#include "aircraft_configuration.h"
#include <cctype>
#include <cmath>
#include <fstream>
#include <initializer_list>
#include <limits>
#include <utility>
#include <json/json.h>

namespace ap {

namespace {

constexpr double MAX_GAIN_MAGNITUDE = 1000.0;
constexpr double MAX_INTEGRAL_LIMIT = 1000000.0;

const Json::Value* findMember(const Json::Value& object,
                              std::initializer_list<const char*> names) {
    if (!object.isObject()) {
        return nullptr;
    }

    for (const char* name : names) {
        if (object.isMember(name)) {
            return &object[name];
        }
    }

    return nullptr;
}

std::string normalizeName(const std::string& value) {
    std::string normalized;
    normalized.reserve(value.size());
    for (unsigned char character : value) {
        if (std::isalnum(character) != 0) {
            normalized.push_back(static_cast<char>(std::tolower(character)));
        }
    }
    return normalized;
}

bool readNumber(const Json::Value& object,
                std::initializer_list<const char*> names,
                double& destination,
                const std::string& path,
                std::string& error,
                bool required) {
    const Json::Value* value = findMember(object, names);
    if (value == nullptr) {
        if (required) {
            error = path + " is required";
            return false;
        }
        return true;
    }

    if (!value->isNumeric() || !std::isfinite(value->asDouble())) {
        error = path + " must be a finite number";
        return false;
    }

    destination = value->asDouble();
    return true;
}

bool readBoolean(const Json::Value& object,
                 std::initializer_list<const char*> names,
                 bool& destination,
                 const std::string& path,
                 std::string& error) {
    const Json::Value* value = findMember(object, names);
    if (value == nullptr) {
        return true;
    }

    if (!value->isBool()) {
        error = path + " must be a boolean";
        return false;
    }

    destination = value->asBool();
    return true;
}

bool readString(const Json::Value& object,
                std::initializer_list<const char*> names,
                std::string& destination,
                const std::string& path,
                std::string& error) {
    const Json::Value* value = findMember(object, names);
    if (value == nullptr) {
        return true;
    }

    if (!value->isString() || value->asString().empty()) {
        error = path + " must be a nonempty string";
        return false;
    }

    destination = value->asString();
    return true;
}

bool readFlapConfigurations(const Json::Value& value,
                            std::vector<FlapConfiguration>& destination,
                            std::string& error) {
    if (!value.isArray() || value.empty()) {
        error = "flight_envelope_params.flap_configurations must be a nonempty array";
        return false;
    }

    std::vector<FlapConfiguration> parsed;
    parsed.reserve(value.size());
    for (Json::ArrayIndex index = 0; index < value.size(); ++index) {
        const Json::Value& entry = value[index];
        if (!entry.isObject()) {
            error = "flight_envelope_params.flap_configurations entries must be objects";
            return false;
        }

        const std::string path = "flight_envelope_params.flap_configurations[" +
                                 std::to_string(index) + "]";
        FlapConfiguration flap;
        if (!readNumber(entry, {"position_deg"}, flap.position_deg,
                        path + ".position_deg", error, true) ||
            !readNumber(entry, {"max_speed_knots"}, flap.max_speed_knots,
                        path + ".max_speed_knots", error, true) ||
            !readNumber(entry, {"min_speed_knots"}, flap.min_speed_knots,
                        path + ".min_speed_knots", error, true) ||
            !readNumber(entry, {"lift_coefficient_mult"}, flap.lift_coefficient_mult,
                        path + ".lift_coefficient_mult", error, true) ||
            !readNumber(entry, {"drag_coefficient_mult"}, flap.drag_coefficient_mult,
                        path + ".drag_coefficient_mult", error, true) ||
            !readString(entry, {"name"}, flap.name, path + ".name", error)) {
            return false;
        }
        if (!entry.isMember("name")) {
            error = path + ".name is required";
            return false;
        }
        parsed.push_back(std::move(flap));
    }

    destination = std::move(parsed);
    return true;
}

bool readLimitRange(const Json::Value& root,
                    std::initializer_list<const char*> names,
                    LimitRange& destination,
                    const std::string& path,
                    std::string& error) {
    const Json::Value* value = findMember(root, names);
    if (value == nullptr) {
        return true;
    }
    if (!value->isObject()) {
        error = path + " must be an object";
        return false;
    }
    return readNumber(*value, {"soft_limit"}, destination.soft_limit,
                      path + ".soft_limit", error, true) &&
           readNumber(*value, {"hard_limit"}, destination.hard_limit,
                      path + ".hard_limit", error, true);
}

bool readEnvelopeLimits(const Json::Value& root,
                        EnvelopeLimits& limits,
                        std::string& error) {
    const Json::Value* values = findMember(root, {"envelope_limits", "flight_envelope_limits"});
    if (values == nullptr) {
        return true;
    }
    if (!values->isObject()) {
        error = "envelope_limits must be an object";
        return false;
    }

    return readLimitRange(*values, {"min_speed_knots", "min_speed"},
                          limits.min_speed_knots, "envelope_limits.min_speed_knots", error) &&
           readLimitRange(*values, {"max_speed_knots", "max_speed"},
                          limits.max_speed_knots, "envelope_limits.max_speed_knots", error) &&
           readLimitRange(*values, {"max_aoa_deg", "max_aoa"},
                          limits.max_aoa_deg, "envelope_limits.max_aoa_deg", error) &&
           readLimitRange(*values, {"min_aoa_deg", "min_aoa"},
                          limits.min_aoa_deg, "envelope_limits.min_aoa_deg", error) &&
           readLimitRange(*values, {"max_bank_angle_deg", "max_bank_angle"},
                          limits.max_bank_angle_deg, "envelope_limits.max_bank_angle_deg", error) &&
           readLimitRange(*values, {"max_pitch_up_deg", "max_pitch_up"},
                          limits.max_pitch_up_deg, "envelope_limits.max_pitch_up_deg", error) &&
           readLimitRange(*values, {"max_pitch_down_deg", "max_pitch_down"},
                          limits.max_pitch_down_deg, "envelope_limits.max_pitch_down_deg", error) &&
           readLimitRange(*values, {"max_load_factor_g", "max_load_factor"},
                          limits.max_load_factor_g, "envelope_limits.max_load_factor_g", error) &&
           readLimitRange(*values, {"min_load_factor_g", "min_load_factor"},
                          limits.min_load_factor_g, "envelope_limits.min_load_factor_g", error) &&
           readNumber(*values, {"vmo_overspeed_margin_knots"},
                      limits.vmo_overspeed_margin_knots,
                      "envelope_limits.vmo_overspeed_margin_knots", error, false) &&
           readNumber(*values, {"aoa_control_accuracy_deg"},
                      limits.aoa_control_accuracy_deg,
                      "envelope_limits.aoa_control_accuracy_deg", error, false) &&
           readNumber(*values, {"max_operating_speed", "vmo_knots"},
                      limits.max_operating_speed,
                      "envelope_limits.max_operating_speed", error, false);
}

bool readStallConfigurationSchedule(const Json::Value& value,
                                    std::vector<StallConfigurationData>& destination,
                                    std::string& error) {
    if (!value.isArray() || value.empty()) {
        error = "stall_protection.configuration_schedule must be a nonempty array";
        return false;
    }

    std::vector<StallConfigurationData> parsed;
    parsed.reserve(value.size());
    for (Json::ArrayIndex index = 0; index < value.size(); ++index) {
        const Json::Value& entry = value[index];
        const std::string path = "stall_protection.configuration_schedule[" +
                                 std::to_string(index) + "]";
        if (!entry.isObject()) {
            error = path + " must be an object";
            return false;
        }

        StallConfigurationData configuration;
        if (!readNumber(entry, {"flap_position_deg"}, configuration.flap_position,
                        path + ".flap_position_deg", error, true) ||
            !readBoolean(entry, {"gear_extended"}, configuration.gear_extended,
                         path + ".gear_extended", error) ||
            !readNumber(entry, {"stall_aoa_deg"}, configuration.stall_aoa_deg,
                        path + ".stall_aoa_deg", error, true) ||
            !readNumber(entry, {"stall_speed_factor"}, configuration.stall_speed_factor,
                        path + ".stall_speed_factor", error, true) ||
            !readNumber(entry, {"warning_margin_deg"}, configuration.warning_margin_deg,
                        path + ".warning_margin_deg", error, true) ||
            !readNumber(entry, {"protection_margin_deg"}, configuration.protection_margin_deg,
                        path + ".protection_margin_deg", error, true) ||
            !readNumber(entry, {"force_gradient_mult"}, configuration.force_gradient_mult,
                        path + ".force_gradient_mult", error, true)) {
            return false;
        }
        if (!entry.isMember("gear_extended")) {
            error = path + ".gear_extended is required";
            return false;
        }
        parsed.push_back(configuration);
    }

    destination = std::move(parsed);
    return true;
}

bool readStallProtectionParameters(const Json::Value& root,
                                   StallProtectionParameters& parameters,
                                   std::string& error) {
    const Json::Value* values = findMember(
        root, {"stall_protection", "stall_protection_params", "stall_params"});
    if (values == nullptr) {
        return true;
    }
    if (!values->isObject()) {
        error = "stall_protection must be an object";
        return false;
    }

    if (!readNumber(*values, {"base_stall_aoa_deg"}, parameters.base_stall_aoa_deg,
                    "stall_protection.base_stall_aoa_deg", error, false) ||
        !readNumber(*values, {"base_stall_speed_kts"}, parameters.base_stall_speed_kts,
                    "stall_protection.base_stall_speed_kts", error, false) ||
        !readNumber(*values, {"warning_margin_deg"}, parameters.warning_margin_deg,
                    "stall_protection.warning_margin_deg", error, false) ||
        !readNumber(*values, {"protection_margin_deg"}, parameters.protection_margin_deg,
                    "stall_protection.protection_margin_deg", error, false) ||
        !readNumber(*values, {"nominal_max_aoa_rate_deg_per_sec"},
                    parameters.nominal_max_aoa_rate_deg_per_sec,
                    "stall_protection.nominal_max_aoa_rate_deg_per_sec", error, false) ||
        !readNumber(*values, {"nominal_max_deceleration_kts_per_sec"},
                    parameters.nominal_max_deceleration_kts_per_sec,
                    "stall_protection.nominal_max_deceleration_kts_per_sec", error, false) ||
        !readNumber(*values, {"warning_annunciation_latency_sec"},
                    parameters.warning_annunciation_latency_sec,
                    "stall_protection.warning_annunciation_latency_sec", error, false) ||
        !readNumber(*values, {"max_stick_shaker_intensity"},
                    parameters.max_stick_shaker_intensity,
                    "stall_protection.max_stick_shaker_intensity", error, false) ||
        !readNumber(*values, {"max_stick_pusher_force"},
                    parameters.max_stick_pusher_force,
                    "stall_protection.max_stick_pusher_force", error, false) ||
        !readNumber(*values, {"max_stick_pusher_force_newtons"},
                    parameters.max_stick_pusher_force_newtons,
                    "stall_protection.max_stick_pusher_force_newtons", error, false) ||
        !readNumber(*values, {"max_stick_pusher_pitch_rate_deg_per_sec"},
                    parameters.max_stick_pusher_pitch_rate_deg_per_sec,
                    "stall_protection.max_stick_pusher_pitch_rate_deg_per_sec", error, false)) {
        return false;
    }

    const Json::Value* schedule = findMember(
        *values, {"configuration_schedule", "stall_schedule"});
    return schedule == nullptr ||
           readStallConfigurationSchedule(*schedule, parameters.configuration_schedule, error);
}

bool readFlightEnvelopeParameters(const Json::Value& root,
                                  FlightEnvelopeParameters& parameters,
                                  std::string& error) {
    const Json::Value* values = findMember(
        root, {"flight_envelope_params", "flight_envelope"});
    if (values == nullptr) {
        return true;
    }
    if (!values->isObject()) {
        error = "flight_envelope_params must be an object";
        return false;
    }

    if (!readNumber(*values, {"mmo", "max_operating_mach"}, parameters.mmo,
                    "flight_envelope_params.mmo", error, false) ||
        !readNumber(*values, {"mach_crossover_altitude_ft", "mmo_crossover_altitude_ft"},
                    parameters.mach_crossover_altitude_ft,
                    "flight_envelope_params.mach_crossover_altitude_ft", error, false) ||
        !readNumber(*values, {"vle_knots", "vle"}, parameters.vle,
                    "flight_envelope_params.vle_knots", error, false) ||
        !readNumber(*values, {"vlo_extend_knots", "vlo_extend"}, parameters.vlo_extend,
                    "flight_envelope_params.vlo_extend_knots", error, false) ||
        !readNumber(*values, {"vlo_retract_knots", "vlo_retract"}, parameters.vlo_retract,
                    "flight_envelope_params.vlo_retract_knots", error, false) ||
        !readNumber(*values, {"clean_max_lift_coefficient"},
                    parameters.clean_max_lift_coefficient,
                    "flight_envelope_params.clean_max_lift_coefficient", error, false) ||
        !readNumber(*values, {"max_bank_angle_with_flaps_deg"},
                    parameters.max_bank_angle_with_flaps_deg,
                    "flight_envelope_params.max_bank_angle_with_flaps_deg", error, false) ||
        !readNumber(*values, {"flap_aoa_increment_deg_per_flap_degree"},
                    parameters.flap_aoa_increment_deg_per_flap_degree,
                    "flight_envelope_params.flap_aoa_increment_deg_per_flap_degree",
                    error, false)) {
        return false;
    }

    const Json::Value* flap_values = findMember(
        *values, {"flap_configurations", "flap_schedule"});
    return flap_values == nullptr ||
           readFlapConfigurations(*flap_values, parameters.flap_configurations, error);
}

bool readControlSurfaces(const Json::Value& values,
                         ConventionalControlSurfaces& surfaces,
                         std::string& error) {
    if (!values.isObject() || values.size() != 4) {
        error = "control_surfaces requires three axes and aileron pitch roll coupling";
        return false;
    }
    const auto readAxis = [&](const char* name, ControlSurfaceParameters& axis) {
        const auto& object = values[name];
        const std::string path = std::string("control_surfaces.") + name;
        if (!object.isObject() || object.size() != 5) {
            error = path + " requires both deflection limits, coefficient, rate and load limit";
            return false;
        }
        const auto read = [&](const char* key, double& value) {
            return readNumber(object, {key}, value, path + "." + key, error, true);
        };
        return read("min_deflection_deg", axis.min_deflection_deg) &&
               read("max_deflection_deg", axis.max_deflection_deg) &&
               read("coefficient_deg", axis.coefficient_deg) &&
               read("max_rate_deg_per_sec", axis.max_rate_deg_per_sec) &&
               read("max_deflection_at_max_load_deg", axis.max_deflection_at_max_load_deg);
    };
    return readAxis("elevator", surfaces.elevator) &&
           readAxis("aileron", surfaces.aileron) &&
           readAxis("rudder", surfaces.rudder) &&
           readNumber(values, {"aileron_pitch_roll_coupling_deg"},
                      surfaces.aileron_pitch_roll_coupling_deg,
                      "control_surfaces.aileron_pitch_roll_coupling_deg", error, true);
}

bool readPidGains(const Json::Value& object,
                  PIDGains& destination,
                  const std::string& path,
                  std::string& error,
                  bool required,
                  bool& present) {
    if (!object.isObject()) {
        error = path + " must be an object";
        return false;
    }

    const bool has_gain_member = findMember(
        object, {"p_gain", "proportional", "kp", "Kp", "p"}) != nullptr;
    present = has_gain_member || findMember(
        object, {"i_gain", "integral", "ki", "Ki", "i"}) != nullptr ||
        findMember(object, {"d_gain", "derivative", "kd", "Kd", "d"}) != nullptr ||
        findMember(object, {"feed_forward", "feedforward", "ff"}) != nullptr ||
        findMember(object, {"max_integral", "integral_limit"}) != nullptr;

    if (!present && !required) {
        return true;
    }

    if (!present && required) {
        error = path + " is required";
        return false;
    }

    if (!readNumber(object, {"p_gain", "proportional", "kp", "Kp", "p"},
                    destination.p_gain, path + ".p_gain", error, true) ||
        !readNumber(object, {"i_gain", "integral", "ki", "Ki", "i"},
                     destination.i_gain, path + ".i_gain", error, true) ||
        !readNumber(object, {"d_gain", "derivative", "kd", "Kd", "d"},
                     destination.d_gain, path + ".d_gain", error, true) ||
        !readNumber(object, {"feed_forward", "feedforward", "ff"},
                     destination.feed_forward, path + ".feed_forward", error, false) ||
        !readNumber(object, {"max_integral", "integral_limit"},
                     destination.max_integral, path + ".max_integral", error, false)) {
        return false;
    }

    return true;
}

bool validatePidGains(const PIDGains& gains,
                      const std::string& path,
                      std::string& error) {
    const bool finite = std::isfinite(gains.p_gain) &&
                        std::isfinite(gains.i_gain) &&
                        std::isfinite(gains.d_gain) &&
                        std::isfinite(gains.feed_forward) &&
                        std::isfinite(gains.max_integral);
    if (!finite) {
        error = path + " contains a nonfinite value";
        return false;
    }

    if (gains.p_gain < 0.0 || gains.i_gain < 0.0 || gains.d_gain < 0.0 ||
        gains.p_gain > MAX_GAIN_MAGNITUDE || gains.i_gain > MAX_GAIN_MAGNITUDE ||
        gains.d_gain > MAX_GAIN_MAGNITUDE ||
        std::abs(gains.feed_forward) > MAX_GAIN_MAGNITUDE ||
        gains.max_integral < 0.0 || gains.max_integral > MAX_INTEGRAL_LIMIT) {
        error = path + " is outside the permitted range";
        return false;
    }

    return true;
}

bool validateControlLawParameters(const ControlLawParameters& parameters,
                                  std::string& error) {
    if (!validatePidGains(parameters.pitch_attitude, "pitch_attitude", error) ||
        !validatePidGains(parameters.roll_attitude, "roll_attitude", error) ||
        !validatePidGains(parameters.yaw_damper, "yaw_damper", error) ||
        !validatePidGains(parameters.altitude_hold, "altitude_hold", error) ||
        !validatePidGains(parameters.heading_hold, "heading_hold", error)) {
        return false;
    }

    if (!parameters.phase_gains_valid) {
        return true;
    }

    for (std::size_t index = 0; index < parameters.phase_gains.size(); ++index) {
        const ControlLawPhaseGains& phase = parameters.phase_gains[index];
        const std::string prefix = "phase_gains[" + std::to_string(index) + "]";
        if (!validatePidGains(phase.pitch_attitude, prefix + ".pitch_attitude", error) ||
            !validatePidGains(phase.roll_attitude, prefix + ".roll_attitude", error) ||
            !validatePidGains(phase.yaw_damper, prefix + ".yaw_damper", error) ||
            !validatePidGains(phase.altitude_hold, prefix + ".altitude_hold", error) ||
            !validatePidGains(phase.heading_hold, prefix + ".heading_hold", error)) {
            return false;
        }
    }

    return true;
}

bool parseAircraftType(const Json::Value& value, AircraftType& type) {
    if (!value.isString()) {
        return false;
    }

    const std::string normalized = normalizeName(value.asString());
    if (normalized == "genericnarrowbody") {
        type = AircraftType::GENERIC_NARROW_BODY;
    } else if (normalized == "genericwidebody") {
        type = AircraftType::GENERIC_WIDE_BODY;
    } else if (normalized == "genericregional" || normalized == "genericregionaljet") {
        type = AircraftType::GENERIC_REGIONAL;
    } else if (normalized == "genericbusiness" || normalized == "genericbusinessjet") {
        type = AircraftType::GENERIC_BUSINESS;
    } else if (normalized == "genericcommuter" || normalized == "genericcommuterturboprop") {
        type = AircraftType::GENERIC_COMMUTER;
    } else if (normalized == "custom") {
        type = AircraftType::CUSTOM;
    } else if (normalized == "boeing737800" || normalized == "b737800" ||
               normalized == "airbusa320200" || normalized == "a320200" ||
               normalized == "boeing777300er" || normalized == "b777300er" ||
               normalized == "airbusa350900" || normalized == "a350900" ||
               normalized == "embraer175" || normalized == "e175" ||
               normalized == "crj900" || normalized == "gulfstreamg550" ||
               normalized == "atr72") {
        type = AircraftType::CUSTOM;
    } else {
        return false;
    }

    return true;
}

const Json::Value* phaseMember(const Json::Value& phase_values, std::size_t index) {
    if (phase_values.isArray()) {
        return index < phase_values.size()
            ? &phase_values[static_cast<Json::ArrayIndex>(index)]
            : nullptr;
    }

    if (!phase_values.isObject()) {
        return nullptr;
    }

    static constexpr const char* PHASE_NAMES[CONTROL_LAW_PHASE_COUNT] = {
        "takeoff", "climb", "cruise", "descent", "approach", "landing", "go_around"
    };
    const Json::Value* direct_value = findMember(phase_values, {PHASE_NAMES[index]});
    if (direct_value != nullptr) {
        return direct_value;
    }

    for (const std::string& member_name : phase_values.getMemberNames()) {
        if (normalizeName(member_name) == normalizeName(PHASE_NAMES[index])) {
            return &phase_values[member_name];
        }
    }

    return nullptr;
}

bool parsePhaseGains(const Json::Value& phase_values,
                     ControlLawParameters& parameters,
                     std::string& error) {
    if (!phase_values.isArray() && !phase_values.isObject()) {
        error = "phase_gains must be an array or an object";
        return false;
    }

    for (std::size_t index = 0; index < parameters.phase_gains.size(); ++index) {
        ControlLawPhaseGains& phase = parameters.phase_gains[index];
        phase.pitch_attitude = parameters.pitch_attitude;
        phase.roll_attitude = parameters.roll_attitude;
        phase.yaw_damper = parameters.yaw_damper;
        phase.altitude_hold = parameters.altitude_hold;
        phase.heading_hold = parameters.heading_hold;

        const Json::Value* phase_value = phaseMember(phase_values, index);
        if (phase_value == nullptr) {
            continue;
        }
        if (!phase_value->isObject()) {
            error = "phase_gains entry must be an object";
            return false;
        }

        bool present = false;
        const Json::Value* pitch_value = findMember(*phase_value, {"pitch_attitude", "pitch"});
        if (pitch_value != nullptr &&
            !readPidGains(*pitch_value, phase.pitch_attitude,
                          "phase_gains entry pitch_attitude", error, false, present)) {
            return false;
        }

        const Json::Value* roll_value = findMember(*phase_value, {"roll_attitude", "roll"});
        if (roll_value != nullptr &&
            !readPidGains(*roll_value, phase.roll_attitude, "phase_gains entry roll_attitude",
                          error, false, present)) {
            return false;
        }

        const Json::Value* yaw_value = findMember(*phase_value, {"yaw_damper", "yaw"});
        if (yaw_value != nullptr &&
            !readPidGains(*yaw_value, phase.yaw_damper, "phase_gains entry yaw_damper",
                          error, false, present)) {
            return false;
        }

        const Json::Value* altitude_value = findMember(*phase_value, {"altitude_hold", "altitude"});
        if (altitude_value != nullptr &&
            !readPidGains(*altitude_value, phase.altitude_hold, "phase_gains entry altitude_hold",
                          error, false, present)) {
            return false;
        }

        const Json::Value* heading_value = findMember(*phase_value, {"heading_hold", "heading"});
        if (heading_value != nullptr &&
            !readPidGains(*heading_value, phase.heading_hold, "phase_gains entry heading_hold",
                          error, false, present)) {
            return false;
        }
    }

    parameters.phase_gains_valid = true;
    return true;
}

bool validateConfiguration(const AircraftConfiguration& config, std::string& error) {
    if (config.name.empty() || config.aircraft_id.empty()) {
        error = "aircraft name and aircraft id are required";
        return false;
    }

    if (!std::isfinite(config.mass_kg) || config.mass_kg <= 0.0 ||
        !std::isfinite(config.wing_area_m2) || config.wing_area_m2 <= 0.0 ||
        !std::isfinite(config.wing_span_m) || config.wing_span_m <= 0.0 ||
        !std::isfinite(config.mean_aerodynamic_chord_m) ||
        config.mean_aerodynamic_chord_m <= 0.0) {
        error = "aircraft physical parameters are invalid";
        return false;
    }

    if (!validateEnvelopeLimits(config.envelope_limits, &error) ||
        !validateStallProtectionParameters(config.stall_params, &error) ||
        !validateControlLawParameters(config.control_law_params, error) ||
        !validateControlSurfaces(config, &error)) {
        return false;
    }

    const auto& response = config.aoa_response;
    if (!std::isfinite(response.pitch_inertia_kg_m2) || response.pitch_inertia_kg_m2 < 0.0 ||
        !std::isfinite(response.trim_aoa_deg) ||
        !std::isfinite(response.pitch_moment_aoa_per_rad) || response.pitch_moment_aoa_per_rad > 0.0 ||
        !std::isfinite(response.pitch_moment_elevator) || response.pitch_moment_elevator >= 0.0 ||
        !std::isfinite(response.pitch_damping_per_sec) || response.pitch_damping_per_sec < 0.0 ||
        !std::isfinite(response.lift_curve_slope_per_rad) || response.lift_curve_slope_per_rad < 0.0 ||
        !std::isfinite(response.prediction_horizon_sec) || response.prediction_horizon_sec < 0.1 ||
        response.prediction_horizon_sec > 2.0 ||
        !std::isfinite(response.response_delay_sec) || response.response_delay_sec < 0.0 ||
        response.response_delay_sec >= response.prediction_horizon_sec) {
        error = "angle of attack response parameters are invalid";
        return false;
    }

    if (!validateApproachEnvelopeMargins(
            config.approach_envelope_margins,
            config.envelope_limits,
            config.control_law_params.max_roll_rate_deg_s,
            &error)) {
        return false;
    }

    if (!validateFlightEnvelopeParameters(config.flight_envelope_params, &error)) {
        return false;
    }

    if (config.gain_calibration.flight_test_validated &&
        (config.gain_calibration.aerodynamic_data_reference.empty() ||
         config.gain_calibration.flight_test_data_reference.empty() ||
         config.gain_calibration.validation_report_reference.empty() ||
         config.gain_calibration.configuration_revision.empty())) {
        error = "validated gains require calibration references and a revision";
        return false;
    }

    return true;
}

}

bool validateControlSurfaces(const AircraftConfiguration& config, std::string* error) {
    const auto fail = [error](const char* name) {
        if (error) *error = std::string("Invalid control_surfaces settings for ") + name;
        return false;
    };
    const auto validPosition = [](Degrees value) {
        // A stop between actuator increments could round past the permitted travel.
        const double steps = value / ACTUATOR_COMMAND_RESOLUTION_DEG;
        return std::isfinite(steps) && std::abs(steps - std::round(steps)) <= 1e-9;
    };
    const auto validAxis = [&](const ControlSurfaceParameters& axis,
                               const ControlSurfaceParameters& limits) {
        return validPosition(axis.min_deflection_deg) &&
               validPosition(axis.max_deflection_deg) &&
               axis.min_deflection_deg >= limits.min_deflection_deg &&
               axis.max_deflection_deg <= limits.max_deflection_deg &&
               validPosition(axis.max_deflection_at_max_load_deg) &&
               axis.max_deflection_at_max_load_deg >= ACTUATOR_COMMAND_RESOLUTION_DEG &&
               axis.max_deflection_at_max_load_deg <= limits.max_deflection_at_max_load_deg &&
               axis.max_deflection_at_max_load_deg <= axis.max_deflection_deg &&
               axis.max_deflection_at_max_load_deg <= -axis.min_deflection_deg &&
               std::isfinite(axis.coefficient_deg) &&
               axis.coefficient_deg > 0.0 && axis.coefficient_deg <= limits.coefficient_deg &&
               std::isfinite(axis.max_rate_deg_per_sec) &&
               axis.max_rate_deg_per_sec > 0.0 &&
               axis.max_rate_deg_per_sec <= limits.max_rate_deg_per_sec;
    };
    const auto& surfaces = config.control_surfaces;
    const auto& limits = CONVENTIONAL_SURFACE_LIMITS;
    if (!validAxis(surfaces.elevator, limits.elevator)) return fail("elevator");
    if (!validAxis(surfaces.aileron, limits.aileron) ||
        !std::isfinite(surfaces.aileron_pitch_roll_coupling_deg) ||
        std::abs(surfaces.aileron_pitch_roll_coupling_deg) >= surfaces.aileron.coefficient_deg) {
        return fail("aileron");
    }
    if (!validAxis(surfaces.rudder, limits.rudder)) return fail("rudder");
    const auto& load = config.envelope_limits.max_load_factor_g;
    if (!std::isfinite(load.soft_limit) || load.soft_limit <= 1.0 ||
        !std::isfinite(load.hard_limit) || load.soft_limit > load.hard_limit) {
        return fail("load factor");
    }
    if (error) error->clear();
    return true;
}

bool validateApproachEnvelopeMargins(
    const ApproachEnvelopeMargins& margins,
    const EnvelopeLimits& envelope_limits,
    double max_roll_rate_deg_s,
    std::string* error) {
    const auto fail = [error](const std::string& message) {
        if (error != nullptr) {
            *error = message;
        }
        return false;
    };

    const bool numeric_values_are_finite =
        std::isfinite(margins.pitch_margin_percent) &&
        std::isfinite(margins.bank_margin_percent) &&
        std::isfinite(margins.roll_rate_margin_dps) &&
        std::isfinite(margins.speed_margin_kts);
    if (!numeric_values_are_finite) {
        return fail("approach envelope margins contain a nonfinite value");
    }

    if (!margins.configured) {
        if (margins.pitch_margin_percent != 0.0 ||
            margins.bank_margin_percent != 0.0 ||
            margins.roll_rate_margin_dps != 0.0 ||
            margins.speed_margin_kts != 0.0 ||
            margins.aircraft_data_validated ||
            !margins.aircraft_data_reference.empty() ||
            !margins.validation_report_reference.empty() ||
            !margins.configuration_revision.empty()) {
            return fail("approach envelope margins are only partially configured");
        }
        if (error != nullptr) {
            error->clear();
        }
        return true;
    }

    if (!margins.aircraft_data_validated ||
        margins.aircraft_data_reference.empty() ||
        margins.validation_report_reference.empty() ||
        margins.configuration_revision.empty()) {
        return fail("approach envelope margins require validated aircraft data references");
    }

    if (margins.pitch_margin_percent <= 0.0 ||
        margins.pitch_margin_percent > 50.0 ||
        margins.bank_margin_percent <= 0.0 ||
        margins.bank_margin_percent > 50.0 ||
        !std::isfinite(max_roll_rate_deg_s) ||
        max_roll_rate_deg_s <= 0.0 ||
        margins.roll_rate_margin_dps <= 0.0 ||
        margins.roll_rate_margin_dps >= max_roll_rate_deg_s) {
        return fail("approach envelope attitude margins are outside the permitted range");
    }

    const double minimum_speed = envelope_limits.min_speed_knots.hard_limit;
    const double maximum_speed = envelope_limits.max_speed_knots.hard_limit;
    if (!std::isfinite(minimum_speed) || !std::isfinite(maximum_speed) ||
        minimum_speed <= 0.0 || maximum_speed <= minimum_speed ||
        margins.speed_margin_kts <= 0.0 ||
        margins.speed_margin_kts * 2.0 >= maximum_speed - minimum_speed) {
        return fail("approach envelope speed margin is outside the permitted range");
    }

    if (error != nullptr) {
        error->clear();
    }
    return true;
}

bool validateFlightEnvelopeParameters(
    const FlightEnvelopeParameters& parameters,
    std::string* error) {
    const auto fail = [error](const std::string& message) {
        if (error != nullptr) {
            *error = message;
        }
        return false;
    };

    if (!std::isfinite(parameters.mmo) || parameters.mmo <= 0.0 || parameters.mmo >= 3.0 ||
        !std::isfinite(parameters.mach_crossover_altitude_ft) ||
        parameters.mach_crossover_altitude_ft < 0.0 ||
        parameters.mach_crossover_altitude_ft > 65000.0 ||
        !std::isfinite(parameters.vle) || parameters.vle <= 0.0 ||
        !std::isfinite(parameters.vlo_extend) || parameters.vlo_extend <= 0.0 ||
        !std::isfinite(parameters.vlo_retract) || parameters.vlo_retract <= 0.0 ||
        parameters.vlo_extend > parameters.vle || parameters.vlo_retract > parameters.vle ||
        !std::isfinite(parameters.clean_max_lift_coefficient) ||
        parameters.clean_max_lift_coefficient <= 0.0 ||
        parameters.clean_max_lift_coefficient > 10.0 ||
        !std::isfinite(parameters.max_bank_angle_with_flaps_deg) ||
        parameters.max_bank_angle_with_flaps_deg <= 0.0 ||
        parameters.max_bank_angle_with_flaps_deg >= 90.0 ||
        !std::isfinite(parameters.flap_aoa_increment_deg_per_flap_degree) ||
        parameters.flap_aoa_increment_deg_per_flap_degree < 0.0 ||
        parameters.flap_aoa_increment_deg_per_flap_degree > 5.0) {
        return fail("flight envelope parameters are outside valid ranges");
    }

    if (parameters.flap_configurations.empty() ||
        !std::isfinite(parameters.flap_configurations.front().position_deg) ||
        std::abs(parameters.flap_configurations.front().position_deg) > 1.0e-6) {
        return fail("flap schedule must start with the clean configuration at zero degrees");
    }

    double previous_position = -1.0;
    double previous_max_speed = std::numeric_limits<double>::infinity();
    double previous_min_speed = std::numeric_limits<double>::infinity();
    for (const auto& flap : parameters.flap_configurations) {
        if (!std::isfinite(flap.position_deg) || flap.position_deg < 0.0 ||
            flap.position_deg > 90.0 || flap.position_deg <= previous_position ||
            !std::isfinite(flap.max_speed_knots) || flap.max_speed_knots <= 0.0 ||
            !std::isfinite(flap.min_speed_knots) || flap.min_speed_knots <= 0.0 ||
            flap.min_speed_knots >= flap.max_speed_knots ||
            flap.max_speed_knots > previous_max_speed ||
            flap.min_speed_knots > previous_min_speed ||
            !std::isfinite(flap.lift_coefficient_mult) ||
            flap.lift_coefficient_mult <= 0.0 || flap.lift_coefficient_mult > 10.0 ||
            !std::isfinite(flap.drag_coefficient_mult) ||
            flap.drag_coefficient_mult <= 0.0 || flap.drag_coefficient_mult > 10.0 ||
            flap.name.empty()) {
            return fail("flap schedule contains invalid or inconsistent entries");
        }
        previous_position = flap.position_deg;
        previous_max_speed = flap.max_speed_knots;
        previous_min_speed = flap.min_speed_knots;
    }

    if (error != nullptr) {
        error->clear();
    }
    return true;
}

bool validateEnvelopeLimits(const EnvelopeLimits& limits, std::string* error) {
    const auto fail = [error](const std::string& message) {
        if (error != nullptr) {
            *error = message;
        }
        return false;
    };
    const auto finiteRange = [](const LimitRange& range) {
        return std::isfinite(range.soft_limit) && std::isfinite(range.hard_limit);
    };

    if (!finiteRange(limits.min_speed_knots) ||
        limits.min_speed_knots.hard_limit <= 0.0 ||
        limits.min_speed_knots.soft_limit < limits.min_speed_knots.hard_limit) {
        return fail("minimum speed limits must be finite, positive and ordered");
    }
    if (!finiteRange(limits.max_speed_knots) ||
        limits.max_speed_knots.soft_limit <= 0.0 ||
        limits.max_speed_knots.hard_limit < limits.max_speed_knots.soft_limit) {
        return fail("maximum speed limits must be finite, positive and ordered");
    }
    if (limits.min_speed_knots.soft_limit >= limits.max_speed_knots.soft_limit ||
        limits.min_speed_knots.soft_limit >= limits.max_operating_speed - limits.vmo_overspeed_margin_knots) {
        return fail("minimum and maximum speed warning ranges must leave a normal operating band");
    }
    if (!finiteRange(limits.max_aoa_deg) ||
        limits.max_aoa_deg.soft_limit <= 0.0 ||
        limits.max_aoa_deg.hard_limit < limits.max_aoa_deg.soft_limit) {
        return fail("maximum AoA limits must be finite, positive and ordered");
    }
    if (!finiteRange(limits.min_aoa_deg) ||
        limits.min_aoa_deg.soft_limit < limits.min_aoa_deg.hard_limit ||
        limits.min_aoa_deg.soft_limit >= limits.max_aoa_deg.soft_limit) {
        return fail("minimum AoA limits must be finite and ordered");
    }
    if (!finiteRange(limits.max_bank_angle_deg) ||
        limits.max_bank_angle_deg.soft_limit <= 0.0 ||
        limits.max_bank_angle_deg.hard_limit >= 90.0 ||
        limits.max_bank_angle_deg.hard_limit < limits.max_bank_angle_deg.soft_limit) {
        return fail("bank angle limits must be finite, positive and ordered below 90 degrees");
    }
    if (!finiteRange(limits.max_pitch_up_deg) ||
        limits.max_pitch_up_deg.soft_limit <= 0.0 ||
        limits.max_pitch_up_deg.hard_limit < limits.max_pitch_up_deg.soft_limit) {
        return fail("pitch up limits must be finite, positive and ordered");
    }
    const bool pitch_down_limits_are_positive =
        limits.max_pitch_down_deg.soft_limit > 0.0 &&
        limits.max_pitch_down_deg.hard_limit > 0.0;
    const bool pitch_down_limits_are_negative =
        limits.max_pitch_down_deg.soft_limit < 0.0 &&
        limits.max_pitch_down_deg.hard_limit < 0.0;
    if (!finiteRange(limits.max_pitch_down_deg) ||
        (!pitch_down_limits_are_positive && !pitch_down_limits_are_negative) ||
        std::abs(limits.max_pitch_down_deg.hard_limit) <
            std::abs(limits.max_pitch_down_deg.soft_limit)) {
        return fail("pitch down limits must have one sign and ordered magnitudes");
    }
    if (!finiteRange(limits.max_load_factor_g) ||
        limits.max_load_factor_g.soft_limit <= 1.0 ||
        limits.max_load_factor_g.hard_limit < limits.max_load_factor_g.soft_limit) {
        return fail("maximum load factor limits must be finite and ordered above 1 g");
    }
    if (!finiteRange(limits.min_load_factor_g) ||
        limits.min_load_factor_g.soft_limit >= 1.0 ||
        limits.min_load_factor_g.soft_limit < limits.min_load_factor_g.hard_limit) {
        return fail("minimum load factor limits must be finite and ordered");
    }
    if (!std::isfinite(limits.vmo_overspeed_margin_knots) ||
        limits.vmo_overspeed_margin_knots < REQUIRED_VMO_OVERSPEED_MARGIN_KNOTS ||
        !std::isfinite(limits.max_operating_speed) ||
        limits.max_operating_speed <= limits.vmo_overspeed_margin_knots) {
        return fail("VMO and its protection margin are invalid");
    }
    if (!std::isfinite(limits.aoa_control_accuracy_deg) ||
        limits.aoa_control_accuracy_deg <= 0.0) {
        return fail("AoA control accuracy must be finite and positive");
    }

    if (error != nullptr) {
        error->clear();
    }
    return true;
}

bool validateStallProtectionParameters(
    const StallProtectionParameters& parameters,
    std::string* error) {
    const auto fail = [error](const std::string& message) {
        if (error != nullptr) {
            *error = message;
        }
        return false;
    };

    if (!std::isfinite(parameters.base_stall_aoa_deg) ||
        parameters.base_stall_aoa_deg <= parameters.warning_margin_deg ||
        parameters.base_stall_aoa_deg > 40.0 ||
        !std::isfinite(parameters.base_stall_speed_kts) ||
        parameters.base_stall_speed_kts <= 0.0 ||
        !std::isfinite(parameters.warning_margin_deg) ||
        parameters.warning_margin_deg <= 0.0 ||
        !std::isfinite(parameters.protection_margin_deg) ||
        parameters.protection_margin_deg <= 0.0 ||
        parameters.protection_margin_deg > parameters.warning_margin_deg ||
        !std::isfinite(parameters.nominal_max_aoa_rate_deg_per_sec) ||
        parameters.nominal_max_aoa_rate_deg_per_sec <= 0.0 ||
        !std::isfinite(parameters.nominal_max_deceleration_kts_per_sec) ||
        parameters.nominal_max_deceleration_kts_per_sec <= 0.0 ||
        !std::isfinite(parameters.warning_annunciation_latency_sec) ||
        parameters.warning_annunciation_latency_sec < 0.0 ||
        !std::isfinite(parameters.max_stick_shaker_intensity) ||
        parameters.max_stick_shaker_intensity <= 0.0 ||
        parameters.max_stick_shaker_intensity > 1.0 ||
        !std::isfinite(parameters.max_stick_pusher_force) ||
        parameters.max_stick_pusher_force <= 0.0 ||
        parameters.max_stick_pusher_force > 1.0 ||
        !std::isfinite(parameters.max_stick_pusher_force_newtons) ||
        parameters.max_stick_pusher_force_newtons <= 0.0 ||
        !std::isfinite(parameters.max_stick_pusher_pitch_rate_deg_per_sec) ||
        parameters.max_stick_pusher_pitch_rate_deg_per_sec <= 0.0) {
        return fail("stall protection parameters are outside valid ranges");
    }

    for (std::size_t index = 0; index < parameters.configuration_schedule.size(); ++index) {
        const auto configuration =
            parameters.resolveConfiguration(parameters.configuration_schedule[index]);
        if (!std::isfinite(configuration.flap_position) ||
            configuration.flap_position < 0.0 ||
            (configuration.flap_position == 0.0 && !configuration.gear_extended) ||
            configuration.flap_position > 90.0 ||
            !std::isfinite(configuration.stall_aoa_deg) ||
            configuration.stall_aoa_deg <= configuration.warning_margin_deg ||
            configuration.stall_aoa_deg > 40.0 ||
            !std::isfinite(configuration.stall_speed_factor) ||
            configuration.stall_speed_factor <= 0.0 ||
            configuration.stall_speed_factor > 10.0 ||
            !std::isfinite(configuration.warning_margin_deg) ||
            configuration.warning_margin_deg <= 0.0 ||
            !std::isfinite(configuration.protection_margin_deg) ||
            configuration.protection_margin_deg <= 0.0 ||
            configuration.protection_margin_deg > configuration.warning_margin_deg ||
            !std::isfinite(configuration.force_gradient_mult) ||
            configuration.force_gradient_mult <= 0.0 ||
            configuration.force_gradient_mult > 10.0) {
            return fail("stall configuration schedule contains invalid entries");
        }
        for (std::size_t previous = 0; previous < index; ++previous) {
            const auto& other = parameters.configuration_schedule[previous];
            if (other.gear_extended == configuration.gear_extended &&
                std::abs(other.flap_position - configuration.flap_position) <= 1.0e-6) {
                return fail("stall configuration schedule contains duplicate flap and gear entries");
            }
        }
    }

    if (error != nullptr) {
        error->clear();
    }
    return true;
}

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
    last_error_.clear();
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
    if (it == configurations_.end()) {
        last_error_ = "aircraft configuration is not registered";
        return false;
    }

    std::string validation_error;
    if (!validateConfiguration(it->second, validation_error)) {
        last_error_ = validation_error;
        return false;
    }

    current_config_ = it->second;
    last_error_.clear();
    return true;
}

bool AircraftConfigurationManager::loadConfigurationFromFile(const std::string& filename) {
    last_error_.clear();

    if (filename.empty()) {
        last_error_ = "configuration filename is empty";
        return false;
    }

    std::ifstream input(filename);
    if (!input.is_open()) {
        last_error_ = "configuration file could not be opened";
        return false;
    }

    Json::CharReaderBuilder reader_builder;
    reader_builder["collectComments"] = false;
    reader_builder["rejectDupKeys"] = true;
    Json::Value root;
    std::string parse_errors;
    if (!Json::parseFromStream(reader_builder, input, &root, &parse_errors)) {
        last_error_ = "configuration file is not valid JSON: " + parse_errors;
        return false;
    }

    if (!root.isObject()) {
        last_error_ = "configuration root must be an object";
        return false;
    }

    AircraftType requested_type = current_config_.type;
    const Json::Value* type_value = findMember(root, {"aircraft_type", "type"});
    if (type_value != nullptr) {
        if (!parseAircraftType(*type_value, requested_type)) {
            last_error_ = "aircraft_type is not recognized";
            return false;
        }
    }

    AircraftConfiguration loaded = current_config_;
    const auto predefined = configurations_.find(requested_type);
    if (requested_type != AircraftType::CUSTOM && predefined != configurations_.end()) {
        loaded = predefined->second;
    } else {
        loaded.control_surfaces = {};
        // Omitted stall settings belong to this aircraft, never the previous selection.
        loaded.stall_params = {};
    }
    loaded.type = requested_type;
    loaded.approach_envelope_margins = {};

    if (type_value != nullptr && requested_type == AircraftType::CUSTOM &&
        !root.isMember("name") && !root.isMember("aircraft_name")) {
        loaded.name = type_value->asString();
    }

    std::string parse_error;
    if (!readString(root, {"name", "aircraft_name"}, loaded.name, "name", parse_error) ||
        !readString(root, {"aircraft_id", "tail_number", "tail_id"}, loaded.aircraft_id,
                    "aircraft_id", parse_error)) {
        last_error_ = parse_error;
        return false;
    }

    const Json::Value* physical_values = findMember(
        root, {"physical_parameters", "aircraft_parameters"});
    if (physical_values != nullptr && !physical_values->isObject()) {
        last_error_ = "physical_parameters must be an object";
        return false;
    }
    const Json::Value& physical = physical_values != nullptr ? *physical_values : root;

    const auto readPhysical = [&](std::initializer_list<const char*> names,
                                  double& destination,
                                  const std::string& path) {
        return readNumber(physical, names, destination, path, parse_error, false);
    };

    if (!readPhysical({"mass_kg"}, loaded.mass_kg, "mass_kg") ||
        !readPhysical({"mtow_kg"}, loaded.mtow_kg, "mtow_kg") ||
        !readPhysical({"mtow_lbs"}, loaded.mtow_lbs, "mtow_lbs") ||
        !readPhysical({"num_engines"}, loaded.num_engines, "num_engines") ||
        !readPhysical({"wing_area_m2"}, loaded.wing_area_m2, "wing_area_m2") ||
        !readPhysical({"wing_span_m"}, loaded.wing_span_m, "wing_span_m") ||
        !readPhysical({"mean_aerodynamic_chord_m"}, loaded.mean_aerodynamic_chord_m,
                      "mean_aerodynamic_chord_m")) {
        last_error_ = parse_error;
        return false;
    }

    const Json::Value* response_values = findMember(root, {"aoa_response"});
    if (response_values != nullptr) {
        if (!response_values->isObject()) {
            last_error_ = "aoa_response must be an object";
            return false;
        }
        auto& response = loaded.aoa_response;
        const auto readResponse = [&](const char* name, double& destination) {
            return readNumber(*response_values, {name}, destination,
                              std::string("aoa_response.") + name, parse_error, true);
        };
        if (!readResponse("pitch_inertia_kg_m2", response.pitch_inertia_kg_m2) ||
            !readResponse("trim_aoa_deg", response.trim_aoa_deg) ||
            !readResponse("pitch_moment_aoa_per_rad", response.pitch_moment_aoa_per_rad) ||
            !readResponse("pitch_moment_elevator", response.pitch_moment_elevator) ||
            !readResponse("pitch_damping_per_sec", response.pitch_damping_per_sec) ||
            !readResponse("lift_curve_slope_per_rad", response.lift_curve_slope_per_rad) ||
            !readResponse("prediction_horizon_sec", response.prediction_horizon_sec) ||
            !readResponse("response_delay_sec", response.response_delay_sec)) {
            last_error_ = parse_error;
            return false;
        }
    }

    if (root.isMember("control_surfaces") &&
        !readControlSurfaces(root["control_surfaces"], loaded.control_surfaces, parse_error)) {
        last_error_ = parse_error;
        return false;
    }

    if (!readFlightEnvelopeParameters(root, loaded.flight_envelope_params, parse_error)) {
        last_error_ = parse_error;
        return false;
    }

    if (!readEnvelopeLimits(root, loaded.envelope_limits, parse_error) ||
        !readStallProtectionParameters(root, loaded.stall_params, parse_error)) {
        last_error_ = parse_error;
        return false;
    }

    const Json::Value* control_values = findMember(
        root, {"control_law_params", "control_law_parameters", "control_law",
               "control_law_gains", "gains"});
    if (control_values == nullptr) {
        control_values = findMember(root, {"pitch_attitude", "pitch", "roll_attitude", "roll",
                                           "yaw_damper", "yaw"});
        if (control_values == nullptr) {
            last_error_ = "control_law_params is required";
            return false;
        }
        control_values = &root;
    }
    if (!control_values->isObject()) {
        last_error_ = "control_law_params must be an object";
        return false;
    }

    const auto readRequiredGains = [&](std::initializer_list<const char*> names,
                                       PIDGains& destination,
                                       const std::string& path) {
        const Json::Value* value = findMember(*control_values, names);
        if (value == nullptr) {
            parse_error = path + " is required";
            return false;
        }
        bool present = false;
        return readPidGains(*value, destination, path, parse_error, true, present);
    };

    const auto readOptionalGains = [&](std::initializer_list<const char*> names,
                                       PIDGains& destination,
                                       const std::string& path) {
        const Json::Value* value = findMember(*control_values, names);
        if (value == nullptr) {
            return true;
        }
        bool present = false;
        return readPidGains(*value, destination, path, parse_error, false, present);
    };

    if (!readRequiredGains({"pitch_attitude", "pitch"},
                           loaded.control_law_params.pitch_attitude, "pitch_attitude") ||
        !readRequiredGains({"roll_attitude", "roll"},
                           loaded.control_law_params.roll_attitude, "roll_attitude") ||
        !readRequiredGains({"yaw_damper", "yaw"},
                           loaded.control_law_params.yaw_damper, "yaw_damper") ||
        !readOptionalGains({"altitude_hold", "altitude"},
                           loaded.control_law_params.altitude_hold, "altitude_hold") ||
        !readOptionalGains({"heading_hold", "heading"},
                           loaded.control_law_params.heading_hold, "heading_hold")) {
        last_error_ = parse_error;
        return false;
    }

    const Json::Value* phase_values = findMember(
        *control_values, {"phase_gains", "phase_gain_schedule"});
    if (phase_values == nullptr) {
        phase_values = findMember(root, {"phase_gains", "phase_gain_schedule"});
    }
    if (phase_values != nullptr &&
        !parsePhaseGains(*phase_values, loaded.control_law_params, parse_error)) {
        last_error_ = parse_error;
        return false;
    }

    const Json::Value* calibration_values = findMember(
        root, {"gain_calibration", "calibration"});
    if (calibration_values != nullptr && !calibration_values->isObject()) {
        last_error_ = "gain_calibration must be an object";
        return false;
    }
    if (calibration_values != nullptr &&
        (!readString(*calibration_values,
                     {"aerodynamic_data_reference", "aerodynamic_reference"},
                     loaded.gain_calibration.aerodynamic_data_reference,
                     "gain_calibration.aerodynamic_data_reference", parse_error) ||
         !readString(*calibration_values,
                     {"flight_test_data_reference", "flight_test_reference"},
                     loaded.gain_calibration.flight_test_data_reference,
                     "gain_calibration.flight_test_data_reference", parse_error) ||
         !readString(*calibration_values,
                     {"validation_report_reference", "validation_reference"},
                     loaded.gain_calibration.validation_report_reference,
                     "gain_calibration.validation_report_reference", parse_error) ||
         !readString(*calibration_values,
                     {"configuration_revision", "revision"},
                     loaded.gain_calibration.configuration_revision,
                     "gain_calibration.configuration_revision", parse_error) ||
         !readBoolean(*calibration_values,
                      {"flight_test_validated", "validated"},
                      loaded.gain_calibration.flight_test_validated,
                      "gain_calibration.flight_test_validated", parse_error))) {
        last_error_ = parse_error;
        return false;
    }

    const Json::Value* approach_margin_values = findMember(
        root, {"approach_envelope_margins"});
    if (approach_margin_values != nullptr) {
        if (!approach_margin_values->isObject()) {
            last_error_ = "approach_envelope_margins must be an object";
            return false;
        }

        ApproachEnvelopeMargins& margins = loaded.approach_envelope_margins;
        margins.configured = true;
        const auto readRequiredMarginString = [&](std::initializer_list<const char*> names,
                                                  std::string& destination,
                                                  const std::string& path) {
            if (findMember(*approach_margin_values, names) == nullptr) {
                parse_error = path + " is required";
                return false;
            }
            return readString(*approach_margin_values, names, destination, path, parse_error);
        };

        if (!readNumber(*approach_margin_values, {"pitch_margin_percent"},
                        margins.pitch_margin_percent,
                        "approach_envelope_margins.pitch_margin_percent", parse_error, true) ||
            !readNumber(*approach_margin_values, {"bank_margin_percent"},
                        margins.bank_margin_percent,
                        "approach_envelope_margins.bank_margin_percent", parse_error, true) ||
            !readNumber(*approach_margin_values, {"roll_rate_margin_dps"},
                        margins.roll_rate_margin_dps,
                        "approach_envelope_margins.roll_rate_margin_dps", parse_error, true) ||
            !readNumber(*approach_margin_values, {"speed_margin_kts"},
                        margins.speed_margin_kts,
                        "approach_envelope_margins.speed_margin_kts", parse_error, true) ||
            !readRequiredMarginString({"aircraft_data_reference"},
                                      margins.aircraft_data_reference,
                                      "approach_envelope_margins.aircraft_data_reference") ||
            !readRequiredMarginString({"validation_report_reference"},
                                      margins.validation_report_reference,
                                      "approach_envelope_margins.validation_report_reference") ||
            !readRequiredMarginString({"configuration_revision"},
                                      margins.configuration_revision,
                                      "approach_envelope_margins.configuration_revision")) {
            last_error_ = parse_error;
            return false;
        }

        if (findMember(*approach_margin_values, {"aircraft_data_validated"}) == nullptr ||
            !readBoolean(*approach_margin_values, {"aircraft_data_validated"},
                         margins.aircraft_data_validated,
                         "approach_envelope_margins.aircraft_data_validated", parse_error)) {
            last_error_ = parse_error.empty()
                ? "approach_envelope_margins.aircraft_data_validated is required"
                : parse_error;
            return false;
        }
    }

    std::string validation_error;
    if (!validateConfiguration(loaded, validation_error)) {
        last_error_ = validation_error;
        return false;
    }

    configurations_[loaded.type] = loaded;
    current_config_ = loaded;
    last_error_.clear();
    return true;
}

// Get the current aircraft configuration
const AircraftConfiguration& AircraftConfigurationManager::getConfiguration() const {
    return current_config_;
}

const std::string& AircraftConfigurationManager::getLastError() const noexcept {
    return last_error_;
}

// Set a custom aircraft configuration
void AircraftConfigurationManager::setCustomConfiguration(const AircraftConfiguration& config) {
    AircraftConfiguration candidate = config;
    candidate.type = AircraftType::CUSTOM;
    if (candidate.name.empty()) {
        candidate.name = "Custom Aircraft";
    }
    if (!validateEnvelopeLimits(candidate.envelope_limits, &last_error_) ||
        !validateFlightEnvelopeParameters(candidate.flight_envelope_params, &last_error_) ||
        !validateStallProtectionParameters(candidate.stall_params, &last_error_) ||
        !validateControlSurfaces(candidate, &last_error_)) {
        return;
    }
    current_config_ = std::move(candidate);
    
    // Also store in configurations map
    configurations_[AircraftType::CUSTOM] = current_config_;
    last_error_.clear();
}

// Register a new aircraft configuration
void AircraftConfigurationManager::registerConfiguration(AircraftType type, const AircraftConfiguration& config) {
    if (!validateEnvelopeLimits(config.envelope_limits, &last_error_) ||
        !validateFlightEnvelopeParameters(config.flight_envelope_params, &last_error_) ||
        !validateStallProtectionParameters(config.stall_params, &last_error_) ||
        !validateControlSurfaces(config, &last_error_)) {
        return;
    }
    configurations_[type] = config;
    last_error_.clear();
}

} // namespace ap
