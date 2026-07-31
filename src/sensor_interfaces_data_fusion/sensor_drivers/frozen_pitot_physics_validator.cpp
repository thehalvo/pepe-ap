#include "../../../include/sensors/frozen_pitot_physics_validator.h"
#include <algorithm>
#include <numeric>
#include <sstream>

namespace autopilot {
namespace sensors {

// Physical constants
static constexpr float G_ACCEL = 9.81f;                    // m/s^2
static constexpr float AIR_GAS_CONSTANT = 287.05f;         // J/(kg·K)
static constexpr float GAMMA_AIR = 1.4f;                   // Specific heat ratio
static constexpr float SEA_LEVEL_PRESSURE_PA = 101325.0f;  // Pa
static constexpr float SEA_LEVEL_TEMP_K = 288.15f;         // K
static constexpr float TEMP_LAPSE_RATE = 0.0065f;          // K/m

FrozenPitotPhysicsValidator::FrozenPitotPhysicsValidator()
    : params_() {}

FrozenPitotPhysicsValidator::FrozenPitotPhysicsValidator(const AircraftParameters& params)
    : params_(params) {}

FrozenPitotPhysicsValidator::ValidationResult FrozenPitotPhysicsValidator::validate(
    const ap::AircraftState& state, const AirDataMeasurements& air_data) {

    ValidationResult result;

    // 1. Energy conservation check
    float energy_error = 0.0f;
    result.checks.energy_conservation = validateEnergyConservation(state, air_data, energy_error);
    if (!result.checks.energy_conservation) {
        result.passed = false;
        result.confidence *= 0.7f;
        result.failure_reason += "Energy conservation violated; ";
    }

    // 2. Lift equation consistency
    float cl_calculated = 0.0f;
    result.checks.lift_equation_consistency = validateLiftEquation(state, air_data, cl_calculated);
    if (!result.checks.lift_equation_consistency) {
        result.passed = false;
        result.confidence *= 0.8f;
        result.failure_reason += "Lift equation inconsistent; ";
    }

    // 3. Drag polar consistency
    if (cl_calculated > 0) {
        result.checks.drag_polar_consistency = validateDragPolar(state, air_data, cl_calculated);
        if (!result.checks.drag_polar_consistency) {
            result.passed = false;
            result.confidence *= 0.85f;
            result.failure_reason += "Drag polar violated; ";
        }
    }

    // 4. Power required consistency
    result.checks.power_required_consistency = validatePowerRequired(state, air_data);
    if (!result.checks.power_required_consistency) {
        result.passed = false;
        result.confidence *= 0.9f;
        result.failure_reason += "Power curve inconsistent; ";
    }

    // 5. Mach-temperature consistency
    result.checks.mach_temperature_consistency = validateMachTemperature(air_data);
    if (!result.checks.mach_temperature_consistency) {
        result.passed = false;
        result.confidence *= 0.85f;
        result.failure_reason += "Mach-temperature mismatch; ";
    }

    // 6. Pressure altitude consistency
    result.checks.pressure_altitude_consistency = validatePressureAltitude(air_data);
    if (!result.checks.pressure_altitude_consistency) {
        result.passed = false;
        result.confidence *= 0.9f;
        result.failure_reason += "Pressure-altitude inconsistent; ";
    }

    return result;
}

bool FrozenPitotPhysicsValidator::checkFrozenPitotSignature(
    const ap::AircraftState& state,
    const AirDataMeasurements& air_data,
    float& anomaly_score) {

    anomaly_score = 0.0f;
    int anomaly_count = 0;

    // 1. Check for inverted IAS-altitude relationship
    // In frozen pitot, IAS increases with altitude (trapped air expands)
    float expected_ias = calculateExpectedIAS(air_data.true_airspeed_kts,
                                             air_data.pressure_altitude_ft,
                                             air_data.static_air_temperature_c);

    float ias_deviation = air_data.indicated_airspeed_kts - expected_ias;

    // Check if IAS is higher than expected at altitude
    if (air_data.pressure_altitude_ft > 10000.0f && ias_deviation > 10.0f) {
        anomaly_score += 0.3f;
        anomaly_count++;
    }

    // 2. Check energy balance violation
    float energy_error = 0.0f;
    if (!validateEnergyConservation(state, air_data, energy_error)) {
        // Specific pattern for frozen pitot: energy appears to increase in climb
        if (state.vertical_speed > 100 && energy_error > 0) {
            anomaly_score += 0.25f;
            anomaly_count++;
        }
    }

    // 3. Check lift coefficient anomaly
    float cl_calc = 0.0f;
    validateLiftEquation(state, air_data, cl_calc);

    // Frozen pitot makes it appear aircraft needs less lift (higher apparent speed)
    if (cl_calc < 0.3f && air_data.indicated_airspeed_kts < 250.0f) {
        anomaly_score += 0.2f;
        anomaly_count++;
    }

    // 4. Check impossible speed for altitude
    // Frozen pitot can show speeds that are aerodynamically impossible
    float max_tas_at_altitude = params_.max_speed_kts *
                               std::sqrt(calculateAirDensity(0, 15) /
                                        calculateAirDensity(air_data.pressure_altitude_ft,
                                                          air_data.static_air_temperature_c));

    if (air_data.true_airspeed_kts > max_tas_at_altitude * 1.1f) {
        anomaly_score += 0.25f;
        anomaly_count++;
    }

    // Normalize score
    if (anomaly_count > 0) {
        anomaly_score = std::min(1.0f, anomaly_score);
        return true;
    }

    return false;
}

bool FrozenPitotPhysicsValidator::validateEnergyConservation(
    const ap::AircraftState& state,
    const AirDataMeasurements& air_data,
    float& error_magnitude) {

    // Total specific energy = kinetic + potential
    // E = V²/2 + g*h

    // Convert units
    float velocity_ms = air_data.true_airspeed_kts * 0.514444f;
    float altitude_m = air_data.pressure_altitude_ft * 0.3048f;

    // Calculate specific energies (per unit mass)
    float kinetic_energy = 0.5f * velocity_ms * velocity_ms;
    float potential_energy = G_ACCEL * altitude_m;
    float total_energy = kinetic_energy + potential_energy;

    // In steady flight, energy rate should equal thrust power minus drag power
    // dE/dt = (T - D) * V / m

    // Estimate thrust and drag
    float air_density = calculateAirDensity(air_data.pressure_altitude_ft,
                                           air_data.static_air_temperature_c);

    // Lift must equal weight in steady flight
    float weight_n = params_.mass_kg * G_ACCEL;
    float cl = calculateLiftCoefficient(velocity_ms, air_density, weight_n);

    // Calculate drag
    float cd = params_.cd0 + params_.k_induced * cl * cl;
    float drag_n = 0.5f * air_density * velocity_ms * velocity_ms * params_.wing_area_sqm * cd;

    // Estimate thrust (simplified - assumes thrust equals drag in steady flight)
    float thrust_n = drag_n;

    // For climbing/descending flight, add component for altitude change
    if (std::abs(state.vertical_speed) > 50) {
        float vertical_speed_ms = state.vertical_speed * 0.00508f;
        float climb_power = weight_n * vertical_speed_ms;
        thrust_n = drag_n + climb_power / velocity_ms;
    }

    // Energy rate from thrust-drag imbalance
    float energy_rate_from_thrust = (thrust_n - drag_n) * velocity_ms / params_.mass_kg;

    // Actual energy rate (would need time history for accurate calculation)
    // For now, estimate from vertical speed and acceleration
    float vertical_speed_ms = state.vertical_speed * 0.00508f;
    float energy_rate_actual = velocity_ms * state.nx * G_ACCEL +
                              G_ACCEL * vertical_speed_ms;

    // Compare
    error_magnitude = std::abs(energy_rate_actual - energy_rate_from_thrust);

    // Allow for some error due to approximations
    const float ENERGY_TOLERANCE = 10.0f; // m²/s³
    return error_magnitude < ENERGY_TOLERANCE;
}

bool FrozenPitotPhysicsValidator::validateLiftEquation(
    const ap::AircraftState& state,
    const AirDataMeasurements& air_data,
    float& cl_calculated) {

    // In coordinated flight: Lift * cos(bank) = Weight
    float velocity_ms = air_data.true_airspeed_kts * 0.514444f;
    float air_density = calculateAirDensity(air_data.pressure_altitude_ft,
                                           air_data.static_air_temperature_c);

    float weight_n = params_.mass_kg * G_ACCEL;

    // Account for bank angle
    float bank_rad = state.attitude.roll * M_PI / 180.0f;
    float required_lift_n = weight_n / std::cos(bank_rad);

    // Account for g-loading
    required_lift_n *= state.load_factor_g;

    // Calculate CL from lift equation
    float dynamic_pressure = 0.5f * air_density * velocity_ms * velocity_ms;

    if (dynamic_pressure < 100.0f) {
        // Speed too low for meaningful calculation
        return true; // Don't flag as error
    }

    cl_calculated = required_lift_n / (dynamic_pressure * params_.wing_area_sqm);

    // Check if CL is reasonable
    return (cl_calculated > 0 && cl_calculated < params_.max_cl);
}

bool FrozenPitotPhysicsValidator::validateDragPolar(
    const ap::AircraftState& state,
    const AirDataMeasurements& air_data,
    float cl_calculated) {

    if (cl_calculated <= 0) return true; // Skip if no valid CL

    // Calculate expected drag coefficient
    float cd_expected = params_.cd0 + params_.k_induced * cl_calculated * cl_calculated;

    // In steady flight, Thrust = Drag
    float velocity_ms = air_data.true_airspeed_kts * 0.514444f;
    float air_density = calculateAirDensity(air_data.pressure_altitude_ft,
                                           air_data.static_air_temperature_c);

    float drag_expected = 0.5f * air_density * velocity_ms * velocity_ms *
                         params_.wing_area_sqm * cd_expected;

    // Get available thrust
    float thrust_available = calculateThrustAvailable(air_data.pressure_altitude_ft,
                                                     air_data.mach_number);

    // In steady flight, thrust should approximately equal drag
    // Allow for climb/descent
    float thrust_for_climb = 0;
    if (std::abs(state.vertical_speed) > 50) {
        float vertical_speed_ms = state.vertical_speed * 0.00508f;
        float weight_n = params_.mass_kg * G_ACCEL;
        thrust_for_climb = weight_n * vertical_speed_ms / velocity_ms;
    }

    float thrust_required = drag_expected + thrust_for_climb;

    // Check if required thrust is achievable
    return thrust_required < thrust_available * 1.1f; // 10% margin
}

bool FrozenPitotPhysicsValidator::validatePowerRequired(
    const ap::AircraftState& state,
    const AirDataMeasurements& air_data) {

    float velocity_ms = air_data.true_airspeed_kts * 0.514444f;

    if (velocity_ms < 10.0f) return true; // Too slow for meaningful check

    // Calculate power required for steady flight
    float air_density = calculateAirDensity(air_data.pressure_altitude_ft,
                                           air_data.static_air_temperature_c);
    float weight_n = params_.mass_kg * G_ACCEL;

    // Simplified power calculation
    // Power = Drag * Velocity
    float cl = calculateLiftCoefficient(velocity_ms, air_density, weight_n);
    float cd = params_.cd0 + params_.k_induced * cl * cl;
    float drag_n = 0.5f * air_density * velocity_ms * velocity_ms * params_.wing_area_sqm * cd;

    float power_required_w = drag_n * velocity_ms;

    // Add power for climb
    if (state.vertical_speed > 50) {
        float vertical_speed_ms = state.vertical_speed * 0.00508f;
        power_required_w += weight_n * vertical_speed_ms;
    }

    // Get available power
    float thrust_available = calculateThrustAvailable(air_data.pressure_altitude_ft,
                                                     air_data.mach_number);
    float power_available_w = thrust_available * velocity_ms;

    // Check if power requirement is reasonable
    return power_required_w < power_available_w * 1.15f; // 15% margin
}

bool FrozenPitotPhysicsValidator::validateAltitudeIASRelationship(
    const AirDataMeasurements& air_data,
    float altitude_change,
    float ias_change) {

    // For frozen pitot tube:
    // - Climbing: IAS increases (wrong - should decrease or stay same)
    // - Descending: IAS decreases (wrong - should increase or stay same)

    if (std::abs(altitude_change) < 100.0f) {
        return true; // Not enough altitude change to validate
    }

    // Calculate expected IAS change for constant TAS
    float tas_kts = air_data.true_airspeed_kts;
    float current_alt = air_data.pressure_altitude_ft;
    float previous_alt = current_alt - altitude_change;

    float current_ias = calculateExpectedIAS(tas_kts, current_alt,
                                            air_data.static_air_temperature_c);
    float previous_ias = calculateExpectedIAS(tas_kts, previous_alt,
                                             air_data.static_air_temperature_c);

    float expected_ias_change = current_ias - previous_ias;

    // Compare actual vs expected
    float deviation = std::abs(ias_change - expected_ias_change);

    // Frozen pitot signature: opposite sign
    if (altitude_change > 0 && ias_change > 5.0f) {
        // Climbing but IAS increasing significantly
        return false;
    }

    if (altitude_change < 0 && ias_change < -5.0f) {
        // Descending but IAS decreasing significantly
        return false;
    }

    return deviation < 10.0f; // Allow 10 knot deviation
}

bool FrozenPitotPhysicsValidator::validateMachTemperature(const AirDataMeasurements& air_data) {
    // Mach = V / a, where a = sqrt(gamma * R * T)

    float temperature_k = air_data.static_air_temperature_c + 273.15f;
    float speed_of_sound_ms = std::sqrt(GAMMA_AIR * AIR_GAS_CONSTANT * temperature_k);

    float tas_ms = air_data.true_airspeed_kts * 0.514444f;
    float calculated_mach = tas_ms / speed_of_sound_ms;

    float mach_error = std::abs(calculated_mach - air_data.mach_number);

    // Allow 2% error
    return mach_error < 0.02f;
}

bool FrozenPitotPhysicsValidator::validatePressureAltitude(const AirDataMeasurements& air_data) {
    // Verify pressure altitude matches static pressure

    // ISA pressure altitude formula
    float pressure_ratio = air_data.static_pressure_pa / SEA_LEVEL_PRESSURE_PA;
    float calculated_altitude_m = (SEA_LEVEL_TEMP_K / TEMP_LAPSE_RATE) *
                                  (1.0f - std::pow(pressure_ratio, 0.190263f));
    float calculated_altitude_ft = calculated_altitude_m * 3.28084f;

    float altitude_error_ft = std::abs(calculated_altitude_ft - air_data.pressure_altitude_ft);

    // Allow 100ft error
    return altitude_error_ft < 100.0f;
}

float FrozenPitotPhysicsValidator::calculateAirDensity(float altitude_ft, float temperature_c) const {
    float altitude_m = altitude_ft * 0.3048f;
    float temperature_k = temperature_c + 273.15f;

    // ISA pressure model
    float pressure_ratio = std::pow(1.0f - TEMP_LAPSE_RATE * altitude_m / SEA_LEVEL_TEMP_K, 5.256f);
    float pressure_pa = SEA_LEVEL_PRESSURE_PA * pressure_ratio;

    // Ideal gas law
    return pressure_pa / (AIR_GAS_CONSTANT * temperature_k);
}

float FrozenPitotPhysicsValidator::calculateExpectedIAS(
    float tas_kts, float altitude_ft, float temperature_c) const {

    // IAS = TAS * sqrt(rho/rho0)
    float rho = calculateAirDensity(altitude_ft, temperature_c);
    float rho0 = calculateAirDensity(0, 15); // Sea level standard

    return tas_kts * std::sqrt(rho / rho0);
}

float FrozenPitotPhysicsValidator::calculateLiftCoefficient(
    float velocity_ms, float air_density, float weight_n) const {

    float dynamic_pressure = 0.5f * air_density * velocity_ms * velocity_ms;

    if (dynamic_pressure < 100.0f) {
        return params_.stall_cl; // Assume near stall at very low speed
    }

    return weight_n / (dynamic_pressure * params_.wing_area_sqm);
}

float FrozenPitotPhysicsValidator::calculateThrustAvailable(float altitude_ft, float mach) const {
    // Simple thrust model with altitude lapse
    float altitude_m = altitude_ft * 0.3048f;
    float density_ratio = calculateAirDensity(altitude_ft, -56.5f) / // Standard temp at altitude
                         calculateAirDensity(0, 15);

    // Thrust decreases with altitude
    float thrust_ratio = std::pow(density_ratio, params_.thrust_lapse_rate);

    // Mach effects (simplified)
    if (mach > 0.8f) {
        thrust_ratio *= (1.0f - (mach - 0.8f) * 2.0f); // Thrust drops above M0.8
    }

    return params_.max_thrust_n * thrust_ratio;
}

// FrozenPitotTrendAnalyzer Implementation

FrozenPitotTrendAnalyzer::FrozenPitotTrendAnalyzer() {}

FrozenPitotTrendAnalyzer::TrendResult FrozenPitotTrendAnalyzer::analyzeTrends(
    const std::vector<ap::AircraftState>& state_history,
    const std::vector<AirDataMeasurements>& air_data_history) {

    TrendResult result;

    if (state_history.size() < MIN_SAMPLES_FOR_TREND ||
        state_history.size() != air_data_history.size()) {
        return result;
    }

    // Build IAS-altitude history
    for (size_t i = 0; i < air_data_history.size(); ++i) {
        result.ias_altitude_history.emplace_back(
            air_data_history[i].pressure_altitude_ft,
            air_data_history[i].indicated_airspeed_kts
        );
    }

    // Calculate IAS-altitude gradient
    result.ias_altitude_gradient = calculateGradient(result.ias_altitude_history);

    // Frozen pitot signature: positive gradient (IAS increases with altitude)
    if (result.ias_altitude_gradient > FROZEN_PITOT_GRADIENT_THRESHOLD) {
        result.frozen_pitot_trend_detected = true;
        result.trend_confidence += 0.4f;
    }

    // Analyze energy anomalies
    result.energy_rate_violation = detectEnergyAnomaly(state_history, air_data_history);
    if (result.energy_rate_violation > 20.0f) { // m²/s³
        result.frozen_pitot_trend_detected = true;
        result.trend_confidence += 0.3f;
    }

    // Analyze lift coefficient stability
    std::vector<float> cl_history;
    FrozenPitotPhysicsValidator validator;

    for (size_t i = 0; i < state_history.size(); ++i) {
        float cl = 0;
        validator.validateLiftEquation(state_history[i], air_data_history[i], cl);
        cl_history.push_back(cl);
    }

    // Calculate CL variance
    float cl_mean = std::accumulate(cl_history.begin(), cl_history.end(), 0.0f) / cl_history.size();
    float cl_variance = 0;
    for (float cl : cl_history) {
        cl_variance += (cl - cl_mean) * (cl - cl_mean);
    }
    cl_variance /= cl_history.size();

    // High variance in CL with steady flight indicates measurement issues
    if (cl_variance > 0.1f && result.frozen_pitot_trend_detected) {
        result.trend_confidence += 0.3f;
    }

    // Calculate trend
    std::vector<std::pair<float, float>> cl_time_series;
    for (size_t i = 0; i < cl_history.size(); ++i) {
        cl_time_series.emplace_back(i, cl_history[i]);
    }
    result.lift_coefficient_trend = calculateGradient(cl_time_series);

    result.trend_confidence = std::min(1.0f, result.trend_confidence);

    return result;
}

void FrozenPitotTrendAnalyzer::reset() {
    // No persistent state to reset in current implementation
}

float FrozenPitotTrendAnalyzer::calculateGradient(
    const std::vector<std::pair<float, float>>& data) const {

    if (data.size() < 2) return 0;

    // Linear regression
    float sum_x = 0, sum_y = 0, sum_xy = 0, sum_xx = 0;
    size_t n = data.size();

    for (const auto& point : data) {
        sum_x += point.first;
        sum_y += point.second;
        sum_xy += point.first * point.second;
        sum_xx += point.first * point.first;
    }

    float denominator = n * sum_xx - sum_x * sum_x;
    if (std::abs(denominator) < 1e-6f) return 0;

    return (n * sum_xy - sum_x * sum_y) / denominator;
}

float FrozenPitotTrendAnalyzer::detectEnergyAnomaly(
    const std::vector<ap::AircraftState>& states,
    const std::vector<AirDataMeasurements>& air_data) const {

    if (states.size() < 2) return 0;

    float max_energy_violation = 0;

    for (size_t i = 1; i < states.size(); ++i) {
        // Calculate energy change
        float v1_ms = air_data[i-1].true_airspeed_kts * 0.514444f;
        float v2_ms = air_data[i].true_airspeed_kts * 0.514444f;
        float h1_m = air_data[i-1].pressure_altitude_ft * 0.3048f;
        float h2_m = air_data[i].pressure_altitude_ft * 0.3048f;

        float energy_change = (0.5f * (v2_ms * v2_ms - v1_ms * v1_ms) +
                              G_ACCEL * (h2_m - h1_m));

        // Time step (assuming 50Hz)
        float dt = 0.02f;
        float energy_rate = energy_change / dt;

        // Expected energy rate based on thrust/drag (simplified)
        // In level flight with no acceleration, should be near zero
        float expected_rate = states[i].nx * G_ACCEL *
                             (v1_ms + v2_ms) / 2.0f;

        float violation = std::abs(energy_rate - expected_rate);
        max_energy_violation = std::max(max_energy_violation, violation);
    }

    return max_energy_violation;
}

} // namespace sensors
} // namespace autopilot