#include "analytical_redundancy_models.h"
#include "logger.h"
#include "subsystem_errors.h"
#include <cmath>
#include <algorithm>
#include <numeric>

namespace ap {

AnalyticalRedundancyModels::AnalyticalRedundancyModels() {
    // Initialize performance metrics
    performance_metrics_["total_estimates"] = 0.0;
    performance_metrics_["valid_estimates"] = 0.0;
    performance_metrics_["fault_detections"] = 0.0;
    performance_metrics_["avg_computation_time_us"] = 0.0;
    performance_metrics_["avg_model_confidence"] = 0.0;
    
    // Initialize model confidence
    for (int i = 0; i < static_cast<int>(ModelType::CG_FROM_FUEL_DISTRIBUTION) + 1; ++i) {
        model_confidence_[static_cast<ModelType>(i)] = 1.0;
    }
}

StatusCode AnalyticalRedundancyModels::initialize(
    std::shared_ptr<AircraftConfiguration> aircraft_config,
    const ModelConfiguration& model_config) {
    
    AP_REQUIREMENT_TRACE("SENSORS-3.1.2", "Initialize analytical redundancy models");
    
    if (!aircraft_config) {
        AP_LOG_ERROR(Subsystem::SENSOR_FUSION, "Invalid aircraft configuration");
        return StatusCode::ERROR_INVALID_PARAMETER;
    }
    
    aircraft_config_ = aircraft_config;
    model_config_ = model_config;
    
    // Initialize adaptive parameters with defaults
    adaptive_parameters_["pressure_correction_factor"] = 1.0;
    adaptive_parameters_["temperature_correction_offset"] = 0.0;
    adaptive_parameters_["accelerometer_bias_x"] = 0.0;
    adaptive_parameters_["accelerometer_bias_y"] = 0.0;
    adaptive_parameters_["accelerometer_bias_z"] = 0.0;
    adaptive_parameters_["gyro_bias_pitch"] = 0.0;
    adaptive_parameters_["gyro_bias_roll"] = 0.0;
    adaptive_parameters_["gyro_bias_yaw"] = 0.0;
    
    AP_LOG_INFO(Subsystem::SENSOR_FUSION, "Analytical redundancy models initialized");
    return StatusCode::OK;
}

AnalyticalRedundancyModels::ModelEstimate 
AnalyticalRedundancyModels::estimateAirspeedFromPressure(
    double static_pressure_pa, double total_pressure_pa,
    double temperature_k, double altitude_m) {
    
    auto start_time = std::chrono::steady_clock::now();
    ModelEstimate estimate;
    estimate.model_used = ModelType::AIRSPEED_FROM_PRESSURE;
    estimate.estimation_time = start_time;
    
    // Validate inputs
    if (static_pressure_pa <= 0 || total_pressure_pa <= 0 || temperature_k <= 0) {
        estimate.validity_reason = "Invalid pressure or temperature inputs";
        estimate.is_valid = false;
        return estimate;
    }
    
    if (total_pressure_pa < static_pressure_pa) {
        estimate.validity_reason = "Total pressure less than static pressure";
        estimate.is_valid = false;
        return estimate;
    }
    
    // Calculate dynamic pressure
    double dynamic_pressure = total_pressure_pa - static_pressure_pa;
    
    // Calculate air density using ideal gas law
    double air_density = static_pressure_pa / (GAS_CONSTANT_AIR * temperature_k);
    
    // Apply pressure correction factor from adaptive parameters
    double correction = adaptive_parameters_["pressure_correction_factor"];
    dynamic_pressure *= correction;
    
    // Calculate calibrated airspeed using Bernoulli's equation
    // V = sqrt(2 * q / rho)
    estimate.value = std::sqrt(2.0 * dynamic_pressure / air_density);
    
    // Calculate uncertainty
    // Uncertainty sources: pressure measurement, temperature, altitude
    double pressure_uncertainty = 50.0; // Pa (typical)
    double temp_uncertainty = 1.0; // K
    double density_uncertainty = air_density * 0.02; // 2% uncertainty
    
    if (model_config_.enable_uncertainty_propagation) {
        // Sensitivity coefficients
        double dv_dq = 1.0 / (air_density * estimate.value); // ∂V/∂q
        double dv_drho = -dynamic_pressure / (air_density * air_density * estimate.value); // ∂V/∂ρ
        
        std::vector<double> uncertainties = {pressure_uncertainty, density_uncertainty};
        std::vector<double> sensitivities = {dv_dq, dv_drho};
        
        estimate.uncertainty = propagateUncertainty(uncertainties, sensitivities);
    } else {
        estimate.uncertainty = estimate.value * 0.02; // 2% default
    }
    
    // Calculate confidence based on operating conditions
    estimate.confidence = 1.0;
    
    // Reduce confidence at low dynamic pressures (low speed)
    if (dynamic_pressure < 1000.0) { // Less than ~40 knots at sea level
        estimate.confidence *= (dynamic_pressure / 1000.0);
    }
    
    // Reduce confidence at extreme altitudes
    if (altitude_m > 12000.0) { // Above 40,000 ft
        estimate.confidence *= 0.9;
    }
    
    // Apply model confidence factor
    estimate.confidence *= model_confidence_[ModelType::AIRSPEED_FROM_PRESSURE];
    
    estimate.is_valid = estimate.confidence >= model_config_.confidence_threshold;
    estimate.inputs_used = {"static_pressure", "total_pressure", "temperature", "altitude"};
    
    auto end_time = std::chrono::steady_clock::now();
    estimate.computation_time_us = std::chrono::duration<double, std::micro>(end_time - start_time).count();
    
    // Update metrics
    performance_metrics_["total_estimates"] += 1.0;
    if (estimate.is_valid) {
        performance_metrics_["valid_estimates"] += 1.0;
    }
    
    return estimate;
}

AnalyticalRedundancyModels::ModelEstimate 
AnalyticalRedundancyModels::estimateAltitudeFromPressure(
    double static_pressure_pa, double qnh_pa, double temperature_k) {
    
    auto start_time = std::chrono::steady_clock::now();
    ModelEstimate estimate;
    estimate.model_used = ModelType::ALTITUDE_FROM_PRESSURE;
    estimate.estimation_time = start_time;
    
    // Validate inputs
    if (static_pressure_pa <= 0 || qnh_pa <= 0 || temperature_k <= 0) {
        estimate.validity_reason = "Invalid pressure or temperature inputs";
        estimate.is_valid = false;
        return estimate;
    }
    
    // Use standard atmosphere model
    // h = (T0/L) * ((P0/P)^(R*L/g*M) - 1)
    // Simplified for troposphere: h = 44330.77 * (1 - (P/P0)^0.190263)
    
    double pressure_ratio = static_pressure_pa / qnh_pa;
    
    // Barometric formula for troposphere (below 11km)
    double altitude_m = (STANDARD_TEMPERATURE / LAPSE_RATE) * 
                       (1.0 - std::pow(pressure_ratio, GAS_CONSTANT_AIR * LAPSE_RATE / GRAVITY));
    
    estimate.value = altitude_m;
    
    // Temperature correction
    if (std::abs(temperature_k - STANDARD_TEMPERATURE) > 5.0) {
        double temp_correction = (temperature_k - STANDARD_TEMPERATURE) / STANDARD_TEMPERATURE;
        estimate.value *= (1.0 + temp_correction * 0.1); // Approximate correction
    }
    
    // Apply adaptive correction
    estimate.value += adaptive_parameters_["temperature_correction_offset"];
    
    // Calculate uncertainty
    if (model_config_.enable_uncertainty_propagation) {
        // Altitude uncertainty from pressure uncertainty
        double pressure_uncertainty = 50.0; // Pa
        double dh_dp = -altitude_m / (static_pressure_pa * 
                       std::log(pressure_ratio)); // Approximate sensitivity
        
        estimate.uncertainty = std::abs(dh_dp * pressure_uncertainty);
    } else {
        estimate.uncertainty = 3.0; // 3 meters default
    }
    
    // Calculate confidence
    estimate.confidence = 1.0;
    
    // Reduce confidence for non-standard conditions
    double temp_deviation = std::abs(temperature_k - STANDARD_TEMPERATURE);
    if (temp_deviation > 20.0) {
        estimate.confidence *= 0.8;
        estimate.validity_reason = "Non-standard temperature";
    }
    
    // Reduce confidence at extreme altitudes
    if (estimate.value > 15000.0 || estimate.value < -1000.0) {
        estimate.confidence *= 0.7;
        estimate.validity_reason = "Extreme altitude";
    }
    
    estimate.confidence *= model_confidence_[ModelType::ALTITUDE_FROM_PRESSURE];
    estimate.is_valid = estimate.confidence >= model_config_.confidence_threshold;
    estimate.inputs_used = {"static_pressure", "qnh", "temperature"};
    
    auto end_time = std::chrono::steady_clock::now();
    estimate.computation_time_us = std::chrono::duration<double, std::micro>(end_time - start_time).count();
    
    return estimate;
}

AnalyticalRedundancyModels::ModelEstimate 
AnalyticalRedundancyModels::estimateAttitudeFromAccelerometer(
    double ax_g, double ay_g, double az_g, bool coordinated_turn) {
    
    auto start_time = std::chrono::steady_clock::now();
    ModelEstimate estimate;
    estimate.model_used = ModelType::ATTITUDE_FROM_ACCELEROMETER;
    estimate.estimation_time = start_time;
    
    // Apply bias corrections
    ax_g -= adaptive_parameters_["accelerometer_bias_x"];
    ay_g -= adaptive_parameters_["accelerometer_bias_y"];
    az_g -= adaptive_parameters_["accelerometer_bias_z"];
    
    // Calculate total acceleration magnitude
    double total_accel = std::sqrt(ax_g * ax_g + ay_g * ay_g + az_g * az_g);
    
    // Check if acceleration is reasonable (should be close to 1g in steady flight)
    if (total_accel < 0.5 || total_accel > 2.0) {
        estimate.validity_reason = "Acceleration magnitude out of range for attitude estimation";
        estimate.is_valid = false;
        return estimate;
    }
    
    // Calculate pitch and roll from accelerometer
    // Pitch: θ = atan2(-ax, sqrt(ay² + az²))
    // Roll: φ = atan2(ay, az)
    
    double pitch_rad = std::atan2(-ax_g, std::sqrt(ay_g * ay_g + az_g * az_g));
    double roll_rad = std::atan2(ay_g, az_g);
    
    // Convert to degrees
    double pitch_deg = pitch_rad * 180.0 / M_PI;
    double roll_deg = roll_rad * 180.0 / M_PI;
    
    // Store combined result (pitch in value, roll in uncertainty temporarily)
    estimate.value = pitch_deg;
    estimate.inputs_used = {"accelerometer_x", "accelerometer_y", "accelerometer_z"};
    
    // Calculate uncertainty based on deviation from 1g
    double g_deviation = std::abs(total_accel - 1.0);
    double base_uncertainty = 1.0 + g_deviation * 10.0; // degrees
    
    // Confidence calculation
    estimate.confidence = 1.0 / (1.0 + g_deviation);
    
    // Reduce confidence during maneuvering
    if (!coordinated_turn && (std::abs(ay_g) > 0.3 || std::abs(ax_g) > 0.3)) {
        estimate.confidence *= 0.7;
        base_uncertainty *= 2.0;
        estimate.validity_reason = "Uncoordinated maneuver detected";
    }
    
    // Reduce confidence at extreme attitudes
    if (std::abs(pitch_deg) > 30.0 || std::abs(roll_deg) > 45.0) {
        estimate.confidence *= 0.8;
        estimate.validity_reason = "Extreme attitude";
    }
    
    estimate.uncertainty = base_uncertainty;
    estimate.confidence *= model_confidence_[ModelType::ATTITUDE_FROM_ACCELEROMETER];
    estimate.is_valid = estimate.confidence >= model_config_.confidence_threshold;
    
    auto end_time = std::chrono::steady_clock::now();
    estimate.computation_time_us = std::chrono::duration<double, std::micro>(end_time - start_time).count();
    
    return estimate;
}

AnalyticalRedundancyModels::ModelEstimate 
AnalyticalRedundancyModels::estimateAttitudeFromRateIntegration(
    double pitch_rate_deg_s, double roll_rate_deg_s, double yaw_rate_deg_s,
    double dt_s, const ap::Attitude& previous_attitude) {
    
    auto start_time = std::chrono::steady_clock::now();
    ModelEstimate estimate;
    estimate.model_used = ModelType::ATTITUDE_FROM_RATE_INTEGRATION;
    estimate.estimation_time = start_time;
    
    // Validate inputs
    if (dt_s <= 0 || dt_s > model_config_.max_extrapolation_time_ms / 1000.0) {
        estimate.validity_reason = "Invalid time step for integration";
        estimate.is_valid = false;
        return estimate;
    }
    
    // Apply gyro bias corrections
    pitch_rate_deg_s -= adaptive_parameters_["gyro_bias_pitch"];
    roll_rate_deg_s -= adaptive_parameters_["gyro_bias_roll"];
    yaw_rate_deg_s -= adaptive_parameters_["gyro_bias_yaw"];
    
    // Convert to radians
    double p = roll_rate_deg_s * M_PI / 180.0;
    double q = pitch_rate_deg_s * M_PI / 180.0;
    double r = yaw_rate_deg_s * M_PI / 180.0;
    
    // Convert previous attitude to quaternion
    double prev_roll_rad = previous_attitude.roll * M_PI / 180.0;
    double prev_pitch_rad = previous_attitude.pitch * M_PI / 180.0;
    double prev_yaw_rad = previous_attitude.yaw * M_PI / 180.0;
    
    Quaternion q_prev = Quaternion::fromEuler(prev_roll_rad, prev_pitch_rad, prev_yaw_rad);
    
    // Integrate using quaternion
    Quaternion q_new = q_prev.integrate(p, q, r, dt_s);
    q_new.normalize();
    
    // Convert back to Euler angles
    double new_roll_rad, new_pitch_rad, new_yaw_rad;
    q_new.toEuler(new_roll_rad, new_pitch_rad, new_yaw_rad);
    
    // Convert to degrees
    estimate.value = new_pitch_rad * 180.0 / M_PI; // Using value for pitch
    double new_roll_deg = new_roll_rad * 180.0 / M_PI;
    
    // Calculate uncertainty (grows with time)
    double rate_uncertainty = 0.1; // deg/s typical gyro noise
    estimate.uncertainty = rate_uncertainty * std::sqrt(dt_s) * 180.0 / M_PI;
    
    // Confidence decreases with integration time
    estimate.confidence = std::exp(-dt_s / 10.0); // Decay with 10s time constant
    
    // Reduce confidence for high rates
    double total_rate = std::sqrt(p*p + q*q + r*r);
    if (total_rate > 1.0) { // More than ~57 deg/s
        estimate.confidence *= 0.8;
        estimate.uncertainty *= 2.0;
    }
    
    estimate.confidence *= model_confidence_[ModelType::ATTITUDE_FROM_RATE_INTEGRATION];
    estimate.is_valid = estimate.confidence >= model_config_.confidence_threshold;
    estimate.inputs_used = {"pitch_rate", "roll_rate", "yaw_rate", "previous_attitude"};
    
    auto end_time = std::chrono::steady_clock::now();
    estimate.computation_time_us = std::chrono::duration<double, std::micro>(end_time - start_time).count();
    
    return estimate;
}

AnalyticalRedundancyModels::ModelEstimate 
AnalyticalRedundancyModels::estimateAoAFromFlightPath(
    double pitch_deg, double flight_path_angle_deg,
    double vertical_speed_mps, double true_airspeed_mps) {
    
    auto start_time = std::chrono::steady_clock::now();
    ModelEstimate estimate;
    estimate.model_used = ModelType::AOA_FROM_FLIGHT_PATH;
    estimate.estimation_time = start_time;
    
    // Method 1: Direct calculation from pitch and flight path angle
    // AoA = pitch - flight_path_angle
    double aoa_method1 = pitch_deg - flight_path_angle_deg;
    
    // Method 2: From vertical speed and true airspeed
    // sin(flight_path_angle) = vertical_speed / true_airspeed
    double aoa_method2 = 0.0;
    bool method2_valid = false;
    
    if (true_airspeed_mps > 10.0) { // Minimum speed for valid calculation
        double sin_gamma = vertical_speed_mps / true_airspeed_mps;
        if (std::abs(sin_gamma) <= 1.0) {
            double gamma_rad = std::asin(sin_gamma);
            double gamma_deg = gamma_rad * 180.0 / M_PI;
            aoa_method2 = pitch_deg - gamma_deg;
            method2_valid = true;
        }
    }
    
    // Combine methods if both valid
    if (method2_valid) {
        // Check consistency
        double difference = std::abs(aoa_method1 - aoa_method2);
        if (difference < 2.0) { // Within 2 degrees
            estimate.value = (aoa_method1 + aoa_method2) / 2.0;
            estimate.confidence = 0.95;
            estimate.uncertainty = difference / 2.0;
        } else {
            // Methods disagree, use weighted average
            estimate.value = 0.7 * aoa_method1 + 0.3 * aoa_method2;
            estimate.confidence = 0.7;
            estimate.uncertainty = difference;
            estimate.validity_reason = "Flight path methods show discrepancy";
        }
    } else {
        estimate.value = aoa_method1;
        estimate.confidence = 0.8;
        estimate.uncertainty = 2.0; // Higher uncertainty with single method
    }
    
    // Validate AoA range
    if (estimate.value < -20.0 || estimate.value > 40.0) {
        estimate.confidence *= 0.5;
        estimate.validity_reason = "AoA outside normal flight envelope";
    }
    
    // Reduce confidence at low speeds
    if (true_airspeed_mps < 50.0) {
        estimate.confidence *= (true_airspeed_mps / 50.0);
        estimate.validity_reason = "Low airspeed reduces accuracy";
    }
    
    estimate.confidence *= model_confidence_[ModelType::AOA_FROM_FLIGHT_PATH];
    estimate.is_valid = estimate.confidence >= model_config_.confidence_threshold;
    estimate.inputs_used = {"pitch", "flight_path_angle", "vertical_speed", "true_airspeed"};
    
    auto end_time = std::chrono::steady_clock::now();
    estimate.computation_time_us = std::chrono::duration<double, std::micro>(end_time - start_time).count();
    
    return estimate;
}

AnalyticalRedundancyModels::ModelEstimate 
AnalyticalRedundancyModels::estimateSideslipFromLateral(
    double lateral_accel_g, double yaw_rate_deg_s,
    double roll_angle_deg, double true_airspeed_mps) {
    
    auto start_time = std::chrono::steady_clock::now();
    ModelEstimate estimate;
    estimate.model_used = ModelType::SIDESLIP_FROM_LATERAL;
    estimate.estimation_time = start_time;
    
    // Validate inputs
    if (true_airspeed_mps < 10.0) {
        estimate.validity_reason = "Airspeed too low for sideslip estimation";
        estimate.is_valid = false;
        return estimate;
    }
    
    // Convert units
    double r = yaw_rate_deg_s * M_PI / 180.0; // rad/s
    double phi = roll_angle_deg * M_PI / 180.0; // rad
    double ay = lateral_accel_g * GRAVITY; // m/s²
    double V = true_airspeed_mps; // m/s
    
    // Lateral force equation in body axes:
    // ay = V * (r - beta * cos(alpha)) + g * sin(phi)
    // Assuming small alpha and coordinated turn:
    // beta ≈ (ay - g * sin(phi)) / (V * r)
    
    double g_component = GRAVITY * std::sin(phi);
    double centripetal = V * r;
    
    if (std::abs(centripetal) < 0.1) {
        // Near zero yaw rate, use simplified model
        estimate.value = (ay - g_component) / V;
    } else {
        // Full calculation
        estimate.value = (ay - g_component) / centripetal;
    }
    
    // Convert to degrees
    estimate.value *= 180.0 / M_PI;
    
    // Limit sideslip to reasonable range
    estimate.value = std::max(-30.0, std::min(30.0, estimate.value));
    
    // Calculate uncertainty
    estimate.uncertainty = 2.0; // Base uncertainty in degrees
    
    // Increase uncertainty at low speeds
    if (true_airspeed_mps < 50.0) {
        estimate.uncertainty *= (50.0 / true_airspeed_mps);
    }
    
    // Calculate confidence
    estimate.confidence = 1.0;
    
    // Reduce confidence for large sideslip
    if (std::abs(estimate.value) > 10.0) {
        estimate.confidence *= 0.8;
        estimate.validity_reason = "Large sideslip angle";
    }
    
    // Reduce confidence during uncoordinated flight
    if (std::abs(lateral_accel_g) > 0.3) {
        estimate.confidence *= 0.7;
        estimate.validity_reason = "Uncoordinated flight detected";
    }
    
    estimate.confidence *= model_confidence_[ModelType::SIDESLIP_FROM_LATERAL];
    estimate.is_valid = estimate.confidence >= model_config_.confidence_threshold;
    estimate.inputs_used = {"lateral_acceleration", "yaw_rate", "roll_angle", "true_airspeed"};
    
    auto end_time = std::chrono::steady_clock::now();
    estimate.computation_time_us = std::chrono::duration<double, std::micro>(end_time - start_time).count();
    
    return estimate;
}

AnalyticalRedundancyModels::ModelEstimate 
AnalyticalRedundancyModels::estimateWind(
    double ground_speed_mps, double ground_track_deg,
    double true_airspeed_mps, double true_heading_deg) {
    
    auto start_time = std::chrono::steady_clock::now();
    ModelEstimate estimate;
    estimate.model_used = ModelType::WIND_ESTIMATION;
    estimate.estimation_time = start_time;
    
    // Wind triangle calculation
    // Ground velocity = Air velocity + Wind velocity
    
    // Convert to radians
    double track_rad = ground_track_deg * M_PI / 180.0;
    double heading_rad = true_heading_deg * M_PI / 180.0;
    
    // Calculate velocity components
    double ground_north = ground_speed_mps * std::cos(track_rad);
    double ground_east = ground_speed_mps * std::sin(track_rad);
    
    double air_north = true_airspeed_mps * std::cos(heading_rad);
    double air_east = true_airspeed_mps * std::sin(heading_rad);
    
    // Wind components
    double wind_north = ground_north - air_north;
    double wind_east = ground_east - air_east;
    
    // Wind speed and direction
    double wind_speed = std::sqrt(wind_north * wind_north + wind_east * wind_east);
    double wind_dir_rad = std::atan2(wind_east, wind_north);
    double wind_dir_deg = wind_dir_rad * 180.0 / M_PI;
    
    // Convert to meteorological convention (direction wind is FROM)
    wind_dir_deg += 180.0;
    if (wind_dir_deg >= 360.0) wind_dir_deg -= 360.0;
    
    estimate.value = wind_speed;
    // Store wind direction in uncertainty field temporarily (would be better as struct)
    estimate.uncertainty = wind_dir_deg;
    
    // Calculate actual uncertainty
    double speed_uncertainty = 1.0; // m/s base uncertainty
    double dir_uncertainty = 5.0; // degrees
    
    // Confidence calculation
    estimate.confidence = 1.0;
    
    // Reduce confidence if wind speed is very high
    if (wind_speed > 50.0) { // > 100 knots
        estimate.confidence *= 0.8;
        estimate.validity_reason = "High wind speed";
    }
    
    // Reduce confidence if ground speed and airspeed are very different
    double speed_ratio = ground_speed_mps / true_airspeed_mps;
    if (speed_ratio < 0.5 || speed_ratio > 2.0) {
        estimate.confidence *= 0.7;
        estimate.validity_reason = "Large speed difference";
    }
    
    estimate.confidence *= model_confidence_[ModelType::WIND_ESTIMATION];
    estimate.is_valid = estimate.confidence >= model_config_.confidence_threshold;
    estimate.inputs_used = {"ground_speed", "ground_track", "true_airspeed", "true_heading"};
    
    auto end_time = std::chrono::steady_clock::now();
    estimate.computation_time_us = std::chrono::duration<double, std::micro>(end_time - start_time).count();
    
    return estimate;
}

std::unordered_map<std::string, AnalyticalRedundancyModels::ModelEstimate>
AnalyticalRedundancyModels::runAllModels(const SensorData& sensor_data, 
                                         const AircraftState& aircraft_state) {
    
    std::unordered_map<std::string, ModelEstimate> estimates;
    
    // Airspeed estimation not available without pressure sensor data
    // Use direct sensor airspeed if valid
    if (sensor_data.airspeed_valid && sensor_data.airspeed_knots > 0) {
        ModelEstimate airspeed_est;
        airspeed_est.value = sensor_data.airspeed_knots;
        airspeed_est.is_valid = true;
        airspeed_est.confidence = 0.9;
        airspeed_est.model_used =ModelType::AIRSPEED_FROM_PRESSURE;
        estimates["airspeed"] = airspeed_est;
    }

    // Altitude estimation not available without pressure sensor data
    // Use direct sensor altitude if valid
    if (sensor_data.altitude_valid && sensor_data.altitude_ft > 0) {
        ModelEstimate altitude_est;
        altitude_est.value = sensor_data.altitude_ft;
        altitude_est.is_valid = true;
        altitude_est.confidence = 0.9;
        altitude_est.model_used =ModelType::ALTITUDE_FROM_PRESSURE;
        estimates["altitude"] = altitude_est;
    }
    
    // Estimate attitude from accelerometer
    auto attitude_accel_est = estimateAttitudeFromAccelerometer(
        aircraft_state.nx, aircraft_state.ny, aircraft_state.nz,
        true // Assume coordinated
    );
    if (attitude_accel_est.is_valid) {
        estimates["attitude_accel"] = attitude_accel_est;
    }
    
    // Estimate AoA using pitch and derived flight path angle
    if (sensor_data.airspeed_valid && aircraft_state.airspeed > 20.0) {
        // Compute flight path angle from vertical speed and ground speed
        double vertical_speed_kts = aircraft_state.vertical_speed / 101.269; // fpm to knots
        double flight_path_angle_deg = std::atan2(vertical_speed_kts, aircraft_state.airspeed) * 180.0 / M_PI;
        auto aoa_est = estimateAoAFromFlightPath(
            aircraft_state.attitude.pitch,
            flight_path_angle_deg,
            aircraft_state.vertical_speed,
            aircraft_state.airspeed
        );
        if (aoa_est.is_valid) {
            estimates["angle_of_attack"] = aoa_est;
        }
    }
    
    // Run custom models
    for (const auto& [name, model_func] : custom_models_) {
        auto custom_est = model_func(sensor_data, aircraft_state);
        if (custom_est.is_valid) {
            estimates[name] = custom_est;
        }
    }
    
    return estimates;
}

std::vector<AnalyticalRedundancyModels::ModelResidual>
AnalyticalRedundancyModels::calculateResiduals(
    const SensorData& sensor_data,
    const std::unordered_map<std::string, ModelEstimate>& model_estimates) {
    
    std::vector<ModelResidual> residuals;
    
    // Airspeed residual
    auto airspeed_it = model_estimates.find("airspeed");
    if (airspeed_it != model_estimates.end() && sensor_data.airspeed_valid) {
        ModelResidual r;
        r.sensor_id = "airspeed_sensor";
        r.model_type = ModelType::AIRSPEED_FROM_PRESSURE;
        r.residual = sensor_data.state.airspeed - airspeed_it->second.value;
        r.normalized_residual = r.residual / (airspeed_it->second.uncertainty + 1.0);
        r.threshold = 3.0; // 3-sigma threshold
        r.fault_detected = std::abs(r.normalized_residual) > r.threshold;
        residuals.push_back(r);
    }
    
    // Altitude residual
    auto altitude_it = model_estimates.find("altitude");
    if (altitude_it != model_estimates.end() && sensor_data.altitude_valid) {
        ModelResidual r;
        r.sensor_id = "altitude_sensor";
        r.model_type = ModelType::ALTITUDE_FROM_PRESSURE;
        r.residual = sensor_data.state.altitude - altitude_it->second.value;
        r.normalized_residual = r.residual / (altitude_it->second.uncertainty + 3.0);
        r.threshold = 3.0;
        r.fault_detected = std::abs(r.normalized_residual) > r.threshold;
        residuals.push_back(r);
    }
    
    // AoA residual
    auto aoa_it = model_estimates.find("angle_of_attack");
    if (aoa_it != model_estimates.end() && sensor_data.aoa_valid) {
        ModelResidual r;
        r.sensor_id = "aoa_sensor";
        r.model_type = ModelType::AOA_FROM_FLIGHT_PATH;
        r.residual = sensor_data.state.angle_of_attack - aoa_it->second.value;
        r.normalized_residual = r.residual / (aoa_it->second.uncertainty + 0.5);
        r.threshold = 3.0;
        r.fault_detected = std::abs(r.normalized_residual) > r.threshold;
        residuals.push_back(r);
    }
    
    return residuals;
}

std::vector<SensorFault>
AnalyticalRedundancyModels::detectFaultsFromResiduals(const std::vector<ModelResidual>& residuals) {
    
    std::vector<SensorFault> faults;
    
    for (const auto& residual : residuals) {
        if (residual.fault_detected) {
            SensorFault fault;
            fault.sensor_id = residual.sensor_id;
            fault.detection_method = FaultDetectionMethod::ANALYTICAL_CHECK;
            fault.fault_time = std::chrono::steady_clock::now();
            fault.fault_magnitude = std::abs(residual.residual);
            
            // Classify fault type based on residual characteristics
            if (std::abs(residual.normalized_residual) > 10.0) {
                fault.fault_type = SensorHealth::FAILED;
                fault.description = "Large deviation from analytical model";
            } else if (std::abs(residual.normalized_residual) > 5.0) {
                fault.fault_type = SensorHealth::QUESTIONABLE;
                fault.description = "Significant deviation from analytical model";
            } else {
                fault.fault_type = SensorHealth::DEGRADED;
                fault.description = "Moderate deviation from analytical model";
            }
            
            fault.is_intermittent = false; // Would need history to determine
            faults.push_back(fault);
            
            // Update model confidence
            updateModelConfidence(residual.model_type, residual.normalized_residual);
            
            // Update metrics
            performance_metrics_["fault_detections"] += 1.0;
        }
    }
    
    return faults;
}

void AnalyticalRedundancyModels::adaptModelParameters(
    const std::vector<SensorData>& sensor_data,
    const std::vector<std::unordered_map<std::string, ModelEstimate>>& model_estimates) {
    
    if (!model_config_.enable_adaptive_parameters) {
        return;
    }
    
    // Simple adaptive parameter update using gradient descent
    const double learning_rate = 0.01;
    
    // Collect residuals over time
    std::vector<double> pressure_residuals;
    std::vector<double> accel_x_residuals;
    std::vector<double> accel_y_residuals;
    std::vector<double> accel_z_residuals;
    
    for (size_t i = 0; i < sensor_data.size() && i < model_estimates.size(); ++i) {
        auto& estimates = model_estimates[i];
        auto& data = sensor_data[i];
        
        // Pressure correction
        auto airspeed_it = estimates.find("airspeed");
        if (airspeed_it != estimates.end() && data.airspeed_valid) {
            double residual = data.state.airspeed - airspeed_it->second.value;
            pressure_residuals.push_back(residual / data.state.airspeed);
        }
        
        // Accelerometer bias
        auto attitude_it = estimates.find("attitude_accel");
        if (attitude_it != estimates.end() && data.attitude_valid) {
            accel_x_residuals.push_back(data.state.nx - data.state.nx); // Would need model prediction
            accel_y_residuals.push_back(data.state.ny - data.state.ny);
            accel_z_residuals.push_back(data.state.nz - data.state.nz);
        }
    }
    
    // Update pressure correction factor
    if (!pressure_residuals.empty()) {
        double avg_residual = std::accumulate(pressure_residuals.begin(), 
                                            pressure_residuals.end(), 0.0) / pressure_residuals.size();
        adaptive_parameters_["pressure_correction_factor"] += learning_rate * avg_residual;
        
        // Limit correction factor
        adaptive_parameters_["pressure_correction_factor"] = 
            std::max(0.9, std::min(1.1, adaptive_parameters_["pressure_correction_factor"]));
    }
    
    // Update accelerometer biases
    if (!accel_x_residuals.empty()) {
        double avg_x = std::accumulate(accel_x_residuals.begin(), 
                                     accel_x_residuals.end(), 0.0) / accel_x_residuals.size();
        double avg_y = std::accumulate(accel_y_residuals.begin(), 
                                     accel_y_residuals.end(), 0.0) / accel_y_residuals.size();
        double avg_z = std::accumulate(accel_z_residuals.begin(), 
                                     accel_z_residuals.end(), 0.0) / accel_z_residuals.size();
        
        adaptive_parameters_["accelerometer_bias_x"] += learning_rate * avg_x;
        adaptive_parameters_["accelerometer_bias_y"] += learning_rate * avg_y;
        adaptive_parameters_["accelerometer_bias_z"] += learning_rate * avg_z;
        
        // Limit biases
        const double max_bias = 0.05; // 0.05g max bias
        adaptive_parameters_["accelerometer_bias_x"] = 
            std::max(-max_bias, std::min(max_bias, adaptive_parameters_["accelerometer_bias_x"]));
        adaptive_parameters_["accelerometer_bias_y"] = 
            std::max(-max_bias, std::min(max_bias, adaptive_parameters_["accelerometer_bias_y"]));
        adaptive_parameters_["accelerometer_bias_z"] = 
            std::max(-max_bias, std::min(max_bias, adaptive_parameters_["accelerometer_bias_z"]));
    }
}

std::unordered_map<std::string, double> 
AnalyticalRedundancyModels::getModelPerformanceMetrics() const {
    auto metrics = performance_metrics_;
    
    // Add model-specific confidence
    double total_confidence = 0.0;
    int model_count = 0;
    for (const auto& [model_type, confidence] : model_confidence_) {
        total_confidence += confidence;
        model_count++;
    }
    
    if (model_count > 0) {
        metrics["avg_model_confidence"] = total_confidence / model_count;
    }
    
    // Add adaptive parameter values
    for (const auto& [param_name, value] : adaptive_parameters_) {
        metrics["adaptive_" + param_name] = value;
    }
    
    return metrics;
}

void AnalyticalRedundancyModels::registerCustomModel(
    const std::string& name,
    std::function<ModelEstimate(const SensorData&, const AircraftState&)> model_function) {
    
    custom_models_[name] = model_function;
    AP_LOG_INFO(Subsystem::SENSOR_FUSION, "Registered custom analytical model: " + name);
}

// Private helper methods

double AnalyticalRedundancyModels::propagateUncertainty(
    const std::vector<double>& input_uncertainties,
    const std::vector<double>& sensitivities) const {
    
    if (input_uncertainties.size() != sensitivities.size()) {
        return 0.0;
    }
    
    // Root-sum-square propagation
    double sum_sq = 0.0;
    for (size_t i = 0; i < input_uncertainties.size(); ++i) {
        double contribution = sensitivities[i] * input_uncertainties[i];
        sum_sq += contribution * contribution;
    }
    
    return std::sqrt(sum_sq);
}

void AnalyticalRedundancyModels::updateModelConfidence(ModelType model, double residual) {
    // Exponential moving average update
    const double alpha = 0.1; // Smoothing factor
    
    // Convert residual to confidence update
    double confidence_factor = 1.0 / (1.0 + std::abs(residual) / 3.0);
    
    model_confidence_[model] = (1.0 - alpha) * model_confidence_[model] + alpha * confidence_factor;
    
    // Limit confidence range
    model_confidence_[model] = std::max(0.1, std::min(1.0, model_confidence_[model]));
}

// Atmosphere model implementation
double AnalyticalRedundancyModels::AtmosphereModel::getPressureAtAltitude(
    double altitude_m, double sea_level_pressure_pa) {
    
    if (altitude_m < 11000.0) {
        // Troposphere
        return sea_level_pressure_pa * std::pow(1.0 - LAPSE_RATE * altitude_m / STANDARD_TEMPERATURE, 
                                               GRAVITY / (GAS_CONSTANT_AIR * LAPSE_RATE));
    } else {
        // Simplified for stratosphere
        double p11 = sea_level_pressure_pa * std::pow(1.0 - LAPSE_RATE * 11000.0 / STANDARD_TEMPERATURE,
                                                      GRAVITY / (GAS_CONSTANT_AIR * LAPSE_RATE));
        return p11 * std::exp(-GRAVITY * (altitude_m - 11000.0) / (GAS_CONSTANT_AIR * 216.65));
    }
}

// Quaternion implementation
AnalyticalRedundancyModels::Quaternion 
AnalyticalRedundancyModels::Quaternion::fromEuler(double roll, double pitch, double yaw) {
    double cr = std::cos(roll * 0.5);
    double sr = std::sin(roll * 0.5);
    double cp = std::cos(pitch * 0.5);
    double sp = std::sin(pitch * 0.5);
    double cy = std::cos(yaw * 0.5);
    double sy = std::sin(yaw * 0.5);
    
    Quaternion q;
    q.w = cr * cp * cy + sr * sp * sy;
    q.x = sr * cp * cy - cr * sp * sy;
    q.y = cr * sp * cy + sr * cp * sy;
    q.z = cr * cp * sy - sr * sp * cy;
    
    return q;
}

void AnalyticalRedundancyModels::Quaternion::toEuler(double& roll, double& pitch, double& yaw) const {
    double sinr_cosp = 2.0 * (w * x + y * z);
    double cosr_cosp = 1.0 - 2.0 * (x * x + y * y);
    roll = std::atan2(sinr_cosp, cosr_cosp);
    
    double sinp = 2.0 * (w * y - z * x);
    if (std::abs(sinp) >= 1.0) {
        pitch = std::copysign(M_PI / 2.0, sinp);
    } else {
        pitch = std::asin(sinp);
    }
    
    double siny_cosp = 2.0 * (w * z + x * y);
    double cosy_cosp = 1.0 - 2.0 * (y * y + z * z);
    yaw = std::atan2(siny_cosp, cosy_cosp);
}

AnalyticalRedundancyModels::Quaternion 
AnalyticalRedundancyModels::Quaternion::integrate(double wx, double wy, double wz, double dt) const {
    // First order integration: q_new = q + 0.5 * dt * omega * q
    double omega_norm = std::sqrt(wx*wx + wy*wy + wz*wz);
    
    if (omega_norm < 1e-6) {
        return *this; // No rotation
    }
    
    // Exponential map
    double half_angle = omega_norm * dt * 0.5;
    double s = std::sin(half_angle) / omega_norm;
    
    Quaternion dq;
    dq.w = std::cos(half_angle);
    dq.x = s * wx;
    dq.y = s * wy;
    dq.z = s * wz;
    
    // Quaternion multiplication: q_new = dq * q
    Quaternion result;
    result.w = dq.w * w - dq.x * x - dq.y * y - dq.z * z;
    result.x = dq.w * x + dq.x * w + dq.y * z - dq.z * y;
    result.y = dq.w * y - dq.x * z + dq.y * w + dq.z * x;
    result.z = dq.w * z + dq.x * y - dq.y * x + dq.z * w;
    
    return result;
}

void AnalyticalRedundancyModels::Quaternion::normalize() {
    double norm = std::sqrt(w*w + x*x + y*y + z*z);
    if (norm > 1e-6) {
        w /= norm;
        x /= norm;
        y /= norm;
        z /= norm;
    }
}

} // namespace ap