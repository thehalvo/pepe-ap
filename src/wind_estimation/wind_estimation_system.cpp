#include "wind_estimation.h"
#include "logger.h"
#include "subsystem_errors.h"
#include <cmath>
#include <algorithm>
#include <numeric>

namespace ap {

WindEstimationSystem::WindEstimationSystem(const WindEstimationConfig& config)
    : config_(config),
      initialized_(false),
      last_update_time_(std::chrono::steady_clock::now()),
      estimation_confidence_(0.0) {
    
    // Initialize Kalman filter state vector [vn, ve, vd, an, ae, ad]
    state_vector_.fill(0.0);
    
    // Initialize covariance matrix with high uncertainty initially
    for (size_t i = 0; i < 6; ++i) {
        for (size_t j = 0; j < 6; ++j) {
            covariance_matrix_[i][j] = (i == j) ? 100.0 : 0.0;
        }
    }
    
    // Initialize process noise matrix
    for (size_t i = 0; i < 6; ++i) {
        for (size_t j = 0; j < 6; ++j) {
            process_noise_matrix_[i][j] = (i == j) ? config_.kalman_process_noise : 0.0;
        }
    }
    
    // Initialize measurement noise matrix
    for (size_t i = 0; i < 3; ++i) {
        for (size_t j = 0; j < 3; ++j) {
            measurement_noise_matrix_[i][j] = (i == j) ? config_.kalman_measurement_noise : 0.0;
        }
    }
    
    // Initialize current wind vector
    current_wind_.north_component = 0.0;
    current_wind_.east_component = 0.0;
    current_wind_.vertical_component = 0.0;
    current_wind_.magnitude = 0.0;
    current_wind_.direction = 0.0;
    current_wind_.confidence = 0.0;
    
    // Initialize atmospheric conditions to ISA standard
    atmospheric_conditions_.air_density = 1.225;
    atmospheric_conditions_.temperature = 288.15;
    atmospheric_conditions_.pressure = 101325.0;
    atmospheric_conditions_.humidity = 0.5;
    atmospheric_conditions_.turbulence = EnvironmentalCondition::CALM;
}

WindEstimationSystem::~WindEstimationSystem() {
    // Cleanup resources
}

StatusCode WindEstimationSystem::initialize() {
    std::lock_guard<std::mutex> lock(mutex_);
    
    if (initialized_) {
        return StatusCode::SUCCESS;
    }
    
    try {
        // Reset all internal state
        wind_history_.clear();
        aircraft_history_.clear();
        weather_history_.clear();
        
        // Reserve space for history vectors
        wind_history_.reserve(1000);
        aircraft_history_.reserve(1000);
        weather_history_.reserve(1000);
        
        // Initialize timing
        last_update_time_ = std::chrono::steady_clock::now();
        estimation_confidence_ = 0.0;
        
        // Set initial atmospheric conditions
        atmospheric_conditions_.timestamp = std::chrono::steady_clock::now();
        
        initialized_ = true;
        
        AP_LOG_INFO(Subsystem::WIND_ESTIMATION, "Wind estimation system initialized");
        return StatusCode::SUCCESS;
        
    } catch (const std::exception& e) {
        AP_LOG_ERROR(Subsystem::WIND_ESTIMATION, 
                    "Failed to initialize wind estimation system: " + std::string(e.what()));
        return StatusCode::FAILURE;
    }
}

StatusCode WindEstimationSystem::updateEstimation(const AircraftState& aircraft_state,
                                                 const WeatherData& weather_data,
                                                 double dt) {
    std::lock_guard<std::mutex> lock(mutex_);
    
    if (!initialized_) {
        return StatusCode::NOT_INITIALIZED;
    }
    
    try {
        // Validate time step
        if (dt <= 0.0 || dt > 1.0) {
            AP_LOG_WARNING(Subsystem::WIND_ESTIMATION, "Invalid time step, using default");
            dt = 0.02; // 50Hz default
        }
        
        // Check minimum ground speed for reliable estimation
        if (aircraft_state.ground_speed < config_.min_ground_speed) {
            AP_LOG_DEBUG(Subsystem::WIND_ESTIMATION, 
                        "Ground speed too low for reliable wind estimation");
            return StatusCode::SUCCESS; // Not an error, just skip update
        }
        
        // Update atmospheric conditions
        updateAtmosphericConditions(weather_data);
        
        // Update Kalman filter with new measurement
        StatusCode kalman_status = updateKalmanFilter(aircraft_state, weather_data, dt);
        if (kalman_status != StatusCode::SUCCESS) {
            AP_LOG_WARNING(Subsystem::WIND_ESTIMATION, "Kalman filter update failed");
        }
        
        // Calculate wind vector from ground track (backup method)
        WindVector groundtrack_wind = calculateWindFromGroundtrack(aircraft_state);
        
        // Blend Kalman filter result with ground track calculation
        double kalman_weight = estimation_confidence_;
        double groundtrack_weight = 1.0 - kalman_weight;
        
        current_wind_.north_component = kalman_weight * state_vector_[0] + 
                                       groundtrack_weight * groundtrack_wind.north_component;
        current_wind_.east_component = kalman_weight * state_vector_[1] + 
                                      groundtrack_weight * groundtrack_wind.east_component;
        current_wind_.vertical_component = kalman_weight * state_vector_[2] + 
                                          groundtrack_weight * groundtrack_wind.vertical_component;
        
        // Calculate magnitude and direction
        current_wind_.magnitude = std::sqrt(current_wind_.north_component * current_wind_.north_component +
                                           current_wind_.east_component * current_wind_.east_component);
        
        if (current_wind_.magnitude > 0.1) {
            current_wind_.direction = std::atan2(current_wind_.east_component, 
                                                current_wind_.north_component) * 180.0 / M_PI;
            if (current_wind_.direction < 0.0) {
                current_wind_.direction += 360.0;
            }
        } else {
            current_wind_.direction = 0.0;
        }
        
        // Update confidence and timestamp
        current_wind_.confidence = calculateEstimationConfidence();
        current_wind_.timestamp = std::chrono::steady_clock::now();
        
        // Store history
        wind_history_.push_back(current_wind_);
        aircraft_history_.push_back(aircraft_state);
        weather_history_.push_back(weather_data);
        
        // Calculate wind gradient
        if (wind_history_.size() > 2) {
            calculateWindGradient(wind_history_, aircraft_history_);
        }
        
        // Detect turbulence if enabled
        if (config_.enable_turbulence_detection && aircraft_history_.size() > 10) {
            detectTurbulence(aircraft_history_);
        }
        
        // Detect windshear if enabled
        if (config_.enable_windshear_detection) {
            detectWindshear(current_gradient_);
        }
        
        // Trim history to maintain reasonable memory usage
        trimHistory(config_.estimation_window_seconds);
        
        last_update_time_ = std::chrono::steady_clock::now();
        return StatusCode::SUCCESS;
        
    } catch (const std::exception& e) {
        AP_LOG_ERROR(Subsystem::WIND_ESTIMATION, 
                    "Wind estimation update failed: " + std::string(e.what()));
        return StatusCode::FAILURE;
    }
}

StatusCode WindEstimationSystem::updateKalmanFilter(const AircraftState& aircraft_state,
                                                   const WeatherData& weather_data,
                                                   double dt) {
    // Simplified Kalman filter implementation
    // State: [vn, ve, vd, an, ae, ad] - wind velocity and acceleration
    
    // Prediction step
    // x_k = F * x_{k-1} + G * u_k
    // P_k = F * P_{k-1} * F^T + Q
    
    // State transition matrix (constant velocity model with acceleration)
    std::array<std::array<double, 6>, 6> F = {{
        {{1.0, 0.0, 0.0, dt, 0.0, 0.0}},
        {{0.0, 1.0, 0.0, 0.0, dt, 0.0}},
        {{0.0, 0.0, 1.0, 0.0, 0.0, dt}},
        {{0.0, 0.0, 0.0, 1.0, 0.0, 0.0}},
        {{0.0, 0.0, 0.0, 0.0, 1.0, 0.0}},
        {{0.0, 0.0, 0.0, 0.0, 0.0, 1.0}}
    }};
    
    // Predict state
    std::array<double, 6> predicted_state = {0.0};
    for (size_t i = 0; i < 6; ++i) {
        for (size_t j = 0; j < 6; ++j) {
            predicted_state[i] += F[i][j] * state_vector_[j];
        }
    }
    
    // Predict covariance
    std::array<std::array<double, 6>, 6> predicted_covariance = {{0.0}};
    for (size_t i = 0; i < 6; ++i) {
        for (size_t j = 0; j < 6; ++j) {
            for (size_t k = 0; k < 6; ++k) {
                for (size_t l = 0; l < 6; ++l) {
                    predicted_covariance[i][j] += F[i][k] * covariance_matrix_[k][l] * F[j][l];
                }
            }
            predicted_covariance[i][j] += process_noise_matrix_[i][j] * dt;
        }
    }
    
    // Measurement update
    // Calculate wind from ground track as measurement
    WindVector measured_wind = calculateWindFromGroundtrack(aircraft_state);
    std::array<double, 3> measurement = {
        measured_wind.north_component,
        measured_wind.east_component,
        measured_wind.vertical_component
    };
    
    // Measurement matrix H (observe wind velocities)
    std::array<std::array<double, 6>, 3> H = {{
        {{1.0, 0.0, 0.0, 0.0, 0.0, 0.0}},
        {{0.0, 1.0, 0.0, 0.0, 0.0, 0.0}},
        {{0.0, 0.0, 1.0, 0.0, 0.0, 0.0}}
    }};
    
    // Innovation
    std::array<double, 3> innovation = {0.0};
    for (size_t i = 0; i < 3; ++i) {
        innovation[i] = measurement[i];
        for (size_t j = 0; j < 6; ++j) {
            innovation[i] -= H[i][j] * predicted_state[j];
        }
    }
    
    // Innovation covariance
    std::array<std::array<double, 3>, 3> innovation_covariance = {{0.0}};
    for (size_t i = 0; i < 3; ++i) {
        for (size_t j = 0; j < 3; ++j) {
            for (size_t k = 0; k < 6; ++k) {
                for (size_t l = 0; l < 6; ++l) {
                    innovation_covariance[i][j] += H[i][k] * predicted_covariance[k][l] * H[j][l];
                }
            }
            innovation_covariance[i][j] += measurement_noise_matrix_[i][j];
        }
    }
    
    // Calculate Kalman gain (simplified for 3x3 matrix inversion)
    std::array<std::array<double, 3>, 6> kalman_gain = {{0.0}};
    double det = innovation_covariance[0][0] * (innovation_covariance[1][1] * innovation_covariance[2][2] - 
                                               innovation_covariance[1][2] * innovation_covariance[2][1]);
    if (std::abs(det) > 1e-10) {
        // Simplified gain calculation for diagonal measurement noise
        for (size_t i = 0; i < 6; ++i) {
            for (size_t j = 0; j < 3; ++j) {
                for (size_t k = 0; k < 3; ++k) {
                    kalman_gain[i][j] += predicted_covariance[i][k] * H[j][k];
                }
                kalman_gain[i][j] /= innovation_covariance[j][j];
            }
        }
    }
    
    // Update state
    for (size_t i = 0; i < 6; ++i) {
        state_vector_[i] = predicted_state[i];
        for (size_t j = 0; j < 3; ++j) {
            state_vector_[i] += kalman_gain[i][j] * innovation[j];
        }
    }
    
    // Update covariance
    covariance_matrix_ = predicted_covariance;
    
    return StatusCode::SUCCESS;
}

WindVector WindEstimationSystem::calculateWindFromGroundtrack(const AircraftState& aircraft_state) const {
    WindVector wind;
    
    // Calculate wind vector from ground track and airspeed
    // Wind = Ground_velocity - Air_velocity
    
    // Convert airspeed and track to velocity components
    double ground_speed_ms = aircraft_state.ground_speed * 0.514444; // knots to m/s
    double airspeed_ms = aircraft_state.airspeed * 0.514444;
    
    // Ground velocity components (North-East-Down)
    double ground_vn = ground_speed_ms * std::cos(aircraft_state.track * M_PI / 180.0);
    double ground_ve = ground_speed_ms * std::sin(aircraft_state.track * M_PI / 180.0);
    
    // Air velocity components (body frame to earth frame)
    double heading_rad = aircraft_state.attitude.yaw * M_PI / 180.0;
    double air_vn = airspeed_ms * std::cos(heading_rad);
    double air_ve = airspeed_ms * std::sin(heading_rad);
    
    // Wind components
    wind.north_component = ground_vn - air_vn;
    wind.east_component = ground_ve - air_ve;
    wind.vertical_component = -aircraft_state.vertical_speed * 0.00508; // fpm to m/s
    
    // Calculate magnitude and direction
    wind.magnitude = std::sqrt(wind.north_component * wind.north_component +
                              wind.east_component * wind.east_component);
    
    if (wind.magnitude > 0.1) {
        wind.direction = std::atan2(wind.east_component, wind.north_component) * 180.0 / M_PI;
        if (wind.direction < 0.0) {
            wind.direction += 360.0;
        }
    } else {
        wind.direction = 0.0;
    }
    
    wind.confidence = 0.7; // Moderate confidence for ground track method
    wind.timestamp = std::chrono::steady_clock::now();
    
    return wind;
}

void WindEstimationSystem::calculateWindGradient(const std::vector<WindVector>& wind_history,
                                                const std::vector<AircraftState>& aircraft_history) {
    if (wind_history.size() < 2 || aircraft_history.size() < 2) {
        return;
    }
    
    // Calculate gradients using recent history
    size_t n = std::min(wind_history.size(), static_cast<size_t>(10));
    
    // Horizontal gradient (change in wind with horizontal distance)
    double horizontal_distance = 0.0;
    double wind_change = 0.0;
    
    for (size_t i = wind_history.size() - n; i < wind_history.size() - 1; ++i) {
        const auto& current_wind = wind_history[i + 1];
        const auto& previous_wind = wind_history[i];
        const auto& current_aircraft = aircraft_history[i + 1];
        const auto& previous_aircraft = aircraft_history[i];
        
        // Calculate horizontal distance
        double dx = current_aircraft.position.longitude - previous_aircraft.position.longitude;
        double dy = current_aircraft.position.latitude - previous_aircraft.position.latitude;
        horizontal_distance += std::sqrt(dx * dx + dy * dy) * 111000.0; // rough conversion to meters
        
        // Calculate wind magnitude change
        wind_change += std::abs(current_wind.magnitude - previous_wind.magnitude);
    }
    
    if (horizontal_distance > 0.0) {
        current_gradient_.horizontal_gradient = (wind_change / horizontal_distance) * 30.48; // per 100ft
    }
    
    // Vertical gradient (change in wind with altitude)
    double altitude_change = 0.0;
    wind_change = 0.0;
    
    for (size_t i = wind_history.size() - n; i < wind_history.size() - 1; ++i) {
        const auto& current_wind = wind_history[i + 1];
        const auto& previous_wind = wind_history[i];
        const auto& current_aircraft = aircraft_history[i + 1];
        const auto& previous_aircraft = aircraft_history[i];
        
        altitude_change += std::abs(current_aircraft.altitude - previous_aircraft.altitude);
        wind_change += std::abs(current_wind.magnitude - previous_wind.magnitude);
    }
    
    if (altitude_change > 0.0) {
        current_gradient_.vertical_gradient = (wind_change / altitude_change) * 100.0; // per 100ft
    }
    
    // Temporal gradient (change in wind with time)
    auto time_span = std::chrono::duration_cast<std::chrono::seconds>(
        wind_history.back().timestamp - wind_history[wind_history.size() - n].timestamp);
    
    if (time_span.count() > 0) {
        current_gradient_.temporal_gradient = wind_change / time_span.count();
    }
    
    current_gradient_.timestamp = std::chrono::steady_clock::now();
}

void WindEstimationSystem::detectTurbulence(const std::vector<AircraftState>& aircraft_history) {
    if (aircraft_history.size() < 20) {
        return;
    }
    
    // Analyze aircraft state variations to detect turbulence
    size_t n = std::min(aircraft_history.size(), static_cast<size_t>(20));
    
    // Calculate standard deviation of vertical acceleration
    double mean_nz = 0.0;
    for (size_t i = aircraft_history.size() - n; i < aircraft_history.size(); ++i) {
        mean_nz += aircraft_history[i].nz;
    }
    mean_nz /= n;
    
    double variance_nz = 0.0;
    for (size_t i = aircraft_history.size() - n; i < aircraft_history.size(); ++i) {
        double diff = aircraft_history[i].nz - mean_nz;
        variance_nz += diff * diff;
    }
    variance_nz /= n;
    double std_nz = std::sqrt(variance_nz);
    
    // Classify turbulence based on vertical acceleration variation
    if (std_nz > 0.3) {
        atmospheric_conditions_.turbulence = EnvironmentalCondition::SEVERE_TURBULENCE;
    } else if (std_nz > 0.15) {
        atmospheric_conditions_.turbulence = EnvironmentalCondition::MODERATE_TURBULENCE;
    } else if (std_nz > 0.05) {
        atmospheric_conditions_.turbulence = EnvironmentalCondition::LIGHT_TURBULENCE;
    } else {
        atmospheric_conditions_.turbulence = EnvironmentalCondition::CALM;
    }
}

void WindEstimationSystem::detectWindshear(const WindGradient& gradient) {
    // Windshear detection based on gradient thresholds
    double total_gradient = std::sqrt(gradient.horizontal_gradient * gradient.horizontal_gradient +
                                     gradient.vertical_gradient * gradient.vertical_gradient);
    
    current_gradient_.shear_detected = total_gradient > config_.gradient_threshold;
    
    if (total_gradient > config_.gradient_threshold * 2.0) {
        current_gradient_.shear_severity = 3; // Critical
    } else if (total_gradient > config_.gradient_threshold * 1.5) {
        current_gradient_.shear_severity = 2; // Warning
    } else if (total_gradient > config_.gradient_threshold) {
        current_gradient_.shear_severity = 1; // Caution
    } else {
        current_gradient_.shear_severity = 0; // None
    }
}

void WindEstimationSystem::updateAtmosphericConditions(const WeatherData& weather_data) {
    // Update atmospheric conditions based on weather data
    // This is a simplified implementation - in reality, these would come from additional sensors
    
    atmospheric_conditions_.timestamp = weather_data.timestamp;
    
    // Estimate air density based on altitude and temperature
    // Using simplified barometric formula
    double altitude_m = 0.0; // Would need current altitude
    atmospheric_conditions_.air_density = 1.225 * std::exp(-altitude_m / 8400.0);
    
    // Update temperature and pressure based on standard atmosphere
    atmospheric_conditions_.temperature = 288.15 - 0.0065 * altitude_m;
    atmospheric_conditions_.pressure = 101325.0 * std::pow(1.0 - 0.0065 * altitude_m / 288.15, 5.26);
}

void WindEstimationSystem::trimHistory(double max_age_seconds) {
    auto now = std::chrono::steady_clock::now();
    auto max_age = std::chrono::duration_cast<std::chrono::steady_clock::duration>(
        std::chrono::duration<double>(max_age_seconds));
    
    // Remove old entries
    while (!wind_history_.empty() && 
           (now - wind_history_.front().timestamp) > max_age) {
        wind_history_.erase(wind_history_.begin());
    }
    
    while (!aircraft_history_.empty() && 
           aircraft_history_.size() > wind_history_.size()) {
        aircraft_history_.erase(aircraft_history_.begin());
    }
    
    while (!weather_history_.empty() && 
           weather_history_.size() > wind_history_.size()) {
        weather_history_.erase(weather_history_.begin());
    }
}

double WindEstimationSystem::calculateEstimationConfidence() const {
    if (wind_history_.size() < 10) {
        return 0.3; // Low confidence with insufficient data
    }
    
    // Calculate confidence based on consistency of recent estimates
    size_t n = std::min(wind_history_.size(), static_cast<size_t>(10));
    
    double mean_magnitude = 0.0;
    for (size_t i = wind_history_.size() - n; i < wind_history_.size(); ++i) {
        mean_magnitude += wind_history_[i].magnitude;
    }
    mean_magnitude /= n;
    
    double variance_magnitude = 0.0;
    for (size_t i = wind_history_.size() - n; i < wind_history_.size(); ++i) {
        double diff = wind_history_[i].magnitude - mean_magnitude;
        variance_magnitude += diff * diff;
    }
    variance_magnitude /= n;
    
    // High confidence if estimates are consistent
    double consistency_factor = 1.0 / (1.0 + variance_magnitude);
    
    // Adjust confidence based on atmospheric conditions
    double turbulence_factor = 1.0;
    switch (atmospheric_conditions_.turbulence) {
        case EnvironmentalCondition::CALM:
            turbulence_factor = 1.0;
            break;
        case EnvironmentalCondition::LIGHT_TURBULENCE:
            turbulence_factor = 0.9;
            break;
        case EnvironmentalCondition::MODERATE_TURBULENCE:
            turbulence_factor = 0.7;
            break;
        case EnvironmentalCondition::SEVERE_TURBULENCE:
            turbulence_factor = 0.5;
            break;
        default:
            turbulence_factor = 0.8;
            break;
    }
    
    return std::min(1.0, consistency_factor * turbulence_factor);
}

// Public interface methods

WindVector WindEstimationSystem::getCurrentWindVector() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return current_wind_;
}

WindGradient WindEstimationSystem::getWindGradient() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return current_gradient_;
}

AtmosphericConditions WindEstimationSystem::getAtmosphericConditions() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return atmospheric_conditions_;
}

WindVector WindEstimationSystem::getWindVectorBodyFrame(const Attitude& aircraft_attitude) const {
    std::lock_guard<std::mutex> lock(mutex_);
    
    WindVector body_wind;
    
    // Transform wind vector from earth frame to body frame
    double psi = aircraft_attitude.yaw * M_PI / 180.0;
    double theta = aircraft_attitude.pitch * M_PI / 180.0;
    double phi = aircraft_attitude.roll * M_PI / 180.0;
    
    // Rotation matrix from earth to body frame
    double cos_psi = std::cos(psi);
    double sin_psi = std::sin(psi);
    double cos_theta = std::cos(theta);
    double sin_theta = std::sin(theta);
    double cos_phi = std::cos(phi);
    double sin_phi = std::sin(phi);
    
    // Transform wind components
    double wind_x = (cos_psi * cos_theta) * current_wind_.north_component +
                    (sin_psi * cos_theta) * current_wind_.east_component +
                    (-sin_theta) * current_wind_.vertical_component;
    
    double wind_y = (cos_psi * sin_theta * sin_phi - sin_psi * cos_phi) * current_wind_.north_component +
                    (sin_psi * sin_theta * sin_phi + cos_psi * cos_phi) * current_wind_.east_component +
                    (cos_theta * sin_phi) * current_wind_.vertical_component;
    
    double wind_z = (cos_psi * sin_theta * cos_phi + sin_psi * sin_phi) * current_wind_.north_component +
                    (sin_psi * sin_theta * cos_phi - cos_psi * sin_phi) * current_wind_.east_component +
                    (cos_theta * cos_phi) * current_wind_.vertical_component;
    
    body_wind.north_component = wind_x;   // Forward (positive = headwind)
    body_wind.east_component = wind_y;    // Right (positive = right crosswind)
    body_wind.vertical_component = wind_z; // Down (positive = downdraft)
    
    body_wind.magnitude = std::sqrt(wind_x * wind_x + wind_y * wind_y + wind_z * wind_z);
    body_wind.confidence = current_wind_.confidence;
    body_wind.timestamp = current_wind_.timestamp;
    
    return body_wind;
}

std::pair<double, double> WindEstimationSystem::getRunwayWindComponents(Degrees runway_heading) const {
    std::lock_guard<std::mutex> lock(mutex_);
    
    // Calculate crosswind and headwind components for runway
    double runway_rad = runway_heading * M_PI / 180.0;
    double wind_angle = (current_wind_.direction - runway_heading) * M_PI / 180.0;
    
    double headwind = current_wind_.magnitude * std::cos(wind_angle);
    double crosswind = current_wind_.magnitude * std::sin(wind_angle);
    
    return std::make_pair(crosswind, headwind);
}

bool WindEstimationSystem::isEstimationValid() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return initialized_ && (estimation_confidence_ > 0.5) && 
           (current_wind_.magnitude < config_.max_wind_speed);
}

double WindEstimationSystem::getEstimationConfidence() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return estimation_confidence_;
}

void WindEstimationSystem::reset() {
    std::lock_guard<std::mutex> lock(mutex_);
    
    wind_history_.clear();
    aircraft_history_.clear();
    weather_history_.clear();
    
    state_vector_.fill(0.0);
    estimation_confidence_ = 0.0;
    
    current_wind_.north_component = 0.0;
    current_wind_.east_component = 0.0;
    current_wind_.vertical_component = 0.0;
    current_wind_.magnitude = 0.0;
    current_wind_.confidence = 0.0;
}

void WindEstimationSystem::setAtmosphericConditions(const AtmosphericConditions& conditions) {
    std::lock_guard<std::mutex> lock(mutex_);
    atmospheric_conditions_ = conditions;
}

void WindEstimationSystem::enableTurbulenceDetection(bool enable) {
    std::lock_guard<std::mutex> lock(mutex_);
    config_.enable_turbulence_detection = enable;
}

void WindEstimationSystem::enableWindshearDetection(bool enable) {
    std::lock_guard<std::mutex> lock(mutex_);
    config_.enable_windshear_detection = enable;
}

} // namespace ap