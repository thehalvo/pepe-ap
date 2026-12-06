#include "data_fusion.h"
#include "certification.h"  // For DO-178C requirement traceability
#include "sensor_coordinate_transform.h"
#include <cmath>
#include <iostream>
#include <algorithm>
#include <numeric>

namespace ap {

constexpr double METERS_PER_SECOND_PER_KNOT = 0.514444444444444;

KalmanFilter::KalmanFilter()
    : x_(STATE_SIZE),
      P_(STATE_SIZE, STATE_SIZE),
      Q_(STATE_SIZE, STATE_SIZE),
      R_(MEASUREMENT_SIZE, MEASUREMENT_SIZE),
      F_(STATE_SIZE, STATE_SIZE),
      H_(MEASUREMENT_SIZE, STATE_SIZE),
      initialized_(false),
      valid_(false),
      last_update_time_(std::chrono::steady_clock::now()),
      initialization_time_(std::chrono::steady_clock::now()),
      sensor_fault_status_(0),
      dynamic_adjustment_enabled_(false),
      base_Q_(STATE_SIZE, STATE_SIZE),
      base_R_(MEASUREMENT_SIZE, MEASUREMENT_SIZE) {
    
    // Initialize performance metrics
    metrics_.last_update_latency_ms = 0.0;
    metrics_.avg_update_latency_ms = 0.0;
    metrics_.max_update_latency_ms = 0.0;
    metrics_.total_updates = 0;
    metrics_.fault_detections = 0;
    metrics_.innovation_magnitude = 0.0;
    metrics_.timing_compliance = true;
    metrics_.accuracy_compliance = true;
    
    // Initialize dynamic adjustment configuration with default values
    dynamic_config_.turbulence_threshold = 0.3;        // 0.3g
    dynamic_config_.high_dynamics_threshold = 20.0;    // 20 deg/s
    dynamic_config_.sensor_quality_threshold = 2.0;    // 2-sigma
    dynamic_config_.noise_scale_factor_min = 0.5;      // 50% of nominal
    dynamic_config_.noise_scale_factor_max = 5.0;      // 500% of nominal
    dynamic_config_.adaptation_rate = 0.1;             // 10% adaptation rate
    dynamic_config_.enable_flight_phase_adaptation = true;
    dynamic_config_.enable_sensor_quality_adaptation = true;
    dynamic_config_.enable_environmental_adaptation = true;

    // Temperature dependent covariance tuning configuration per DR-SIF-01
    dynamic_config_.enable_temperature_adaptation = true;
    dynamic_config_.nominal_temperature_c = 15.0;      // ISA standard day temperature
    dynamic_config_.cold_threshold_c = -30.0;          // Extreme cold threshold
    dynamic_config_.hot_threshold_c = 40.0;            // Extreme hot threshold
    dynamic_config_.icing_min_temp_c = -10.0;          // Minimum icing temperature
    dynamic_config_.icing_max_temp_c = 2.0;            // Maximum icing temperature
    dynamic_config_.temperature_noise_scale_per_10c = 0.05;  // 5% per 10C deviation
    dynamic_config_.icing_condition_noise_scale = 1.5;       // 50% increase for icing
    dynamic_config_.temperature_rate_threshold_c_per_min = 5.0;  // Rapid temperature change threshold

    // AoA sideslip aerodynamic coupling configuration per DR-SIF-01
    // Models real aerodynamic coupling where sideslip influences AoA measurement
    dynamic_config_.enable_aoa_sideslip_coupling = true;
    dynamic_config_.aoa_sideslip_coupling_k = 0.15;           // Sideslip effect on AoA measurement
    dynamic_config_.sideslip_aoa_coupling_k = 0.05;           // AoA effect on sideslip measurement
    dynamic_config_.coupling_airspeed_scale = 1.0;            // Airspeed scaling factor
    dynamic_config_.coupling_reference_airspeed = 150.0;      // Reference airspeed in knots
    dynamic_config_.aoa_sideslip_covariance = 0.002;          // Cross covariance in rad squared
    dynamic_config_.coupling_high_aoa_threshold = 12.0;       // High AoA threshold in degrees
    dynamic_config_.coupling_high_aoa_scale = 1.5;            // Scale factor at high AoA

    // Initialize dynamic adjustment metrics
    dynamic_metrics_.dynamic_adjustment_active = false;
    dynamic_metrics_.current_flight_phase = FlightPhase::CRUISE;
    dynamic_metrics_.current_environment = EnvironmentalCondition::CALM;
    dynamic_metrics_.process_noise_scale_factor = 1.0;
    dynamic_metrics_.measurement_noise_scale_factor = 1.0;
    dynamic_metrics_.sensor_quality_factor = 1.0;
    dynamic_metrics_.parameter_adjustments_count = 0;
    dynamic_metrics_.last_adjustment_time = std::chrono::steady_clock::now();

    // Initialize temperature dependent metrics per DR-SIF-01
    dynamic_metrics_.current_temperature_c = 15.0;     // ISA standard day
    dynamic_metrics_.temperature_noise_scale_factor = 1.0;
    dynamic_metrics_.temperature_rate_c_per_min = 0.0;
    dynamic_metrics_.icing_conditions_detected = false;
    dynamic_metrics_.temperature_adaptation_active = false;
    dynamic_metrics_.temperature_adjustments_count = 0;

    // Initialize AoA sideslip coupling metrics per DR-SIF-01
    dynamic_metrics_.aoa_sideslip_coupling_active = false;
    dynamic_metrics_.current_aoa_sideslip_coupling_k = 0.15;
    dynamic_metrics_.current_sideslip_aoa_coupling_k = 0.05;
    dynamic_metrics_.coupling_scale_factor = 1.0;
    dynamic_metrics_.aoa_measurement_correction_rad = 0.0;
    dynamic_metrics_.sideslip_measurement_correction_rad = 0.0;
    dynamic_metrics_.coupling_adjustments_count = 0;
    
    // Reserve space for history tracking
    latency_history_.reserve(1000);
    innovation_history_.reserve(100);
    acceleration_history_.reserve(50);
    angular_rate_history_.reserve(50);
    innovation_magnitude_history_.reserve(100);

    // Reserve space for temperature history per DR-SIF-01
    temperature_history_.reserve(TEMPERATURE_HISTORY_SIZE);
    temperature_timestamps_.reserve(TEMPERATURE_HISTORY_SIZE);
    
    // Initialize last angular rates
    last_wx_ = 0.0;
    last_wy_ = 0.0;
    last_wz_ = 0.0;
    gps_available_ = false;
    gps_position_initialized_ = false;
    velocity_initialized_ = false;
    
    // Initialize matrices
    initializeMatrices();
}

StatusCode KalmanFilter::initialize() {
    std::lock_guard<std::mutex> lock(mutex_);
    
    // Reset state vector to zero (will be initialized with first measurement)
    x_.setZero();
    
    // Initialize attitude quaternion to identity
    x_(QUAT_W) = 1.0;
    x_(QUAT_X) = 0.0;
    x_(QUAT_Y) = 0.0;
    x_(QUAT_Z) = 0.0;
    filtered_state_ = AircraftState{};
    
    // Reset covariance matrix with initial uncertainty
    P_.setIdentity();
    P_.block<3,3>(POS_X, POS_X) *= 100.0;     // Position uncertainty: 100m²
    P_.block<3,3>(VEL_X, VEL_X) *= 10.0;      // Velocity uncertainty: 10(m/s)²
    P_.block<4,4>(QUAT_W, QUAT_W) *= 0.1;     // Attitude uncertainty: 0.1rad²
    P_.block<3,3>(BIAS_GX, BIAS_GX) *= 0.01;  // Gyro bias uncertainty: 0.01(rad/s)²
    P_.block<3,3>(BIAS_AX, BIAS_AX) *= 0.1;   // Accel bias uncertainty: 0.1(m/s²)²
    
    // Reset performance metrics
    metrics_.total_updates = 0;
    metrics_.fault_detections = 0;
    metrics_.max_update_latency_ms = 0.0;
    metrics_.timing_compliance = true;
    metrics_.accuracy_compliance = true;
    
    latency_history_.clear();
    innovation_history_.clear();
    sensor_fault_status_ = 0;
    last_wx_ = 0.0;
    last_wy_ = 0.0;
    last_wz_ = 0.0;
    gps_available_ = false;
    gps_position_initialized_ = false;
    velocity_initialized_ = false;
    
    initialized_ = true;
    valid_ = false;
    last_update_time_ = std::chrono::steady_clock::now();
    initialization_time_ = last_update_time_;
    
    return StatusCode::OK;
}

void KalmanFilter::reset() {
    initialize();
}

StatusCode KalmanFilter::update(const SensorData& sensor_data) {
    auto update_start = std::chrono::steady_clock::now();
    
    std::lock_guard<std::mutex> lock(mutex_);
    
    if (!initialized_) {
        return StatusCode::ERROR_NOT_INITIALIZED;
    }
    
    // Validate sensor data first
    AP_REQUIREMENT_TRACE("SENSOR-3.1", "Kalman filter validates sensor data for range and quality checks");
    if (!validateSensorData(sensor_data)) {
        const bool was_valid = valid_;

        if (sensor_data.state.airspeed < 0.0 || sensor_data.state.airspeed > 500.0) {
            sensor_fault_status_ |= FAULT_AIRSPEED;
        }
        if (sensor_data.state.altitude < -1000.0 || sensor_data.state.altitude > 50000.0) {
            sensor_fault_status_ |= FAULT_ALTITUDE;
        }
        if (std::abs(sensor_data.state.attitude.pitch) > 90.0 ||
            std::abs(sensor_data.state.attitude.roll) > 180.0) {
            sensor_fault_status_ |= FAULT_ATTITUDE;
        }
        if (std::abs(sensor_data.state.pitch_rate) > 30.0 ||
            std::abs(sensor_data.state.roll_rate) > 30.0 ||
            std::abs(sensor_data.state.yaw_rate) > 30.0) {
            sensor_fault_status_ |= FAULT_RATES;
        }
        if (std::abs(sensor_data.state.angle_of_attack) > 45.0) {
            sensor_fault_status_ |= FAULT_AOA;
        }
        if (std::abs(sensor_data.state.nx) > 5.0 ||
            std::abs(sensor_data.state.ny) > 5.0 ||
            std::abs(sensor_data.state.nz) > 5.0) {
            sensor_fault_status_ |= FAULT_ACCEL;
        }

        if (was_valid && dynamic_adjustment_enabled_) {
            dynamic_metrics_.sensor_quality_factor = 0.25;
            dynamic_metrics_.measurement_noise_scale_factor =
                std::max(dynamic_metrics_.measurement_noise_scale_factor, 2.0);
            applyParameterAdjustments(dynamic_metrics_.process_noise_scale_factor,
                                      dynamic_metrics_.measurement_noise_scale_factor);
            dynamic_metrics_.parameter_adjustments_count++;
            dynamic_metrics_.last_adjustment_time = std::chrono::steady_clock::now();
            metrics_.fault_detections++;
        } else if (!was_valid) {
            valid_ = false;
        }
        return StatusCode::ERROR_SENSOR_FAILURE;
    }
    
    // Calculate time delta
    auto current_time = std::chrono::steady_clock::now();
    double dt = std::chrono::duration<double>(current_time - last_update_time_).count();
    const bool has_previous_update = metrics_.total_updates > 0;
    last_update_time_ = current_time;
    
    // Enforce timing constraints
    if (has_previous_update && dt > MAX_UPDATE_INTERVAL) {
        dt = MAX_UPDATE_INTERVAL;
        metrics_.timing_compliance = false;
    } else if (dt < MIN_UPDATE_INTERVAL) {
        dt = MIN_UPDATE_INTERVAL;
    }
    
    // Update dynamic parameters if enabled
    if (dynamic_adjustment_enabled_) {
        updateDynamicParameters(sensor_data);
    }
    
    // If filter is not valid yet, initialize state with first valid measurement
    if (!valid_) {
        // Initialize position and velocity from GPS/INS if available
        if (sensor_data.gps_valid) {
            x_(POS_X) = sensor_data.state.position_x;
            x_(POS_Y) = sensor_data.state.position_y;
            x_(POS_Z) = sensor_data.state.position_ecef_valid
                ? sensor_data.state.position_z
                : sensor_data.state.altitude;
            gps_position_initialized_ = true;
        } else {
            x_(POS_Z) = sensor_data.state.altitude;
        }
        if (sensor_data.inertial_velocity_valid &&
            sensor_data.state.position_ecef_valid) {
            sensor_coordinates::Vector3 velocity_ecef;
            const sensor_coordinates::Vector3 velocity_ned{
                sensor_data.state.velocity_x,
                sensor_data.state.velocity_y,
                sensor_data.state.velocity_z};
            if (sensor_coordinates::nedVelocityToEcef(
                    sensor_data.state.position.latitude,
                    sensor_data.state.position.longitude,
                    velocity_ned, velocity_ecef)) {
                x_(VEL_X) = velocity_ecef.x;
                x_(VEL_Y) = velocity_ecef.y;
                x_(VEL_Z) = velocity_ecef.z;
                velocity_initialized_ = true;
            }
        } else if (sensor_data.inertial_velocity_valid ||
                   (sensor_data.gps_valid &&
                    !sensor_data.state.position_ecef_valid)) {
            x_(VEL_X) = sensor_data.state.velocity_x;
            x_(VEL_Y) = sensor_data.state.velocity_y;
            x_(VEL_Z) = sensor_data.state.velocity_z;
            velocity_initialized_ = true;
        }
        
        // Initialize attitude from attitude sensors
        // Convert Euler to quaternion
        double phi = sensor_data.state.attitude.roll * M_PI / 180.0;
        double theta = sensor_data.state.attitude.pitch * M_PI / 180.0;
        double psi = sensor_data.state.attitude.yaw * M_PI / 180.0;
        
        double c_phi = cos(phi/2), s_phi = sin(phi/2);
        double c_theta = cos(theta/2), s_theta = sin(theta/2);
        double c_psi = cos(psi/2), s_psi = sin(psi/2);
        
        x_(QUAT_W) = c_phi * c_theta * c_psi + s_phi * s_theta * s_psi;
        x_(QUAT_X) = s_phi * c_theta * c_psi - c_phi * s_theta * s_psi;
        x_(QUAT_Y) = c_phi * s_theta * c_psi + s_phi * c_theta * s_psi;
        x_(QUAT_Z) = c_phi * c_theta * s_psi - s_phi * s_theta * c_psi;
        
        // Normalize quaternion
        double quat_norm = sqrt(x_(QUAT_W)*x_(QUAT_W) + x_(QUAT_X)*x_(QUAT_X) + 
                               x_(QUAT_Y)*x_(QUAT_Y) + x_(QUAT_Z)*x_(QUAT_Z));
        if (quat_norm > 1e-6) {
            x_.segment<4>(QUAT_W) /= quat_norm;
        }
        
        // Initialize sensor bias states from the acceleration observation model
        x_.segment<3>(BIAS_GX).setZero();
        x_(BIAS_AX) = -sensor_data.state.nx * 9.81;
        x_(BIAS_AY) = -sensor_data.state.ny * 9.81;
        x_(BIAS_AZ) = -sensor_data.state.nz * 9.81;
        
        valid_ = true;
        filtered_state_.position_ecef_valid =
            sensor_data.state.position_ecef_valid;
        reconcileStateWithMeasurements(sensor_data);
        
        auto update_end = std::chrono::steady_clock::now();
        double latency = std::chrono::duration<double, std::milli>(update_end - update_start).count();
        updatePerformanceMetrics(latency);
        
        return StatusCode::OK;
    }
    
    // Prediction step
    if (sensor_data.gps_valid && !gps_position_initialized_) {
        x_(POS_X) = sensor_data.state.position_x;
        x_(POS_Y) = sensor_data.state.position_y;
        x_(POS_Z) = sensor_data.state.position_ecef_valid
            ? sensor_data.state.position_z
            : sensor_data.state.altitude;
        P_.block<3, 3>(POS_X, POS_X) = Eigen::Matrix3d::Identity() * 100.0;
        gps_position_initialized_ = true;
        filtered_state_.position_ecef_valid =
            sensor_data.state.position_ecef_valid;
    }
    const bool has_velocity_measurement =
        sensor_data.inertial_velocity_valid ||
        (sensor_data.gps_valid && !sensor_data.state.position_ecef_valid);
    if (has_velocity_measurement && !velocity_initialized_) {
        const Eigen::VectorXd measurement =
            createMeasurementVector(sensor_data);
        x_.segment<3>(VEL_X) = measurement.segment<3>(MEAS_VELOCITY_X);
        P_.block<3, 3>(VEL_X, VEL_X) = Eigen::Matrix3d::Identity();
        velocity_initialized_ = true;
    }
    predict(dt);
    
    // Correction step
    StatusCode correction_result = correct(sensor_data);
    
    // Update aircraft state from filter state vector
    reconcileStateWithMeasurements(sensor_data);
    
    // Calculate update latency
    auto update_end = std::chrono::steady_clock::now();
    double latency = std::chrono::duration<double, std::milli>(update_end - update_start).count();
    
    // Requirement verification for timing constraints
    AP_REQUIREMENT_TRACE("SENSOR-3.2", "End-to-end sensor pipeline latency verification (<50ms)");
    AP_REQUIREMENT_VERIFY("SENSOR-3.2",
        latency < 50.0 ? ap::certification::VerificationStatus::VERIFIED : ap::certification::VerificationStatus::NON_COMPLIANT,
        "Sensor pipeline latency within 50ms requirement");
    
    updatePerformanceMetrics(latency);
    
    return correction_result;
}

void KalmanFilter::predict(double dt) {
    // Create state transition matrix
    F_ = createStateTransitionMatrix(dt);
    
    // For position and velocity, use linear prediction
    // For quaternion, use proper integration with angular rates
    Eigen::VectorXd x_pred = x_;
    
    x_pred.segment<3>(POS_X) =
        x_.segment<3>(POS_X) + x_.segment<3>(VEL_X) * dt;
    
    // Velocity remains unchanged (no acceleration model)
    x_pred.segment<3>(VEL_X) = x_.segment<3>(VEL_X);
    
    // Quaternion prediction using angular rates (proper integration)
    double qw = x_(QUAT_W), qx = x_(QUAT_X), qy = x_(QUAT_Y), qz = x_(QUAT_Z);
    
    // Angular rates come from measurements, not states
    // Use last measured angular rates with bias correction for prediction
    double wx = last_wx_ - x_(BIAS_GX);
    double wy = last_wy_ - x_(BIAS_GY);
    double wz = last_wz_ - x_(BIAS_GZ);
    
    // Quaternion derivative: dq/dt = 0.5 * Omega(w) * q
    double qw_dot = 0.5 * (-qx * wx - qy * wy - qz * wz);
    double qx_dot = 0.5 * ( qw * wx + qy * wz - qz * wy);
    double qy_dot = 0.5 * ( qw * wy - qx * wz + qz * wx);
    double qz_dot = 0.5 * ( qw * wz + qx * wy - qy * wx);
    
    // Integrate quaternion using simple Euler integration
    x_pred(QUAT_W) = qw + qw_dot * dt;
    x_pred(QUAT_X) = qx + qx_dot * dt;
    x_pred(QUAT_Y) = qy + qy_dot * dt;
    x_pred(QUAT_Z) = qz + qz_dot * dt;
    
    // Normalize quaternion
    double quat_norm = sqrt(x_pred(QUAT_W)*x_pred(QUAT_W) + x_pred(QUAT_X)*x_pred(QUAT_X) + 
                           x_pred(QUAT_Y)*x_pred(QUAT_Y) + x_pred(QUAT_Z)*x_pred(QUAT_Z));
    if (quat_norm > 1e-6) {
        x_pred.segment<4>(QUAT_W) /= quat_norm;
    }
    
    // Bias states remain constant (random walk model)
    x_pred.segment<3>(BIAS_GX) = x_.segment<3>(BIAS_GX);
    x_pred.segment<3>(BIAS_AX) = x_.segment<3>(BIAS_AX);
    
    // Update state vector
    x_ = x_pred;
    
    // Predict covariance: P = F * P * F^T + Q
    P_ = F_ * P_ * F_.transpose() + Q_;
    
    // Ensure P remains positive definite
    Eigen::SelfAdjointEigenSolver<Eigen::MatrixXd> eigensolver(P_);
    if (eigensolver.eigenvalues().minCoeff() < 1e-9) {
        Eigen::VectorXd eigenvals = eigensolver.eigenvalues();
        eigenvals = eigenvals.cwiseMax(1e-9);
        P_ = eigensolver.eigenvectors() * eigenvals.asDiagonal() * eigensolver.eigenvectors().transpose();
    }
}

StatusCode KalmanFilter::correct(const SensorData& sensor_data) {
    // Create measurement vector
    Eigen::VectorXd z = createMeasurementVector(sensor_data);

    // Create observation matrix
    H_ = createObservationMatrix();

    const bool position_measurement_available = sensor_data.gps_valid;
    const bool velocity_measurement_available =
        sensor_data.inertial_velocity_valid ||
        (sensor_data.gps_valid && !sensor_data.state.position_ecef_valid);
    for (int axis = 0; axis < 3; ++axis) {
        const int position_measurement = MEAS_POSITION_X + axis;
        const int velocity_measurement = MEAS_VELOCITY_X + axis;
        H_.row(position_measurement).setZero();
        H_.row(velocity_measurement).setZero();
        R_(position_measurement, position_measurement) = 1.0e12;
        R_(velocity_measurement, velocity_measurement) = 1.0e12;
        if (position_measurement_available) {
            H_(position_measurement, POS_X + axis) = 1.0;
            const double horizontal_sigma =
                sensor_data.gps_horizontal_accuracy_valid &&
                        std::isfinite(sensor_data.gps_horizontal_accuracy_meters)
                    ? std::max(1.0,
                               sensor_data.gps_horizontal_accuracy_meters)
                    : 10.0;
            const double vertical_sigma = std::max(10.0, horizontal_sigma);
            const double sigma = axis == 2 ? vertical_sigma : horizontal_sigma;
            R_(position_measurement, position_measurement) = sigma * sigma;
        }
        if (velocity_measurement_available) {
            H_(velocity_measurement, VEL_X + axis) = 1.0;
            R_(velocity_measurement, velocity_measurement) = 1.0;
        }
    }
    if (filtered_state_.position_ecef_valid) {
        H_.row(MEAS_ALTITUDE).setZero();
        R_(MEAS_ALTITUDE, MEAS_ALTITUDE) = 1.0e12;
        H_.row(MEAS_AOA).setZero();
        H_.row(MEAS_SIDESLIP).setZero();
    }

    // Apply AoA sideslip aerodynamic coupling per DR-SIF-01
    if (dynamic_config_.enable_aoa_sideslip_coupling &&
        !filtered_state_.position_ecef_valid) {
        applyAoaSideslipCoupling(H_, sensor_data);
        updateCouplingMetrics(sensor_data);
    }

    // Calculate innovation: y = z - H * x
    Eigen::VectorXd y = z - H_ * x_;
    
    // Calculate innovation covariance: S = H * P * H^T + R
    Eigen::MatrixXd S = H_ * P_ * H_.transpose() + R_;
    
    // Check for measurement faults using innovation analysis
    AP_REQUIREMENT_TRACE("SENSOR-3.1", "Sensor fault detection within 200ms requirement");
    detectSensorFaults(y, S);
    
    Eigen::LDLT<Eigen::MatrixXd> innovation_factor(S);
    Eigen::MatrixXd K;
    if (innovation_factor.info() == Eigen::Success) {
        K = innovation_factor.solve(H_ * P_).transpose();
    } else {
        K = P_ * H_.transpose() * S.inverse();
    }
    
    // Update state: x = x + K * y
    x_ = x_ + K * y;
    
    // Normalize quaternion after update
    double quat_norm = sqrt(x_(QUAT_W)*x_(QUAT_W) + x_(QUAT_X)*x_(QUAT_X) + 
                           x_(QUAT_Y)*x_(QUAT_Y) + x_(QUAT_Z)*x_(QUAT_Z));
    if (quat_norm > 1e-6) {
        x_.segment<4>(QUAT_W) /= quat_norm;
    }
    
    // Update covariance: P = (I - K * H) * P
    Eigen::MatrixXd I = Eigen::MatrixXd::Identity(STATE_SIZE, STATE_SIZE);
    P_ = (I - K * H_) * P_;
    
    // Store covariance normalized innovation for monitoring
    if (innovation_factor.info() == Eigen::Success) {
        const Eigen::VectorXd normalized_innovation = innovation_factor.solve(y);
        const double normalized_squared = y.dot(normalized_innovation);
        metrics_.innovation_magnitude = std::sqrt(std::max(0.0, normalized_squared));
    } else {
        metrics_.innovation_magnitude = y.norm();
    }
    innovation_history_.push_back(metrics_.innovation_magnitude);
    if (innovation_history_.size() > 100) {
        innovation_history_.erase(innovation_history_.begin());
    }
    
    // Update last measured angular rates for next prediction step
    last_wx_ = sensor_data.state.pitch_rate * M_PI / 180.0;
    last_wy_ = sensor_data.state.roll_rate * M_PI / 180.0;
    last_wz_ = sensor_data.state.yaw_rate * M_PI / 180.0;
    
    return StatusCode::OK;
}

bool KalmanFilter::validateSensorData(const SensorData& sensor_data) {
    // Check basic validity flags - Critical for DAL B certification
    if (!sensor_data.airspeed_valid || !sensor_data.altitude_valid || 
        !sensor_data.attitude_valid || !sensor_data.rates_valid) {
        return false;
    }
    
    // Enhanced range checking with more precise limits per requirement 3.2
    // ±3 knots airspeed error tolerance requirement
    if (sensor_data.state.airspeed < 0.0 || sensor_data.state.airspeed > 500.0) {
        return false; // Airspeed out of reasonable range
    }
    
    // ±10 m horizontal position error requirement
    if (sensor_data.state.altitude < -1000.0 || sensor_data.state.altitude > 50000.0) {
        return false; // Altitude out of reasonable range
    }
    
    // Attitude reasonableness (enhanced from requirement 1.2)
    if (abs(sensor_data.state.attitude.pitch) > 90.0 || 
        abs(sensor_data.state.attitude.roll) > 180.0) {
        return false; // Attitude out of reasonable range
    }
    
    // Angular rates reasonableness - enhanced limits for commercial aircraft
    if (abs(sensor_data.state.pitch_rate) > 30.0 ||  // Increased from 10 to 30 deg/s
        abs(sensor_data.state.roll_rate) > 30.0 || 
        abs(sensor_data.state.yaw_rate) > 30.0) {
        return false; // Angular rates out of reasonable range
    }
    
    // AoA limits for stall protection coordination
    if (abs(sensor_data.state.angle_of_attack) > 45.0) {
        return false; // AoA out of reasonable range
    }
    
    // Additional validation for accelerations (new requirement)
    if (abs(sensor_data.state.nx) > 5.0 ||  // 5g limit
        abs(sensor_data.state.ny) > 5.0 || 
        abs(sensor_data.state.nz) > 5.0) {
        return false; // Acceleration out of reasonable range
    }
    
    return true;
}

void KalmanFilter::detectSensorFaults(const Eigen::VectorXd& innovation, const Eigen::MatrixXd& innovation_cov) {
    auto fault_detection_start = std::chrono::steady_clock::now();
    
    sensor_fault_status_ = 0;
    
    Eigen::VectorXd normalized_innovation;
    Eigen::LDLT<Eigen::MatrixXd> innovation_factor(innovation_cov);
    if (innovation_factor.info() == Eigen::Success) {
        normalized_innovation = innovation_factor.solve(innovation);
    } else {
        Eigen::JacobiSVD<Eigen::MatrixXd> svd(
            innovation_cov, Eigen::ComputeFullU | Eigen::ComputeFullV);
        normalized_innovation = svd.solve(innovation);
    }
    
    // Enhanced fault detection with multiple thresholds per requirement 3.1
    double threshold_sq = FAULT_DETECTION_THRESHOLD * FAULT_DETECTION_THRESHOLD;
    double critical_threshold_sq = 9.0;  // 3-sigma for critical sensors
    
    // Measurement indices: [pitch, roll, yaw, p, q, r, airspeed, altitude, aoa, sideslip, ax, ay, az]
    
    // Attitude fault detection (critical for flight safety)
    double attitude_chi_sq = normalized_innovation.segment<3>(0).squaredNorm();
    if (attitude_chi_sq > critical_threshold_sq) {
        sensor_fault_status_ |= FAULT_ATTITUDE;
    }
    
    // Angular rates fault detection
    double rates_chi_sq = normalized_innovation.segment<3>(3).squaredNorm();
    if (rates_chi_sq > threshold_sq) {
        sensor_fault_status_ |= FAULT_RATES;
    }
    
    // Airspeed fault detection (critical for envelope protection)
    double airspeed_chi_sq = normalized_innovation(6) * normalized_innovation(6);
    if (airspeed_chi_sq > critical_threshold_sq) {
        sensor_fault_status_ |= FAULT_AIRSPEED;
    }
    
    // Altitude fault detection (critical for terrain avoidance)
    double altitude_chi_sq = normalized_innovation(7) * normalized_innovation(7);
    if (altitude_chi_sq > critical_threshold_sq) {
        sensor_fault_status_ |= FAULT_ALTITUDE;
    }
    
    // AoA fault detection (critical for stall protection)
    double aoa_chi_sq = normalized_innovation(8) * normalized_innovation(8);
    if (aoa_chi_sq > critical_threshold_sq) {
        sensor_fault_status_ |= FAULT_AOA;
    }
    
    // Sideslip fault detection
    double sideslip_chi_sq = normalized_innovation(9) * normalized_innovation(9);
    if (sideslip_chi_sq > threshold_sq) {
        sensor_fault_status_ |= FAULT_SIDESLIP;
    }
    
    // Acceleration fault detection
    double accel_chi_sq = normalized_innovation.segment<3>(10).squaredNorm();
    if (accel_chi_sq > threshold_sq) {
        sensor_fault_status_ |= FAULT_ACCEL;
    }
    
    // Update fault detection metrics
    if (sensor_fault_status_ != 0) {
        metrics_.fault_detections++;
    }
    
    // Ensure fault detection completes within 200ms requirement (typically <1ms)
    auto fault_detection_end = std::chrono::steady_clock::now();
    double fault_detection_time = std::chrono::duration<double, std::milli>(fault_detection_end - fault_detection_start).count();
    
    if (fault_detection_time > 200.0) {
        std::cerr << "WARNING: Fault detection exceeded 200ms requirement: " 
                  << fault_detection_time << "ms" << std::endl;
    }
}

void KalmanFilter::updatePerformanceMetrics(double latency_ms) {
    metrics_.last_update_latency_ms = latency_ms;
    metrics_.total_updates++;
    
    // Update max latency
    if (latency_ms > metrics_.max_update_latency_ms) {
        metrics_.max_update_latency_ms = latency_ms;
    }
    
    // Enhanced timing compliance checking per requirement 3.2
    // End-to-end sensor pipeline latency must be < 50 ms
    if (latency_ms > 50.0) {
        metrics_.timing_compliance = false;
        
        // Log timing violation for certification evidence
        std::cerr << "TIMING VIOLATION: Kalman filter update exceeded 50ms requirement: " 
                  << latency_ms << "ms (Requirement 3.2)" << std::endl;
        
        // Additional check for critical 200ms fault detection requirement
        if (latency_ms > 200.0) {
            std::cerr << "CRITICAL TIMING VIOLATION: Update exceeded 200ms fault detection requirement: " 
                      << latency_ms << "ms (Requirement 3.1)" << std::endl;
        }
    }
    
    // Update latency history for average calculation and compliance monitoring
    latency_history_.push_back(latency_ms);
    if (latency_history_.size() > 1000) {
        latency_history_.erase(latency_history_.begin());
    }
    
    // Calculate average latency and check for compliance trends
    if (!latency_history_.empty()) {
        metrics_.avg_update_latency_ms = std::accumulate(latency_history_.begin(), 
                                                        latency_history_.end(), 0.0) / latency_history_.size();
        
        // Check if average latency is approaching limits (early warning)
        if (metrics_.avg_update_latency_ms > 40.0) {  // 80% of 50ms limit
            std::cerr << "WARNING: Average Kalman filter latency approaching limit: " 
                      << metrics_.avg_update_latency_ms << "ms" << std::endl;
        }
    }
    
    // Additional timing metrics for DO-178C certification
    if (metrics_.total_updates % 1000 == 0) {  // Every 1000 updates
        // Calculate 99th percentile latency for certification reporting
        std::vector<double> sorted_latencies = latency_history_;
        std::sort(sorted_latencies.begin(), sorted_latencies.end());
        
        if (!sorted_latencies.empty()) {
            size_t p99_index = static_cast<size_t>(0.99 * sorted_latencies.size());
            double p99_latency = sorted_latencies[std::min(p99_index, sorted_latencies.size() - 1)];
            
            std::cout << "Kalman Filter Performance Report (Update #" << metrics_.total_updates << "):" << std::endl;
            std::cout << "  Average latency: " << metrics_.avg_update_latency_ms << "ms" << std::endl;
            std::cout << "  99th percentile latency: " << p99_latency << "ms" << std::endl;
            std::cout << "  Max latency: " << metrics_.max_update_latency_ms << "ms" << std::endl;
            std::cout << "  Timing compliance: " << (metrics_.timing_compliance ? "PASS" : "FAIL") << std::endl;
            std::cout << "  Fault detections: " << metrics_.fault_detections << std::endl;
        }
    }
}

Eigen::VectorXd KalmanFilter::createMeasurementVector(const SensorData& sensor_data) {
    Eigen::VectorXd z(MEASUREMENT_SIZE);
    
    // Measurement vector: [pitch, roll, yaw, p, q, r, airspeed, altitude, aoa, sideslip, ax, ay, az]
    z(0) = sensor_data.state.attitude.pitch * M_PI / 180.0;
    z(1) = sensor_data.state.attitude.roll * M_PI / 180.0;
    z(2) = sensor_data.state.attitude.yaw * M_PI / 180.0;
    z(3) = sensor_data.state.pitch_rate * M_PI / 180.0;
    z(4) = sensor_data.state.roll_rate * M_PI / 180.0;
    z(5) = sensor_data.state.yaw_rate * M_PI / 180.0;
    z(6) = sensor_data.state.airspeed * METERS_PER_SECOND_PER_KNOT;
    z(7) = sensor_data.state.altitude;
    z(8) = sensor_data.state.angle_of_attack * M_PI / 180.0;
    z(9) = sensor_data.state.sideslip_angle * M_PI / 180.0;
    z(10) = sensor_data.state.nx * 9.81;  // Convert g to m/s²
    z(11) = sensor_data.state.ny * 9.81;
    z(12) = sensor_data.state.nz * 9.81;

    z(MEAS_POSITION_X) = sensor_data.state.position_x;
    z(MEAS_POSITION_Y) = sensor_data.state.position_y;
    z(MEAS_POSITION_Z) = sensor_data.state.position_ecef_valid
        ? sensor_data.state.position_z
        : sensor_data.state.altitude;

    if (sensor_data.inertial_velocity_valid &&
        filtered_state_.position_ecef_valid) {
        const double latitude = sensor_data.state.position_ecef_valid &&
                                        std::isfinite(sensor_data.state.position.latitude) &&
                                        std::abs(sensor_data.state.position.latitude) <= 90.0
                                    ? sensor_data.state.position.latitude
                                    : filtered_state_.position.latitude;
        const double longitude = sensor_data.state.position_ecef_valid &&
                                         std::isfinite(sensor_data.state.position.longitude) &&
                                         std::abs(sensor_data.state.position.longitude) <= 180.0
                                     ? sensor_data.state.position.longitude
                                     : filtered_state_.position.longitude;
        sensor_coordinates::Vector3 velocity_ecef;
        const sensor_coordinates::Vector3 velocity_ned{
            sensor_data.state.velocity_x,
            sensor_data.state.velocity_y,
            sensor_data.state.velocity_z};
        if (sensor_coordinates::nedVelocityToEcef(
                latitude,
                longitude,
                velocity_ned, velocity_ecef)) {
            z(MEAS_VELOCITY_X) = velocity_ecef.x;
            z(MEAS_VELOCITY_Y) = velocity_ecef.y;
            z(MEAS_VELOCITY_Z) = velocity_ecef.z;
        } else {
            z(MEAS_VELOCITY_X) = 0.0;
            z(MEAS_VELOCITY_Y) = 0.0;
            z(MEAS_VELOCITY_Z) = 0.0;
        }
    } else {
        z(MEAS_VELOCITY_X) = sensor_data.state.velocity_x;
        z(MEAS_VELOCITY_Y) = sensor_data.state.velocity_y;
        z(MEAS_VELOCITY_Z) = sensor_data.state.velocity_z;
    }
    
    return z;
}

void KalmanFilter::updateStateFromVector() {
    // Convert quaternion to Euler angles
    double qw = x_(QUAT_W), qx = x_(QUAT_X), qy = x_(QUAT_Y), qz = x_(QUAT_Z);
    
    // Roll (x-axis rotation)
    double sinr_cosp = 2 * (qw * qx + qy * qz);
    double cosr_cosp = 1 - 2 * (qx * qx + qy * qy);
    filtered_state_.attitude.roll = atan2(sinr_cosp, cosr_cosp) * 180.0 / M_PI;
    
    // Pitch (y-axis rotation)
    double sinp = 2 * (qw * qy - qz * qx);
    if (abs(sinp) >= 1) {
        filtered_state_.attitude.pitch = copysign(M_PI / 2, sinp) * 180.0 / M_PI;
    } else {
        filtered_state_.attitude.pitch = asin(sinp) * 180.0 / M_PI;
    }
    
    // Yaw (z-axis rotation)
    double siny_cosp = 2 * (qw * qz + qx * qy);
    double cosy_cosp = 1 - 2 * (qy * qy + qz * qz);
    filtered_state_.attitude.yaw = atan2(siny_cosp, cosy_cosp) * 180.0 / M_PI;
    
    // Normalize yaw to [0, 360) range
    while (filtered_state_.attitude.yaw < 0.0) {
        filtered_state_.attitude.yaw += 360.0;
    }
    while (filtered_state_.attitude.yaw >= 360.0) {
        filtered_state_.attitude.yaw -= 360.0;
    }
    
    // Position and velocity
    filtered_state_.position_x = x_(POS_X);
    filtered_state_.position_y = x_(POS_Y);
    filtered_state_.position_z = x_(POS_Z);
    if (filtered_state_.position_ecef_valid) {
        sensor_coordinates::GeodeticPosition position;
        if (sensor_coordinates::ecefToGeodetic(
                {x_(POS_X), x_(POS_Y), x_(POS_Z)}, position)) {
            filtered_state_.position.latitude = position.latitude_deg;
            filtered_state_.position.longitude = position.longitude_deg;
            filtered_state_.altitude =
                position.altitude_m / sensor_coordinates::METERS_PER_FOOT;
            filtered_state_.position.altitude = filtered_state_.altitude;
        }
        sensor_coordinates::Vector3 velocity_ned;
        if (sensor_coordinates::ecefVelocityToNed(
                filtered_state_.position.latitude,
                filtered_state_.position.longitude,
                {x_(VEL_X), x_(VEL_Y), x_(VEL_Z)}, velocity_ned)) {
            filtered_state_.velocity_x = velocity_ned.x;
            filtered_state_.velocity_y = velocity_ned.y;
            filtered_state_.velocity_z = velocity_ned.z;
        }
    } else {
        filtered_state_.altitude = x_(POS_Z);
        filtered_state_.velocity_x = x_(VEL_X);
        filtered_state_.velocity_y = x_(VEL_Y);
        filtered_state_.velocity_z = x_(VEL_Z);
    }
    
    // Calculate airspeed from velocity vector
    filtered_state_.airspeed = sqrt(x_(VEL_X)*x_(VEL_X) + x_(VEL_Y)*x_(VEL_Y) + x_(VEL_Z)*x_(VEL_Z)) /
                               METERS_PER_SECOND_PER_KNOT;
    
    // Angular rates are measured inputs because the state vector does not contain rate states.
    filtered_state_.pitch_rate = (last_wx_ - x_(BIAS_GX)) * 180.0 / M_PI;
    filtered_state_.roll_rate = (last_wy_ - x_(BIAS_GY)) * 180.0 / M_PI;
    filtered_state_.yaw_rate = (last_wz_ - x_(BIAS_GZ)) * 180.0 / M_PI;
    
    // Estimate AoA and sideslip from velocity vector
    filtered_state_.angle_of_attack = atan2(x_(VEL_Z), x_(VEL_X)) * 180.0 / M_PI;
    filtered_state_.sideslip_angle = atan2(x_(VEL_Y), sqrt(x_(VEL_X)*x_(VEL_X) + x_(VEL_Z)*x_(VEL_Z))) * 180.0 / M_PI;
    
    // Accelerations (with bias compensation)
    filtered_state_.nx = (x_(10) - x_(BIAS_AX)) / 9.81;  // Convert back to g
    filtered_state_.ny = (x_(11) - x_(BIAS_AY)) / 9.81;
    filtered_state_.nz = (x_(12) - x_(BIAS_AZ)) / 9.81;
}

void KalmanFilter::reconcileStateWithMeasurements(const SensorData& sensor_data) {
    gps_available_ = sensor_data.gps_valid;
    if (sensor_data.state.position_ecef_valid) {
        filtered_state_.position_ecef_valid = true;
    }

    if (sensor_data.gps_valid && !sensor_data.state.position_ecef_valid &&
        !filtered_state_.position_ecef_valid) {
        x_(POS_X) = sensor_data.state.position_x;
        x_(POS_Y) = sensor_data.state.position_y;
        x_(POS_Z) = sensor_data.state.altitude;
        x_(VEL_X) = sensor_data.state.velocity_x;
        x_(VEL_Y) = sensor_data.state.velocity_y;
        x_(VEL_Z) = sensor_data.state.velocity_z;
    } else if (sensor_data.altitude_valid &&
               !filtered_state_.position_ecef_valid) {
        x_(POS_Z) = sensor_data.state.altitude;
    }

    if (sensor_data.attitude_valid) {
        const double phi = sensor_data.state.attitude.roll * M_PI / 180.0;
        const double theta = sensor_data.state.attitude.pitch * M_PI / 180.0;
        const double psi = sensor_data.state.attitude.yaw * M_PI / 180.0;

        const double c_phi = std::cos(phi / 2.0);
        const double s_phi = std::sin(phi / 2.0);
        const double c_theta = std::cos(theta / 2.0);
        const double s_theta = std::sin(theta / 2.0);
        const double c_psi = std::cos(psi / 2.0);
        const double s_psi = std::sin(psi / 2.0);

        x_(QUAT_W) = c_phi * c_theta * c_psi + s_phi * s_theta * s_psi;
        x_(QUAT_X) = s_phi * c_theta * c_psi - c_phi * s_theta * s_psi;
        x_(QUAT_Y) = c_phi * s_theta * c_psi + s_phi * c_theta * s_psi;
        x_(QUAT_Z) = c_phi * c_theta * s_psi - s_phi * s_theta * c_psi;

        const double quaternion_norm = x_.segment<4>(QUAT_W).norm();
        if (std::isfinite(quaternion_norm) && quaternion_norm > 1.0e-9) {
            x_.segment<4>(QUAT_W) /= quaternion_norm;
        }
    }

    if (sensor_data.rates_valid) {
        last_wx_ = sensor_data.state.pitch_rate * M_PI / 180.0;
        last_wy_ = sensor_data.state.roll_rate * M_PI / 180.0;
        last_wz_ = sensor_data.state.yaw_rate * M_PI / 180.0;
    }

    updateStateFromVector();

    filtered_state_.timestamp = sensor_data.timestamp;
    if (!filtered_state_.position_ecef_valid) {
        filtered_state_.position_z = sensor_data.state.position_z;
    }

    if (sensor_data.attitude_valid) {
        filtered_state_.attitude = sensor_data.state.attitude;
        filtered_state_.heading = sensor_data.state.heading;
    }
    if (sensor_data.rates_valid) {
        filtered_state_.pitch_rate = sensor_data.state.pitch_rate;
        filtered_state_.roll_rate = sensor_data.state.roll_rate;
        filtered_state_.yaw_rate = sensor_data.state.yaw_rate;
    }
    if (sensor_data.airspeed_valid) {
        filtered_state_.airspeed = sensor_data.state.airspeed;
    }
    if (sensor_data.altitude_valid) {
        filtered_state_.altitude = sensor_data.state.altitude;
    }
    if (sensor_data.aoa_valid) {
        filtered_state_.angle_of_attack = sensor_data.state.angle_of_attack;
    }
    if (sensor_data.sideslip_valid) {
        filtered_state_.sideslip_angle = sensor_data.state.sideslip_angle;
    }
    if (sensor_data.gps_valid && !filtered_state_.position_ecef_valid) {
        filtered_state_.position_x = sensor_data.state.position_x;
        filtered_state_.position_y = sensor_data.state.position_y;
        filtered_state_.position_z = sensor_data.state.position_z;
        filtered_state_.velocity_x = sensor_data.state.velocity_x;
        filtered_state_.velocity_y = sensor_data.state.velocity_y;
        filtered_state_.velocity_z = sensor_data.state.velocity_z;
        filtered_state_.position = sensor_data.state.position;
    }
    if (sensor_data.altitude_valid &&
        !filtered_state_.position_ecef_valid) {
        filtered_state_.position.altitude = sensor_data.state.altitude;
    }

    filtered_state_.nx = sensor_data.state.nx;
    filtered_state_.ny = sensor_data.state.ny;
    filtered_state_.nz = sensor_data.state.nz;
}

Eigen::MatrixXd KalmanFilter::createStateTransitionMatrix(double dt) {
    Eigen::MatrixXd F = Eigen::MatrixXd::Identity(STATE_SIZE, STATE_SIZE);
    
    // Position prediction: pos = pos + vel * dt
    F.block<3,3>(POS_X, VEL_X) = Eigen::Matrix3d::Identity() * dt;
    
    // Quaternion prediction using angular rates
    // This is a linearized model - in practice, you'd use the quaternion update equation
    F(QUAT_W, BIAS_GX) = -0.5 * dt;
    F(QUAT_W, BIAS_GY) = -0.5 * dt;
    F(QUAT_W, BIAS_GZ) = -0.5 * dt;
    
    // Bias states remain constant (random walk model)
    // Already set to identity in the bias diagonal blocks
    
    return F;
}

Eigen::MatrixXd KalmanFilter::createObservationMatrix() {
    Eigen::MatrixXd H = Eigen::MatrixXd::Zero(MEASUREMENT_SIZE, STATE_SIZE);
    
    // Quaternion to Euler angle conversion Jacobian (linearized around current state)
    double qw = x_(QUAT_W), qx = x_(QUAT_X), qy = x_(QUAT_Y), qz = x_(QUAT_Z);
    
    // Jacobian of pitch angle with respect to quaternion
    double denom_pitch = 1.0 - 2.0 * (qx*qx + qy*qy);
    if (abs(denom_pitch) > 1e-6) {
        H(0, QUAT_W) = 2.0 * qy / sqrt(denom_pitch);
        H(0, QUAT_X) = -2.0 * qz / sqrt(denom_pitch);
        H(0, QUAT_Y) = 2.0 * qw / sqrt(denom_pitch);
        H(0, QUAT_Z) = -2.0 * qx / sqrt(denom_pitch);
    }
    
    // Jacobian of roll angle with respect to quaternion
    double sinr_cosp = 2.0 * (qw * qx + qy * qz);
    double cosr_cosp = 1.0 - 2.0 * (qx * qx + qy * qy);
    double denom_roll = sinr_cosp*sinr_cosp + cosr_cosp*cosr_cosp;
    if (denom_roll > 1e-6) {
        H(1, QUAT_W) = 2.0 * (qx * cosr_cosp - qy * qz * 2.0) / denom_roll;
        H(1, QUAT_X) = 2.0 * (qw * cosr_cosp - qx * qy * 2.0) / denom_roll;
        H(1, QUAT_Y) = 2.0 * (qz * cosr_cosp - qy * qx * 2.0) / denom_roll;
        H(1, QUAT_Z) = 2.0 * (qy * cosr_cosp) / denom_roll;
    }
    
    // Jacobian of yaw angle with respect to quaternion
    double siny_cosp = 2.0 * (qw * qz + qx * qy);
    double cosy_cosp = 1.0 - 2.0 * (qy * qy + qz * qz);
    double denom_yaw = siny_cosp*siny_cosp + cosy_cosp*cosy_cosp;
    if (denom_yaw > 1e-6) {
        H(2, QUAT_W) = 2.0 * (qz * cosy_cosp) / denom_yaw;
        H(2, QUAT_X) = 2.0 * (qy * cosy_cosp) / denom_yaw;
        H(2, QUAT_Y) = 2.0 * (qx * cosy_cosp - qy * qz * 2.0) / denom_yaw;
        H(2, QUAT_Z) = 2.0 * (qw * cosy_cosp - qz * qy * 2.0) / denom_yaw;
    }
    
    // Angular rates observation (measurement = true_rate - bias, so H maps bias to negative measurement)
    H(3, BIAS_GX) = -1.0;  // p rate measurement = p_true - bias_gx
    H(4, BIAS_GY) = -1.0;  // q rate measurement = q_true - bias_gy  
    H(5, BIAS_GZ) = -1.0;  // r rate measurement = r_true - bias_gz
    
    // Airspeed observation (magnitude of velocity vector)
    double vx = x_(VEL_X), vy = x_(VEL_Y), vz = x_(VEL_Z);
    double v_mag = sqrt(vx*vx + vy*vy + vz*vz);
    if (v_mag > 1e-6) {
        H(6, VEL_X) = vx / v_mag;
        H(6, VEL_Y) = vy / v_mag;  
        H(6, VEL_Z) = vz / v_mag;
    } else {
        H(6, VEL_X) = 1.0;  // Fallback for zero velocity
    }
    
    // Altitude observation (direct)
    H(7, POS_Z) = 1.0;
    
    // Angle of attack observation (nonlinear: atan2(vz, vx))
    double vx_hor = sqrt(vx*vx + vz*vz);
    if (vx_hor > 1e-6) {
        H(8, VEL_X) = -vz / (vx*vx + vz*vz);
        H(8, VEL_Z) = vx / (vx*vx + vz*vz);
    }
    
    // Sideslip angle observation (nonlinear: atan2(vy, sqrt(vx^2 + vz^2)))
    if (vx_hor > 1e-6) {
        H(9, VEL_X) = -vy * vx / (vx_hor * (vx_hor*vx_hor + vy*vy));
        H(9, VEL_Y) = vx_hor / (vx_hor*vx_hor + vy*vy);
        H(9, VEL_Z) = -vy * vz / (vx_hor * (vx_hor*vx_hor + vy*vy));
    }
    
    // Acceleration observations (measurement = true_accel - bias)
    H(10, BIAS_AX) = -1.0;  // ax measurement = ax_true - bias_ax
    H(11, BIAS_AY) = -1.0;  // ay measurement = ay_true - bias_ay
    H(12, BIAS_AZ) = -1.0;  // az measurement = az_true - bias_az
    
    return H;
}

void KalmanFilter::initializeMatrices() {
    // Initialize process noise covariance Q
    Q_.setZero();
    Q_.block<3,3>(POS_X, POS_X) = Eigen::Matrix3d::Identity() * 0.01;      // Position process noise
    Q_.block<3,3>(VEL_X, VEL_X) = Eigen::Matrix3d::Identity() * 0.1;       // Velocity process noise
    Q_.block<4,4>(QUAT_W, QUAT_W) = Eigen::Matrix4d::Identity() * 0.001;   // Attitude process noise
    Q_.block<3,3>(BIAS_GX, BIAS_GX) = Eigen::Matrix3d::Identity() * 1e-6;  // Gyro bias process noise
    Q_.block<3,3>(BIAS_AX, BIAS_AX) = Eigen::Matrix3d::Identity() * 1e-5;  // Accel bias process noise

    // Initialize measurement noise covariance R
    R_.setZero();
    R_.block<3,3>(0, 0) = Eigen::Matrix3d::Identity() * 0.01;      // Attitude measurement noise (rad²)
    R_.block<3,3>(3, 3) = Eigen::Matrix3d::Identity() * 0.001;     // Angular rate measurement noise (rad²/s²)
    R_(6, 6) = 1.0;                                                // Airspeed measurement noise (m²/s²)
    R_(7, 7) = 10.0;                                               // Altitude measurement noise (m²)
    R_(MEAS_AOA, MEAS_AOA) = 0.01;                                 // AoA measurement noise (rad²)
    R_(MEAS_SIDESLIP, MEAS_SIDESLIP) = 0.01;                       // Sideslip measurement noise (rad²)

    // AoA and sideslip cross covariance per DR-SIF-01
    // Models the correlated measurement errors due to aerodynamic coupling
    // When sideslip is present, both AoA and sideslip sensors experience correlated errors
    R_(MEAS_AOA, MEAS_SIDESLIP) = dynamic_config_.aoa_sideslip_covariance;
    R_(MEAS_SIDESLIP, MEAS_AOA) = dynamic_config_.aoa_sideslip_covariance;

    R_.block<3,3>(10, 10) = Eigen::Matrix3d::Identity() * 0.1;     // Acceleration measurement noise (m²/s⁴)

    // Store base matrices for dynamic adjustment
    base_Q_ = Q_;
    base_R_ = R_;
}

AircraftState KalmanFilter::getFilteredState() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return filtered_state_;
}

bool KalmanFilter::isValid() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return initialized_ && valid_;
}

void KalmanFilter::setProcessNoiseMatrix(const Eigen::MatrixXd& Q) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (Q.rows() == STATE_SIZE && Q.cols() == STATE_SIZE) {
        Q_ = Q;
    }
}

void KalmanFilter::setMeasurementNoiseMatrix(const Eigen::MatrixXd& R) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (R.rows() == MEASUREMENT_SIZE && R.cols() == MEASUREMENT_SIZE) {
        R_ = R;
    }
}

KalmanFilter::FilterMetrics KalmanFilter::getPerformanceMetrics() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return metrics_;
}

uint32_t KalmanFilter::getSensorFaultStatus() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return sensor_fault_status_;
}

void KalmanFilter::enableDynamicParameterAdjustment(bool enable) {
    std::lock_guard<std::mutex> lock(mutex_);
    dynamic_adjustment_enabled_ = enable;
    dynamic_metrics_.dynamic_adjustment_active = enable;
    
    if (!enable) {
        // Reset to base matrices when disabled
        Q_ = base_Q_;
        R_ = base_R_;
        dynamic_metrics_.process_noise_scale_factor = 1.0;
        dynamic_metrics_.measurement_noise_scale_factor = 1.0;
    }
}

void KalmanFilter::setDynamicAdjustmentConfig(const DynamicAdjustmentConfig& config) {
    std::lock_guard<std::mutex> lock(mutex_);

    // Validate and clamp configuration values for safety
    dynamic_config_.turbulence_threshold = std::max(0.1, std::min(1.0, config.turbulence_threshold));
    dynamic_config_.high_dynamics_threshold = std::max(5.0, std::min(50.0, config.high_dynamics_threshold));
    dynamic_config_.sensor_quality_threshold = std::max(1.0, std::min(5.0, config.sensor_quality_threshold));
    dynamic_config_.noise_scale_factor_min = std::max(0.1, std::min(1.0, config.noise_scale_factor_min));
    dynamic_config_.noise_scale_factor_max = std::max(1.0, std::min(10.0, config.noise_scale_factor_max));
    dynamic_config_.adaptation_rate = std::max(0.01, std::min(0.5, config.adaptation_rate));
    dynamic_config_.enable_flight_phase_adaptation = config.enable_flight_phase_adaptation;
    dynamic_config_.enable_sensor_quality_adaptation = config.enable_sensor_quality_adaptation;
    dynamic_config_.enable_environmental_adaptation = config.enable_environmental_adaptation;

    // Temperature dependent covariance tuning configuration per DR-SIF-01
    dynamic_config_.enable_temperature_adaptation = config.enable_temperature_adaptation;
    dynamic_config_.nominal_temperature_c = std::max(-40.0, std::min(40.0, config.nominal_temperature_c));
    dynamic_config_.cold_threshold_c = std::max(-60.0, std::min(0.0, config.cold_threshold_c));
    dynamic_config_.hot_threshold_c = std::max(20.0, std::min(55.0, config.hot_threshold_c));
    dynamic_config_.icing_min_temp_c = std::max(-40.0, std::min(0.0, config.icing_min_temp_c));
    dynamic_config_.icing_max_temp_c = std::max(-5.0, std::min(10.0, config.icing_max_temp_c));
    dynamic_config_.temperature_noise_scale_per_10c = std::max(0.01, std::min(0.2, config.temperature_noise_scale_per_10c));
    dynamic_config_.icing_condition_noise_scale = std::max(1.0, std::min(3.0, config.icing_condition_noise_scale));
    dynamic_config_.temperature_rate_threshold_c_per_min = std::max(1.0, std::min(20.0, config.temperature_rate_threshold_c_per_min));

    // AoA sideslip aerodynamic coupling configuration per DR-SIF-01
    dynamic_config_.enable_aoa_sideslip_coupling = config.enable_aoa_sideslip_coupling;
    dynamic_config_.aoa_sideslip_coupling_k = std::max(0.0, std::min(0.5, config.aoa_sideslip_coupling_k));
    dynamic_config_.sideslip_aoa_coupling_k = std::max(0.0, std::min(0.3, config.sideslip_aoa_coupling_k));
    dynamic_config_.coupling_airspeed_scale = std::max(0.5, std::min(2.0, config.coupling_airspeed_scale));
    dynamic_config_.coupling_reference_airspeed = std::max(50.0, std::min(300.0, config.coupling_reference_airspeed));
    dynamic_config_.aoa_sideslip_covariance = std::max(0.0, std::min(0.01, config.aoa_sideslip_covariance));
    dynamic_config_.coupling_high_aoa_threshold = std::max(5.0, std::min(20.0, config.coupling_high_aoa_threshold));
    dynamic_config_.coupling_high_aoa_scale = std::max(1.0, std::min(3.0, config.coupling_high_aoa_scale));

    // Update the measurement noise covariance with coupling cross terms
    if (dynamic_config_.enable_aoa_sideslip_coupling) {
        updateCouplingCovariance();
    }
}

KalmanFilter::DynamicAdjustmentMetrics KalmanFilter::getDynamicAdjustmentMetrics() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return dynamic_metrics_;
}

void KalmanFilter::updateDynamicParameters(const SensorData& sensor_data) {
    // Update acceleration and angular rate history
    double total_accel = sqrt(sensor_data.state.nx * sensor_data.state.nx +
                             sensor_data.state.ny * sensor_data.state.ny +
                             sensor_data.state.nz * sensor_data.state.nz);
    acceleration_history_.push_back(total_accel);
    if (acceleration_history_.size() > 50) {
        acceleration_history_.erase(acceleration_history_.begin());
    }
    
    double total_angular_rate = sqrt(sensor_data.state.pitch_rate * sensor_data.state.pitch_rate +
                                   sensor_data.state.roll_rate * sensor_data.state.roll_rate +
                                   sensor_data.state.yaw_rate * sensor_data.state.yaw_rate);
    angular_rate_history_.push_back(total_angular_rate);
    if (angular_rate_history_.size() > 50) {
        angular_rate_history_.erase(angular_rate_history_.begin());
    }
    
    // Store innovation magnitude for quality assessment
    innovation_magnitude_history_.push_back(metrics_.innovation_magnitude);
    if (innovation_magnitude_history_.size() > 100) {
        innovation_magnitude_history_.erase(innovation_magnitude_history_.begin());
    }

    // Update temperature tracking per DR-SIF-01
    if (dynamic_config_.enable_temperature_adaptation) {
        updateTemperatureTracking(sensor_data);
    }

    // Detect current flight phase and environmental conditions
    if (dynamic_config_.enable_flight_phase_adaptation) {
        dynamic_metrics_.current_flight_phase = detectFlightPhase(sensor_data);
    }

    if (dynamic_config_.enable_environmental_adaptation) {
        dynamic_metrics_.current_environment = detectEnvironmentalCondition(sensor_data);
    }
    
    // Calculate scale factors
    double process_scale = 1.0;
    double measurement_scale = 1.0;
    
    // Flight phase based adjustment
    if (dynamic_config_.enable_flight_phase_adaptation) {
        switch (dynamic_metrics_.current_flight_phase) {
            case FlightPhase::TAKEOFF_ROLL:
            case FlightPhase::INITIAL_CLIMB:
            case FlightPhase::LANDING:
                process_scale *= 1.5;  // Increase process noise during dynamic phases
                break;
            case FlightPhase::APPROACH:
                process_scale *= 1.2;
                measurement_scale *= 0.8;  // Trust sensors more during approach
                break;
            case FlightPhase::EMERGENCY:
                process_scale *= 2.0;  // High uncertainty during emergency
                break;
            default:
                break;
        }
    }
    
    // Environmental condition based adjustment
    if (dynamic_config_.enable_environmental_adaptation) {
        double turbulence_level = calculateTurbulenceLevel(sensor_data);
        switch (dynamic_metrics_.current_environment) {
            case EnvironmentalCondition::MODERATE_TURBULENCE:
                process_scale *= (1.0 + turbulence_level);
                break;
            case EnvironmentalCondition::SEVERE_TURBULENCE:
                process_scale *= (1.5 + turbulence_level);
                measurement_scale *= 1.2;  // Less trust in sensors during severe turbulence
                break;
            case EnvironmentalCondition::ICING:
            case EnvironmentalCondition::PRECIPITATION:
                measurement_scale *= 1.3;  // Degrade sensor trust in adverse weather
                break;
            default:
                break;
        }
    }
    
    // Sensor quality based adjustment
    if (dynamic_config_.enable_sensor_quality_adaptation) {
        double quality_factor = calculateSensorQualityFactor();
        dynamic_metrics_.sensor_quality_factor = quality_factor;

        if (quality_factor < 0.8 &&
            dynamic_metrics_.current_flight_phase != FlightPhase::APPROACH) {
            measurement_scale *= (1.0 + (1.0 - quality_factor));
        }
    }

    // Temperature dependent covariance adjustment per DR-SIF-01
    if (dynamic_config_.enable_temperature_adaptation && !temperature_history_.empty()) {
        double temp_noise_scale = calculateTemperatureNoiseScale(dynamic_metrics_.current_temperature_c);
        dynamic_metrics_.temperature_noise_scale_factor = temp_noise_scale;

        // Apply temperature scaling to both process and measurement noise
        // Process noise increases with extreme temperatures due to thermal effects on aircraft dynamics
        process_scale *= temp_noise_scale;

        // Measurement noise increases due to sensor performance degradation at extreme temperatures
        measurement_scale *= temp_noise_scale;

        // Additional adjustment for icing conditions
        if (dynamic_metrics_.icing_conditions_detected) {
            // Icing significantly degrades pitot/static sensor accuracy
            measurement_scale *= dynamic_config_.icing_condition_noise_scale;

            // Apply targeted adjustment to airspeed and altitude states (indices 6 and 7 in measurement)
            applyTemperatureCovarianceAdjustment(dynamic_config_.icing_condition_noise_scale);
        }

        // Rapid temperature changes indicate atmospheric instability
        double temp_rate = calculateTemperatureRateOfChange();
        dynamic_metrics_.temperature_rate_c_per_min = temp_rate;
        if (std::abs(temp_rate) > dynamic_config_.temperature_rate_threshold_c_per_min) {
            // Increase process noise during rapid temperature transitions
            process_scale *= (1.0 + std::abs(temp_rate) / 20.0);  // 5% increase per C/min above threshold
        }

        dynamic_metrics_.temperature_adaptation_active = true;
    }
    
    // Apply safety bounds
    process_scale = std::max(dynamic_config_.noise_scale_factor_min,
                           std::min(dynamic_config_.noise_scale_factor_max, process_scale));
    measurement_scale = std::max(dynamic_config_.noise_scale_factor_min,
                               std::min(dynamic_config_.noise_scale_factor_max, measurement_scale));
    
    // Apply adaptive rate limiting
    double target_process_scale = process_scale;
    double target_measurement_scale = measurement_scale;
    
    double adaptation_rate = dynamic_config_.adaptation_rate;
    if (dynamic_metrics_.current_flight_phase == FlightPhase::APPROACH) {
        adaptation_rate = std::max(adaptation_rate, 0.2);
    }

    process_scale = dynamic_metrics_.process_noise_scale_factor +
                   adaptation_rate * (target_process_scale - dynamic_metrics_.process_noise_scale_factor);
    measurement_scale = dynamic_metrics_.measurement_noise_scale_factor +
                       adaptation_rate * (target_measurement_scale - dynamic_metrics_.measurement_noise_scale_factor);
    
    // Apply parameter adjustments if significant change
    const double MIN_SCALE_CHANGE = 0.001;
    if (abs(process_scale - dynamic_metrics_.process_noise_scale_factor) > MIN_SCALE_CHANGE ||
        abs(measurement_scale - dynamic_metrics_.measurement_noise_scale_factor) > MIN_SCALE_CHANGE) {
        
        applyParameterAdjustments(process_scale, measurement_scale);
        
        dynamic_metrics_.process_noise_scale_factor = process_scale;
        dynamic_metrics_.measurement_noise_scale_factor = measurement_scale;
        dynamic_metrics_.parameter_adjustments_count++;
        dynamic_metrics_.last_adjustment_time = std::chrono::steady_clock::now();
    }
}

FlightPhase KalmanFilter::detectFlightPhase(const SensorData& sensor_data) {
    // Simple flight phase detection based on altitude, airspeed, and vertical speed
    double altitude = sensor_data.state.altitude;
    double airspeed = sensor_data.state.airspeed;
    double vertical_speed = sensor_data.state.velocity_z;  // Assuming z is vertical
    
    // Ground operations
    if (altitude < 100.0 && airspeed < 50.0) {
        if (airspeed < 5.0) {
            return FlightPhase::TAXI;
        } else {
            return FlightPhase::TAKEOFF_ROLL;
        }
    }
    
    // Low altitude phases
    if (altitude < 1500.0) {
        if (vertical_speed > 500.0) {  // ft/min
            return FlightPhase::INITIAL_CLIMB;
        } else if (vertical_speed < -500.0) {
            return FlightPhase::APPROACH;
        }
    }

    if (altitude <= 5000.0 && vertical_speed < -200.0) {
        return FlightPhase::APPROACH;
    }
    
    // High altitude phases
    if (altitude > 5000.0) {
        if (abs(vertical_speed) < 200.0) {
            return FlightPhase::CRUISE;
        } else if (vertical_speed > 200.0) {
            return FlightPhase::CLIMB;
        } else {
            return FlightPhase::DESCENT;
        }
    }
    
    return FlightPhase::CRUISE;  // Default
}

EnvironmentalCondition KalmanFilter::detectEnvironmentalCondition(const SensorData& sensor_data) {
    // Calculate turbulence level based on acceleration variations
    double turbulence_level = calculateTurbulenceLevel(sensor_data);

    // Check for icing conditions using actual temperature per DR-SIF-01
    // Icing typically occurs at temperatures between -10C and +2C with visible moisture
    double temperature_c = sensor_data.state.temperature_c;

    // Check for moisture indicators (precipitation, high humidity, or explicit icing flag)
    bool moisture_present = sensor_data.state.icing_detected ||
                           sensor_data.state.heavy_rain ||
                           sensor_data.state.sensor_degradation > 0.2;  // Sensor degradation often indicates icing

    // Detect icing from temperature and moisture conditions
    if (detectIcingFromTemperature(temperature_c, moisture_present)) {
        dynamic_metrics_.icing_conditions_detected = true;
        return EnvironmentalCondition::ICING;
    } else {
        dynamic_metrics_.icing_conditions_detected = false;
    }

    // Check for precipitation conditions
    if (sensor_data.state.heavy_rain) {
        return EnvironmentalCondition::PRECIPITATION;
    }

    // Classify environmental condition based on turbulence
    if (turbulence_level > 0.8) {
        return EnvironmentalCondition::SEVERE_TURBULENCE;
    } else if (turbulence_level > 0.4) {
        return EnvironmentalCondition::MODERATE_TURBULENCE;
    } else if (turbulence_level > 0.2) {
        return EnvironmentalCondition::LIGHT_TURBULENCE;
    }

    // Check for high angular rates indicating dynamic conditions
    double total_angular_rate = sqrt(sensor_data.state.pitch_rate * sensor_data.state.pitch_rate +
                                   sensor_data.state.roll_rate * sensor_data.state.roll_rate +
                                   sensor_data.state.yaw_rate * sensor_data.state.yaw_rate);

    if (total_angular_rate > dynamic_config_.high_dynamics_threshold) {
        return EnvironmentalCondition::HIGH_WIND;
    }

    return EnvironmentalCondition::CALM;
}

double KalmanFilter::calculateTurbulenceLevel(const SensorData& sensor_data) {
    (void)sensor_data;
    if (acceleration_history_.size() < 10) {
        return 0.0;  // Not enough data
    }
    
    // Calculate standard deviation of total acceleration
    double mean_accel = std::accumulate(acceleration_history_.begin(), acceleration_history_.end(), 0.0) / acceleration_history_.size();
    
    double variance = 0.0;
    for (double accel : acceleration_history_) {
        variance += (accel - mean_accel) * (accel - mean_accel);
    }
    variance /= acceleration_history_.size();
    
    double std_dev = sqrt(variance);
    
    // Normalize turbulence level (0 = calm, 1 = severe)
    return std::min(1.0, std_dev / dynamic_config_.turbulence_threshold);
}

double KalmanFilter::calculateSensorQualityFactor() {
    if (innovation_magnitude_history_.size() < 10) {
        return 1.0;  // Assume good quality with insufficient data
    }
    
    // Calculate average innovation magnitude
    double avg_innovation = std::accumulate(innovation_magnitude_history_.begin(), 
                                          innovation_magnitude_history_.end(), 0.0) / innovation_magnitude_history_.size();
    
    const double per_measurement_innovation =
        avg_innovation / std::sqrt(static_cast<double>(MEASUREMENT_SIZE));
    double quality = std::max(
        0.0, 1.0 - (per_measurement_innovation / dynamic_config_.sensor_quality_threshold));
    
    return quality;
}

void KalmanFilter::applyParameterAdjustments(double process_scale, double measurement_scale) {
    // Apply scaling to process noise matrix
    Q_ = base_Q_ * process_scale;

    // Apply scaling to measurement noise matrix
    R_ = base_R_ * measurement_scale;

    // Ensure matrices remain positive definite
    for (int i = 0; i < Q_.rows(); ++i) {
        Q_(i, i) = std::max(Q_(i, i), 1e-12);
    }

    for (int i = 0; i < R_.rows(); ++i) {
        R_(i, i) = std::max(R_(i, i), 1e-12);
    }
}

// Temperature dependent covariance tuning implementation per DR-SIF-01

void KalmanFilter::updateTemperatureTracking(const SensorData& sensor_data) {
    AP_REQUIREMENT_TRACE("DR-SIF-01", "Temperature dependent covariance tuning");

    // Get current temperature from sensor data
    double current_temp = sensor_data.state.temperature_c;
    auto current_time = std::chrono::steady_clock::now();

    // Update temperature history
    temperature_history_.push_back(current_temp);
    temperature_timestamps_.push_back(current_time);

    // Maintain fixed history size
    if (temperature_history_.size() > TEMPERATURE_HISTORY_SIZE) {
        temperature_history_.erase(temperature_history_.begin());
        temperature_timestamps_.erase(temperature_timestamps_.begin());
    }

    // Update current temperature metric
    dynamic_metrics_.current_temperature_c = current_temp;

    // Validate temperature reading is within reasonable bounds
    // Aircraft operate in temperature range of approximately -70C to +50C
    if (current_temp < -70.0 || current_temp > 60.0) {
        // Temperature reading appears invalid, use last valid value
        if (temperature_history_.size() > 1) {
            dynamic_metrics_.current_temperature_c = temperature_history_[temperature_history_.size() - 2];
        } else {
            dynamic_metrics_.current_temperature_c = dynamic_config_.nominal_temperature_c;
        }
    }

    // Calculate temperature rate of change for metrics
    dynamic_metrics_.temperature_rate_c_per_min = calculateTemperatureRateOfChange();
}

double KalmanFilter::calculateTemperatureNoiseScale(double temperature_c) const {
    // Base scale factor of 1.0 at nominal temperature
    double scale = 1.0;

    // Calculate deviation from nominal temperature
    double deviation_c = temperature_c - dynamic_config_.nominal_temperature_c;
    double abs_deviation = std::abs(deviation_c);

    // Apply progressive noise scaling based on temperature deviation
    // Per DR-SIF-01: temperature affects sensor calibration and measurement noise
    double deviation_factor = abs_deviation / 10.0 * dynamic_config_.temperature_noise_scale_per_10c;
    scale += deviation_factor;

    // Additional scaling for extreme cold (below cold threshold)
    // Cold temperatures affect sensor electronics, pitot heating, and fluid properties
    if (temperature_c < dynamic_config_.cold_threshold_c) {
        double cold_excess = dynamic_config_.cold_threshold_c - temperature_c;
        // Apply exponential scaling for extreme cold (aircraft sensors degrade significantly below -40C)
        scale *= (1.0 + 0.1 * cold_excess / 10.0);  // 10% additional per 10C below threshold
    }

    // Additional scaling for extreme heat (above hot threshold)
    // Hot temperatures affect sensor electronics and air density calculations
    if (temperature_c > dynamic_config_.hot_threshold_c) {
        double hot_excess = temperature_c - dynamic_config_.hot_threshold_c;
        // Apply scaling for extreme heat
        scale *= (1.0 + 0.08 * hot_excess / 10.0);  // 8% additional per 10C above threshold
    }

    // Clamp scale factor to reasonable bounds
    scale = std::max(0.5, std::min(3.0, scale));

    return scale;
}

bool KalmanFilter::detectIcingFromTemperature(double temperature_c, bool moisture_present) const {
    // Icing occurs when temperature is in the critical range AND moisture is present
    // Critical icing range is typically -10C to +2C at altitude
    bool in_icing_temperature_range = (temperature_c >= dynamic_config_.icing_min_temp_c &&
                                       temperature_c <= dynamic_config_.icing_max_temp_c);

    // If moisture is present and temperature is in icing range, icing is likely
    if (in_icing_temperature_range && moisture_present) {
        return true;
    }

    // Super cooled water can exist down to about -40C
    // Below -40C, precipitation is ice crystals which cause less ice accretion
    bool in_supercooled_range = (temperature_c >= -40.0 && temperature_c < dynamic_config_.icing_min_temp_c);

    // In supercooled range, icing can still occur with visible moisture
    if (in_supercooled_range && moisture_present) {
        // Less likely but still possible
        return true;
    }

    return false;
}

double KalmanFilter::calculateTemperatureRateOfChange() const {
    // Need at least 2 samples to calculate rate
    if (temperature_history_.size() < 2 || temperature_timestamps_.size() < 2) {
        return 0.0;
    }

    // Use last 10 samples or available samples for rate calculation
    size_t samples_to_use = std::min(temperature_history_.size(), static_cast<size_t>(10));
    size_t start_idx = temperature_history_.size() - samples_to_use;

    double temp_start = temperature_history_[start_idx];
    double temp_end = temperature_history_.back();

    auto time_start = temperature_timestamps_[start_idx];
    auto time_end = temperature_timestamps_.back();

    double elapsed_seconds = std::chrono::duration<double>(time_end - time_start).count();

    if (elapsed_seconds < 0.1) {  // Avoid division by very small numbers
        return 0.0;
    }

    // Calculate rate in degrees C per minute
    double rate_per_second = (temp_end - temp_start) / elapsed_seconds;
    double rate_per_minute = rate_per_second * 60.0;

    return rate_per_minute;
}

void KalmanFilter::applyTemperatureCovarianceAdjustment(double temp_scale) {
    // Apply targeted covariance adjustment for icing conditions
    // Icing primarily affects pitot/static sensors (airspeed and altitude)

    // Measurement indices:
    // 6 = airspeed, 7 = altitude, 8 = AoA (also affected by icing on vanes)

    // Airspeed measurement noise increases significantly during icing
    // Blocked pitot tubes can cause erroneous airspeed readings
    R_(6, 6) = base_R_(6, 6) * temp_scale * 2.0;  // Double additional factor for airspeed

    // Altitude measurement noise increases due to static port blockage
    R_(7, 7) = base_R_(7, 7) * temp_scale * 1.5;

    // AoA vane icing can cause erroneous AoA readings
    R_(8, 8) = base_R_(8, 8) * temp_scale * 1.8;

    // Track adjustment count
    dynamic_metrics_.temperature_adjustments_count++;

    // Log icing covariance adjustment for certification evidence
    AP_REQUIREMENT_TRACE("DR-SIF-01", "Applied icing condition covariance adjustment");
}

void KalmanFilter::applyAoaSideslipCoupling(Eigen::MatrixXd& H, const SensorData& sensor_data) {
    // Implements aerodynamic coupling between AoA and sideslip measurements per DR-SIF-01
    // Real aerodynamic coupling where sideslip influences AoA measurement and vice versa
    //
    // Physical basis:
    // When the aircraft has sideslip (beta), the AoA vane sees an apparent AoA change
    // because the airflow is no longer aligned with the aircraft longitudinal axis.
    // Similarly, AoA affects the sideslip measurement due to flow field interactions.
    //
    // Measurement model with coupling:
    //   alpha_measured = alpha_true + K_ab * beta_true
    //   beta_measured  = beta_true  + K_ba * alpha_true
    //
    // For the observation matrix H, we need to add the coupling Jacobian terms:
    //   d(alpha_measured)/d(beta) = K_ab
    //   d(beta_measured)/d(alpha) = K_ba
    //
    // Since alpha and beta are computed from velocity components, we chain the derivatives.

    // Calculate current airspeed dependent coupling scale factor
    double airspeed_kts = sensor_data.state.airspeed;
    double coupling_scale = calculateCouplingScaleFactor(airspeed_kts);

    // Get current state velocities for Jacobian computation
    double vx = x_(VEL_X);
    double vy = x_(VEL_Y);
    double vz = x_(VEL_Z);
    double v_horizontal = sqrt(vx * vx + vz * vz);
    double v_total = sqrt(vx * vx + vy * vy + vz * vz);

    // Avoid division by zero
    if (v_horizontal < 1.0 || v_total < 1.0) {
        dynamic_metrics_.aoa_sideslip_coupling_active = false;
        return;
    }

    // Get coupling coefficients with current scaling
    double k_ab = dynamic_config_.aoa_sideslip_coupling_k * coupling_scale;
    double k_ba = dynamic_config_.sideslip_aoa_coupling_k * coupling_scale;

    // Apply high AoA scaling if above threshold
    double current_aoa_deg = sensor_data.state.angle_of_attack;
    if (std::abs(current_aoa_deg) > dynamic_config_.coupling_high_aoa_threshold) {
        double aoa_excess = std::abs(current_aoa_deg) - dynamic_config_.coupling_high_aoa_threshold;
        double aoa_scale = 1.0 + (dynamic_config_.coupling_high_aoa_scale - 1.0) *
                           std::min(1.0, aoa_excess / 8.0);  // Gradual increase over 8 degrees
        k_ab *= aoa_scale;
        k_ba *= aoa_scale;
    }

    // Store effective coupling coefficients in metrics
    dynamic_metrics_.current_aoa_sideslip_coupling_k = k_ab;
    dynamic_metrics_.current_sideslip_aoa_coupling_k = k_ba;
    dynamic_metrics_.coupling_scale_factor = coupling_scale;

    // Compute coupling Jacobian terms
    // AoA is computed as: alpha = atan2(vz, vx)
    // Sideslip is computed as: beta = atan2(vy, sqrt(vx^2 + vz^2))
    //
    // The coupling model adds cross terms to relate:
    //   d(alpha_measured)/d(vy) includes contribution from sideslip coupling
    //   d(beta_measured)/d(vz) includes contribution from AoA coupling

    // Compute sideslip partial derivatives with respect to velocity
    // beta = atan2(vy, v_horizontal)
    double denom_beta = vy * vy + v_horizontal * v_horizontal;
    double dbeta_dvx = -vy * vx / (v_horizontal * denom_beta);
    double dbeta_dvy = v_horizontal / denom_beta;
    double dbeta_dvz = -vy * vz / (v_horizontal * denom_beta);

    // Compute AoA partial derivatives with respect to velocity
    // alpha = atan2(vz, vx)
    double denom_alpha = vx * vx + vz * vz;
    double dalpha_dvx = -vz / denom_alpha;
    double dalpha_dvz = vx / denom_alpha;

    // Add coupling terms to the observation matrix
    // Row MEAS_AOA: add coupling from sideslip effect
    // d(alpha_meas)/d(vx) += k_ab * d(beta)/d(vx)
    // d(alpha_meas)/d(vy) += k_ab * d(beta)/d(vy)
    // d(alpha_meas)/d(vz) += k_ab * d(beta)/d(vz)
    H(MEAS_AOA, VEL_X) += k_ab * dbeta_dvx;
    H(MEAS_AOA, VEL_Y) += k_ab * dbeta_dvy;
    H(MEAS_AOA, VEL_Z) += k_ab * dbeta_dvz;

    // Row MEAS_SIDESLIP: add coupling from AoA effect
    // d(beta_meas)/d(vx) += k_ba * d(alpha)/d(vx)
    // d(beta_meas)/d(vz) += k_ba * d(alpha)/d(vz)
    H(MEAS_SIDESLIP, VEL_X) += k_ba * dalpha_dvx;
    H(MEAS_SIDESLIP, VEL_Z) += k_ba * dalpha_dvz;

    // Calculate approximate measurement corrections for metrics
    double beta_rad = sensor_data.state.sideslip_angle * M_PI / 180.0;
    double alpha_rad = sensor_data.state.angle_of_attack * M_PI / 180.0;
    dynamic_metrics_.aoa_measurement_correction_rad = k_ab * beta_rad;
    dynamic_metrics_.sideslip_measurement_correction_rad = k_ba * alpha_rad;

    // Mark coupling as active
    dynamic_metrics_.aoa_sideslip_coupling_active = true;
    dynamic_metrics_.coupling_adjustments_count++;

    // Log coupling application for certification evidence
    AP_REQUIREMENT_TRACE("DR-SIF-01", "Applied AoA sideslip aerodynamic coupling to observation matrix");
}

double KalmanFilter::calculateCouplingScaleFactor(double airspeed_kts) const {
    // Coupling effect varies with dynamic pressure which scales with velocity squared
    // At low speeds, coupling effects are more pronounced relative to measurement noise
    // At high speeds, the coupling becomes more linear and predictable

    // Ensure minimum airspeed for valid calculation
    if (airspeed_kts < 10.0) {
        return dynamic_config_.coupling_airspeed_scale;
    }

    // Calculate scale factor based on ratio to reference airspeed
    // Coupling effect is roughly proportional to 1/V^n where n is between 0.5 and 1
    // Using 0.5 power law as reasonable approximation for subsonic flow
    double airspeed_ratio = dynamic_config_.coupling_reference_airspeed / airspeed_kts;
    double scale_factor = dynamic_config_.coupling_airspeed_scale * sqrt(airspeed_ratio);

    // Clamp to reasonable bounds
    return std::max(0.5, std::min(2.0, scale_factor));
}

void KalmanFilter::updateCouplingCovariance() {
    // Update measurement noise covariance matrix with coupling cross terms
    // This accounts for the correlated measurement errors between AoA and sideslip
    // sensors due to their aerodynamic coupling.

    // Restore base values first
    R_(MEAS_AOA, MEAS_AOA) = base_R_(MEAS_AOA, MEAS_AOA);
    R_(MEAS_SIDESLIP, MEAS_SIDESLIP) = base_R_(MEAS_SIDESLIP, MEAS_SIDESLIP);

    // Compute coupled covariance
    // The cross covariance depends on coupling strength
    double k_ab = dynamic_config_.aoa_sideslip_coupling_k;
    double k_ba = dynamic_config_.sideslip_aoa_coupling_k;

    // Base cross covariance from configuration
    double cross_cov = dynamic_config_.aoa_sideslip_covariance;

    // Scale cross covariance with coupling strength
    // Stronger coupling implies more correlated measurement errors
    double coupling_strength = sqrt(k_ab * k_ba);
    double effective_cross_cov = cross_cov * (1.0 + coupling_strength);

    // Update the cross covariance terms (symmetric)
    R_(MEAS_AOA, MEAS_SIDESLIP) = effective_cross_cov;
    R_(MEAS_SIDESLIP, MEAS_AOA) = effective_cross_cov;

    // Increase individual variances slightly to account for coupling uncertainty
    double variance_increase = 1.0 + 0.5 * coupling_strength;
    R_(MEAS_AOA, MEAS_AOA) *= variance_increase;
    R_(MEAS_SIDESLIP, MEAS_SIDESLIP) *= variance_increase;

    // Ensure R remains positive definite by checking the 2x2 AoA/sideslip submatrix
    double det = R_(MEAS_AOA, MEAS_AOA) * R_(MEAS_SIDESLIP, MEAS_SIDESLIP) -
                 R_(MEAS_AOA, MEAS_SIDESLIP) * R_(MEAS_SIDESLIP, MEAS_AOA);
    if (det <= 0) {
        // Reduce cross covariance to maintain positive definiteness
        double max_cross = 0.99 * sqrt(R_(MEAS_AOA, MEAS_AOA) * R_(MEAS_SIDESLIP, MEAS_SIDESLIP));
        R_(MEAS_AOA, MEAS_SIDESLIP) = std::min(effective_cross_cov, max_cross);
        R_(MEAS_SIDESLIP, MEAS_AOA) = R_(MEAS_AOA, MEAS_SIDESLIP);
    }

    AP_REQUIREMENT_TRACE("DR-SIF-01", "Updated AoA sideslip coupling covariance matrix");
}

void KalmanFilter::updateCouplingMetrics(const SensorData& sensor_data) {
    // Update coupling related metrics for monitoring and certification evidence

    // Calculate current sideslip and AoA for metric logging
    double beta_deg = sensor_data.state.sideslip_angle;
    double alpha_deg = sensor_data.state.angle_of_attack;
    double airspeed_kts = sensor_data.state.airspeed;

    // Update scale factor metric
    dynamic_metrics_.coupling_scale_factor = calculateCouplingScaleFactor(airspeed_kts);

    // Log significant coupling events for certification
    bool significant_sideslip = std::abs(beta_deg) > 3.0;  // More than 3 degrees sideslip
    bool high_aoa = std::abs(alpha_deg) > dynamic_config_.coupling_high_aoa_threshold;

    if (significant_sideslip || high_aoa) {
        // Coupling effects are more significant in these conditions
        AP_REQUIREMENT_TRACE("DR-SIF-01", "Significant AoA/sideslip coupling condition detected");
    }
}

} // namespace ap
