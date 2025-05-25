#include "data_fusion.h"
#include <cmath>
#include <iostream>
#include <algorithm>
#include <numeric>

namespace ap {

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
      sensor_fault_status_(0) {
    
    // Initialize performance metrics
    metrics_.last_update_latency_ms = 0.0;
    metrics_.avg_update_latency_ms = 0.0;
    metrics_.max_update_latency_ms = 0.0;
    metrics_.total_updates = 0;
    metrics_.fault_detections = 0;
    metrics_.innovation_magnitude = 0.0;
    metrics_.timing_compliance = true;
    metrics_.accuracy_compliance = true;
    
    // Reserve space for history tracking
    latency_history_.reserve(1000);
    innovation_history_.reserve(100);
    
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
    if (!validateSensorData(sensor_data)) {
        valid_ = false;
        return StatusCode::ERROR_SENSOR_FAILURE;
    }
    
    // Calculate time delta
    auto current_time = std::chrono::steady_clock::now();
    double dt = std::chrono::duration<double>(current_time - last_update_time_).count();
    last_update_time_ = current_time;
    
    // Enforce timing constraints
    if (dt > MAX_UPDATE_INTERVAL) {
        dt = MAX_UPDATE_INTERVAL;
        metrics_.timing_compliance = false;
    } else if (dt < MIN_UPDATE_INTERVAL) {
        dt = MIN_UPDATE_INTERVAL;
    }
    
    // If filter is not valid yet, initialize state with first valid measurement
    if (!valid_) {
        // Initialize position and velocity from GPS/INS if available
        if (sensor_data.gps_valid) {
            x_(POS_X) = sensor_data.state.position_x;
            x_(POS_Y) = sensor_data.state.position_y;
            x_(POS_Z) = sensor_data.state.altitude;
            x_(VEL_X) = sensor_data.state.velocity_x;
            x_(VEL_Y) = sensor_data.state.velocity_y;
            x_(VEL_Z) = sensor_data.state.velocity_z;
        } else {
            // Use altitude from barometric sensor
            x_(POS_Z) = sensor_data.state.altitude;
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
        
        // Initialize biases to zero
        x_.segment<3>(BIAS_GX).setZero();
        x_.segment<3>(BIAS_AX).setZero();
        
        valid_ = true;
        updateStateFromVector();
        
        auto update_end = std::chrono::steady_clock::now();
        double latency = std::chrono::duration<double, std::milli>(update_end - update_start).count();
        updatePerformanceMetrics(latency);
        
        return StatusCode::OK;
    }
    
    // Prediction step
    predict(dt);
    
    // Correction step
    StatusCode correction_result = correct(sensor_data);
    
    // Update aircraft state from filter state vector
    updateStateFromVector();
    
    // Calculate update latency
    auto update_end = std::chrono::steady_clock::now();
    double latency = std::chrono::duration<double, std::milli>(update_end - update_start).count();
    updatePerformanceMetrics(latency);
    
    return correction_result;
}

void KalmanFilter::predict(double dt) {
    // Create state transition matrix
    F_ = createStateTransitionMatrix(dt);
    
    // Predict state: x = F * x
    x_ = F_ * x_;
    
    // Normalize quaternion
    double quat_norm = sqrt(x_(QUAT_W)*x_(QUAT_W) + x_(QUAT_X)*x_(QUAT_X) + 
                           x_(QUAT_Y)*x_(QUAT_Y) + x_(QUAT_Z)*x_(QUAT_Z));
    if (quat_norm > 1e-6) {
        x_.segment<4>(QUAT_W) /= quat_norm;
    }
    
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
    
    // Calculate innovation: y = z - H * x
    Eigen::VectorXd y = z - H_ * x_;
    
    // Calculate innovation covariance: S = H * P * H^T + R
    Eigen::MatrixXd S = H_ * P_ * H_.transpose() + R_;
    
    // Check for measurement faults using innovation analysis
    detectSensorFaults(y, S);
    
    // Calculate Kalman gain: K = P * H^T * S^(-1)
    Eigen::MatrixXd K = P_ * H_.transpose() * S.inverse();
    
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
    
    // Store innovation magnitude for monitoring
    metrics_.innovation_magnitude = y.norm();
    innovation_history_.push_back(metrics_.innovation_magnitude);
    if (innovation_history_.size() > 100) {
        innovation_history_.erase(innovation_history_.begin());
    }
    
    return StatusCode::OK;
}

bool KalmanFilter::validateSensorData(const SensorData& sensor_data) {
    // Check basic validity flags
    if (!sensor_data.airspeed_valid || !sensor_data.altitude_valid || 
        !sensor_data.attitude_valid || !sensor_data.rates_valid) {
        return false;
    }
    
    // Check for reasonable ranges
    if (sensor_data.state.airspeed < 0.0 || sensor_data.state.airspeed > 500.0) {
        return false; // Airspeed out of reasonable range
    }
    
    if (sensor_data.state.altitude < -1000.0 || sensor_data.state.altitude > 50000.0) {
        return false; // Altitude out of reasonable range
    }
    
    if (abs(sensor_data.state.attitude.pitch) > 90.0 || 
        abs(sensor_data.state.attitude.roll) > 180.0) {
        return false; // Attitude out of reasonable range
    }
    
    if (abs(sensor_data.state.pitch_rate) > 10.0 || 
        abs(sensor_data.state.roll_rate) > 10.0 || 
        abs(sensor_data.state.yaw_rate) > 10.0) {
        return false; // Angular rates out of reasonable range
    }
    
    if (abs(sensor_data.state.angle_of_attack) > 45.0) {
        return false; // AoA out of reasonable range
    }
    
    return true;
}

void KalmanFilter::detectSensorFaults(const Eigen::VectorXd& innovation, const Eigen::MatrixXd& innovation_cov) {
    sensor_fault_status_ = 0;
    
    // Calculate normalized innovation (Mahalanobis distance)
    Eigen::VectorXd normalized_innovation = innovation_cov.inverse() * innovation;
    
    // Check each measurement for faults using 3-sigma threshold
    double threshold_sq = FAULT_DETECTION_THRESHOLD * FAULT_DETECTION_THRESHOLD;
    
    // Measurement indices: [pitch, roll, yaw, p, q, r, airspeed, altitude, aoa, sideslip, ax, ay, az]
    if (normalized_innovation.segment<3>(0).squaredNorm() > threshold_sq) {
        sensor_fault_status_ |= FAULT_ATTITUDE;
    }
    
    if (normalized_innovation.segment<3>(3).squaredNorm() > threshold_sq) {
        sensor_fault_status_ |= FAULT_RATES;
    }
    
    if (normalized_innovation(6) * normalized_innovation(6) > threshold_sq) {
        sensor_fault_status_ |= FAULT_AIRSPEED;
    }
    
    if (normalized_innovation(7) * normalized_innovation(7) > threshold_sq) {
        sensor_fault_status_ |= FAULT_ALTITUDE;
    }
    
    if (normalized_innovation(8) * normalized_innovation(8) > threshold_sq) {
        sensor_fault_status_ |= FAULT_AOA;
    }
    
    if (normalized_innovation(9) * normalized_innovation(9) > threshold_sq) {
        sensor_fault_status_ |= FAULT_SIDESLIP;
    }
    
    if (normalized_innovation.segment<3>(10).squaredNorm() > threshold_sq) {
        sensor_fault_status_ |= FAULT_ACCEL;
    }
    
    if (sensor_fault_status_ != 0) {
        metrics_.fault_detections++;
    }
}

void KalmanFilter::updatePerformanceMetrics(double latency_ms) {
    metrics_.last_update_latency_ms = latency_ms;
    metrics_.total_updates++;
    
    // Update max latency
    if (latency_ms > metrics_.max_update_latency_ms) {
        metrics_.max_update_latency_ms = latency_ms;
    }
    
    // Check timing compliance (50ms requirement)
    if (latency_ms > 50.0) {
        metrics_.timing_compliance = false;
    }
    
    // Update latency history for average calculation
    latency_history_.push_back(latency_ms);
    if (latency_history_.size() > 1000) {
        latency_history_.erase(latency_history_.begin());
    }
    
    // Calculate average latency
    if (!latency_history_.empty()) {
        metrics_.avg_update_latency_ms = std::accumulate(latency_history_.begin(), 
                                                        latency_history_.end(), 0.0) / latency_history_.size();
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
    z(6) = sensor_data.state.airspeed;
    z(7) = sensor_data.state.altitude;
    z(8) = sensor_data.state.angle_of_attack * M_PI / 180.0;
    z(9) = sensor_data.state.sideslip_angle * M_PI / 180.0;
    z(10) = sensor_data.state.nx * 9.81;  // Convert g to m/s²
    z(11) = sensor_data.state.ny * 9.81;
    z(12) = sensor_data.state.nz * 9.81;
    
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
    filtered_state_.altitude = x_(POS_Z);
    filtered_state_.velocity_x = x_(VEL_X);
    filtered_state_.velocity_y = x_(VEL_Y);
    filtered_state_.velocity_z = x_(VEL_Z);
    
    // Calculate airspeed from velocity vector
    filtered_state_.airspeed = sqrt(x_(VEL_X)*x_(VEL_X) + x_(VEL_Y)*x_(VEL_Y) + x_(VEL_Z)*x_(VEL_Z));
    
    // Angular rates (with bias compensation)
    filtered_state_.pitch_rate = (x_(3) - x_(BIAS_GX)) * 180.0 / M_PI;  // Estimated rates minus bias
    filtered_state_.roll_rate = (x_(4) - x_(BIAS_GY)) * 180.0 / M_PI;
    filtered_state_.yaw_rate = (x_(5) - x_(BIAS_GZ)) * 180.0 / M_PI;
    
    // Estimate AoA and sideslip from velocity vector
    filtered_state_.angle_of_attack = atan2(x_(VEL_Z), x_(VEL_X)) * 180.0 / M_PI;
    filtered_state_.sideslip_angle = atan2(x_(VEL_Y), sqrt(x_(VEL_X)*x_(VEL_X) + x_(VEL_Z)*x_(VEL_Z))) * 180.0 / M_PI;
    
    // Accelerations (with bias compensation)
    filtered_state_.nx = (x_(10) - x_(BIAS_AX)) / 9.81;  // Convert back to g
    filtered_state_.ny = (x_(11) - x_(BIAS_AY)) / 9.81;
    filtered_state_.nz = (x_(12) - x_(BIAS_AZ)) / 9.81;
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
    
    // Direct observation of attitude (quaternion to Euler conversion would be nonlinear)
    // This is a simplified linear model
    H.block<3,4>(0, QUAT_W) = Eigen::MatrixXd::Identity(3, 4).leftCols(3);  // Simplified
    
    // Direct observation of angular rates
    H.block<3,3>(3, BIAS_GX) = -Eigen::Matrix3d::Identity();  // Rates minus bias
    
    // Direct observation of airspeed (magnitude of velocity)
    H(6, VEL_X) = 1.0;  // Simplified - should be nonlinear
    
    // Direct observation of altitude
    H(7, POS_Z) = 1.0;
    
    // AoA and sideslip observations (simplified)
    H(8, VEL_Z) = 1.0;  // Simplified
    H(9, VEL_Y) = 1.0;  // Simplified
    
    // Direct observation of accelerations
    H.block<3,3>(10, BIAS_AX) = -Eigen::Matrix3d::Identity();  // Accel minus bias
    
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
    R_(8, 8) = 0.01;                                               // AoA measurement noise (rad²)
    R_(9, 9) = 0.01;                                               // Sideslip measurement noise (rad²)
    R_.block<3,3>(10, 10) = Eigen::Matrix3d::Identity() * 0.1;     // Acceleration measurement noise (m²/s⁴)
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

} // namespace ap