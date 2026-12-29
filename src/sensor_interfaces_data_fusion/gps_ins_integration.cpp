#include "../../include/sensors/gps_ins_integration.h"
#include <unsupported/Eigen/MatrixFunctions>
#include <cmath>

namespace autopilot {
namespace sensors {

// Implementation class for GPS/INS integration
class GPSINSTightlyCoupledIntegration::Implementation {
public:
    Implementation(const GPSINSConfig& config) 
        : config_(config), 
          filter_(config),
          integration_state_(GPSINSIntegrationState::UNINITIALIZED),
          last_gps_time_(std::chrono::steady_clock::now()),
          gps_outage_time_(0.0),
          imu_buffer_size_(100),
          total_imu_samples_(0) {
        
        // Initialize navigation solution
        nav_solution_ = {};
        nav_solution_.integration_state = GPSINSIntegrationState::UNINITIALIZED;
        
        // IMU buffer initialized (std::deque manages its own memory)
    }
    
    bool initialize(const Eigen::Vector3d& initial_position_ecef,
                   const Eigen::Vector3d& initial_velocity_ecef,
                   const Eigen::Quaterniond& initial_attitude) {
        // Initialize navigation state
        nav_solution_.position_ecef_m = initial_position_ecef;
        nav_solution_.velocity_ecef_ms = initial_velocity_ecef;
        nav_solution_.attitude_quaternion = initial_attitude;
        
        // Convert ECEF to geodetic coordinates
        ecefToGeodetic(initial_position_ecef, 
                       nav_solution_.latitude_rad,
                       nav_solution_.longitude_rad,
                       nav_solution_.altitude_m);
        
        // Initialize biases to zero
        nav_solution_.gyro_bias_rps.setZero();
        nav_solution_.accel_bias_ms2.setZero();
        nav_solution_.gyro_scale_factor.setOnes();
        nav_solution_.accel_scale_factor.setOnes();
        
        // Initialize GPS states
        nav_solution_.receiver_clock_bias_m = 0.0;
        nav_solution_.receiver_clock_drift_mps = 0.0;
        
        // Set initial uncertainties
        nav_solution_.position_uncertainty_m = 
            Eigen::Vector3d::Constant(config_.initial_position_uncertainty_m);
        nav_solution_.velocity_uncertainty_ms = 
            Eigen::Vector3d::Constant(config_.initial_velocity_uncertainty_ms);
        nav_solution_.attitude_uncertainty_rad = 
            Eigen::Vector3d::Constant(config_.initial_attitude_uncertainty_deg * M_PI / 180.0);
        
        // Initialize filter covariance
        initializeFilterCovariance();
        
        // Start in coarse alignment mode
        integration_state_ = GPSINSIntegrationState::COARSE_ALIGNMENT;
        alignment_start_time_ = std::chrono::steady_clock::now();
        last_imu_time_ = alignment_start_time_;
        last_gps_time_ = alignment_start_time_;
        nav_solution_.timestamp = alignment_start_time_;
        nav_solution_.time_since_last_gps_s = 0.0;
        gps_outage_time_ = 0.0;
        total_imu_samples_ = 0;
        imu_buffer_.clear();

        return true;
    }
    
    bool processIMU(const IMUData& imu_data) {
        if (!imu_data.data_valid) {
            return false;
        }
        
        auto current_time = imu_data.timestamp;
        
        // Handle first IMU sample
        if (total_imu_samples_ == 0) {
            last_imu_time_ = current_time;
            total_imu_samples_++;
            return true;
        }
        
        // Calculate time delta
        double dt = std::chrono::duration<double>(current_time - last_imu_time_).count();
        
        // Validate time delta
        if (dt <= 0 || dt > 0.1) {  // Max 100ms gap
            return false;
        }
        
        // Store in buffer for alignment/calibration
        if (integration_state_ == GPSINSIntegrationState::COARSE_ALIGNMENT) {
            imu_buffer_.push_back(imu_data);
            if (imu_buffer_.size() > imu_buffer_size_) {
                imu_buffer_.pop_front();
            }
            
            // Check if alignment period is complete
            auto alignment_duration = std::chrono::duration<double>(
                current_time - alignment_start_time_).count();
            
            if (alignment_duration >= config_.initial_alignment_time_s) {
                performCoarseAlignment();
                integration_state_ = GPSINSIntegrationState::FINE_ALIGNMENT;
            }
        }
        
        // Apply calibration to IMU data
        IMUData calibrated_imu = calibrateIMU(imu_data);
        
        // Mechanize INS equations
        INSMechanization::mechanize(nav_solution_, calibrated_imu, dt);
        nav_solution_.timestamp = current_time;
        
        // Kalman filter prediction
        filter_.predict(calibrated_imu, nav_solution_, dt);
        updateNavigationUncertainties();
        
        // Update timing
        last_imu_time_ = current_time;
        total_imu_samples_++;
        
        // Check for GPS outage
        auto time_since_gps = std::chrono::duration<double>(
            current_time - last_gps_time_).count();
        nav_solution_.time_since_last_gps_s = time_since_gps;
        
        if (time_since_gps > 1.0 && integration_state_ == GPSINSIntegrationState::NAVIGATION) {
            integration_state_ = GPSINSIntegrationState::GPS_OUTAGE;
            gps_outage_time_ = 0.0;
        }
        
        if (integration_state_ == GPSINSIntegrationState::GPS_OUTAGE) {
            gps_outage_time_ += dt;
        }
        
        // Update solution validity
        updateSolutionValidity();
        
        // Performance monitoring
        auto process_time = std::chrono::steady_clock::now();
        auto processing_ms = std::chrono::duration<double, std::milli>(
            process_time - current_time).count();
        
        if (processing_ms > GPSINSConfig::MAX_PROCESSING_TIME_MS) {
            // Log timing violation
        }
        
        return true;
    }
    
    bool processGPSMeasurements(const std::vector<GPSRawMeasurement>& measurements,
                               const GPSData& gps_solution) {
        if (measurements.empty()) {
            return false;
        }
        
        // Validate measurements
        std::vector<GPSRawMeasurement> valid_measurements;
        for (const auto& meas : measurements) {
            if (validateGPSMeasurement(meas)) {
                valid_measurements.push_back(meas);
            }
        }
        
        if (valid_measurements.size() < 4) {  // Need at least 4 satellites
            return false;
        }

        const auto empty_timestamp = std::chrono::steady_clock::time_point{};
        auto gps_timestamp = empty_timestamp;
        for (const auto& measurement : valid_measurements) {
            if (measurement.timestamp != empty_timestamp &&
                (gps_timestamp == empty_timestamp || measurement.timestamp > gps_timestamp)) {
                gps_timestamp = measurement.timestamp;
            }
        }
        if (gps_timestamp == empty_timestamp) {
            gps_timestamp = std::chrono::steady_clock::now();
        }
        last_gps_time_ = gps_timestamp;
        nav_solution_.timestamp = gps_timestamp;
        nav_solution_.time_since_last_gps_s = 0.0;
        
        nav_solution_.num_satellites_used = valid_measurements.size();
        
        // Handle different integration states
        switch (integration_state_) {
            case GPSINSIntegrationState::COARSE_ALIGNMENT:
                performFineAlignment(gps_solution);
                integration_state_ = GPSINSIntegrationState::FINE_ALIGNMENT;
                break;

            case GPSINSIntegrationState::FINE_ALIGNMENT:
                performFineAlignment(gps_solution);
                integration_state_ = GPSINSIntegrationState::NAVIGATION;
                break;
                
            case GPSINSIntegrationState::GPS_OUTAGE:
                integration_state_ = GPSINSIntegrationState::REACQUISITION;
                // Fall through
                
            case GPSINSIntegrationState::REACQUISITION:
                if (performReacquisition(valid_measurements, gps_solution)) {
                    integration_state_ = GPSINSIntegrationState::NAVIGATION;
                    gps_outage_time_ = 0.0;
                }
                break;
                
            case GPSINSIntegrationState::NAVIGATION:
            case GPSINSIntegrationState::DEGRADED:
                // Normal GPS update
                break;
                
            default:
                return false;
        }
        
        // Kalman filter update
        filter_.update(valid_measurements, nav_solution_);
        
        // Apply error state correction
        filter_.correctNominalState(nav_solution_);
        
        // Update covariance
        updateNavigationUncertainties();
        
        // Integrity monitoring
        auto integrity_status = GPSINSIntegrityMonitor::performIntegrityCheck(
            nav_solution_, valid_measurements, filter_);
        
        // Innovation monitoring
        nav_solution_.innovation_chi_squared = filter_.getInnovationChiSquared();

        if (!filter_.isInnovationConsistent()) {
            integration_state_ = GPSINSIntegrationState::DEGRADED;
        }
        
        // Reset error state after correction
        filter_.resetErrorState();
        
        // Update solution validity
        updateSolutionValidity();
        
        return true;
    }
    
    GPSINSNavigationSolution getNavigationSolution() const {
        auto solution = nav_solution_;
        solution.integration_state = integration_state_;
        return solution;
    }
    
    bool isHealthy() const {
        return nav_solution_.solution_valid &&
               integration_state_ != GPSINSIntegrationState::UNINITIALIZED &&
               filter_.isInnovationConsistent();
    }
    
    float getFilterResidualRMS() const {
        // Calculate RMS of recent innovations
        return std::sqrt(nav_solution_.innovation_chi_squared / 
                        std::max(1, static_cast<int>(nav_solution_.num_satellites_used)));
    }
    
    Eigen::MatrixXd getStateCovariance() const {
        return filter_.getCovariance();
    }
    
    bool resetFilter() {
        filter_.resetErrorState();
        integration_state_ = GPSINSIntegrationState::COARSE_ALIGNMENT;
        alignment_start_time_ = std::chrono::steady_clock::now();
        imu_buffer_.clear();
        return true;
    }
    
    bool enterGPSOutageMode() {
        integration_state_ = GPSINSIntegrationState::GPS_OUTAGE;
        gps_outage_time_ = 0.0;
        return true;
    }
    
    bool exitGPSOutageMode() {
        if (integration_state_ == GPSINSIntegrationState::GPS_OUTAGE) {
            integration_state_ = GPSINSIntegrationState::REACQUISITION;
            return true;
        }
        return false;
    }
    
    bool updateIMUCalibration(const Eigen::Vector3d& gyro_bias,
                             const Eigen::Vector3d& accel_bias) {
        nav_solution_.gyro_bias_rps = gyro_bias;
        nav_solution_.accel_bias_ms2 = accel_bias;
        return true;
    }
    
private:
    GPSINSConfig config_;
    ErrorStateKalmanFilter filter_;
    GPSINSNavigationSolution nav_solution_;
    GPSINSIntegrationState integration_state_;
    
    // Timing
    std::chrono::steady_clock::time_point last_imu_time_;
    std::chrono::steady_clock::time_point last_gps_time_;
    std::chrono::steady_clock::time_point alignment_start_time_;
    double gps_outage_time_;
    
    // IMU buffering for alignment
    std::deque<IMUData> imu_buffer_;
    size_t imu_buffer_size_;
    uint64_t total_imu_samples_;
    
    void initializeFilterCovariance() {
        ErrorStateKalmanFilter::StateCovariance P0;
        P0.setZero();
        
        // Position uncertainty
        P0.block<3,3>(0,0) = Eigen::Matrix3d::Identity() * 
            std::pow(config_.initial_position_uncertainty_m, 2);
        
        // Velocity uncertainty
        P0.block<3,3>(3,3) = Eigen::Matrix3d::Identity() * 
            std::pow(config_.initial_velocity_uncertainty_ms, 2);
        
        // Attitude uncertainty
        double att_var = std::pow(config_.initial_attitude_uncertainty_deg * M_PI / 180.0, 2);
        P0.block<3,3>(6,6) = Eigen::Matrix3d::Identity() * att_var;
        
        // Bias uncertainties
        P0.block<3,3>(9,9) = Eigen::Matrix3d::Identity() * 
            std::pow(config_.gyro_bias_stability_rps, 2);
        P0.block<3,3>(12,12) = Eigen::Matrix3d::Identity() * 
            std::pow(config_.accel_bias_stability_ms2, 2);
        
        // Clock uncertainties
        P0(15,15) = 100.0;  // 10m clock bias uncertainty
        P0(16,16) = 1.0;    // 1m/s clock drift uncertainty
        
        filter_.setCovariance(P0);
    }
    
    void performCoarseAlignment() {
        if (imu_buffer_.empty()) return;
        
        // Calculate average specific force for leveling
        Eigen::Vector3d avg_specific_force = Eigen::Vector3d::Zero();
        for (const auto& imu : imu_buffer_) {
            avg_specific_force += imu.specific_force_mps2;
        }
        avg_specific_force /= imu_buffer_.size();
        
        // Estimate initial roll and pitch from gravity
        double gravity_magnitude = avg_specific_force.norm();
        double roll = std::atan2(-avg_specific_force.y(), -avg_specific_force.z());
        double pitch = std::atan2(avg_specific_force.x(), 
            std::sqrt(avg_specific_force.y() * avg_specific_force.y() + 
                     avg_specific_force.z() * avg_specific_force.z()));
        // Initial yaw is unknown - use current value or magnetic heading if available
        double yaw = 0.0;  // Would use magnetometer if available
        
        // Update attitude
        nav_solution_.attitude_quaternion = 
            Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()) *
            Eigen::AngleAxisd(pitch, Eigen::Vector3d::UnitY()) *
            Eigen::AngleAxisd(roll, Eigen::Vector3d::UnitX());
        
        nav_solution_.euler_angles_rad = Eigen::Vector3d(roll, pitch, yaw);
        
        // Estimate initial gyro bias from stationary data
        if (imu_buffer_.size() > 10) {
            Eigen::Vector3d avg_gyro = Eigen::Vector3d::Zero();
            for (const auto& imu : imu_buffer_) {
                avg_gyro += imu.angular_rate_rps;
            }
            avg_gyro /= imu_buffer_.size();
            
            // Subtract Earth rotation
            Eigen::Vector3d earth_rate_body = 
                nav_solution_.attitude_quaternion.inverse() * 
                INSMechanization::earthRotationRate();
            
            nav_solution_.gyro_bias_rps = avg_gyro - earth_rate_body;
        }
    }
    
    void performFineAlignment(const GPSData& gps_solution) {
        // Use GPS position/velocity for fine alignment
        Eigen::Vector3d gps_position_ecef;
        geodeticToECEF(gps_solution.latitude_deg * M_PI / 180.0,
                       gps_solution.longitude_deg * M_PI / 180.0,
                       gps_solution.altitude_msl_m,
                       gps_position_ecef);
        
        // Update position
        nav_solution_.position_ecef_m = gps_position_ecef;
        nav_solution_.latitude_rad = gps_solution.latitude_deg * M_PI / 180.0;
        nav_solution_.longitude_rad = gps_solution.longitude_deg * M_PI / 180.0;
        nav_solution_.altitude_m = gps_solution.altitude_msl_m;
        
        // Convert GPS velocity to ECEF
        Eigen::Vector3d vel_ned(gps_solution.velocity_north_ms,
                               gps_solution.velocity_east_ms,
                               gps_solution.velocity_down_ms);
        
        nav_solution_.velocity_ecef_ms = INSMechanization::nedToEcef(
            vel_ned, nav_solution_.latitude_rad, nav_solution_.longitude_rad);
        
        nav_solution_.velocity_ned_ms = vel_ned;
        
        // Update clock states
        nav_solution_.receiver_clock_bias_m = 0;  // Will be estimated by filter
        nav_solution_.receiver_clock_drift_mps = 0;
    }
    
    bool performReacquisition(const std::vector<GPSRawMeasurement>& measurements,
                             const GPSData& gps_solution) {
        // Check position difference
        Eigen::Vector3d gps_position_ecef;
        geodeticToECEF(gps_solution.latitude_deg * M_PI / 180.0,
                       gps_solution.longitude_deg * M_PI / 180.0,
                       gps_solution.altitude_msl_m,
                       gps_position_ecef);
        
        double position_error = (nav_solution_.position_ecef_m - gps_position_ecef).norm();
        
        if (position_error > 100.0 || gps_outage_time_ > 60.0) {
            performFineAlignment(gps_solution);
        }

        initializeFilterCovariance();
        filter_.resetErrorState();

        return true;
    }
    
    IMUData calibrateIMU(const IMUData& raw_imu) {
        IMUData calibrated = raw_imu;
        
        // Apply bias correction
        calibrated.specific_force_mps2 -= nav_solution_.accel_bias_ms2;
        calibrated.angular_rate_rps -= nav_solution_.gyro_bias_rps;
        
        // Apply scale factor correction
        calibrated.specific_force_mps2 = calibrated.specific_force_mps2.cwiseProduct(
            nav_solution_.accel_scale_factor);
        calibrated.angular_rate_rps = calibrated.angular_rate_rps.cwiseProduct(
            nav_solution_.gyro_scale_factor);
        
        // Temperature compensation would go here
        
        return calibrated;
    }
    
    bool validateGPSMeasurement(const GPSRawMeasurement& meas) {
        // Check signal quality
        if (meas.cnr_db_hz < 28.0) return false;
        
        // Check pseudorange validity
        if (meas.pseudorange_m < 18000000 || meas.pseudorange_m > 26000000) {
            return false;
        }
        
        // Check satellite elevation (would need to calculate)
        // if (elevation < 5 degrees) return false;
        
        return true;
    }
    
    void updateNavigationUncertainties() {
        auto P = filter_.getCovariance();
        
        // Extract uncertainties from covariance diagonal
        nav_solution_.position_uncertainty_m = 
            Eigen::Vector3d(std::sqrt(P(0,0)), std::sqrt(P(1,1)), std::sqrt(P(2,2)));
        
        nav_solution_.velocity_uncertainty_ms = 
            Eigen::Vector3d(std::sqrt(P(3,3)), std::sqrt(P(4,4)), std::sqrt(P(5,5)));
        
        nav_solution_.attitude_uncertainty_rad = 
            Eigen::Vector3d(std::sqrt(P(6,6)), std::sqrt(P(7,7)), std::sqrt(P(8,8)));
        
        nav_solution_.gyro_bias_uncertainty_rps = 
            Eigen::Vector3d(std::sqrt(P(9,9)), std::sqrt(P(10,10)), std::sqrt(P(11,11)));
        
        nav_solution_.accel_bias_uncertainty_ms2 = 
            Eigen::Vector3d(std::sqrt(P(12,12)), std::sqrt(P(13,13)), std::sqrt(P(14,14)));
        
        nav_solution_.clock_bias_uncertainty_m = std::sqrt(P(15,15));
        nav_solution_.clock_drift_uncertainty_mps = std::sqrt(P(16,16));
    }
    
    void updateSolutionValidity() {
        // Check against DO-178C requirements
        bool position_ok = nav_solution_.position_uncertainty_m.cwiseAbs().maxCoeff() <
                          GPSINSConfig::MAX_POSITION_ERROR_M;
        
        bool velocity_ok = nav_solution_.velocity_uncertainty_ms.cwiseAbs().maxCoeff() <
                          GPSINSConfig::MAX_VELOCITY_ERROR_MS;
        
        bool attitude_ok = nav_solution_.attitude_uncertainty_rad.cwiseAbs().maxCoeff() *
                           180.0 / M_PI < 1.0;
        
        bool state_ok = integration_state_ == GPSINSIntegrationState::NAVIGATION ||
                       integration_state_ == GPSINSIntegrationState::DEGRADED ||
                       integration_state_ == GPSINSIntegrationState::GPS_OUTAGE;
        
        bool innovation_ok = filter_.isInnovationConsistent();
        
        nav_solution_.solution_valid = position_ok && velocity_ok && 
                                     attitude_ok && state_ok && innovation_ok;

        // Additional checks for GPS outage
        if (integration_state_ == GPSINSIntegrationState::GPS_OUTAGE) {
            // Degrade validity based on outage duration
            if (gps_outage_time_ > 30.0) {
                nav_solution_.solution_valid = false;
            }
        }
    }
    
    void ecefToGeodetic(const Eigen::Vector3d& ecef, 
                       double& lat, double& lon, double& alt) {
        // WGS84 ellipsoid parameters
        const double a = INSMechanization::WGS84_A;
        const double e2 = INSMechanization::WGS84_E2;
        
        double p = std::sqrt(ecef.x() * ecef.x() + ecef.y() * ecef.y());
        lon = std::atan2(ecef.y(), ecef.x());
        
        // Iterative computation of latitude
        double lat_old = std::atan2(ecef.z(), p * (1 - e2));
        double N;
        
        for (int i = 0; i < 5; i++) {
            double sin_lat = std::sin(lat_old);
            N = a / std::sqrt(1 - e2 * sin_lat * sin_lat);
            lat = std::atan2(ecef.z() + e2 * N * sin_lat, p);
            if (std::abs(lat - lat_old) < 1e-9) break;
            lat_old = lat;
        }
        
        // Altitude
        alt = p / std::cos(lat) - N;
    }
    
    void geodeticToECEF(double lat, double lon, double alt,
                       Eigen::Vector3d& ecef) {
        const double a = INSMechanization::WGS84_A;
        const double e2 = INSMechanization::WGS84_E2;
        
        double sin_lat = std::sin(lat);
        double cos_lat = std::cos(lat);
        double N = a / std::sqrt(1 - e2 * sin_lat * sin_lat);
        
        ecef.x() = (N + alt) * cos_lat * std::cos(lon);
        ecef.y() = (N + alt) * cos_lat * std::sin(lon);
        ecef.z() = (N * (1 - e2) + alt) * sin_lat;
    }
};

// Main class implementation
GPSINSTightlyCoupledIntegration::GPSINSTightlyCoupledIntegration(const GPSINSConfig& config)
    : pImpl(std::make_unique<Implementation>(config)) {}

GPSINSTightlyCoupledIntegration::~GPSINSTightlyCoupledIntegration() = default;

bool GPSINSTightlyCoupledIntegration::initialize(const Eigen::Vector3d& initial_position_ecef,
                                                const Eigen::Vector3d& initial_velocity_ecef,
                                                const Eigen::Quaterniond& initial_attitude) {
    return pImpl->initialize(initial_position_ecef, initial_velocity_ecef, initial_attitude);
}

bool GPSINSTightlyCoupledIntegration::processIMU(const IMUData& imu_data) {
    return pImpl->processIMU(imu_data);
}

bool GPSINSTightlyCoupledIntegration::processGPSMeasurements(
    const std::vector<GPSRawMeasurement>& measurements,
    const GPSData& gps_solution) {
    return pImpl->processGPSMeasurements(measurements, gps_solution);
}

GPSINSNavigationSolution GPSINSTightlyCoupledIntegration::getNavigationSolution() const {
    return pImpl->getNavigationSolution();
}

bool GPSINSTightlyCoupledIntegration::isHealthy() const {
    return pImpl->isHealthy();
}

float GPSINSTightlyCoupledIntegration::getFilterResidualRMS() const {
    return pImpl->getFilterResidualRMS();
}

Eigen::MatrixXd GPSINSTightlyCoupledIntegration::getStateCovariance() const {
    return pImpl->getStateCovariance();
}

bool GPSINSTightlyCoupledIntegration::resetFilter() {
    return pImpl->resetFilter();
}

bool GPSINSTightlyCoupledIntegration::enterGPSOutageMode() {
    return pImpl->enterGPSOutageMode();
}

bool GPSINSTightlyCoupledIntegration::exitGPSOutageMode() {
    return pImpl->exitGPSOutageMode();
}

bool GPSINSTightlyCoupledIntegration::updateIMUCalibration(const Eigen::Vector3d& gyro_bias,
                                                          const Eigen::Vector3d& accel_bias) {
    return pImpl->updateIMUCalibration(gyro_bias, accel_bias);
}

// Error-State Kalman Filter implementation
ErrorStateKalmanFilter::ErrorStateKalmanFilter(const GPSINSConfig& config) 
    : config_(config), innovation_chi_squared_(0.0) {
    
    // Initialize state and covariance
    error_state_.setZero();
    P_.setIdentity();
    
    // Initialize process noise for IMU
    Q_imu_ = Eigen::MatrixXd::Zero(12, 12);  // For gyro and accel noise
    
    // Gyro noise
    double gyro_noise_var = std::pow(config.gyro_noise_density_rps_sqrt_hz, 2) * 
                           config.imu_sample_rate_hz;
    Q_imu_.block<3,3>(0,0) = Eigen::Matrix3d::Identity() * gyro_noise_var;
    
    // Accel noise
    double accel_noise_var = std::pow(config.accel_noise_density_ms2_sqrt_hz, 2) * 
                            config.imu_sample_rate_hz;
    Q_imu_.block<3,3>(3,3) = Eigen::Matrix3d::Identity() * accel_noise_var;
    
    // Gyro bias random walk
    double gyro_bias_var = std::pow(config.gyro_bias_stability_rps, 2);
    Q_imu_.block<3,3>(6,6) = Eigen::Matrix3d::Identity() * gyro_bias_var;
    
    // Accel bias random walk
    double accel_bias_var = std::pow(config.accel_bias_stability_ms2, 2);
    Q_imu_.block<3,3>(9,9) = Eigen::Matrix3d::Identity() * accel_bias_var;
    
    // GPS measurement noise
    R_gps_(0,0) = std::pow(config.pseudorange_sigma_m, 2);
    R_gps_(1,1) = std::pow(config.pseudorange_rate_sigma_mps, 2);
    R_gps_(0,1) = R_gps_(1,0) = 0;
    
    innovation_history_.clear();
}

void ErrorStateKalmanFilter::setCovariance(const StateCovariance& covariance) {
    P_ = covariance;
}

void ErrorStateKalmanFilter::predict(const IMUData& imu_data,
                                     const GPSINSNavigationSolution& nominal_state,
                                     double dt) {
    // Compute state transition matrix
    Eigen::MatrixXd F = Eigen::MatrixXd::Identity(STATE_DIM, STATE_DIM);
    computeStateTransition(F, imu_data, nominal_state, dt);
    
    // Compute process noise matrix
    Eigen::MatrixXd Q = Eigen::MatrixXd::Zero(STATE_DIM, STATE_DIM);
    
    // Map IMU noise to state space
    Eigen::MatrixXd G = Eigen::MatrixXd::Zero(STATE_DIM, 12);
    G.block<3,3>(3,3) = Eigen::Matrix3d::Identity();  // Accel noise → velocity
    G.block<3,3>(6,0) = Eigen::Matrix3d::Identity();  // Gyro noise → attitude
    G.block<3,3>(9,6) = Eigen::Matrix3d::Identity();  // Gyro bias noise
    G.block<3,3>(12,9) = Eigen::Matrix3d::Identity(); // Accel bias noise
    
    Eigen::MatrixXd discrete_imu_noise = Q_imu_;
    discrete_imu_noise.block<3,3>(0,0) *= dt;
    discrete_imu_noise.block<3,3>(3,3) *= dt;
    Q = G * discrete_imu_noise * G.transpose() * dt;
    
    // Add clock noise
    Q(15,15) = 0.01 * dt;  // Clock bias noise
    Q(16,16) = 0.001 * dt; // Clock drift noise
    
    // Propagate error state (remains zero in error-state formulation)
    // error_state_ = F * error_state_;  // This is zero
    
    // Propagate covariance
    P_ = F * P_ * F.transpose() + Q;
}

void ErrorStateKalmanFilter::update(const std::vector<GPSRawMeasurement>& measurements,
                                   const GPSINSNavigationSolution& nominal_state) {
    int num_measurements = measurements.size() * MEASUREMENT_DIM_PER_SAT;
    
    // Compute measurement Jacobian
    Eigen::MatrixXd H(num_measurements, STATE_DIM);
    computeMeasurementJacobian(H, measurements, nominal_state);
    
    // Compute innovation
    Eigen::VectorXd innovation = computeInnovation(measurements, nominal_state);
    
    // Measurement noise matrix
    Eigen::MatrixXd R = Eigen::MatrixXd::Zero(num_measurements, num_measurements);
    for (int i = 0; i < measurements.size(); i++) {
        R.block<2,2>(i*2, i*2) = R_gps_;
    }
    
    // Innovation covariance
    Eigen::MatrixXd S = H * P_ * H.transpose() + R;
    
    // Kalman gain
    Eigen::MatrixXd K = P_ * H.transpose() * S.inverse();
    K.block(6, 0, 3, num_measurements).setZero();
    
    // Update error state
    error_state_ = K * innovation;
    
    // Update covariance
    Eigen::MatrixXd I_KH = Eigen::MatrixXd::Identity(STATE_DIM, STATE_DIM) - K * H;
    P_ = I_KH * P_ * I_KH.transpose() + K * R * K.transpose();  // Joseph form
    
    // Innovation monitoring
    innovation_chi_squared_ = innovation.transpose() * S.inverse() * innovation;
    innovation_history_.push_back(
        innovation_chi_squared_ / static_cast<double>(std::max(1, num_measurements)));
    if (innovation_history_.size() > 100) {
        innovation_history_.pop_front();
    }
}

void ErrorStateKalmanFilter::correctNominalState(GPSINSNavigationSolution& nominal_state) const {
    // Apply position correction
    nominal_state.position_ecef_m += error_state_.segment<3>(0);
    
    // Apply velocity correction
    nominal_state.velocity_ecef_ms += error_state_.segment<3>(3);
    
    // Apply attitude correction (small angle approximation)
    Eigen::Vector3d attitude_error = error_state_.segment<3>(6);
    Eigen::Quaterniond q_error(1.0, 
                               attitude_error(0)/2, 
                               attitude_error(1)/2, 
                               attitude_error(2)/2);
    q_error.normalize();
    nominal_state.attitude_quaternion = nominal_state.attitude_quaternion * q_error;
    nominal_state.attitude_quaternion.normalize();
    
    // Apply bias corrections
    nominal_state.gyro_bias_rps += error_state_.segment<3>(9);
    nominal_state.accel_bias_ms2 += error_state_.segment<3>(12);
    
    // Apply clock corrections
    nominal_state.receiver_clock_bias_m += error_state_(15);
    nominal_state.receiver_clock_drift_mps += error_state_(16);
}

void ErrorStateKalmanFilter::resetErrorState() {
    error_state_.setZero();
}

bool ErrorStateKalmanFilter::isInnovationConsistent() const {
    if (innovation_history_.size() < 10) return true;
    
    // Check if recent innovations are consistent with chi-squared distribution
    double avg_chi_squared = 0;
    for (const auto& chi2 : innovation_history_) {
        avg_chi_squared += chi2;
    }
    avg_chi_squared /= innovation_history_.size();
    
    // Degrees of freedom = 2 * num_satellites (pseudorange + pseudorange rate)
    // Chi-squared test threshold (simplified)
    return avg_chi_squared < 3.0;  // Would use proper chi-squared table
}

Eigen::Matrix3d ErrorStateKalmanFilter::skewSymmetric(const Eigen::Vector3d& v) const {
    Eigen::Matrix3d m;
    m << 0, -v.z(), v.y(),
         v.z(), 0, -v.x(),
         -v.y(), v.x(), 0;
    return m;
}

void ErrorStateKalmanFilter::computeStateTransition(Eigen::MatrixXd& F, 
                                                   const IMUData& imu_data,
                                                   const GPSINSNavigationSolution& state, 
                                                   double dt) {
    // Get rotation matrix
    Eigen::Matrix3d C_b_n = INSMechanization::computeRotationMatrix(state.attitude_quaternion);
    
    // Position derivative
    F.block<3,3>(0,3) = Eigen::Matrix3d::Identity() * dt;
    
    // Velocity derivative
    F.block<3,3>(3,6) = -C_b_n * skewSymmetric(imu_data.specific_force_mps2) * dt;
    F.block<3,3>(3,12) = -C_b_n * dt;  // Accel bias effect
    
    // Attitude derivative
    F.block<3,3>(6,6) = Eigen::Matrix3d::Identity() - skewSymmetric(imu_data.angular_rate_rps) * dt;
    F.block<3,3>(6,9) = -Eigen::Matrix3d::Identity() * dt;  // Gyro bias effect
    
    // Clock dynamics
    F(15,16) = dt;  // Clock drift affects clock bias
}

void ErrorStateKalmanFilter::computeMeasurementJacobian(Eigen::MatrixXd& H,
                                                       const std::vector<GPSRawMeasurement>& measurements,
                                                       const GPSINSNavigationSolution& state) {
    H.setZero();
    
    for (size_t i = 0; i < measurements.size(); i++) {
        const auto& meas = measurements[i];
        
        // Line-of-sight vector
        Eigen::Vector3d los = GPSMeasurementPredictor::lineOfSightVector(
            state.position_ecef_m, meas.satellite_position_ecef_m);
        
        // Pseudorange measurement
        H.block<1,3>(i*2, 0) = -los.transpose();     // Position
        H(i*2, 15) = 1.0;                            // Clock bias
        
        // Pseudorange rate measurement
        H.block<1,3>(i*2+1, 3) = -los.transpose();   // Velocity
        H(i*2+1, 16) = 1.0;                          // Clock drift
    }
}

Eigen::VectorXd ErrorStateKalmanFilter::computeInnovation(
    const std::vector<GPSRawMeasurement>& measurements,
    const GPSINSNavigationSolution& state) {
    
    Eigen::VectorXd innovation(measurements.size() * MEASUREMENT_DIM_PER_SAT);
    
    for (size_t i = 0; i < measurements.size(); i++) {
        const auto& meas = measurements[i];
        
        // Predicted pseudorange
        double predicted_range = GPSMeasurementPredictor::predictPseudorange(
            state.position_ecef_m, meas.satellite_position_ecef_m, 
            state.receiver_clock_bias_m);
        
        // Predicted pseudorange rate
        double predicted_range_rate = GPSMeasurementPredictor::predictPseudorangeRate(
            state.position_ecef_m, state.velocity_ecef_ms,
            meas.satellite_position_ecef_m, meas.satellite_velocity_ecef_ms,
            state.receiver_clock_drift_mps);
        
        // Innovation
        innovation(i*2) = meas.pseudorange_m - predicted_range;
        innovation(i*2+1) = meas.pseudorange_rate_ms - predicted_range_rate;
    }
    
    return innovation;
}

// INS Mechanization implementation
void INSMechanization::mechanize(GPSINSNavigationSolution& state,
                                const IMUData& imu_data,
                                double dt) {
    // Get rotation matrix
    Eigen::Matrix3d C_b_n = computeRotationMatrix(state.attitude_quaternion);
    
    // Transform specific force to the local north east down frame
    Eigen::Vector3d specific_force_ned = C_b_n * imu_data.specific_force_mps2;
    Eigen::Vector3d gravity_ned(0.0, 0.0, 9.80665);
    Eigen::Vector3d acceleration_ecef = nedToEcef(
        specific_force_ned + gravity_ned,
        state.latitude_rad,
        state.longitude_rad);

    // Update velocity
    state.velocity_ecef_ms += acceleration_ecef * dt;
    
    // Update position
    state.position_ecef_m += state.velocity_ecef_ms * dt;
    
    // Update attitude
    Eigen::Vector3d angle_increment = imu_data.angular_rate_rps * dt;
    double angle = angle_increment.norm();
    
    if (angle > 1e-8) {
        Eigen::Quaterniond q_update(Eigen::AngleAxisd(angle, angle_increment / angle));
        state.attitude_quaternion = state.attitude_quaternion * q_update;
        state.attitude_quaternion.normalize();
    }
    
    // Convert to Euler angles
    Eigen::Matrix3d R = state.attitude_quaternion.toRotationMatrix();
    state.euler_angles_rad(0) = std::atan2(R(2,1), R(2,2));  // Roll
    state.euler_angles_rad(1) = -std::asin(R(2,0));          // Pitch
    state.euler_angles_rad(2) = std::atan2(R(1,0), R(0,0));  // Yaw
    
    // Update geodetic coordinates
    // (Would implement ECEF to geodetic conversion)
    
    // Update NED velocity
    state.velocity_ned_ms = ecefToNed(state.velocity_ecef_ms, 
                                     state.latitude_rad, 
                                     state.longitude_rad);
}

Eigen::Matrix3d INSMechanization::computeRotationMatrix(const Eigen::Quaterniond& q) {
    return q.toRotationMatrix();
}

Eigen::Vector3d INSMechanization::ecefToNed(const Eigen::Vector3d& ecef,
                                           double lat, double lon) {
    Eigen::Matrix3d R_en;
    double sin_lat = std::sin(lat);
    double cos_lat = std::cos(lat);
    double sin_lon = std::sin(lon);
    double cos_lon = std::cos(lon);
    
    R_en << -sin_lat*cos_lon, -sin_lat*sin_lon, cos_lat,
            -sin_lon,          cos_lon,          0,
            -cos_lat*cos_lon, -cos_lat*sin_lon, -sin_lat;
    
    return R_en * ecef;
}

Eigen::Vector3d INSMechanization::nedToEcef(const Eigen::Vector3d& ned,
                                           double lat, double lon) {
    Eigen::Matrix3d R_ne;
    double sin_lat = std::sin(lat);
    double cos_lat = std::cos(lat);
    double sin_lon = std::sin(lon);
    double cos_lon = std::cos(lon);
    
    R_ne << -sin_lat*cos_lon, -sin_lon, -cos_lat*cos_lon,
            -sin_lat*sin_lon,  cos_lon, -cos_lat*sin_lon,
             cos_lat,          0,       -sin_lat;
    
    return R_ne * ned;
}

double INSMechanization::earthRadius(double latitude) {
    double sin_lat = std::sin(latitude);
    double cos_lat = std::cos(latitude);
    
    double a = WGS84_A;
    double b = a * (1 - WGS84_F);
    
    double num = std::pow(a * a * cos_lat, 2) + std::pow(b * b * sin_lat, 2);
    double den = std::pow(a * cos_lat, 2) + std::pow(b * sin_lat, 2);
    
    return std::sqrt(num / den);
}

Eigen::Vector3d INSMechanization::earthRotationRate() {
    return Eigen::Vector3d(0, 0, WGS84_OMEGA);
}

Eigen::Vector3d INSMechanization::gravity(const Eigen::Vector3d& position_ecef) {
    // Simplified gravity model (would use full WGS84 gravity model)
    double r = position_ecef.norm();
    double g = 9.780318 * (1 + 0.0053024 * std::pow(position_ecef.z() / r, 2));
    
    return -g * position_ecef / r;
}

// GPS Measurement Predictor implementation
double GPSMeasurementPredictor::predictPseudorange(const Eigen::Vector3d& user_position_ecef,
                                                  const Eigen::Vector3d& satellite_position_ecef,
                                                  double receiver_clock_bias) {
    double geometric_range = (satellite_position_ecef - user_position_ecef).norm();
    double sagnac = sagnacCorrection(user_position_ecef, satellite_position_ecef);
    
    return geometric_range + receiver_clock_bias + sagnac;
}

double GPSMeasurementPredictor::predictPseudorangeRate(
    const Eigen::Vector3d& user_position_ecef,
    const Eigen::Vector3d& user_velocity_ecef,
    const Eigen::Vector3d& satellite_position_ecef,
    const Eigen::Vector3d& satellite_velocity_ecef,
    double receiver_clock_drift) {
    
    Eigen::Vector3d los = lineOfSightVector(user_position_ecef, satellite_position_ecef);
    Eigen::Vector3d relative_velocity = satellite_velocity_ecef - user_velocity_ecef;
    
    return los.dot(relative_velocity) + receiver_clock_drift;
}

Eigen::Vector3d GPSMeasurementPredictor::lineOfSightVector(
    const Eigen::Vector3d& user_position,
    const Eigen::Vector3d& satellite_position) {
    
    Eigen::Vector3d los = satellite_position - user_position;
    return los.normalized();
}

double GPSMeasurementPredictor::sagnacCorrection(const Eigen::Vector3d& user_position,
                                                const Eigen::Vector3d& satellite_position) {
    // Sagnac effect due to Earth rotation
    const double c = 299792458.0;  // Speed of light
    const double omega_e = INSMechanization::WGS84_OMEGA;
    
    double range = (satellite_position - user_position).norm();
    double travel_time = range / c;
    
    // Simplified Sagnac correction
    return omega_e / c * (satellite_position.x() * user_position.y() - 
                         satellite_position.y() * user_position.x());
}

// Integrity Monitor implementation
GPSINSIntegrityMonitor::IntegrityStatus GPSINSIntegrityMonitor::performIntegrityCheck(
    const GPSINSNavigationSolution& solution,
    const std::vector<GPSRawMeasurement>& measurements,
    const ErrorStateKalmanFilter& filter) {
    
    IntegrityStatus status;
    status.integrity_valid = true;
    status.num_excluded_satellites = 0;
    
    // Solution separation RAIM
    if (measurements.size() >= 6) {  // Need redundancy for RAIM
        // Would implement full solution separation algorithm
        // For now, use innovation test
        
        double chi_squared = filter.getInnovationChiSquared();
        int dof = measurements.size() * 2 - 17;  // Measurements - states
        
        // Chi-squared test (simplified)
        if (chi_squared > dof * 3.0) {
            status.integrity_valid = false;
        }
    }
    
    // Calculate protection levels (simplified)
    auto P = filter.getCovariance();
    double k_h = 6.0;  // Alert limit multiplier for 10^-7 probability
    double k_v = 5.33;
    
    status.horizontal_protection_level_m = k_h * std::sqrt(P(0,0) + P(1,1));
    status.vertical_protection_level_m = k_v * std::sqrt(P(2,2));
    
    // Time to alert (depends on filter convergence)
    status.time_to_alert_s = 6.0;  // RNP requirement
    
    return status;
}

bool GPSINSIntegrityMonitor::detectMeasurementFault(const Eigen::VectorXd& innovation,
                                                   const Eigen::MatrixXd& innovation_covariance) {
    // Normalized innovation squared
    double nis = innovation.transpose() * innovation_covariance.inverse() * innovation;
    
    // Chi-squared test
    int dof = innovation.size();
    double threshold = dof * 3.0;  // Would use proper chi-squared table
    
    return nis > threshold;
}

bool GPSINSIntegrityMonitor::detectIMUFault(const IMUData& imu_data,
                                           const GPSINSNavigationSolution& solution) {
    // Check for excessive rates
    if (imu_data.angular_rate_rps.norm() > 10.0) {  // 573 deg/s
        return true;
    }
    
    // Check for excessive accelerations
    if (imu_data.specific_force_mps2.norm() > 100.0) {  // ~10g
        return true;
    }
    
    // Check for sensor saturation
    if (imu_data.status_flags & 0x01) {  // Saturation flag
        return true;
    }
    
    return false;
}

} // namespace sensors
} // namespace autopilot
