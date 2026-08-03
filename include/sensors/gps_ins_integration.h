#ifndef GPS_INS_INTEGRATION_H
#define GPS_INS_INTEGRATION_H

#include "gps_sensor_interface.h"
#include "../sensor_interface.h"
#include <Eigen/Dense>
#include <deque>

namespace autopilot {
namespace sensors {

// Tightly-coupled GPS/INS integration states
enum class GPSINSIntegrationState {
    UNINITIALIZED = 0,
    COARSE_ALIGNMENT = 1,       // Initial alignment phase
    FINE_ALIGNMENT = 2,         // Fine alignment using GPS
    NAVIGATION = 3,             // Normal navigation mode
    GPS_OUTAGE = 4,             // INS-only navigation
    DEGRADED = 5,               // Partial GPS availability
    REACQUISITION = 6           // Reacquiring GPS after outage
};

// Integration filter type
enum class IntegrationFilterType {
    EXTENDED_KALMAN_FILTER = 0,     // Standard EKF
    UNSCENTED_KALMAN_FILTER = 1,    // UKF for better nonlinearity handling
    ERROR_STATE_KALMAN_FILTER = 2,  // Error-state formulation
    PARTICLE_FILTER = 3             // For highly nonlinear cases
};

// GPS measurement types for tight coupling
struct GPSRawMeasurement {
    uint8_t satellite_prn;          // Satellite ID
    double pseudorange_m;           // Raw pseudorange measurement
    double pseudorange_rate_ms;     // Doppler-derived range rate
    double carrier_phase_cycles;    // Carrier phase measurement
    double cnr_db_hz;              // Carrier-to-noise ratio
    
    // Measurement quality indicators
    bool cycle_slip_detected;       // Carrier phase cycle slip
    bool half_cycle_resolved;       // Half-cycle ambiguity resolved
    uint8_t lock_time_s;           // Continuous lock time
    
    // Corrections
    double ionosphere_correction_m; // Ionospheric delay correction
    double troposphere_correction_m;// Tropospheric delay correction
    double satellite_clock_correction_s; // Satellite clock error
    
    // Satellite position/velocity (ECEF)
    Eigen::Vector3d satellite_position_ecef_m;
    Eigen::Vector3d satellite_velocity_ecef_ms;
    
    // Measurement timestamp
    std::chrono::steady_clock::time_point timestamp;
};

// IMU data structure for integration
struct IMUData {
    Eigen::Vector3d specific_force_mps2;    // Accelerometer measurements
    Eigen::Vector3d angular_rate_rps;       // Gyroscope measurements
    
    // Temperature for compensation
    float temperature_c;
    
    // Quality indicators
    bool data_valid;
    uint32_t status_flags;
    
    // Timestamp
    std::chrono::steady_clock::time_point timestamp;
};

// Integrated navigation solution
struct GPSINSNavigationSolution {
    // Position (multiple representations)
    Eigen::Vector3d position_ecef_m;        // Earth-Centered Earth-Fixed
    double latitude_rad;                    // Geodetic latitude
    double longitude_rad;                   // Geodetic longitude
    double altitude_m;                      // Height above ellipsoid
    
    // Velocity
    Eigen::Vector3d velocity_ecef_ms;       // ECEF velocity
    Eigen::Vector3d velocity_ned_ms;        // North-East-Down velocity
    
    // Attitude
    Eigen::Quaterniond attitude_quaternion; // Body to navigation frame
    Eigen::Vector3d euler_angles_rad;       // Roll, pitch, yaw
    
    // Accelerations
    Eigen::Vector3d acceleration_ned_ms2;   // Linear acceleration in NED
    
    // Biases and scale factors
    Eigen::Vector3d gyro_bias_rps;         // Gyroscope bias
    Eigen::Vector3d accel_bias_ms2;        // Accelerometer bias
    Eigen::Vector3d gyro_scale_factor;     // Gyroscope scale factor error
    Eigen::Vector3d accel_scale_factor;    // Accelerometer scale factor error
    
    // GPS-specific states for tight coupling
    double receiver_clock_bias_m;           // GPS receiver clock bias
    double receiver_clock_drift_mps;        // GPS receiver clock drift
    std::vector<double> carrier_phase_ambiguities; // Integer ambiguities
    
    // Uncertainty (covariance diagonal elements)
    Eigen::Vector3d position_uncertainty_m;
    Eigen::Vector3d velocity_uncertainty_ms;
    Eigen::Vector3d attitude_uncertainty_rad;
    Eigen::Vector3d gyro_bias_uncertainty_rps;
    Eigen::Vector3d accel_bias_uncertainty_ms2;
    double clock_bias_uncertainty_m;
    double clock_drift_uncertainty_mps;
    
    // Solution quality
    GPSINSIntegrationState integration_state;
    uint8_t num_satellites_used;
    float gdop;                            // Geometric dilution of precision
    float innovation_chi_squared;          // Innovation test statistic
    bool solution_valid;
    
    // Timing
    std::chrono::steady_clock::time_point timestamp;
    double time_since_last_gps_s;          // Time since last GPS update
};

// Configuration for GPS/INS integration
struct GPSINSConfig {
    // Integration parameters
    IntegrationFilterType filter_type = IntegrationFilterType::ERROR_STATE_KALMAN_FILTER;
    GPSINSCouplingMode coupling_mode = GPSINSCouplingMode::TIGHT_COUPLING;
    
    // IMU parameters
    double imu_sample_rate_hz = 100.0;
    double gyro_noise_density_rps_sqrt_hz = 0.01 * M_PI / 180.0;  // 0.01 deg/s/sqrt(Hz)
    double gyro_bias_stability_rps = 1.0 * M_PI / 180.0 / 3600.0; // 1 deg/hr
    double accel_noise_density_ms2_sqrt_hz = 0.001;               // 1 mg/sqrt(Hz)
    double accel_bias_stability_ms2 = 0.1e-3 * 9.81;             // 0.1 mg
    
    // GPS parameters
    double pseudorange_sigma_m = 5.0;
    double pseudorange_rate_sigma_mps = 0.1;
    double carrier_phase_sigma_cycles = 0.01;
    
    // Initial alignment
    double initial_alignment_time_s = 30.0;
    double initial_position_uncertainty_m = 10.0;
    double initial_velocity_uncertainty_ms = 1.0;
    double initial_attitude_uncertainty_deg = 1.0;
    
    // Innovation thresholds
    double position_innovation_threshold_m = 30.0;
    double velocity_innovation_threshold_ms = 5.0;
    double max_gdop = 10.0;
    
    // DO-178C requirements
    static constexpr double MAX_POSITION_ERROR_M = 10.0;      // RNP 0.1 requirement
    static constexpr double MAX_VELOCITY_ERROR_MS = 1.0;
    static constexpr double MAX_ATTITUDE_ERROR_DEG = 0.5;
    static constexpr double MAX_PROCESSING_TIME_MS = 10.0;    // 100Hz requirement
};

// Main GPS/INS integration class
class GPSINSTightlyCoupledIntegration {
public:
    GPSINSTightlyCoupledIntegration(const GPSINSConfig& config);
    ~GPSINSTightlyCoupledIntegration();
    
    // Initialize the integration filter
    bool initialize(const Eigen::Vector3d& initial_position_ecef,
                   const Eigen::Vector3d& initial_velocity_ecef,
                   const Eigen::Quaterniond& initial_attitude);
    
    // Process IMU data (prediction step)
    bool processIMU(const IMUData& imu_data);
    
    // Process GPS measurements (update step)
    bool processGPSMeasurements(const std::vector<GPSRawMeasurement>& measurements,
                               const GPSData& gps_solution);
    
    // Get current navigation solution
    GPSINSNavigationSolution getNavigationSolution() const;
    
    // Get filter health and diagnostics
    bool isHealthy() const;
    float getFilterResidualRMS() const;
    Eigen::MatrixXd getStateCovariance() const;
    
    // Reset and recovery
    bool resetFilter();
    bool enterGPSOutageMode();
    bool exitGPSOutageMode();
    
    // Calibration and configuration
    bool updateIMUCalibration(const Eigen::Vector3d& gyro_bias,
                             const Eigen::Vector3d& accel_bias);
    bool setProcessNoise(double gyro_noise, double accel_noise);
    
private:
    class Implementation;
    std::unique_ptr<Implementation> pImpl;
};

// Error-State Kalman Filter for GPS/INS integration
class ErrorStateKalmanFilter {
public:
    // State vector: [position_error(3), velocity_error(3), attitude_error(3),
    //                gyro_bias(3), accel_bias(3), clock_bias, clock_drift]
    static constexpr int STATE_DIM = 17;
    static constexpr int MEASUREMENT_DIM_PER_SAT = 2;  // Pseudorange + pseudorange rate
    
    using StateVector = Eigen::Matrix<double, STATE_DIM, 1>;
    using StateCovariance = Eigen::Matrix<double, STATE_DIM, STATE_DIM>;
    
    ErrorStateKalmanFilter(const GPSINSConfig& config);
    
    // Prediction step using IMU data
    void predict(const IMUData& imu_data,
                 const GPSINSNavigationSolution& nominal_state,
                 double dt);
    
    // Update step using GPS measurements
    void update(const std::vector<GPSRawMeasurement>& measurements,
               const GPSINSNavigationSolution& nominal_state);
    
    // Get error state and covariance
    StateVector getErrorState() const { return error_state_; }
    StateCovariance getCovariance() const { return P_; }
    void setCovariance(const StateCovariance& covariance);
    
    // Apply error state correction to nominal state
    void correctNominalState(GPSINSNavigationSolution& nominal_state) const;
    
    // Reset error state after correction
    void resetErrorState();
    
    // Innovation monitoring
    double getInnovationChiSquared() const { return innovation_chi_squared_; }
    bool isInnovationConsistent() const;
    
private:
    GPSINSConfig config_;
    StateVector error_state_;
    StateCovariance P_;
    
    // Process noise matrices
    Eigen::MatrixXd Q_imu_;        // IMU process noise
    Eigen::Matrix2d R_gps_;        // GPS measurement noise per satellite
    
    // Innovation monitoring
    double innovation_chi_squared_;
    std::deque<double> innovation_history_;
    
    // Helper functions
    Eigen::Matrix3d skewSymmetric(const Eigen::Vector3d& v) const;
    void computeStateTransition(Eigen::MatrixXd& F, const IMUData& imu_data,
                               const GPSINSNavigationSolution& state, double dt);
    void computeMeasurementJacobian(Eigen::MatrixXd& H, 
                                   const std::vector<GPSRawMeasurement>& measurements,
                                   const GPSINSNavigationSolution& state);
    Eigen::VectorXd computeInnovation(const std::vector<GPSRawMeasurement>& measurements,
                                     const GPSINSNavigationSolution& state);
};

// INS mechanization equations
class INSMechanization {
public:
    // Update position, velocity, and attitude using IMU data
    static void mechanize(GPSINSNavigationSolution& state,
                         const IMUData& imu_data,
                         double dt);
    
    // Coordinate transformations
    static Eigen::Matrix3d computeRotationMatrix(const Eigen::Quaterniond& q);
    static Eigen::Vector3d ecefToNed(const Eigen::Vector3d& ecef,
                                     double lat, double lon);
    static Eigen::Vector3d nedToEcef(const Eigen::Vector3d& ned,
                                     double lat, double lon);
    
    // Earth model parameters
    static double earthRadius(double latitude);
    static Eigen::Vector3d earthRotationRate();
    static Eigen::Vector3d gravity(const Eigen::Vector3d& position_ecef);
    
    // WGS84 parameters
    static constexpr double WGS84_A = 6378137.0;           // Semi-major axis
    static constexpr double WGS84_F = 1.0 / 298.257223563; // Flattening
    static constexpr double WGS84_E2 = 2 * WGS84_F - WGS84_F * WGS84_F; // First eccentricity squared
    static constexpr double WGS84_OMEGA = 7.2921151467e-5; // Earth rotation rate (rad/s)
    
private:
    // Coriolis and transport rate calculations
    static Eigen::Vector3d transportRate(const Eigen::Vector3d& velocity_ned,
                                        double latitude, double height);
};

// GPS measurement prediction for tight coupling
class GPSMeasurementPredictor {
public:
    // Predict pseudorange from user position to satellite
    static double predictPseudorange(const Eigen::Vector3d& user_position_ecef,
                                    const Eigen::Vector3d& satellite_position_ecef,
                                    double receiver_clock_bias);
    
    // Predict pseudorange rate (Doppler)
    static double predictPseudorangeRate(const Eigen::Vector3d& user_position_ecef,
                                        const Eigen::Vector3d& user_velocity_ecef,
                                        const Eigen::Vector3d& satellite_position_ecef,
                                        const Eigen::Vector3d& satellite_velocity_ecef,
                                        double receiver_clock_drift);
    
    // Compute line-of-sight unit vector
    static Eigen::Vector3d lineOfSightVector(const Eigen::Vector3d& user_position,
                                            const Eigen::Vector3d& satellite_position);
    
    // Sagnac effect correction for Earth rotation
    static double sagnacCorrection(const Eigen::Vector3d& user_position,
                                  const Eigen::Vector3d& satellite_position);
};

// Integrity monitoring for integrated solution
class GPSINSIntegrityMonitor {
public:
    struct IntegrityStatus {
        bool integrity_valid;
        double horizontal_protection_level_m;
        double vertical_protection_level_m;
        double time_to_alert_s;
        uint8_t num_excluded_satellites;
        std::vector<uint8_t> excluded_satellite_prns;
    };
    
    // Perform solution separation RAIM
    static IntegrityStatus performIntegrityCheck(
        const GPSINSNavigationSolution& solution,
        const std::vector<GPSRawMeasurement>& measurements,
        const ErrorStateKalmanFilter& filter);
    
    // Innovation-based fault detection
    static bool detectMeasurementFault(const Eigen::VectorXd& innovation,
                                      const Eigen::MatrixXd& innovation_covariance);
    
    // IMU fault detection
    static bool detectIMUFault(const IMUData& imu_data,
                              const GPSINSNavigationSolution& solution);
};

} // namespace sensors
} // namespace autopilot

#endif // GPS_INS_INTEGRATION_H
