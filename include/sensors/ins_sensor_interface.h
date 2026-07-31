#ifndef INS_SENSOR_INTERFACE_H
#define INS_SENSOR_INTERFACE_H

#include "../sensor_interface.h"
#include <Eigen/Dense>
#include <array>
#include <chrono>

namespace autopilot {
namespace sensors {

// INS sensor types
enum class INSSensorType {
    RING_LASER_GYRO = 0,        // RLG - highest accuracy
    FIBER_OPTIC_GYRO = 1,       // FOG - high accuracy
    MEMS_SENSOR = 2,            // MEMS - lower accuracy, low cost
    HEMISPHERICAL_RESONATOR = 3 // HRG - high reliability
};

// INS alignment states
enum class INSAlignmentState {
    UNALIGNED = 0,
    COARSE_ALIGNMENT = 1,       // Initial coarse alignment
    FINE_ALIGNMENT = 2,         // Fine alignment in progress
    ALIGNED = 3,                // Fully aligned and ready
    ALIGNMENT_FAILED = 4        // Alignment failed
};

// INS operational modes
enum class INSOperationMode {
    NORMAL = 0,                 // Normal operation
    DEGRADED = 1,               // Degraded accuracy
    AIDED_ONLY = 2,             // GPS/other aiding only
    FREE_INERTIAL = 3,          // Pure inertial navigation
    ATTITUDE_ONLY = 4,          // Attitude reference only
    MAINTENANCE = 5             // Maintenance/calibration mode
};

// INS calibration parameters
struct INSCalibration {
    // Gyroscope calibration
    Eigen::Matrix3d gyro_misalignment;      // Misalignment matrix
    Eigen::Vector3d gyro_bias;              // Bias (rad/s)
    Eigen::Vector3d gyro_scale_factor;      // Scale factor error
    Eigen::Matrix3d gyro_g_sensitivity;     // G-sensitivity matrix

    // Accelerometer calibration
    Eigen::Matrix3d accel_misalignment;     // Misalignment matrix
    Eigen::Vector3d accel_bias;             // Bias (m/s²)
    Eigen::Vector3d accel_scale_factor;     // Scale factor error
    Eigen::Matrix3d accel_nonlinearity;     // Nonlinearity coefficients

    // Temperature compensation
    struct TemperatureCompensation {
        float reference_temp_c = 25.0;
        Eigen::Vector3d gyro_temp_bias_coeff;       // rad/s/°C
        Eigen::Vector3d gyro_temp_scale_coeff;      // ppm/°C
        Eigen::Vector3d accel_temp_bias_coeff;      // m/s²/°C
        Eigen::Vector3d accel_temp_scale_coeff;     // ppm/°C
    } temp_compensation;

    // Calibration validity
    std::chrono::system_clock::time_point calibration_date;
    float calibration_temperature_c;
    bool is_valid;
    uint32_t calibration_checksum;
};

// Raw IMU measurements
struct RawIMUMeasurement {
    // Raw sensor counts
    std::array<int32_t, 3> gyro_counts;     // Gyro ADC counts
    std::array<int32_t, 3> accel_counts;    // Accel ADC counts

    // Converted values (before calibration)
    Eigen::Vector3d angular_rate_raw;       // rad/s
    Eigen::Vector3d specific_force_raw;     // m/s²

    // Sensor temperatures
    float gyro_temp_c[3];                   // Individual gyro temps
    float accel_temp_c[3];                  // Individual accel temps
    float imu_board_temp_c;                 // Board temperature

    // Status and quality
    uint32_t status_flags;                  // Sensor status bits
    uint8_t data_quality;                   // 0-100 quality metric
    bool data_valid;

    // Timing
    std::chrono::steady_clock::time_point timestamp;
    uint64_t imu_time_count;                // Internal IMU time counter
};

// Compensated IMU output
struct CompensatedIMUData {
    // Calibrated measurements
    Eigen::Vector3d angular_rate_rps;       // Compensated angular rate
    Eigen::Vector3d specific_force_mps2;    // Compensated specific force

    // Delta angles and velocities (for coning/sculling)
    Eigen::Vector3d delta_angle_rad;        // Integrated angle change
    Eigen::Vector3d delta_velocity_mps;     // Integrated velocity change
    double delta_time_s;                    // Integration interval

    // Compensation status
    bool gyro_compensation_applied;
    bool accel_compensation_applied;
    bool coning_correction_applied;
    bool sculling_correction_applied;

    // Quality metrics
    float gyro_noise_estimate_rps;          // Current noise estimate
    float accel_noise_estimate_mps2;        // Current noise estimate
    float temperature_stability;            // 0-1 stability metric

    // Timing
    std::chrono::steady_clock::time_point timestamp;
};

// INS navigation solution
struct INSNavigationState {
    // Position
    Eigen::Vector3d position_ecef_m;        // ECEF position
    double latitude_rad;
    double longitude_rad;
    double altitude_msl_m;

    // Velocity
    Eigen::Vector3d velocity_ecef_mps;      // ECEF velocity
    Eigen::Vector3d velocity_ned_mps;       // NED velocity

    // Attitude
    Eigen::Quaterniond attitude_quaternion; // Body to navigation
    double roll_rad;
    double pitch_rad;
    double heading_rad;                     // True heading

    // Angular rates
    Eigen::Vector3d body_rates_rps;         // Body angular rates
    Eigen::Vector3d earth_rates_rps;        // Earth rate in body

    // Accelerations
    Eigen::Vector3d linear_accel_body_mps2; // Body accelerations
    Eigen::Vector3d linear_accel_ned_mps2;  // NED accelerations

    // Navigation quality
    INSAlignmentState alignment_state;
    INSOperationMode operation_mode;
    float position_accuracy_m;              // CEP position accuracy
    float velocity_accuracy_mps;            // 1-sigma velocity accuracy
    float heading_accuracy_rad;             // 1-sigma heading accuracy
    float attitude_accuracy_rad;            // 1-sigma attitude accuracy

    // Time since last update
    double time_since_last_gps_s;
    double navigation_time_s;               // Total nav time

    // Validity and status
    bool position_valid;
    bool velocity_valid;
    bool attitude_valid;
    uint32_t status_flags;

    std::chrono::steady_clock::time_point timestamp;
};

// INS performance monitoring
struct INSPerformanceMetrics {
    // Allan variance parameters (from factory cal)
    double gyro_angle_random_walk;          // rad/√s
    double gyro_bias_instability;           // rad/s
    double accel_velocity_random_walk;      // m/s/√s
    double accel_bias_instability;          // m/s²

    // Real-time performance
    double current_gyro_noise_rms;          // rad/s
    double current_accel_noise_rms;         // m/s²
    double gyro_bias_drift_rate;            // rad/s/hr
    double accel_bias_drift_rate;           // m/s²/hr

    // Alignment performance
    double alignment_time_s;
    double alignment_accuracy_rad;
    uint32_t alignment_attempts;
    uint32_t alignment_failures;

    // Navigation performance
    double position_drift_rate_m_per_hr;    // Free inertial drift
    double heading_drift_rate_deg_per_hr;   // Heading drift

    // System health
    float sensor_health_score;              // 0-100 health metric
    uint32_t total_operating_hours;
    uint32_t power_cycles;

    std::chrono::steady_clock::time_point last_calibration;
};

// Main INS sensor interface
class INSSensor : public ap::InertialSensor {
public:
    INSSensor(const std::string& name, INSSensorType type)
        : name_(name), sensor_type_(type) {}
    virtual ~INSSensor() = default;

    // From Sensor base class
    std::string getName() const override { return name_; }

    // From InertialSensor
    ap::Attitude getAttitude() const override;
    void getAngularRates(ap::DegreesPerSecond& pitch_rate,
                        ap::DegreesPerSecond& roll_rate,
                        ap::DegreesPerSecond& yaw_rate) const override;
    void getAccelerations(double& nx, double& ny, double& nz) const override;

    // INS-specific interfaces

    // Raw data access
    virtual RawIMUMeasurement getRawMeasurement() const = 0;
    virtual CompensatedIMUData getCompensatedData() const = 0;

    // Navigation solution
    virtual INSNavigationState getNavigationState() const = 0;
    virtual bool updateNavigationState(const INSNavigationState& external_update) = 0;

    // Calibration
    virtual bool loadCalibration(const INSCalibration& calibration) = 0;
    virtual bool saveCalibration(INSCalibration& calibration) const = 0;
    virtual bool performFieldCalibration() = 0;

    // Alignment
    virtual bool startAlignment(bool use_gps_aiding = true) = 0;
    virtual bool isAligned() const = 0;
    virtual INSAlignmentState getAlignmentState() const = 0;
    virtual float getAlignmentProgress() const = 0; // 0-100%

    // Configuration
    virtual bool setOperationMode(INSOperationMode mode) = 0;
    virtual INSOperationMode getOperationMode() const = 0;
    virtual bool configureBandwidth(float gyro_bw_hz, float accel_bw_hz) = 0;

    // Performance monitoring
    virtual INSPerformanceMetrics getPerformanceMetrics() const = 0;
    virtual bool runPerformanceTest() = 0;

    // Built-in test
    virtual bool performBuiltInTest() = 0;
    virtual bool performContinuousBuiltInTest() = 0;
    virtual uint32_t getBuiltInTestResults() const = 0;

    // Temperature compensation
    virtual bool enableTemperatureCompensation(bool enable) = 0;
    virtual float getCurrentTemperature() const = 0;

    // Data logging
    virtual bool startDataLogging(const std::string& filename) = 0;
    virtual bool stopDataLogging() = 0;

    // Sensor type
    INSSensorType getSensorType() const { return sensor_type_; }

protected:
    std::string name_;
    INSSensorType sensor_type_;
    mutable std::mutex data_mutex_;

    // Current state
    INSNavigationState current_state_;
    CompensatedIMUData current_imu_data_;
    RawIMUMeasurement current_raw_data_;
};

// High-grade INS implementation (RLG/FOG based)
class HighGradeINS : public INSSensor {
public:
    HighGradeINS(const std::string& name, INSSensorType type);
    ~HighGradeINS();

    // Implement all virtual functions
    ap::StatusCode initialize() override;
    ap::StatusCode read() override;
    bool isValid() const override;
    std::chrono::steady_clock::time_point getLastUpdateTime() const override;

    // INS-specific implementations
    RawIMUMeasurement getRawMeasurement() const override;
    CompensatedIMUData getCompensatedData() const override;
    INSNavigationState getNavigationState() const override;
    bool updateNavigationState(const INSNavigationState& external_update) override;

    // Calibration
    bool loadCalibration(const INSCalibration& calibration) override;
    bool saveCalibration(INSCalibration& calibration) const override;
    bool performFieldCalibration() override;

    // Alignment
    bool startAlignment(bool use_gps_aiding = true) override;
    bool isAligned() const override;
    INSAlignmentState getAlignmentState() const override;
    float getAlignmentProgress() const override;

    // Configuration
    bool setOperationMode(INSOperationMode mode) override;
    INSOperationMode getOperationMode() const override;
    bool configureBandwidth(float gyro_bw_hz, float accel_bw_hz) override;

    // Performance monitoring
    INSPerformanceMetrics getPerformanceMetrics() const override;
    bool runPerformanceTest() override;

    // Built in test
    bool performBuiltInTest() override;
    bool performContinuousBuiltInTest() override;
    uint32_t getBuiltInTestResults() const override;

    // Temperature compensation
    bool enableTemperatureCompensation(bool enable) override;
    float getCurrentTemperature() const override;

    // Additional high grade features
    bool enablePrecisionMode(bool enable);
    bool performGyroCompassing();
    bool performMultiPositionAlignment();

    // Data logging
    bool startDataLogging(const std::string& filename) override;
    bool stopDataLogging() override;

    // DO-178C timing requirements
    static constexpr double MAX_IMU_LATENCY_MS = 5.0;      // 5ms max latency
    static constexpr double MIN_IMU_RATE_HZ = 100.0;       // 100Hz minimum
    static constexpr double MAX_ALIGNMENT_TIME_S = 300.0;  // 5 min max align

private:
    class Implementation;
    std::unique_ptr<Implementation> pImpl;
};

// MEMS INS implementation (lower grade)
class MEMSINS : public INSSensor {
public:
    MEMSINS(const std::string& name);
    ~MEMSINS();

    // Implement all virtual functions
    ap::StatusCode initialize() override;
    ap::StatusCode read() override;
    bool isValid() const override;
    std::chrono::steady_clock::time_point getLastUpdateTime() const override;

    // MEMS-specific features
    bool enableVibratorCompensation(bool enable);
    bool performThermalCalibration();
    bool setLowPowerMode(bool enable);

    // DO-178C requirements for MEMS
    static constexpr double MAX_MEMS_DRIFT_RATE_DPS = 10.0;  // 10°/s max drift
    static constexpr double MAX_MEMS_BIAS_MGS = 50.0;        // 50mg max bias

private:
    class Implementation;
    std::unique_ptr<Implementation> pImpl;
};

// INS redundancy manager
class INSRedundancyManager {
public:
    struct RedundancyConfiguration {
        uint8_t num_ins_units;              // Number of INS units
        bool enable_voting;                 // Enable voting logic
        bool enable_blending;               // Enable solution blending
        float max_attitude_diff_deg;        // Max diff for valid comparison
        float max_position_diff_m;          // Max diff for valid comparison
        float max_velocity_diff_mps;        // Max diff for valid comparison
    };

    struct RedundancyStatus {
        uint8_t num_valid_units;
        uint8_t primary_unit;
        bool redundancy_available;
        bool disagreement_detected;
        float max_attitude_deviation_deg;
        float max_position_deviation_m;
        float max_velocity_deviation_mps;
    };

    // Process redundant INS measurements
    static INSNavigationState processRedundantINS(
        const std::vector<INSNavigationState>& ins_states,
        const RedundancyConfiguration& config,
        RedundancyStatus& status);

    // INS comparison and validation
    static bool compareINSStates(const INSNavigationState& ins1,
                                 const INSNavigationState& ins2,
                                 float& attitude_diff_deg,
                                 float& position_diff_m,
                                 float& velocity_diff_mps);

    // Select best INS based on health metrics
    static uint8_t selectBestINS(const std::vector<INSSensor*>& ins_units);

    // Blend multiple INS solutions
    static INSNavigationState blendINSSolutions(
        const std::vector<INSNavigationState>& ins_states,
        const std::vector<float>& weights);
};

} // namespace sensors
} // namespace autopilot

#endif // INS_SENSOR_INTERFACE_H