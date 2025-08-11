#ifndef AOA_SENSOR_CALIBRATION_H
#define AOA_SENSOR_CALIBRATION_H

#include "../sensor_interface.h"
#include <Eigen/Dense>
#include <deque>
#include <chrono>

namespace autopilot {
namespace sensors {

// AoA sensor types
enum class AoASensorType {
    VANE_TYPE = 0,          // Traditional mechanical vane
    PRESSURE_DIFFERENTIAL = 1, // Differential pressure based
    NULLING_TYPE = 2,       // Self-nulling vane
    SMART_PROBE = 3         // Multi-hole smart probe
};

// AoA calibration methods
enum class AoACalibrationMethod {
    GROUND_CALIBRATION = 0,  // Static ground calibration
    IN_FLIGHT_GPS = 1,       // GPS-aided in-flight calibration
    IN_FLIGHT_PITOT = 2,     // Pitot-static aided calibration
    WIND_TUNNEL = 3,         // Wind tunnel calibration data
    NEURAL_NETWORK = 4       // Adaptive neural network calibration
};

// AoA sensor failure modes
enum class AoASensorFailure {
    NONE = 0,
    VANE_STUCK = 1,         // Mechanical vane stuck
    ICING = 2,              // Ice accumulation on vane
    BEARING_WEAR = 3,       // Excessive bearing friction
    ELECTRICAL_FAULT = 4,   // Potentiometer/RVDT failure
    CALIBRATION_DRIFT = 5,  // Calibration out of tolerance
    ASYMMETRIC_FLOW = 6,    // Sideslip-induced error
    VIBRATION_EXCESSIVE = 7, // Structural vibration
    HEATER_FAILURE = 8      // Anti-ice heater fault
};

// Individual AoA sensor data
struct AoASensorData {
    uint8_t sensor_id;              // Sensor identifier
    AoASensorType sensor_type;      // Type of sensor
    
    // Raw measurements
    float vane_angle_deg;           // Raw vane angle
    float electrical_output_v;      // Voltage/current output
    float temperature_c;            // Sensor temperature
    
    // Calibrated values
    float calibrated_aoa_deg;       // Calibrated angle of attack
    float indicated_aoa_deg;        // Indicated AoA (after filtering)
    float aoa_rate_deg_s;           // Rate of change
    
    // Quality metrics
    float signal_quality;           // 0-1 quality indicator
    float noise_level_deg;          // Measured noise level
    bool data_valid;                // Overall validity flag
    AoASensorFailure failure_mode;  // Detected failure
    
    // Heater status
    bool heater_enabled;
    float heater_current_a;
    bool heater_fault;
    
    // Timestamp
    std::chrono::steady_clock::time_point timestamp;
};

// AoA calibration data structure
struct AoACalibrationData {
    // Polynomial calibration coefficients
    std::vector<double> polynomial_coefficients;  // a0 + a1*x + a2*x^2 + ...
    
    // Lookup table calibration
    struct CalibrationPoint {
        float raw_angle_deg;
        float true_aoa_deg;
        float airspeed_kts;     // For speed-dependent calibration
        float altitude_ft;      // For altitude-dependent calibration
    };
    std::vector<CalibrationPoint> calibration_table;
    
    // Temperature compensation
    float temperature_coefficient_deg_per_c;
    float reference_temperature_c;
    
    // Installation corrections
    float installation_offset_deg;      // Zero offset
    float upwash_correction_factor;     // Local flow field correction
    float sideslip_coupling_factor;     // Beta coupling effect
    
    // Neural network weights (if applicable)
    Eigen::MatrixXd nn_weights_hidden;
    Eigen::MatrixXd nn_weights_output;
    Eigen::VectorXd nn_bias_hidden;
    Eigen::VectorXd nn_bias_output;
    
    // Calibration metadata
    AoACalibrationMethod calibration_method;
    std::chrono::system_clock::time_point calibration_date;
    float calibration_airspeed_range_kts[2];  // Min/max airspeed
    float calibration_altitude_range_ft[2];   // Min/max altitude
    uint32_t calibration_points_count;
    float calibration_residual_rms_deg;
};

// Runtime calibration state
struct AoACalibrationState {
    // Kalman filter states for bias estimation
    double bias_estimate_deg;
    double bias_variance;
    double scale_factor_estimate;
    double scale_factor_variance;
    
    // Calibration history
    std::deque<std::pair<float, float>> calibration_history;  // (raw, reference)
    size_t max_history_size = 1000;
    
    // Calibration quality metrics
    float current_calibration_error_deg;
    float calibration_confidence;  // 0-1
    bool calibration_converged;
    uint32_t calibration_update_count;
    
    // Environmental conditions during calibration
    float ambient_temperature_c;
    float ambient_pressure_pa;
};

// AoA sensor with runtime calibration
class CalibratedAoASensor : public Sensor {
public:
    CalibratedAoASensor(uint8_t sensor_id, AoASensorType type);
    virtual ~CalibratedAoASensor() = default;
    
    // Sensor interface implementation
    bool initialize() override;
    bool read(SensorData& data) override;
    bool isValid() const override;
    
    // Calibration methods
    bool loadCalibration(const AoACalibrationData& calibration);
    bool performGroundCalibration(const std::vector<std::pair<float, float>>& reference_points);
    bool updateRuntimeCalibration(float reference_aoa_deg, float airspeed_kts, float altitude_ft);
    
    // Get calibration state
    AoACalibrationState getCalibrationState() const { return calibration_state_; }
    AoACalibrationData getCalibrationData() const { return calibration_data_; }
    
    // Sensor-specific methods
    AoASensorData getSensorData() const { return current_data_; }
    bool enableHeater(bool enable);
    bool performSelfTest();
    
    // Fault injection for testing
    void injectFault(AoASensorFailure fault) { injected_fault_ = fault; }
    void clearFault() { injected_fault_ = AoASensorFailure::NONE; }
    
protected:
    // Apply calibration to raw measurement
    float applyCalibration(float raw_angle_deg, float temperature_c,
                          float airspeed_kts, float altitude_ft);
    
    // Detect sensor failures
    AoASensorFailure detectFailure();
    
    // Filter noisy measurements
    float filterMeasurement(float raw_value);
    
private:
    uint8_t sensor_id_;
    AoASensorType sensor_type_;
    AoASensorData current_data_;
    AoACalibrationData calibration_data_;
    AoACalibrationState calibration_state_;
    
    // Filtering
    std::deque<float> measurement_buffer_;
    size_t filter_window_size_ = 5;
    
    // Fault detection
    AoASensorFailure injected_fault_ = AoASensorFailure::NONE;
    uint32_t stuck_counter_ = 0;
    float last_valid_angle_ = 0.0f;
    
    // Performance metrics
    std::chrono::steady_clock::time_point last_update_time_;
    uint32_t total_updates_ = 0;
    uint32_t failed_updates_ = 0;
};

// Advanced AoA calibration algorithms
class AoACalibrationAlgorithms {
public:
    // Polynomial fitting using least squares
    static bool fitPolynomial(const std::vector<std::pair<float, float>>& data_points,
                             std::vector<double>& coefficients,
                             int polynomial_order = 3);
    
    // Speed and altitude dependent calibration
    static bool fit3DCalibration(
        const std::vector<std::tuple<float, float, float, float>>& data_points,  // raw, true, speed, alt
        AoACalibrationData& calibration);
    
    // Neural network training for adaptive calibration
    static bool trainNeuralNetwork(
        const std::vector<std::vector<float>>& inputs,   // [raw_angle, temp, speed, alt]
        const std::vector<float>& targets,               // true AoA
        AoACalibrationData& calibration);
    
    // In-flight calibration using GPS data
    static bool performGPSAidedCalibration(
        const std::vector<AoASensorData>& aoa_history,
        const std::vector<GPSINSNavigationSolution>& gps_history,
        const std::vector<AirDataMeasurements>& airdata_history,
        AoACalibrationData& calibration);
    
    // Upwash correction estimation
    static float estimateUpwashCorrection(float indicated_aoa_deg,
                                         float airspeed_kts,
                                         float flap_position_deg);
    
    // Temperature compensation
    static float computeTemperatureCompensation(float temperature_c,
                                               float reference_temp_c,
                                               float temp_coefficient);
};

// Runtime calibration manager for multiple AoA sensors
class AoARuntimeCalibrationManager {
public:
    struct CalibrationConfig {
        bool enable_runtime_calibration = true;
        bool enable_gps_aided_calibration = true;
        float max_calibration_adjustment_deg = 2.0;
        float calibration_convergence_threshold_deg = 0.1;
        uint32_t min_calibration_samples = 100;
        float outlier_threshold_deg = 5.0;
    };
    
    AoARuntimeCalibrationManager(const CalibrationConfig& config);
    
    // Add sensor to be managed
    void addSensor(std::shared_ptr<CalibratedAoASensor> sensor);
    
    // Update calibration with reference data
    void updateCalibration(const GPSINSNavigationSolution& gps_ins,
                          const AirDataMeasurements& air_data,
                          float wind_speed_ms = 0,
                          float wind_direction_deg = 0);
    
    // Cross-check multiple sensors
    bool performCrossCalibration();
    
    // Get calibration quality metrics
    struct CalibrationQuality {
        float overall_quality;  // 0-1
        float bias_stability_deg;
        float scale_factor_stability;
        uint32_t samples_collected;
        float time_since_last_update_s;
        bool calibration_recommended;
    };
    CalibrationQuality getCalibrationQuality() const;
    
    // Save/load calibration to persistent storage
    bool saveCalibration(const std::string& filename);
    bool loadCalibration(const std::string& filename);
    
private:
    CalibrationConfig config_;
    std::vector<std::shared_ptr<CalibratedAoASensor>> sensors_;
    
    // Reference AoA calculation from GPS/INS
    float calculateReferenceAoA(const GPSINSNavigationSolution& gps_ins,
                               const AirDataMeasurements& air_data,
                               float wind_speed_ms,
                               float wind_direction_deg);
    
    // Outlier detection
    bool isOutlier(float measured_aoa, float reference_aoa);
    
    // Calibration history for quality assessment
    struct CalibrationSample {
        std::chrono::steady_clock::time_point timestamp;
        float measured_aoa_deg;
        float reference_aoa_deg;
        float airspeed_kts;
        float altitude_ft;
        float weight;  // Sample weight based on conditions
    };
    std::deque<CalibrationSample> calibration_history_;
    
    // Statistics
    uint32_t total_updates_ = 0;
    uint32_t successful_updates_ = 0;
    uint32_t outliers_rejected_ = 0;
};

// Kalman filter for AoA sensor bias estimation
class AoABiasEstimator {
public:
    AoABiasEstimator();
    
    // Update filter with measurement and reference
    void update(float measured_aoa_deg, float reference_aoa_deg, double dt);
    
    // Get current estimates
    double getBiasEstimate() const { return state_(0); }
    double getScaleFactorEstimate() const { return state_(1); }
    double getBiasVariance() const { return P_(0, 0); }
    double getScaleFactorVariance() const { return P_(1, 1); }
    
    // Reset filter
    void reset();
    
    // Check convergence
    bool isConverged(double bias_threshold = 0.1, double scale_threshold = 0.01) const;
    
private:
    // State: [bias, scale_factor]
    Eigen::Vector2d state_;
    Eigen::Matrix2d P_;  // Covariance
    
    // Process and measurement noise
    Eigen::Matrix2d Q_;  // Process noise
    double R_;           // Measurement noise
    
    // Innovation monitoring
    double innovation_;
    double innovation_variance_;
    std::deque<double> innovation_history_;
};

} // namespace sensors
} // namespace autopilot

#endif // AOA_SENSOR_CALIBRATION_H