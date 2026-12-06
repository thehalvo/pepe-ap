#ifndef DATA_FUSION_H
#define DATA_FUSION_H

#include "ap_types.h"
#include "aircraft_state_publisher.h"
#include "sensor_accuracy_validation.h"
#include "time_synchronization.h"
#include <array>
#include <chrono>
#include <cstddef>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <vector>
#include <Eigen/Dense>

namespace ap {

/**
 * @brief Interface for a data fusion filter
 * 
 * DAL: B (hazardous failure condition)
 */
class DataFusionFilter {
public:
    virtual ~DataFusionFilter() = default;
    
    /**
     * @brief Initialize the filter
     * @return Status code indicating success or failure
     */
    virtual StatusCode initialize() = 0;
    
    /**
     * @brief Reset the filter state
     */
    virtual void reset() = 0;
    
    /**
     * @brief Update the filter with new sensor data
     * @param sensor_data New sensor data
     * @return Status code indicating success or failure
     */
    virtual StatusCode update(const SensorData& sensor_data) = 0;
    
    /**
     * @brief Get the filtered aircraft state
     * @return Filtered aircraft state
     */
    virtual AircraftState getFilteredState() const = 0;
    
    /**
     * @brief Check if the filter is valid
     * @return true if the filter is valid, false otherwise
     */
    virtual bool isValid() const = 0;

    virtual double getFusionWeight() const { return 1.0; }
};

/**
 * @brief Advanced Kalman filter for sensor data fusion
 * 
 * This implementation meets DO-178C DAL B requirements with:
 * - Full matrix-based EKF for attitude and position estimation
 * - Sensor validation and fault detection (200ms requirement)
 * - Timing constraints (40Hz update rate, <50ms latency)
 * - Redundancy management and data quality assessment
 * 
 * State vector: [position(3), velocity(3), attitude_q(4), bias_gyro(3), bias_accel(3)]
 * Total: 16 states
 * 
 * DAL: B (hazardous failure condition)
 */
class KalmanFilter : public DataFusionFilter {
public:
    static constexpr int STATE_SIZE = 16;
    static constexpr int MEASUREMENT_SIZE = 19;
    static constexpr double MAX_UPDATE_INTERVAL = 0.1; // 100ms max between updates
    static constexpr double MIN_UPDATE_INTERVAL = 0.001; // 1ms min between updates
    static constexpr double FAULT_DETECTION_THRESHOLD = 3.0; // 3-sigma fault detection
    
    KalmanFilter();
    ~KalmanFilter() override = default;
    
    StatusCode initialize() override;
    void reset() override;
    StatusCode update(const SensorData& sensor_data) override;
    AircraftState getFilteredState() const override;
    bool isValid() const override;
    
    /**
     * @brief Set process noise covariance matrix
     * @param Q Process noise covariance matrix (16x16)
     */
    void setProcessNoiseMatrix(const Eigen::MatrixXd& Q);
    
    /**
     * @brief Set measurement noise covariance matrix
     * @param R Measurement noise covariance matrix (19x19)
     */
    void setMeasurementNoiseMatrix(const Eigen::MatrixXd& R);
    
    /**
     * @brief Enable or disable dynamic parameter adjustment
     * @param enable True to enable dynamic adjustment, false to use static parameters
     */
    void enableDynamicParameterAdjustment(bool enable);
    
    /**
     * @brief Set dynamic adjustment configuration parameters
     * @param config Configuration for dynamic parameter adjustment
     */
    struct DynamicAdjustmentConfig {
        double turbulence_threshold;          // G-force threshold to detect turbulence (default: 0.3g)
        double high_dynamics_threshold;       // Angular rate threshold for high dynamics (default: 20 deg/s)
        double sensor_quality_threshold;      // Innovation threshold for sensor quality assessment (default: 2.0)
        double noise_scale_factor_min;        // Minimum noise scaling factor (default: 0.5)
        double noise_scale_factor_max;        // Maximum noise scaling factor (default: 5.0)
        double adaptation_rate;               // Rate of parameter adaptation (default: 0.1)
        bool enable_flight_phase_adaptation;  // Enable flight phase specific tuning
        bool enable_sensor_quality_adaptation; // Enable sensor quality based tuning
        bool enable_environmental_adaptation; // Enable environmental condition based tuning

        // Temperature dependent covariance tuning per DR-SIF-01
        bool enable_temperature_adaptation;   // Enable temperature based covariance tuning
        double nominal_temperature_c;         // Nominal operating temperature in Celsius (default: 15.0)
        double cold_threshold_c;              // Temperature below which cold adjustment applies (default: -30.0)
        double hot_threshold_c;               // Temperature above which hot adjustment applies (default: 40.0)
        double icing_min_temp_c;              // Minimum icing temperature (default: -10.0)
        double icing_max_temp_c;              // Maximum icing temperature (default: 2.0)
        double temperature_noise_scale_per_10c; // Noise scale factor per 10C deviation from nominal (default: 0.05)
        double icing_condition_noise_scale;   // Additional noise scale for icing conditions (default: 1.5)
        double temperature_rate_threshold_c_per_min; // Temperature rate change threshold (default: 5.0)

        // AoA and sideslip aerodynamic coupling per DR-SIF-01
        // Real aerodynamic coupling where sideslip influences AoA measurement
        bool enable_aoa_sideslip_coupling;    // Enable aerodynamic coupling model (default: true)
        double aoa_sideslip_coupling_k;       // Coupling coefficient: alpha_measured = alpha_true + k * beta (default: 0.15)
        double sideslip_aoa_coupling_k;       // Coupling coefficient: beta_measured = beta_true + k * alpha (default: 0.05)
        double coupling_airspeed_scale;       // Airspeed scaling factor for coupling (default: 1.0 at 150 kts reference)
        double coupling_reference_airspeed;   // Reference airspeed for coupling scaling in knots (default: 150.0)
        double aoa_sideslip_covariance;       // Cross covariance between AoA and sideslip measurements in rad squared (default: 0.002)
        double coupling_high_aoa_threshold;   // AoA threshold above which coupling increases in degrees (default: 12.0)
        double coupling_high_aoa_scale;       // Scale factor for coupling at high AoA (default: 1.5)
    };
    
    void setDynamicAdjustmentConfig(const DynamicAdjustmentConfig& config);
    
    /**
     * @brief Get current dynamic adjustment status and metrics
     * @return Current adjustment status and applied scaling factors
     */
    struct DynamicAdjustmentMetrics {
        bool dynamic_adjustment_active;
        FlightPhase current_flight_phase;
        EnvironmentalCondition current_environment;
        double process_noise_scale_factor;
        double measurement_noise_scale_factor;
        double sensor_quality_factor;
        int parameter_adjustments_count;
        std::chrono::steady_clock::time_point last_adjustment_time;

        // Temperature dependent metrics per DR-SIF-01
        double current_temperature_c;              // Current outside air temperature
        double temperature_noise_scale_factor;     // Temperature based noise scaling
        double temperature_rate_c_per_min;         // Rate of temperature change
        bool icing_conditions_detected;            // Icing conditions detected from temperature
        bool temperature_adaptation_active;        // Temperature adaptation currently active
        int temperature_adjustments_count;         // Number of temperature based adjustments

        // AoA sideslip coupling metrics per DR-SIF-01
        bool aoa_sideslip_coupling_active;         // Coupling model currently applied
        double current_aoa_sideslip_coupling_k;    // Current effective AoA to sideslip coupling coefficient
        double current_sideslip_aoa_coupling_k;    // Current effective sideslip to AoA coupling coefficient
        double coupling_scale_factor;              // Current airspeed based coupling scale factor
        double aoa_measurement_correction_rad;     // AoA measurement correction due to sideslip in radians
        double sideslip_measurement_correction_rad;// Sideslip measurement correction due to AoA in radians
        int coupling_adjustments_count;            // Number of coupling adjustments applied
    };
    
    DynamicAdjustmentMetrics getDynamicAdjustmentMetrics() const;
    
    /**
     * @brief Get filter performance metrics
     * @return Performance metrics for certification compliance
     */
    struct FilterMetrics {
        double last_update_latency_ms;
        double avg_update_latency_ms;
        double max_update_latency_ms;
        int total_updates;
        int fault_detections;
        double innovation_magnitude;
        bool timing_compliance;
        bool accuracy_compliance;
    };
    
    FilterMetrics getPerformanceMetrics() const;
    
    /**
     * @brief Check sensor fault detection status
     * @return Bitmask of detected sensor faults
     */
    uint32_t getSensorFaultStatus() const;

private:
    // Kalman filter matrices
    Eigen::VectorXd x_;           // State vector (16x1)
    Eigen::MatrixXd P_;           // Error covariance matrix (16x16)
    Eigen::MatrixXd Q_;           // Process noise covariance (16x16)
    Eigen::MatrixXd R_;           // Measurement noise covariance (13x13)
    Eigen::MatrixXd F_;           // State transition matrix (16x16)
    Eigen::MatrixXd H_;           // Observation matrix (13x16)
    
    // Filter state
    AircraftState filtered_state_;
    bool initialized_;
    bool valid_;
    
    // Timing and performance monitoring
    std::chrono::steady_clock::time_point last_update_time_;
    std::chrono::steady_clock::time_point initialization_time_;
    FilterMetrics metrics_;
    std::vector<double> latency_history_;
    
    // Fault detection
    uint32_t sensor_fault_status_;
    std::vector<double> innovation_history_;
    
    // Thread safety
    mutable std::mutex mutex_;
    
    // Dynamic parameter adjustment
    bool dynamic_adjustment_enabled_;
    DynamicAdjustmentConfig dynamic_config_;
    DynamicAdjustmentMetrics dynamic_metrics_;
    Eigen::MatrixXd base_Q_;                // Base process noise matrix
    Eigen::MatrixXd base_R_;                // Base measurement noise matrix
    std::vector<double> acceleration_history_;
    std::vector<double> angular_rate_history_;
    std::vector<double> innovation_magnitude_history_;
    
    // Last measured angular rates for prediction step
    double last_wx_, last_wy_, last_wz_;
    bool gps_available_;
    bool gps_position_initialized_;
    bool velocity_initialized_;
    
    // Private methods
    void initializeMatrices();
    void predict(double dt);
    StatusCode correct(const SensorData& sensor_data);
    bool validateSensorData(const SensorData& sensor_data);
    void updatePerformanceMetrics(double latency_ms);
    void detectSensorFaults(const Eigen::VectorXd& innovation, const Eigen::MatrixXd& innovation_cov);
    Eigen::VectorXd createMeasurementVector(const SensorData& sensor_data);
    void updateStateFromVector();
    void reconcileStateWithMeasurements(const SensorData& sensor_data);
    Eigen::MatrixXd createStateTransitionMatrix(double dt);
    Eigen::MatrixXd createObservationMatrix();
    
    // Dynamic parameter adjustment methods
    void updateDynamicParameters(const SensorData& sensor_data);
    FlightPhase detectFlightPhase(const SensorData& sensor_data);
    EnvironmentalCondition detectEnvironmentalCondition(const SensorData& sensor_data);
    double calculateTurbulenceLevel(const SensorData& sensor_data);
    double calculateSensorQualityFactor();
    void applyParameterAdjustments(double process_scale, double measurement_scale);

    // Temperature dependent covariance tuning methods per DR-SIF-01
    void updateTemperatureTracking(const SensorData& sensor_data);
    double calculateTemperatureNoiseScale(double temperature_c) const;
    bool detectIcingFromTemperature(double temperature_c, bool moisture_present) const;
    double calculateTemperatureRateOfChange() const;
    void applyTemperatureCovarianceAdjustment(double temp_scale);

    // AoA sideslip aerodynamic coupling methods per DR-SIF-01
    void applyAoaSideslipCoupling(Eigen::MatrixXd& H, const SensorData& sensor_data);
    double calculateCouplingScaleFactor(double airspeed_kts) const;
    void updateCouplingCovariance();
    void updateCouplingMetrics(const SensorData& sensor_data);

    // Temperature tracking history
    std::vector<double> temperature_history_;
    std::vector<std::chrono::steady_clock::time_point> temperature_timestamps_;
    static constexpr size_t TEMPERATURE_HISTORY_SIZE = 60; // 60 samples for rate calculation

    // Measurement vector indices for coupling reference
    enum MeasurementIndex {
        MEAS_PITCH = 0, MEAS_ROLL = 1, MEAS_YAW = 2,
        MEAS_P = 3, MEAS_Q = 4, MEAS_R = 5,
        MEAS_AIRSPEED = 6, MEAS_ALTITUDE = 7,
        MEAS_AOA = 8, MEAS_SIDESLIP = 9,
        MEAS_AX = 10, MEAS_AY = 11, MEAS_AZ = 12,
        MEAS_POSITION_X = 13, MEAS_POSITION_Y = 14,
        MEAS_POSITION_Z = 15, MEAS_VELOCITY_X = 16,
        MEAS_VELOCITY_Y = 17, MEAS_VELOCITY_Z = 18
    };
    
    // State vector indices
    enum StateIndex {
        POS_X = 0, POS_Y = 1, POS_Z = 2,
        VEL_X = 3, VEL_Y = 4, VEL_Z = 5,
        QUAT_W = 6, QUAT_X = 7, QUAT_Y = 8, QUAT_Z = 9,
        BIAS_GX = 10, BIAS_GY = 11, BIAS_GZ = 12,
        BIAS_AX = 13, BIAS_AY = 14, BIAS_AZ = 15
    };
    
    // Sensor fault flags
    enum SensorFaultFlags {
        FAULT_AIRSPEED = 0x01,
        FAULT_ALTITUDE = 0x02,
        FAULT_ATTITUDE = 0x04,
        FAULT_RATES = 0x08,
        FAULT_AOA = 0x10,
        FAULT_SIDESLIP = 0x20,
        FAULT_ACCEL = 0x40,
        FAULT_GPS = 0x80
    };
};

/**
 * @brief Complementary filter for data fusion
 * 
 * A simpler alternative to Kalman filtering
 * 
 * DAL: B (hazardous failure condition)
 */
class ComplementaryFilter : public DataFusionFilter {
public:
    ComplementaryFilter();
    ~ComplementaryFilter() override = default;
    
    /**
     * @brief Initialize the complementary filter
     * @return Status code indicating success or failure
     */
    StatusCode initialize() override;
    
    /**
     * @brief Reset the complementary filter state
     */
    void reset() override;
    
    /**
     * @brief Update the complementary filter with new sensor data
     * @param sensor_data New sensor data
     * @return Status code indicating success or failure
     */
    StatusCode update(const SensorData& sensor_data) override;
    
    /**
     * @brief Get the filtered aircraft state
     * @return Filtered aircraft state
     */
    AircraftState getFilteredState() const override;
    
    /**
     * @brief Check if the filter is valid
     * @return true if the filter is valid, false otherwise
     */
    bool isValid() const override;
    
    /**
     * @brief Set the filter time constant
     * @param time_constant Time constant in seconds
     */
    void setTimeConstant(double time_constant);

private:
    AircraftState filtered_state_;
    
    // Complementary filter parameters
    double alpha_; // Filter coefficient
    
    // Filter status
    bool initialized_;
    bool valid_;
    
    // Last update time
    std::chrono::steady_clock::time_point last_update_time_;
    
    // Thread safety
    mutable std::mutex mutex_;
};

/**
 * @brief Data Fusion manager
 * 
 * Manages multiple data fusion filters and provides a unified interface
 * 
 * DAL: B (hazardous failure condition)
 */
class DataFusionManager {
public:
    static constexpr std::size_t DEFAULT_FILTER_COUNT = 2;

    struct SensorChannelInput {
        std::string source_id;
        SensorData sensor_data;
        bool valid{false};
    };

    DataFusionManager();
    ~DataFusionManager();
    
    /**
     * @brief Initialize the data fusion manager
     * @return Status code indicating success or failure
     */
    StatusCode initialize();
    
    /**
     * @brief Update the data fusion with new sensor data
     * @param sensor_data New sensor data
     * @return Status code indicating success or failure
     */
    StatusCode update(const SensorData& sensor_data);

    StatusCode updateWithIndependentSources(
        const std::vector<SensorChannelInput>& source_inputs);
    
    /**
     * @brief Update the data fusion with synchronized sensor data
     * @param synchronized_data Time-synchronized sensor data from multiple sources
     * @return Status code indicating success or failure
     */
    StatusCode updateWithSynchronizedData(const SynchronizedSensorData& synchronized_data);
    
    /**
     * @brief Get the fused aircraft state
     * @return Fused aircraft state
     */
    AircraftState getFusedState() const;

    FusedStateSnapshot getFusedStateSnapshot() const;

    SensorFusionMetadata getFusedStateMetadata() const;

    std::optional<AircraftStatePublication> getLatestPublishedState() const;

    bool isLatestPublishedStateFresh(
        std::chrono::steady_clock::duration maximum_age,
        TimePoint now = std::chrono::steady_clock::now()) const;

    SensorAccuracyValidation::AccuracyStatus getGPSAccuracyStatus() const;
    
    /**
     * @brief Add a new data fusion filter
     * @param filter Pointer to the filter to add
     * @return Status code indicating success or failure
     */
    StatusCode addFilter(std::unique_ptr<DataFusionFilter> filter);

    StatusCode setFilterWeight(std::size_t filter_index, double weight);

    double getFilterWeight(std::size_t filter_index) const;
    
    /**
     * @brief Get the number of valid filters
     * @return Number of valid filters
     */
    int getValidFilterCount() const;
    
    /**
     * @brief Check if the data fusion is valid
     * @return true if the data fusion is valid, false otherwise
     */
    bool isValid() const;
    
    /**
     * @brief Get cross-validation metrics for filter consistency monitoring
     * @return Metrics indicating filter agreement and potential failures
     */
    struct CrossValidationMetrics {
        double max_attitude_disagreement;     // Maximum attitude difference between filters (degrees)
        double max_position_disagreement;     // Maximum position difference between filters (meters)
        double max_velocity_disagreement;     // Maximum velocity difference between filters (m/s)
        bool filters_consistent;              // True if all filters agree within tolerance
        int num_valid_filters;               // Number of currently valid filters
    };
    
    CrossValidationMetrics getCrossValidationMetrics() const;

private:
    /**
     * @brief Combine states from multiple filters
     * @param states Vector of aircraft states from different filters
     * @return Combined aircraft state
     */
    AircraftState combineStates(
        const std::vector<AircraftState>& states,
        const std::vector<double>& weights) const;
    
    /**
     * @brief Perform cross-validation between multiple filter outputs
     * @param states Vector of aircraft states from different filters
     */
    void performCrossValidation(const std::vector<AircraftState>& states);
    
    /**
     * @brief Validate accuracy requirements per DO-178C Section 3.2
     * @param fused_state The combined fused state
     * @param individual_states Individual filter states for comparison
     */
    void validateAccuracyRequirements(const AircraftState& fused_state, const std::vector<AircraftState>& individual_states);

    bool hasGPSAccuracyViolation(const SensorData& sensor_data);
    void rejectGPSInput(SensorData& sensor_data);

    std::vector<std::unique_ptr<DataFusionFilter>> filters_;
    std::vector<double> filter_weights_;
    AircraftStatePublisher state_publisher_;
    SensorAccuracyValidation gps_accuracy_validator_;
    bool initialized_;
    mutable std::mutex mutex_;
    
    // Cross-validation metrics
    CrossValidationMetrics cross_validation_metrics_;
};

} // namespace ap

#endif // DATA_FUSION_H
