#ifndef SENSOR_DATA_COORDINATOR_H
#define SENSOR_DATA_COORDINATOR_H

#include "cross_system_coordination_framework.h"
#include "data_fusion.h"
#include "sps_sensor_fusion_interface.h"
#include <memory>
#include <map>
#include <vector>
#include <chrono>

namespace ap {

class ISensorDataProvider;

/**
 * @brief Sensor arbitration method
 */
enum class SensorArbitrationMethod {
    MEDIAN_SELECT,           // Select median value
    FAULT_TOLERANT_AVERAGE,  // Average with outlier rejection
    WEIGHTED_FUSION,         // Weight by confidence/quality
    VOTING,                  // Majority voting for discrete values
    KALMAN_FUSION,          // Kalman filter-based fusion
    MIN_SELECT,             // Select minimum (conservative)
    MAX_SELECT              // Select maximum (conservative)
};

/**
 * @brief Sensor data quality metrics
 */
struct SensorQualityMetrics {
    double confidence_level;      // 0.0 to 1.0
    double noise_level;          // Standard deviation
    double update_rate_hz;       // Actual update rate
    std::chrono::steady_clock::time_point last_update;
    bool data_valid;
    size_t consecutive_failures;
    double drift_rate;          // Sensor drift detection
};

/**
 * @brief Coordinated sensor result
 */
struct CoordinatedSensorResult {
    std::string sensor_type;
    double arbitrated_value;
    double confidence;
    SensorArbitrationMethod method_used;
    std::map<std::string, double> system_contributions; // System -> weight
    std::vector<std::string> rejected_sources;
    std::chrono::microseconds arbitration_time;
    bool meets_accuracy_requirements;
};

/**
 * @brief Sensor conflict detection
 */
struct SensorConflict {
    std::string sensor_type;
    std::vector<std::string> conflicting_systems;
    double max_deviation;
    double threshold_exceeded_by;
    std::chrono::steady_clock::time_point detection_time;
    std::string recommended_action;
};

/**
 * @brief Sensor Data Coordinator implementation
 */
class SensorDataCoordinator : public ISystemCoordinator {
public:
    explicit SensorDataCoordinator(std::shared_ptr<DataFusionManager> fusion_mgr);

    std::string getSystemId() const override { return "SENSOR_COORD"; }

    CoordinationPriority getCurrentPriority() const override {
        // Sensor coordination is foundational
        return CoordinationPriority::CRITICAL_SAFETY;
    }

    CoordinationResult processCoordinationRequest(const CoordinationRequest& request) override;

    std::map<std::string, double> getCoordinationState() const override;

    bool canYieldAuthority(const std::string& to_system, double percentage) const override {
        // Sensor coordination doesn't yield - it provides data
        return false;
    }

    std::chrono::milliseconds getTimingConstraints() const override {
        return std::chrono::milliseconds(50); // 50ms for sensor fusion
    }

private:
    std::shared_ptr<DataFusionManager> fusion_mgr_;
    mutable std::mutex state_mutex_;
};

/**
 * @brief Multi-System Sensor Data Coordination Module
 *
 * Coordinates sensor data across FCC, FEP, SPS, and AFD to ensure
 * consistent and accurate sensor readings for all systems.
 *
 * Key features:
 * - Multi-source sensor arbitration
 * - Fault detection and isolation
 * - Quality-based weighting
 * - Timing synchronization
 * - Conflict resolution
 * - Performance tracking for certification
 *
 * DAL: A (sensor data critical for all safety functions)
 */
class SensorDataCoordinationModule {
public:
    /**
     * @brief Configuration
     */
    struct Configuration {
        std::map<std::string, SensorArbitrationMethod> sensor_methods;
        double max_sensor_deviation_percent;
        double outlier_threshold_sigma;
        bool enable_drift_compensation;
        bool enable_predictive_fusion;
        std::chrono::milliseconds max_sensor_age;
        std::chrono::milliseconds synchronization_window;
        double min_confidence_threshold;
        double max_noise_threshold;
        size_t min_valid_sources;

        Configuration()
            : max_sensor_deviation_percent(5.0)
            , outlier_threshold_sigma(3.0)
            , enable_drift_compensation(true)
            , enable_predictive_fusion(true)
            , max_sensor_age(100)
            , synchronization_window(20)
            , min_confidence_threshold(0.7)
            , max_noise_threshold(0.1)
            , min_valid_sources(2) {}
    };

    /**
     * @brief Constructor
     * @param framework Cross-system coordination framework
     * @param config Configuration
     */
    SensorDataCoordinationModule(
        std::shared_ptr<CrossSystemCoordinationFramework> framework,
        const Configuration& config = Configuration());

    SensorDataCoordinationModule(
        std::shared_ptr<CrossSystemCoordinationFramework> framework,
        std::shared_ptr<DataFusionManager> fusion_mgr,
        const Configuration& config = Configuration());

    /**
     * @brief Initialize the module
     * @return Status code
     */
    StatusCode initialize();

    /**
     * @brief Register sensor data source
     * @param system_id System providing sensor data
     * @param sensor_interface Sensor interface
     * @return Status code
     */
    StatusCode registerSensorSource(
        const std::string& system_id,
        std::shared_ptr<ISensorDataProvider> sensor_interface);

    /**
     * @brief Coordinate sensor data across systems
     * @param sensor_type Type of sensor (e.g., "airspeed", "aoa", "altitude")
     * @param timestamp Desired timestamp for synchronization
     * @return Coordinated sensor result
     */
    CoordinatedSensorResult coordinateSensorData(
        const std::string& sensor_type,
        std::chrono::steady_clock::time_point timestamp = std::chrono::steady_clock::now());

    /**
     * @brief Get sensor quality metrics for a system
     * @param system_id System identifier
     * @param sensor_type Sensor type
     * @return Quality metrics
     */
    SensorQualityMetrics getSensorQuality(
        const std::string& system_id,
        const std::string& sensor_type) const;

    /**
     * @brief Detect sensor conflicts
     * @return Vector of detected conflicts
     */
    std::vector<SensorConflict> detectSensorConflicts() const;

    /**
     * @brief Set arbitration method for sensor type
     * @param sensor_type Sensor type
     * @param method Arbitration method
     */
    void setArbitrationMethod(
        const std::string& sensor_type,
        SensorArbitrationMethod method);

    /**
     * @brief Get performance metrics
     * @return Map of metrics
     */
    std::map<std::string, double> getMetrics() const;

    /**
     * @brief Generate sensor coordination report
     * @return Report string
     */
    std::string generateReport() const;

    /**
     * @brief Enable/disable sensor source
     * @param system_id System identifier
     * @param enabled true to enable
     */
    void setSensorSourceEnabled(const std::string& system_id, bool enabled);

private:
    /**
     * @brief Collect sensor readings from all sources
     * @param sensor_type Sensor type
     * @param timestamp Target timestamp
     * @return Map of system -> sensor reading
     */
    std::map<std::string, double> collectSensorReadings(
        const std::string& sensor_type,
        std::chrono::steady_clock::time_point timestamp);

    /**
     * @brief Apply arbitration method
     * @param readings Sensor readings
     * @param method Arbitration method
     * @param quality_metrics Quality metrics for each source
     * @return Arbitrated result
     */
    CoordinatedSensorResult applyArbitration(
        const std::map<std::string, double>& readings,
        SensorArbitrationMethod method,
        const std::map<std::string, SensorQualityMetrics>& quality_metrics);

    /**
     * @brief Detect outliers in sensor readings
     * @param readings Sensor readings
     * @param threshold_sigma Threshold in standard deviations
     * @return Set of outlier system IDs
     */
    std::set<std::string> detectOutliers(
        const std::map<std::string, double>& readings,
        double threshold_sigma);

    /**
     * @brief Update sensor quality metrics
     * @param system_id System identifier
     * @param sensor_type Sensor type
     * @param reading Current reading
     */
    void updateQualityMetrics(
        const std::string& system_id,
        const std::string& sensor_type,
        double reading);

    /**
     * @brief Synchronize sensor timestamps
     * @param readings Raw readings with timestamps
     * @param target_time Target synchronization time
     * @return Synchronized readings
     */
    std::map<std::string, double> synchronizeSensorData(
        const std::map<std::string, std::pair<double, std::chrono::steady_clock::time_point>>& readings,
        std::chrono::steady_clock::time_point target_time);

    /**
     * @brief Apply Kalman fusion
     * @param readings Sensor readings
     * @param quality_metrics Quality metrics
     * @return Fused value and confidence
     */
    std::pair<double, double> applyKalmanFusion(
        const std::map<std::string, double>& readings,
        const std::map<std::string, SensorQualityMetrics>& quality_metrics);

    /**
     * @brief Calculate weighted fusion
     * @param readings Sensor readings
     * @param quality_metrics Quality metrics
     * @return Fused value and confidence
     */
    std::pair<double, double> calculateWeightedFusion(
        const std::map<std::string, double>& readings,
        const std::map<std::string, SensorQualityMetrics>& quality_metrics);

    /**
     * @brief Check if arbitration meets accuracy requirements
     * @param result Arbitration result
     * @param sensor_type Sensor type
     * @return true if requirements met
     */
    bool checkAccuracyRequirements(
        const CoordinatedSensorResult& result,
        const std::string& sensor_type);

    // Framework and configuration
    std::shared_ptr<CrossSystemCoordinationFramework> framework_;
    std::shared_ptr<SensorDataCoordinator> sensor_coordinator_;
    std::shared_ptr<DataFusionManager> fusion_mgr_;
    Configuration config_;

    // Sensor sources
    std::map<std::string, std::shared_ptr<ISensorDataProvider>> sensor_sources_;
    std::map<std::string, bool> source_enabled_;

    // Quality tracking
    std::map<std::pair<std::string, std::string>, SensorQualityMetrics> quality_metrics_;
    std::map<std::string, std::vector<double>> sensor_history_; // For drift detection

    // Conflict tracking
    std::vector<SensorConflict> active_conflicts_;
    std::chrono::steady_clock::time_point last_conflict_check_;

    // Performance metrics
    struct Metrics {
        size_t total_arbitrations;
        size_t successful_arbitrations;
        size_t timing_violations;
        size_t accuracy_violations;
        size_t conflict_detections;
        std::map<std::string, size_t> outlier_rejections; // System -> count
        double average_arbitration_time_us;
        double max_arbitration_time_us;
        std::map<SensorArbitrationMethod, size_t> method_usage;
    } mutable metrics_;

    // Thread safety
    mutable std::mutex mutex_;

    // Kalman filter states (simplified)
    struct KalmanState {
        double estimate;
        double error_covariance;
        double process_noise;
        double measurement_noise;
    };
    std::map<std::string, KalmanState> kalman_states_;
};

/**
 * @brief Interface for systems to provide sensor data
 */
class ISensorDataProvider {
public:
    virtual ~ISensorDataProvider() = default;

    /**
     * @brief Get sensor reading
     * @param sensor_type Type of sensor
     * @param timestamp Timestamp of reading
     * @return Sensor value and actual timestamp
     */
    virtual std::pair<double, std::chrono::steady_clock::time_point> getSensorReading(
        const std::string& sensor_type) = 0;

    /**
     * @brief Get available sensor types
     * @return Vector of sensor type names
     */
    virtual std::vector<std::string> getAvailableSensors() const = 0;

    /**
     * @brief Get sensor health status
     * @param sensor_type Sensor type
     * @return true if healthy
     */
    virtual bool isSensorHealthy(const std::string& sensor_type) const = 0;
};

/**
 * @brief Factory to create sensor coordination module
 */
std::unique_ptr<SensorDataCoordinationModule> createSensorCoordinator(
    std::shared_ptr<CrossSystemCoordinationFramework> framework,
    const SensorDataCoordinationModule::Configuration& config =
        SensorDataCoordinationModule::Configuration{});

std::unique_ptr<SensorDataCoordinationModule> createSensorCoordinator(
    std::shared_ptr<CrossSystemCoordinationFramework> framework,
    std::shared_ptr<DataFusionManager> fusion_mgr,
    const SensorDataCoordinationModule::Configuration& config =
        SensorDataCoordinationModule::Configuration{});

/**
 * @brief Create default sensor arbitration configuration
 * @return Configuration with default methods for each sensor type
 */
SensorDataCoordinationModule::Configuration createDefaultSensorConfiguration();

} // namespace ap

#endif // SENSOR_DATA_COORDINATOR_H
