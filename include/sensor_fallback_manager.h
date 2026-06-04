#ifndef SENSOR_FALLBACK_MANAGER_H
#define SENSOR_FALLBACK_MANAGER_H

#include "ap_types.h"
#include "sensor_interface.h"
#include <chrono>
#include <memory>
#include <mutex>
#include <string>
#include <unordered_map>
#include <vector>
#include <functional>

namespace ap {

/**
 * @brief Sensor fallback data source management for failure scenarios
 * 
 * Implements automatic fallback to secondary sensors and analytical models
 * when primary sensors fail, per DO-178C Section 3.1 requirements.
 * 
 * DAL: B (hazardous failure condition)
 */
class SensorFallbackManager {
public:
    /**
     * @brief Sensor data source types
     */
    enum class DataSourceType {
        PRIMARY_SENSOR,      // Primary physical sensor
        SECONDARY_SENSOR,    // Backup physical sensor
        TERTIARY_SENSOR,     // Third backup sensor (for triple redundancy)
        ANALYTICAL_MODEL,    // Model-based estimation
        CROSS_CHANNEL_DATA,  // Data from redundant FCC channel
        LAST_KNOWN_GOOD,     // Frozen last valid value
        DEFAULT_SAFE_VALUE   // Conservative default value
    };
    
    /**
     * @brief Sensor failure modes
     */
    enum class FailureMode {
        NO_FAILURE,
        TOTAL_FAILURE,       // Complete sensor failure
        RANGE_EXCEEDANCE,    // Value outside valid range
        RATE_EXCEEDANCE,     // Rate of change too high
        FROZEN_VALUE,        // Sensor stuck at constant value
        NOISY_DATA,          // Excessive noise/jitter
        INTERMITTENT,        // Sporadic failures
        CROSS_CHECK_FAIL     // Disagreement with other sensors
    };
    
    /**
     * @brief Fallback configuration for a sensor type
     */
    struct FallbackConfig {
        std::string sensor_type;                           // e.g., "airspeed", "altitude"
        std::vector<std::string> primary_sensor_ids;       // Primary sensor identifiers
        std::vector<std::string> fallback_sensor_ids;      // Fallback sensors in priority order
        bool enable_analytical_model;                      // Use analytical estimation
        bool enable_cross_channel_data;                    // Use data from other FCC
        bool enable_last_known_good;                       // Freeze last good value
        double max_frozen_duration_ms;                     // Max time to use frozen value
        double analytical_model_confidence;                // Confidence factor for model
        std::function<double(const SensorData&)> analytical_model; // Model function
        double default_safe_value;                         // Conservative default
        std::string default_safe_value_description;        // Description of default behavior
    };
    
    /**
     * @brief Active fallback status for monitoring
     */
    struct FallbackStatus {
        std::string sensor_type;
        DataSourceType active_source;
        std::string active_sensor_id;
        FailureMode detected_failure;
        std::chrono::steady_clock::time_point fallback_start_time;
        double time_in_fallback_ms;
        double data_quality_factor;  // 0.0 to 1.0, 1.0 = best quality
        bool is_degraded;
        std::string status_message;
    };
    
    /**
     * @brief Sensor health metrics for a specific sensor
     */
    struct SensorHealthMetrics {
        std::string sensor_id;
        bool is_valid;
        FailureMode current_failure_mode;
        int consecutive_failures;
        double failure_rate_per_hour;
        std::chrono::steady_clock::time_point last_valid_reading;
        std::chrono::steady_clock::time_point last_failure_time;
        double mean_time_between_failures_hours;
        std::vector<std::pair<std::chrono::steady_clock::time_point, FailureMode>> recent_failures;
    };
    
    SensorFallbackManager();
    ~SensorFallbackManager() = default;
    
    /**
     * @brief Initialize the fallback manager
     * @return Status code
     */
    StatusCode initialize();
    
    /**
     * @brief Configure fallback for a sensor type
     * @param config Fallback configuration
     * @return Status code
     */
    StatusCode configureFallback(const FallbackConfig& config);
    
    /**
     * @brief Process sensor data and apply fallback if needed
     * @param sensor_type Type of sensor (e.g., "airspeed")
     * @param primary_data Primary sensor data
     * @param all_sensor_data All available sensor data
     * @param output_data Output data after fallback processing
     * @return Status code
     */
    StatusCode processSensorData(const std::string& sensor_type,
                                const SensorData& primary_data,
                                const std::vector<SensorData>& all_sensor_data,
                                SensorData& output_data);
    
    /**
     * @brief Report sensor failure
     * @param sensor_id Sensor identifier
     * @param failure_mode Type of failure detected
     * @param timestamp Time of failure detection
     */
    void reportSensorFailure(const std::string& sensor_id,
                            FailureMode failure_mode,
                            std::chrono::steady_clock::time_point timestamp = std::chrono::steady_clock::now());
    
    /**
     * @brief Get active fallback status for a sensor type
     * @param sensor_type Type of sensor
     * @return Current fallback status
     */
    FallbackStatus getFallbackStatus(const std::string& sensor_type) const;
    
    /**
     * @brief Get all active fallbacks
     * @return Map of sensor types to fallback status
     */
    std::unordered_map<std::string, FallbackStatus> getAllFallbackStatus() const;
    
    /**
     * @brief Get sensor health metrics
     * @param sensor_id Sensor identifier
     * @return Health metrics for the sensor
     */
    SensorHealthMetrics getSensorHealth(const std::string& sensor_id) const;
    
    /**
     * @brief Check if any sensor is in fallback mode
     * @return true if any fallback is active
     */
    bool isAnyFallbackActive() const;
    
    /**
     * @brief Get data quality factor for current configuration
     * @param sensor_type Type of sensor
     * @return Quality factor (0.0 to 1.0)
     */
    double getDataQualityFactor(const std::string& sensor_type) const;
    
    /**
     * @brief Enable/disable analytical model fallback
     * @param sensor_type Type of sensor
     * @param enable true to enable
     */
    void enableAnalyticalFallback(const std::string& sensor_type, bool enable);
    
    /**
     * @brief Set analytical model for a sensor type
     * @param sensor_type Type of sensor
     * @param model Model function
     * @param confidence Confidence factor (0.0 to 1.0)
     */
    void setAnalyticalModel(const std::string& sensor_type,
                           std::function<double(const SensorData&)> model,
                           double confidence = 0.7);
    
    /**
     * @brief Clear failure history for a sensor
     * @param sensor_id Sensor identifier
     */
    void clearSensorFailureHistory(const std::string& sensor_id);
    
    /**
     * @brief Get fallback statistics for reporting
     */
    struct FallbackStatistics {
        int total_fallbacks_triggered;
        int active_fallbacks;
        std::unordered_map<std::string, int> fallbacks_by_type;
        std::unordered_map<FailureMode, int> failures_by_mode;
        double avg_time_in_fallback_ms;
        double max_time_in_fallback_ms;
        std::chrono::steady_clock::time_point stats_start_time;
    };
    
    FallbackStatistics getStatistics() const;

    /**
     * @brief Notify fallback manager of external frozen pitot detection
     *
     * Called by FrozenPitotFallbackIntegration when frozen pitot is detected.
     * Triggers automatic airspeed source switching per FR-SIF-06/FR-SIF-07.
     *
     * @param sensor_id Sensor identifier of frozen pitot source
     * @param confidence Frozen pitot detection confidence (0.0 to 1.0)
     * @param timestamp Detection timestamp
     */
    void notifyFrozenPitotDetected(const std::string& sensor_id,
                                   double confidence,
                                   std::chrono::steady_clock::time_point timestamp = std::chrono::steady_clock::now());

    /**
     * @brief Notify fallback manager of frozen pitot recovery
     *
     * Called when frozen pitot condition clears and primary source can be restored.
     *
     * @param sensor_id Sensor identifier that recovered
     */
    void notifyFrozenPitotRecovered(const std::string& sensor_id);

    /**
     * @brief Check if frozen pitot fallback is currently active for a sensor
     * @param sensor_id Sensor identifier
     * @return True if frozen pitot fallback is active
     */
    bool isFrozenPitotFallbackActive(const std::string& sensor_id) const;

private:
    /**
     * @brief Detect sensor failure mode
     * @param sensor_data Current sensor data
     * @param sensor_id Sensor identifier
     * @return Detected failure mode
     */
    FailureMode detectFailureMode(const SensorData& sensor_data, const std::string& sensor_id);
    
    /**
     * @brief Select best available data source
     * @param sensor_type Type of sensor
     * @param all_sensor_data All available sensor data
     * @return Selected data source type and sensor ID
     */
    std::pair<DataSourceType, std::string> selectDataSource(const std::string& sensor_type,
                                                           const std::vector<SensorData>& all_sensor_data);
    
    /**
     * @brief Apply analytical model
     * @param sensor_type Type of sensor
     * @param input_data Input sensor data for model
     * @return Estimated value from model
     */
    double applyAnalyticalModel(const std::string& sensor_type, const SensorData& input_data);
    
    /**
     * @brief Check if frozen value timeout exceeded
     * @param sensor_type Type of sensor
     * @return true if timeout exceeded
     */
    bool isFrozenValueTimeout(const std::string& sensor_type) const;
    
    /**
     * @brief Update sensor health metrics
     * @param sensor_id Sensor identifier
     * @param is_valid Current validity status
     * @param failure_mode Current failure mode
     */
    void updateSensorHealth(const std::string& sensor_id, bool is_valid, FailureMode failure_mode);
    
    /**
     * @brief Calculate data quality factor based on source
     * @param source_type Type of data source
     * @param sensor_health Health metrics of source sensor
     * @return Quality factor (0.0 to 1.0)
     */
    double calculateQualityFactor(DataSourceType source_type, const SensorHealthMetrics& sensor_health) const;
    
    // Configuration storage
    std::unordered_map<std::string, FallbackConfig> fallback_configs_;
    
    // Active fallback status
    std::unordered_map<std::string, FallbackStatus> active_fallbacks_;
    
    // Sensor health tracking
    std::unordered_map<std::string, SensorHealthMetrics> sensor_health_;
    
    // Last known good values
    std::unordered_map<std::string, std::pair<double, std::chrono::steady_clock::time_point>> last_known_good_;
    
    // Statistics
    FallbackStatistics statistics_;
    
    // Thread safety
    mutable std::mutex mutex_;
    
    // Performance monitoring
    std::chrono::steady_clock::time_point last_update_time_;

    // Frozen pitot detection state (FR-SIF-06/FR-SIF-07)
    struct FrozenPitotState {
        bool frozen_detected;
        double detection_confidence;
        std::chrono::steady_clock::time_point detection_time;
        std::chrono::steady_clock::time_point last_update;
    };
    std::unordered_map<std::string, FrozenPitotState> frozen_pitot_states_;

    // Previous sensor values for frozen value detection
    struct PreviousSensorValue {
        double value;
        std::chrono::steady_clock::time_point timestamp;
        uint32_t frozen_sample_count;
    };
    std::unordered_map<std::string, PreviousSensorValue> previous_sensor_values_;

    // Rate of change tracking for rate exceedance detection
    struct RateOfChangeState {
        double last_value;
        std::chrono::steady_clock::time_point last_time;
        double max_rate_per_second;
    };
    std::unordered_map<std::string, RateOfChangeState> rate_of_change_states_;

    // Frozen value detection thresholds
    static constexpr double FROZEN_VALUE_TOLERANCE = 0.1;
    static constexpr uint32_t FROZEN_SAMPLE_THRESHOLD = 25;
    static constexpr double MAX_AIRSPEED_RATE_KTS_SEC = 50.0;
    static constexpr double MAX_ALTITUDE_RATE_FT_SEC = 500.0;
};

} // namespace ap

#endif // SENSOR_FALLBACK_MANAGER_H