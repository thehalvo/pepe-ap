#ifndef TIME_SYNCHRONIZATION_H
#define TIME_SYNCHRONIZATION_H

#include "ap_types.h"
#include <chrono>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <queue>
#include <string>
#include <vector>

namespace ap {

/**
 * @brief Timestamped sensor measurement
 * 
 * Contains sensor data with precise timing information for synchronization
 * 
 * DAL: B (hazardous failure condition)
 */
struct TimestampedSensorData {
    SensorData data;
    std::chrono::steady_clock::time_point timestamp;
    std::chrono::steady_clock::time_point arrival_time;
    std::string sensor_id;
    uint32_t sequence_number;
    bool is_valid;
    
    TimestampedSensorData() 
        : timestamp(std::chrono::steady_clock::now())
        , arrival_time(std::chrono::steady_clock::now())
        , sequence_number(0)
        , is_valid(false) {}
};

/**
 * @brief Synchronized sensor data output
 * 
 * Contains time-aligned sensor data from multiple asynchronous sources
 * 
 * DAL: B (hazardous failure condition)
 */
struct SynchronizedSensorData {
    SensorData fused_data;
    std::chrono::steady_clock::time_point sync_timestamp;
    std::vector<std::string> contributing_sensors;
    double max_time_offset_ms;
    bool sync_quality_acceptable;
    uint32_t sync_sequence_number;
    
    SynchronizedSensorData()
        : sync_timestamp(std::chrono::steady_clock::now())
        , max_time_offset_ms(0.0)
        , sync_quality_acceptable(false)
        , sync_sequence_number(0) {}
};

/**
 * @brief Time synchronization manager for asynchronous sensors
 * 
 * Provides time alignment of sensor data from multiple asynchronous sources
 * to meet DO-178C DAL B requirements:
 * - 40Hz minimum processing rate
 * - <50ms end-to-end latency
 * - 200ms fault detection
 * - Timing drift compensation
 * - Performance monitoring
 * 
 * DAL: B (hazardous failure condition)
 */
class TimeSynchronizationManager {
public:
    static constexpr double TARGET_UPDATE_RATE_HZ = 40.0;
    static constexpr double MAX_LATENCY_MS = 50.0;
    static constexpr double MAX_SYNC_WINDOW_MS = 25.0;  // Maximum time window for synchronization
    static constexpr double CLOCK_DRIFT_THRESHOLD_MS = 5.0;  // Threshold for clock drift detection
    static constexpr size_t MAX_BUFFER_SIZE = 100;  // Maximum buffered measurements per sensor
    
    TimeSynchronizationManager();
    ~TimeSynchronizationManager();
    
    /**
     * @brief Initialize the time synchronization manager
     * @return Status code indicating success or failure
     */
    StatusCode initialize();
    
    /**
     * @brief Register a new sensor for time synchronization
     * @param sensor_id Unique identifier for the sensor
     * @param nominal_rate_hz Expected update rate for this sensor
     * @return Status code indicating success or failure
     */
    StatusCode registerSensor(const std::string& sensor_id, double nominal_rate_hz);
    
    /**
     * @brief Add timestamped sensor data for synchronization
     * @param sensor_data Sensor data with timestamp information
     * @return Status code indicating success or failure
     */
    StatusCode addSensorData(const TimestampedSensorData& sensor_data);
    
    /**
     * @brief Get synchronized sensor data
     * @param target_time Target time for synchronization (if not provided, uses current time)
     * @return Synchronized sensor data
     */
    SynchronizedSensorData getSynchronizedData(
        std::chrono::steady_clock::time_point target_time = std::chrono::steady_clock::now());
    
    /**
     * @brief Check if synchronization is valid
     * @return true if synchronization is valid, false otherwise
     */
    bool isSynchronizationValid() const;
    
    /**
     * @brief Performance metrics for time synchronization
     */
    struct SyncPerformanceMetrics {
        double avg_sync_latency_ms;
        double max_sync_latency_ms;
        double min_sync_latency_ms;
        double sync_success_rate;
        uint32_t total_sync_operations;
        uint32_t failed_sync_operations;
        uint32_t clock_drift_detections;
        bool timing_compliance;
        std::map<std::string, double> sensor_drift_ms;
    };
    
    /**
     * @brief Get performance metrics for certification compliance
     * @return Performance metrics
     */
    SyncPerformanceMetrics getPerformanceMetrics() const;
    
    /**
     * @brief Clear old sensor data to prevent memory buildup
     * @param max_age_ms Maximum age of data to keep (milliseconds)
     */
    void clearOldData(double max_age_ms = 1000.0);

private:
    /**
     * @brief Sensor timing information
     */
    struct SensorTimingInfo {
        std::string sensor_id;
        double nominal_rate_hz;
        std::chrono::steady_clock::time_point last_update_time;
        std::chrono::steady_clock::time_point registration_time;
        std::queue<TimestampedSensorData> data_buffer;
        double estimated_drift_ms;
        uint32_t total_measurements;
        uint32_t missed_measurements;
        bool is_active;
        
        SensorTimingInfo(const std::string& id, double rate)
            : sensor_id(id)
            , nominal_rate_hz(rate)
            , last_update_time(std::chrono::steady_clock::now())
            , registration_time(std::chrono::steady_clock::now())
            , estimated_drift_ms(0.0)
            , total_measurements(0)
            , missed_measurements(0)
            , is_active(true) {}
    };
    
    /**
     * @brief Find sensor data closest to target time
     * @param sensor_info Sensor timing information
     * @param target_time Target synchronization time
     * @return Iterator to closest data or end if not found
     */
    std::optional<TimestampedSensorData> findClosestData(
        SensorTimingInfo& sensor_info,
        std::chrono::steady_clock::time_point target_time);
    
    /**
     * @brief Interpolate sensor data between two timestamps
     * @param data1 Earlier timestamped data
     * @param data2 Later timestamped data
     * @param target_time Target interpolation time
     * @return Interpolated sensor data
     */
    TimestampedSensorData interpolateSensorData(
        const TimestampedSensorData& data1,
        const TimestampedSensorData& data2,
        std::chrono::steady_clock::time_point target_time);
    
    /**
     * @brief Detect and compensate for clock drift
     * @param sensor_id Sensor identifier
     */
    void detectClockDrift(const std::string& sensor_id);
    
    /**
     * @brief Validate synchronization quality
     * @param sync_data Synchronized sensor data to validate
     * @return true if synchronization quality is acceptable
     */
    bool validateSynchronizationQuality(const SynchronizedSensorData& sync_data);
    
    /**
     * @brief Update performance metrics
     * @param sync_latency_ms Synchronization latency in milliseconds
     * @param sync_success Success status of synchronization
     */
    void updatePerformanceMetrics(double sync_latency_ms, bool sync_success);
    
    /**
     * @brief Combine sensor data from multiple sources
     * @param sensor_data_list Vector of timestamped sensor data
     * @return Combined sensor data
     */
    SensorData combineSensorData(const std::vector<TimestampedSensorData>& sensor_data_list);
    
    // Sensor management
    std::map<std::string, std::unique_ptr<SensorTimingInfo>> sensor_timing_map_;
    
    // Synchronization state
    bool initialized_;
    uint32_t sync_sequence_counter_;
    std::chrono::steady_clock::time_point last_sync_time_;
    
    // Performance monitoring
    SyncPerformanceMetrics performance_metrics_;
    std::vector<double> latency_history_;
    
    // Thread safety
    mutable std::mutex mutex_;
    
    // Timing validation
    std::chrono::steady_clock::time_point initialization_time_;
};

/**
 * @brief Clock drift detector for individual sensors
 * 
 * Monitors sensor timing behavior to detect clock drift and timing anomalies
 * 
 * DAL: B (hazardous failure condition)
 */
class ClockDriftDetector {
public:
    static constexpr size_t DRIFT_WINDOW_SIZE = 50;  // Number of measurements for drift analysis
    static constexpr double MAX_DRIFT_RATE_MS_PER_SEC = 1.0;  // Maximum acceptable drift rate
    
    ClockDriftDetector(const std::string& sensor_id);
    ~ClockDriftDetector() = default;
    
    /**
     * @brief Add timing measurement for drift analysis
     * @param measurement_time Time of sensor measurement
     * @param arrival_time Time measurement arrived at sync manager
     */
    void addTimingMeasurement(
        std::chrono::steady_clock::time_point measurement_time,
        std::chrono::steady_clock::time_point arrival_time);
    
    /**
     * @brief Get current estimated drift
     * @return Estimated drift in milliseconds
     */
    double getEstimatedDrift() const;
    
    /**
     * @brief Check if drift is within acceptable limits
     * @return true if drift is acceptable, false otherwise
     */
    bool isDriftAcceptable() const;
    
    /**
     * @brief Reset drift detection
     */
    void reset();

private:
    struct TimingMeasurement {
        std::chrono::steady_clock::time_point measurement_time;
        std::chrono::steady_clock::time_point arrival_time;
        double latency_ms;
        
        TimingMeasurement(
            std::chrono::steady_clock::time_point meas_time,
            std::chrono::steady_clock::time_point arr_time)
            : measurement_time(meas_time)
            , arrival_time(arr_time) {
            latency_ms = std::chrono::duration<double, std::milli>(arr_time - meas_time).count();
        }
    };
    
    std::string sensor_id_;
    std::queue<TimingMeasurement> timing_window_;
    double estimated_drift_ms_;
    mutable std::mutex mutex_;
    
    void calculateDrift();
};

} // namespace ap

#endif // TIME_SYNCHRONIZATION_H