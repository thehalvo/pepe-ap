#ifndef SENSOR_VALIDATION_MANAGER_H
#define SENSOR_VALIDATION_MANAGER_H

#include "ap_types.h"
#include "sensor_reasonableness_bounds.h"
#include <chrono>
#include <memory>
#include <mutex>
#include <string>
#include <unordered_map>
#include <vector>
#include <deque>
#include <atomic>

namespace ap {

/**
 * @brief Sensor validation and 200ms fault flagging per DO-178C Section 3.1
 * 
 * Implements real-time sensor validation with guaranteed 200ms detection
 * and flagging of invalid or spurious sensor data.
 * 
 * DAL: B (hazardous failure condition)
 */
class SensorValidationManager {
public:
    // Maximum time to flag invalid data per requirement
    static constexpr double MAX_FAULT_DETECTION_TIME_MS = 200.0;
    
    /**
     * @brief Types of sensor validation failures
     */
    enum class ValidationFailureType {
        NO_FAILURE,
        RANGE_EXCEEDED,           // Value outside valid range
        RATE_EXCEEDED,            // Rate of change too high
        SPIKE_DETECTED,           // Sudden spike in data
        NOISE_EXCESSIVE,          // Too much noise/jitter
        FROZEN_VALUE,             // Value not changing
        CROSS_CHECK_FAILED,       // Disagreement with other sensors
        TIMING_VIOLATION,         // Update rate issue
        SIGNAL_QUALITY_LOW,       // Poor signal quality
        CHECKSUM_ERROR,           // Data integrity issue
        DISCONTINUITY_DETECTED    // Jump in data
    };
    
    /**
     * @brief Sensor validation result
     */
    struct ValidationResult {
        bool is_valid;
        ValidationFailureType failure_type;
        double confidence_factor;     // 0.0 to 1.0
        std::string failure_details;
        std::chrono::steady_clock::time_point validation_time;
        double validation_latency_ms;
    };
    
    /**
     * @brief Real-time sensor validation state
     */
    struct SensorValidationState {
        std::string sensor_id;
        bool is_currently_valid;
        ValidationFailureType current_failure;
        std::chrono::steady_clock::time_point last_valid_time;
        std::chrono::steady_clock::time_point failure_detection_start;
        std::chrono::steady_clock::time_point failure_flagged_time;
        double time_to_flag_ms;
        int consecutive_failures;
        std::deque<ValidationResult> recent_validations;
        double average_confidence;
        
        // Statistics for 200ms compliance monitoring
        int total_validations;
        int violations_200ms;
        double max_detection_time_ms;
        double avg_detection_time_ms;
    };
    
    /**
     * @brief Configuration for sensor validation
     */
    struct ValidationConfig {
        std::string sensor_type;
        bool enable_range_check;
        bool enable_rate_check;
        bool enable_spike_detection;
        bool enable_noise_detection;
        bool enable_frozen_detection;
        bool enable_cross_check;
        
        // Thresholds
        double spike_threshold_sigma;     // Standard deviations for spike
        double noise_threshold_rms;       // RMS threshold for noise
        double frozen_time_threshold_ms;  // Time before declaring frozen
        int consecutive_failures_allowed; // Before flagging invalid
        
        // Cross-check parameters
        std::vector<std::string> cross_check_sensors;
        double cross_check_tolerance;
    };
    
    SensorValidationManager();
    ~SensorValidationManager() = default;
    
    /**
     * @brief Initialize the validation manager
     * @param reasonableness_bounds Reference to reasonableness bounds checker
     * @return Status code
     */
    StatusCode initialize(std::shared_ptr<SensorReasonablenessBounds> reasonableness_bounds);
    
    /**
     * @brief Configure validation for a sensor type
     * @param config Validation configuration
     * @return Status code
     */
    StatusCode configureValidation(const ValidationConfig& config);
    
    /**
     * @brief Validate sensor data with 200ms guarantee
     * @param sensor_id Sensor identifier
     * @param sensor_type Type of sensor
     * @param current_data Current sensor reading
     * @param timestamp Reading timestamp
     * @return Validation result
     */
    ValidationResult validateSensorData(const std::string& sensor_id,
                                       const std::string& sensor_type,
                                       const SensorData& current_data,
                                       std::chrono::steady_clock::time_point timestamp = std::chrono::steady_clock::now());
    
    /**
     * @brief Batch validate multiple sensors
     * @param sensor_readings Map of sensor ID to sensor data
     * @return Map of sensor ID to validation results
     */
    std::unordered_map<std::string, ValidationResult> validateBatch(
        const std::unordered_map<std::string, SensorData>& sensor_readings);
    
    /**
     * @brief Get validation state for a sensor
     * @param sensor_id Sensor identifier
     * @return Current validation state
     */
    SensorValidationState getValidationState(const std::string& sensor_id) const;
    
    /**
     * @brief Check if sensor is currently flagged as invalid
     * @param sensor_id Sensor identifier
     * @return true if flagged invalid
     */
    bool isSensorFlagged(const std::string& sensor_id) const;
    
    /**
     * @brief Get time since sensor was flagged
     * @param sensor_id Sensor identifier
     * @return Time in milliseconds, 0 if not flagged
     */
    double getTimeSinceFlagged(const std::string& sensor_id) const;
    
    /**
     * @brief Clear validation fault for a sensor
     * @param sensor_id Sensor identifier
     */
    void clearFault(const std::string& sensor_id);
    
    /**
     * @brief Get 200ms compliance statistics
     */
    struct ComplianceStatistics {
        int total_detections;
        int detections_within_200ms;
        double compliance_percentage;
        double max_detection_time_ms;
        double avg_detection_time_ms;
        std::unordered_map<std::string, int> violations_by_sensor;
    };
    
    ComplianceStatistics get200msComplianceStats() const;
    
    /**
     * @brief Enable/disable specific validation checks
     */
    void enableRangeChecking(const std::string& sensor_type, bool enable);
    void enableRateChecking(const std::string& sensor_type, bool enable);
    void enableSpikeDetection(const std::string& sensor_type, bool enable);
    void enableNoiseDetection(const std::string& sensor_type, bool enable);
    void enableFrozenValueDetection(const std::string& sensor_type, bool enable);
    void enableCrossChecking(const std::string& sensor_type, bool enable);
    
    /**
     * @brief Register sensor for cross-checking
     * @param sensor_id Primary sensor
     * @param cross_check_sensors List of sensors to cross-check against
     * @param tolerance Acceptable difference
     */
    void registerCrossCheck(const std::string& sensor_id,
                           const std::vector<std::string>& cross_check_sensors,
                           double tolerance);
    
    /**
     * @brief Real-time validation monitoring
     */
    struct RealTimeValidationMetrics {
        std::atomic<int> active_validations{0};
        std::atomic<int> validations_per_second{0};
        std::atomic<double> current_latency_ms{0.0};
        std::atomic<double> max_latency_ms{0.0};
        std::atomic<bool> is_200ms_compliant{true};
        std::chrono::steady_clock::time_point last_violation_time{};

        RealTimeValidationMetrics() = default;
        RealTimeValidationMetrics(const RealTimeValidationMetrics& other) {
            active_validations.store(other.active_validations.load());
            validations_per_second.store(other.validations_per_second.load());
            current_latency_ms.store(other.current_latency_ms.load());
            max_latency_ms.store(other.max_latency_ms.load());
            is_200ms_compliant.store(other.is_200ms_compliant.load());
            last_violation_time = other.last_violation_time;
        }
        RealTimeValidationMetrics& operator=(const RealTimeValidationMetrics& other) {
            if (this != &other) {
                active_validations.store(other.active_validations.load());
                validations_per_second.store(other.validations_per_second.load());
                current_latency_ms.store(other.current_latency_ms.load());
                max_latency_ms.store(other.max_latency_ms.load());
                is_200ms_compliant.store(other.is_200ms_compliant.load());
                last_violation_time = other.last_violation_time;
            }
            return *this;
        }
    };
    
    RealTimeValidationMetrics getRealTimeMetrics() const;
    
private:
    /**
     * @brief Perform range validation
     */
    ValidationResult validateRange(const std::string& sensor_type,
                                  const SensorData& data);
    
    /**
     * @brief Perform rate of change validation
     */
    ValidationResult validateRate(const std::string& sensor_id,
                                 const std::string& sensor_type,
                                 const SensorData& current_data,
                                 const SensorData& previous_data,
                                 double dt);
    
    /**
     * @brief Detect spikes in sensor data
     */
    ValidationResult detectSpike(const std::string& sensor_id,
                                const SensorData& current_data);
    
    /**
     * @brief Detect excessive noise
     */
    ValidationResult detectNoise(const std::string& sensor_id,
                                const SensorData& current_data);
    
    /**
     * @brief Detect frozen sensor values
     */
    ValidationResult detectFrozenValue(const std::string& sensor_id,
                                      const SensorData& current_data);
    
    /**
     * @brief Perform cross-sensor validation
     */
    ValidationResult crossCheckSensors(const std::string& sensor_id,
                                      const SensorData& primary_data,
                                      const std::unordered_map<std::string, SensorData>& all_data);
    
    /**
     * @brief Update validation state with timing guarantees
     */
    void updateValidationState(const std::string& sensor_id,
                              const ValidationResult& result,
                              std::chrono::steady_clock::time_point detection_start);
    
    /**
     * @brief Calculate moving statistics for noise detection
     */
    struct MovingStatistics {
        std::deque<double> values;
        size_t window_size;
        double sum;
        double sum_squared;
        
        void addValue(double value);
        double getMean() const;
        double getStdDev() const;
        double getRMS() const;
    };
    
    // Configuration storage
    std::unordered_map<std::string, ValidationConfig> validation_configs_;
    
    // Validation state for each sensor
    std::unordered_map<std::string, SensorValidationState> validation_states_;
    
    // Previous sensor readings for rate/frozen detection
    std::unordered_map<std::string, std::pair<SensorData, std::chrono::steady_clock::time_point>> previous_readings_;
    
    // Moving statistics for spike/noise detection
    std::unordered_map<std::string, MovingStatistics> sensor_statistics_;
    
    // Reasonableness bounds checker
    std::shared_ptr<SensorReasonablenessBounds> reasonableness_bounds_;
    
    // Real-time metrics
    mutable RealTimeValidationMetrics real_time_metrics_;
    
    // Compliance statistics
    mutable ComplianceStatistics compliance_stats_;
    
    // Thread safety
    mutable std::mutex mutex_;
    
    // Timing enforcement
    std::chrono::steady_clock::time_point last_validation_cycle_;
    std::atomic<bool> timing_monitor_active_;
};

} // namespace ap

#endif // SENSOR_VALIDATION_MANAGER_H