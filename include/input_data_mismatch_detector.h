#ifndef INPUT_DATA_MISMATCH_DETECTOR_H
#define INPUT_DATA_MISMATCH_DETECTOR_H

#include "ap_types.h"
#include "reference_instrumentation_comparison_framework.h"
#include <chrono>
#include <vector>
#include <unordered_map>
#include <memory>
#include <mutex>
#include <deque>

namespace ap {

/**
 * @brief Mismatch severity levels
 */
enum class MismatchSeverity {
    NONE,       // No mismatch detected
    MINOR,      // Within acceptable tolerance
    MODERATE,   // Approaching limits
    SEVERE,     // Exceeds operational limits
    CRITICAL    // Safety-critical mismatch
};

/**
 * @brief Type of sensor data mismatch
 */
enum class MismatchType {
    VALUE_DEVIATION,    // Values differ beyond threshold
    RATE_DEVIATION,     // Rate of change differs
    FROZEN_SENSOR,      // Sensor value not changing
    SPIKE_DETECTED,     // Sudden value spike
    DRIFT_DETECTED,     // Gradual drift between sensors
    NOISE_EXCESSIVE,    // Excessive noise on sensor
    PHASE_SHIFT,        // Time delay between sensors
    INTERMITTENT        // Intermittent mismatch
};

/**
 * @brief Input data mismatch details
 */
struct InputDataMismatch {
    std::string parameter_name;
    MismatchType type;
    MismatchSeverity severity;
    double channel_a_value;
    double channel_b_value;
    double deviation;
    double threshold;
    std::chrono::steady_clock::time_point detection_time;
    int consecutive_occurrences;
    bool is_persistent;
};

/**
 * @brief Sensor validation criteria
 */
struct SensorValidationCriteria {
    double value_tolerance;      // Absolute value tolerance
    double rate_tolerance;       // Rate of change tolerance
    double noise_threshold;      // Noise level threshold
    Milliseconds freeze_timeout; // Time before declaring frozen
    int spike_filter_samples;    // Samples for spike detection
    double drift_rate_limit;     // Maximum drift rate
};

/**
 * @brief Mismatch detection configuration
 */
struct MismatchDetectionConfig {
    // Sensor-specific criteria
    std::unordered_map<std::string, SensorValidationCriteria> sensor_criteria;

    // Global settings
    Milliseconds detection_window_ms = 100.0;    // Detection time window
    int min_consecutive_samples = 3;             // Min samples for detection
    double phase_shift_tolerance_ms = 10.0;      // Max phase shift allowed
    bool enable_adaptive_thresholds = true;      // Adaptive threshold adjustment
    bool enable_sensor_fusion = true;            // Use sensor fusion for validation
};

/**
 * @brief Sensor health assessment
 */
struct SensorHealthAssessment {
    std::string sensor_name;
    double health_score;         // 0.0 to 1.0
    bool is_healthy;
    std::vector<std::string> issues;
    std::chrono::steady_clock::time_point assessment_time;
};

/**
 * @brief Channel sensor data snapshot
 */
struct ChannelSensorSnapshot {
    int channel_id;
    SensorData sensor_data;
    std::chrono::steady_clock::time_point timestamp;
    bool data_valid;
};

/**
 * @brief Mismatch detection statistics
 */
struct MismatchDetectionStats {
    uint64_t total_comparisons;
    uint64_t total_mismatches;
    std::unordered_map<std::string, uint64_t> mismatch_counts_by_parameter;
    std::unordered_map<MismatchType, uint64_t> mismatch_counts_by_type;
    double average_detection_time_ms;
    std::chrono::steady_clock::time_point last_mismatch_time;
};

/**
 * @brief Input data mismatch detector for dual-redundant channels
 *
 * Provides comprehensive detection and analysis of input data mismatches
 * between redundant FCC channels. Implements various detection algorithms
 * including value deviation, rate deviation, sensor freezing, spike detection,
 * and drift analysis.
 *
 * Features:
 * - Multi-algorithm mismatch detection
 * - Adaptive threshold adjustment
 * - Sensor health assessment
 * - Historical data analysis
 * - Statistical mismatch tracking
 *
 * Requirements addressed:
 * - FCC-1.3.4: Input data mismatch detection between channels
 * - FCC-1.3.3: Detection within 100ms requirement
 *
 * DAL: A (safety-critical)
 */
class InputDataMismatchDetector {
public:
    /**
     * @brief Constructor
     * @param config Mismatch detection configuration
     */
    explicit InputDataMismatchDetector(const MismatchDetectionConfig& config);

    ~InputDataMismatchDetector() = default;

    /**
     * @brief Initialize the mismatch detector
     * @return Status code
     */
    StatusCode initialize();

    /**
     * @brief Detect mismatches between channel sensor data
     * @param channel_a_data Channel A sensor snapshot
     * @param channel_b_data Channel B sensor snapshot
     * @return Vector of detected mismatches
     */
    std::vector<InputDataMismatch> detectMismatches(
        const ChannelSensorSnapshot& channel_a_data,
        const ChannelSensorSnapshot& channel_b_data);

    /**
     * @brief Assess sensor health across channels
     * @param sensor_name Sensor to assess
     * @return Health assessment
     */
    SensorHealthAssessment assessSensorHealth(const std::string& sensor_name) const;

    /**
     * @brief Get overall sensor health status
     * @return Map of sensor names to health assessments
     */
    std::unordered_map<std::string, SensorHealthAssessment> getOverallSensorHealth() const;

    /**
     * @brief Update adaptive thresholds based on conditions
     * @param flight_phase Current flight phase
     * @param environmental_conditions Environmental conditions
     */
    void updateAdaptiveThresholds(FlightPhase flight_phase,
                                 const sensors::validation::EnvironmentalConditions& environmental_conditions);

    /**
     * @brief Get mismatch detection statistics
     * @return Current statistics
     */
    MismatchDetectionStats getStatistics() const;

    /**
     * @brief Clear mismatch history
     */
    void clearHistory() {
        std::lock_guard<std::mutex> lock(mutex_);
        sensor_history_.clear();
        mismatch_history_.clear();
    }

    /**
     * @brief Set sensor validation criteria
     * @param sensor_name Sensor name
     * @param criteria Validation criteria
     */
    void setSensorCriteria(const std::string& sensor_name,
                          const SensorValidationCriteria& criteria);

    /**
     * @brief Check if a specific sensor has persistent mismatches
     * @param sensor_name Sensor to check
     * @return true if persistent mismatches detected
     */
    bool hasPersistentMismatch(const std::string& sensor_name) const;

    /**
     * @brief Get recent mismatch history
     * @return Vector of recent mismatches
     */
    std::vector<InputDataMismatch> getMismatchHistory() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return std::vector<InputDataMismatch>(mismatch_history_.begin(),
                                            mismatch_history_.end());
    }

private:
    /**
     * @brief Detect value deviation between channels
     * @param param_name Parameter name
     * @param value_a Channel A value
     * @param value_b Channel B value
     * @param threshold Deviation threshold
     * @return Optional mismatch if detected
     */
    std::optional<InputDataMismatch> detectValueDeviation(
        const std::string& param_name,
        double value_a, double value_b,
        double threshold);

    /**
     * @brief Detect rate of change deviation
     * @param param_name Parameter name
     * @param channel_a Channel A ID
     * @param channel_b Channel B ID
     * @return Optional mismatch if detected
     */
    std::optional<InputDataMismatch> detectRateDeviation(
        const std::string& param_name,
        int channel_a, int channel_b);

    /**
     * @brief Detect frozen sensor condition
     * @param param_name Parameter name
     * @param channel_id Channel ID
     * @return true if sensor appears frozen
     */
    bool detectFrozenSensor(const std::string& param_name, int channel_id);

    /**
     * @brief Detect sensor value spike
     * @param param_name Parameter name
     * @param channel_id Channel ID
     * @param current_value Current sensor value
     * @return true if spike detected
     */
    bool detectSpike(const std::string& param_name, int channel_id,
                    double current_value);

    /**
     * @brief Detect sensor drift between channels
     * @param param_name Parameter name
     * @param channel_a Channel A ID
     * @param channel_b Channel B ID
     * @return Drift rate if significant
     */
    std::optional<double> detectDrift(const std::string& param_name,
                                     int channel_a, int channel_b);

    /**
     * @brief Calculate noise level for sensor
     * @param param_name Parameter name
     * @param channel_id Channel ID
     * @return Noise level metric
     */
    double calculateNoiseLevel(const std::string& param_name, int channel_id);

    /**
     * @brief Detect phase shift between channels
     * @param param_name Parameter name
     * @param channel_a Channel A ID
     * @param channel_b Channel B ID
     * @return Phase shift in milliseconds
     */
    double detectPhaseShift(const std::string& param_name,
                           int channel_a, int channel_b);

    /**
     * @brief Determine mismatch severity
     * @param deviation Deviation value
     * @param threshold Base threshold
     * @return Severity level
     */
    MismatchSeverity determineSeverity(double deviation, double threshold);

    /**
     * @brief Update sensor history
     * @param channel_id Channel ID
     * @param sensor_data Sensor data snapshot
     */
    void updateSensorHistory(int channel_id, const SensorData& sensor_data);

    /**
     * @brief Update mismatch history
     * @param mismatch Detected mismatch
     */
    void updateMismatchHistory(const InputDataMismatch& mismatch);

    /**
     * @brief Get sensor value by name
     * @param sensor_data Sensor data structure
     * @param param_name Parameter name
     * @return Sensor value
     */
    double getSensorValue(const SensorData& sensor_data,
                         const std::string& param_name) const;

    /**
     * @brief Calculate rate of change for parameter
     * @param param_name Parameter name
     * @param channel_id Channel ID
     * @return Rate of change
     */
    double calculateRateOfChange(const std::string& param_name, int channel_id);

    // Configuration
    MismatchDetectionConfig config_;

    // Sensor history for trend analysis
    struct SensorHistoryEntry {
        double value;
        std::chrono::steady_clock::time_point timestamp;
    };

    using SensorHistory = std::deque<SensorHistoryEntry>;
    std::unordered_map<std::string, std::unordered_map<int, SensorHistory>> sensor_history_;

    // Mismatch history
    static constexpr size_t MAX_MISMATCH_HISTORY = 1000;
    std::deque<InputDataMismatch> mismatch_history_;

    // Statistics
    mutable std::mutex mutex_;
    MismatchDetectionStats stats_;

    // Adaptive thresholds
    std::unordered_map<std::string, double> adaptive_thresholds_;

    // Consecutive mismatch tracking
    std::unordered_map<std::string, int> consecutive_mismatch_counts_;

    // Last values for change detection
    std::unordered_map<std::string, std::unordered_map<int, double>> last_values_;
    std::unordered_map<std::string, std::unordered_map<int,
        std::chrono::steady_clock::time_point>> last_update_times_;
};

} // namespace ap

#endif // INPUT_DATA_MISMATCH_DETECTOR_H