#ifndef SENSOR_VALIDATION_MANAGER_H
#define SENSOR_VALIDATION_MANAGER_H

#include "ap_types.h"
#include "sensor_reasonableness_bounds.h"
#include "sensor_timing_validation.h"
#include <chrono>
#include <memory>
#include <mutex>
#include <string>
#include <unordered_map>
#include <vector>
#include <array>
#include <deque>
#include <atomic>
#include <optional>
#include <cstdint>
#include <functional>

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
    static constexpr double FROZEN_DETECTION_INTERVAL_MS =
        MAX_FAULT_DETECTION_TIME_MS - SensorTimingValidation::MAX_PERIOD_MS -
        SensorTimingValidation::MAX_PIPELINE_LATENCY_MS;
    static_assert(FROZEN_DETECTION_INTERVAL_MS > 0.0);
    static constexpr double MAX_CREW_ALERT_TIME_MS = 500.0;
    static constexpr size_t FAULT_TIMING_HISTORY_SIZE = 50000;
    enum class AirspeedEncoding { DIRECT, ARINC429 };
    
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
        bool is_valid{true};
        ValidationFailureType failure_type{ValidationFailureType::NO_FAILURE};
        double confidence_factor{1.0};
        std::string failure_details;
        std::chrono::steady_clock::time_point validation_time;
        double validation_latency_ms{0.0};
    };

    /**
     * @brief Timing evidence for one detected sensor fault
     *
     * The occurrence time is the injected fault time when supplied by the
     * source. Otherwise the estimate uses the start of the unchanged interval
     * for frozen readings or the first invalid sample for other faults. A crew
     * alert is recorded only after the publisher confirms delivery.
     */
    struct FaultTimingRecord {
        uint64_t event_id{0};
        std::string sensor_id;
        ValidationFailureType failure_type{ValidationFailureType::NO_FAILURE};
        std::chrono::steady_clock::time_point fault_occurrence_time{};
        std::chrono::steady_clock::time_point detection_time{};
        std::chrono::steady_clock::time_point crew_alert_time{};
        double fault_to_detection_ms{0.0};
        double fault_to_crew_alert_ms{0.0};
        double detection_to_crew_alert_ms{0.0};
        bool occurrence_time_is_estimated{true};
        bool detection_within_200ms{false};
        bool crew_alert_recorded{false};
        bool crew_alert_within_500ms{false};
    };

    /**
     * @brief Summary of occurrence, detection, and crew alert timing evidence
     */
    struct FaultTimingStatistics {
        size_t detected_faults{0};
        size_t detections_within_200ms{0};
        size_t detection_timing_violations{0};
        size_t crew_alerts_recorded{0};
        size_t crew_alerts_within_500ms{0};
        size_t crew_alert_timing_violations{0};
        size_t faults_without_crew_alert{0};
        size_t estimated_occurrence_times{0};
        double detection_compliance_percentage{0.0};
        double crew_alert_compliance_percentage{0.0};
        double average_fault_to_detection_ms{0.0};
        double maximum_fault_to_detection_ms{0.0};
        double average_fault_to_crew_alert_ms{0.0};
        double average_detection_to_crew_alert_ms{0.0};
    };

    using CrewAlertDispatcher = std::function<std::optional<std::chrono::steady_clock::time_point>(
        const FaultTimingRecord&)>;
    
    /**
     * @brief Real-time sensor validation state
     */
    struct SensorValidationState {
        std::string sensor_id;
        bool is_currently_valid{true};
        ValidationFailureType current_failure{ValidationFailureType::NO_FAILURE};
        std::chrono::steady_clock::time_point last_valid_time{};
        std::chrono::steady_clock::time_point failure_detection_start{};
        std::chrono::steady_clock::time_point failure_flagged_time{};
        std::chrono::steady_clock::time_point crew_alert_time{};
        double time_to_flag_ms{0.0};
        int consecutive_failures{0};
        std::deque<ValidationResult> recent_validations;
        double average_confidence{1.0};
        uint64_t fault_event_id{0};
        bool occurrence_time_is_estimated{true};
        bool crew_alert_recorded{false};
        
        // Statistics for 200ms compliance monitoring
        int total_validations{0};
        int violations_200ms{0};
        double max_detection_time_ms{0.0};
        double avg_detection_time_ms{0.0};
    };
    
    /**
     * @brief Configuration for sensor validation
     */
    struct ValidationConfig {
        std::string sensor_type;
        bool enable_range_check{false};
        bool enable_rate_check{false};
        bool enable_spike_detection{false};
        bool enable_noise_detection{false};
        bool enable_frozen_detection{false};
        bool enable_cross_check{false};
        
        // Thresholds
        double spike_threshold_sigma{0.0};
        double noise_threshold_rms{0.0};
        double frozen_time_threshold_ms{0.0};
        int consecutive_failures_allowed{0};
        
        // Cross-check parameters
        std::vector<std::string> cross_check_sensors;
        double cross_check_tolerance{0.0};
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
     * @param motion_data Motion channels from the same acquisition as the isolated field
     * @param observation_time Observation clock for acquisition freshness checks
     * @return Validation result
     */
    ValidationResult validateSensorData(const std::string& sensor_id,
                                       const std::string& sensor_type,
                                       const SensorData& current_data,
                                       std::chrono::steady_clock::time_point timestamp = std::chrono::steady_clock::now(),
                                       std::optional<std::chrono::steady_clock::time_point> fault_occurrence_time = std::nullopt,
                                       AirspeedEncoding encoding = AirspeedEncoding::DIRECT,
                                       const SensorData* motion_data = nullptr,
                                       std::optional<std::chrono::steady_clock::time_point> observation_time = std::nullopt);
    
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
     * @brief Record confirmation that a detected fault was presented to the crew
     * @param event_id Fault event identifier from SensorValidationState
     * @param alert_time Time the crew facing alert was presented
     * @return Status code
     */
    StatusCode recordCrewAlert(
        uint64_t event_id,
        std::chrono::steady_clock::time_point alert_time = std::chrono::steady_clock::now());

    /**
     * @brief Get retained fault timing records
     */
    std::vector<FaultTimingRecord> getFaultTimingHistory() const;

    /**
     * @brief Get timing evidence for detection and crew alert delivery
     */
    FaultTimingStatistics getFaultTimingStatistics() const;

    /**
     * @brief Set the crew alert output used when a sensor fault is detected
     *
     * The dispatcher must return promptly. Return a presentation timestamp
     * when delivery is confirmed, or no value when delivery will be reported
     * later with recordCrewAlert.
     */
    void setCrewAlertDispatcher(CrewAlertDispatcher dispatcher);
    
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
                                  const SensorData& data,
                                  const SensorData* flight_phase_context);
    
    /**
     * @brief Perform rate of change validation
     */
    ValidationResult validateRate(const std::string& sensor_id,
                                 const std::string& sensor_type,
                                 const SensorData& current_data,
                                 const SensorData& previous_data,
                                 double dt,
                                 const SensorData* flight_phase_context);
    
    struct MovingStatistics {
        struct Sample {
            TimePoint timestamp;
            double value;
        };
        std::array<Sample, 20> samples{};
        size_t count{0};
        size_t next{0};

        struct Trend {
            double expected;
            double rms;
            double residual_sigma;
            double step;
        };

        void addValue(TimePoint timestamp, double value);
        Trend fitTrend() const;
    };

    ValidationResult detectSpike(const MovingStatistics::Trend& trend,
                                 double value, double threshold, AirspeedEncoding encoding) const;
    ValidationResult detectNoise(double rms, double threshold) const;

    struct FrozenMeasurement {
        std::array<double, 3> values{};
        TimePoint unchanged_since{};
        std::optional<double> inertial_speed_knots;
        bool flagged{false};
    };

    ValidationResult detectFrozenValue(FrozenMeasurement& anchor,
                                       const std::string& sensor_type,
                                       const SensorData& current_data,
                                       TimePoint timestamp, double threshold_ms,
                                       AirspeedEncoding encoding,
                                       const SensorData& motion_data) const;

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
                              std::optional<TimePoint> fault_occurrence_time,
                              std::optional<TimePoint> inferred_occurrence_time,
                              int failures_allowed, bool revised_vote);
    
    // Configuration storage
    std::unordered_map<std::string, ValidationConfig> validation_configs_;
    
    // Validation state for each sensor
    std::unordered_map<std::string, SensorValidationState> validation_states_;
    
    struct Reading {
        SensorData data;
        TimePoint timestamp;
    };
    struct ReadingHistory {
        TimePoint last_observed{};
        std::optional<Reading> latest;
        std::optional<Reading> previous;
        FrozenMeasurement frozen;
        FrozenMeasurement prior_frozen;
    };
    std::unordered_map<std::string, ReadingHistory> previous_readings_;
    
    // Moving statistics for spike/noise detection
    std::unordered_map<std::string, MovingStatistics> sensor_statistics_;
    
    // Reasonableness bounds checker
    std::shared_ptr<SensorReasonablenessBounds> reasonableness_bounds_;
    
    // Real-time metrics
    mutable RealTimeValidationMetrics real_time_metrics_;
    
    // Compliance statistics
    mutable ComplianceStatistics compliance_stats_;

    // Retained timing evidence for detected sensor faults
    std::deque<FaultTimingRecord> fault_timing_history_;
    uint64_t next_fault_event_id_{1};
    CrewAlertDispatcher crew_alert_dispatcher_;
    
    // Thread safety
    mutable std::mutex mutex_;
    
    // Timing enforcement
    std::chrono::steady_clock::time_point last_validation_cycle_;
    std::atomic<bool> timing_monitor_active_;
};

} // namespace ap

#endif // SENSOR_VALIDATION_MANAGER_H
