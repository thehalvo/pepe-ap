#ifndef SPS_SENSOR_FUSION_INTERFACE_H
#define SPS_SENSOR_FUSION_INTERFACE_H

#include "ap_types.h"
#include "sensor_redundancy.h"
#include "sensor_voting_algorithms.h"
#include <chrono>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <unordered_map>
#include <vector>

namespace ap {

inline bool isFreshSPSSensorTimestamp(TimePoint timestamp,
                                     TimePoint now,
                                     double maximum_age_ms) {
    if (timestamp == TimePoint{}) {
        return true;
    }
    if (timestamp > now || maximum_age_ms < 0.0) {
        return false;
    }
    return std::chrono::duration<double, std::milli>(now - timestamp).count() <=
           maximum_age_ms;
}

// Forward declarations
class KalmanFilter;
class DataFusionManager;

/**
 * @brief Sensor source identification for SPS data provenance tracking
 *
 * Identifies the specific sensor(s) that contributed to a fused value,
 * providing full visibility into data sources for safety critical stall detection.
 *
 * @requirement [FR-SIF-06] Flag invalid or spurious sensor data
 * @requirement [SR-SP-05] Redundant AoA sensing for stall detection
 *
 * DAL: A (catastrophic failure condition)
 */
enum class SPSSensorSource {
    UNKNOWN,                    // Source not determined
    PRIMARY,                    // Primary sensor channel
    SECONDARY,                  // Secondary sensor channel
    TERTIARY,                   // Tertiary sensor channel
    VOTED_AVERAGE,              // Average of multiple sensors
    VOTED_MEDIAN,               // Median selected value
    VOTED_MAJORITY,             // Majority vote result
    ANALYTICAL_MODEL,           // Derived from analytical model
    KALMAN_FILTERED,            // Output from Kalman filter fusion
    COMPLEMENTARY_FILTERED,     // Output from complementary filter
    BACKUP_COMPUTED,            // Backup computed value (e.g., airspeed derived AoA)
    DEGRADED_SINGLE             // Single sensor in degraded mode
};

/**
 * @brief Sensor selection decision record for audit and diagnostics
 *
 * Records how and why a particular sensor source was selected for use,
 * providing traceability for certification compliance.
 */
struct SPSSensorSelectionDecision {
    SPSSensorSource selected_source;        // Which source was selected
    std::string selection_reason;           // Why this source was selected
    std::vector<SPSSensorSource> rejected_sources;  // Sources that were not used
    std::vector<std::string> rejection_reasons;     // Why each was rejected
    std::chrono::steady_clock::time_point decision_time;  // When decision was made
    double selection_confidence;            // Confidence in selection (0.0 to 1.0)
    bool forced_selection;                  // Selection was forced due to constraints
};

/**
 * @brief Individual sensor channel data with quality metrics
 *
 * Provides full visibility into each sensor channel's data before fusion,
 * allowing SPS to validate and track individual sensor contributions.
 */
struct SPSSensorChannelData {
    std::string sensor_id;                  // Unique sensor identifier
    SPSSensorSource source_type;            // Type of this sensor source
    double raw_value;                       // Raw sensor reading
    double filtered_value;                  // Filtered/processed value
    double uncertainty;                     // Measurement uncertainty (1 sigma)
    SensorHealth health;                    // Current health status
    double quality_factor;                  // Quality factor (0.0 to 1.0)
    bool is_valid;                          // Whether data is valid for use
    bool contributed_to_fusion;             // Whether this sensor contributed to fusion
    std::chrono::steady_clock::time_point timestamp;  // Measurement timestamp
    double latency_ms;                      // Measurement latency in milliseconds
};

/**
 * @brief SPS specific fused sensor data with full provenance tracking
 *
 * Contains all sensor values needed by SPS for stall detection with
 * complete traceability to source sensors and fusion decisions.
 *
 * @requirement [IR-SP-01] Receive angle of attack data from the sensor fusion subsystem
 * @requirement [IR-SP-02] Receive airspeed data from the sensor fusion subsystem
 * @requirement [SR-SP-05] Redundant AoA sensing for stall detection
 * @requirement [FR-SP-03] Monitor pitch rates to identify approach to stall
 */
struct SPSFusedSensorData {
    // Primary AoA data with provenance
    double aoa_deg;                         // Fused angle of attack (degrees)
    double aoa_uncertainty_deg;             // AoA uncertainty (degrees, 1 sigma)
    SPSSensorSource aoa_source;             // Source of AoA value
    SPSSensorSelectionDecision aoa_selection;  // How AoA source was selected
    std::vector<SPSSensorChannelData> aoa_channels;  // All AoA sensor channels

    // Airspeed data with provenance
    double airspeed_kts;                    // Fused airspeed (knots)
    double airspeed_uncertainty_kts;        // Airspeed uncertainty (knots, 1 sigma)
    SPSSensorSource airspeed_source;        // Source of airspeed value
    SPSSensorSelectionDecision airspeed_selection;  // Airspeed source selection
    std::vector<SPSSensorChannelData> airspeed_channels;  // All airspeed channels

    // Pitch rate data with provenance
    double pitch_rate_deg_s;                // Fused pitch rate (deg/s)
    double pitch_rate_uncertainty_deg_s;    // Pitch rate uncertainty
    SPSSensorSource pitch_rate_source;      // Source of pitch rate
    std::vector<SPSSensorChannelData> pitch_rate_channels;  // Pitch rate channels

    // Additional state data for stall prediction
    double altitude_ft;                     // Barometric altitude (feet)
    double vertical_speed_fpm;              // Vertical speed (feet/minute)
    double mach_number;                     // Current Mach number
    double dynamic_pressure_psf;            // Dynamic pressure (lb/sq ft)

    // Aircraft configuration state
    double flap_position_deg;               // Flap deflection (degrees)
    bool gear_down;                         // Landing gear status
    bool slats_extended;                    // Slat position
    double weight_lbs;                      // Current aircraft weight
    double cg_percent_mac;                  // CG position (percent MAC)

    // Overall fusion quality metrics
    double overall_confidence;              // Overall data confidence (0.0 to 1.0)
    bool meets_sps_requirements;            // Whether data meets SPS requirements
    std::string quality_assessment;         // Human readable quality assessment
    std::chrono::steady_clock::time_point fusion_time;  // When fusion was performed
    double fusion_latency_ms;               // Time to complete fusion

    // Degradation tracking
    bool degraded_mode;                     // Operating in degraded mode
    std::string degradation_reason;         // Reason for degradation if applicable
    int valid_aoa_sensor_count;             // Number of valid AoA sensors
    int valid_airspeed_sensor_count;        // Number of valid airspeed sensors
};

/**
 * @brief SPS sensor fusion requirements contract
 *
 * Defines the minimum requirements that sensor fusion providers must meet
 * to supply valid data to the Stall Protection System.
 *
 * @requirement [IR-SP-01] Receive angle of attack data from the sensor fusion subsystem
 * @requirement [IR-SP-02] Receive airspeed data from the sensor fusion subsystem
 * @requirement [SR-SP-05] Redundant AoA sensing for stall detection
 * @requirement [DR-SP-04] AoA based stall warning with airspeed backup
 *
 * DAL: A (catastrophic failure condition)
 */
struct SPSSensorFusionContract {
    // Minimum sensor requirements
    int min_aoa_sensors_required;           // Minimum valid AoA sensors
    int min_airspeed_sensors_required;      // Minimum valid airspeed sensors
    bool require_pitch_rate;                // Whether pitch rate is mandatory

    // Data quality thresholds
    double max_aoa_uncertainty_deg;         // Maximum acceptable AoA uncertainty
    double max_airspeed_uncertainty_kts;    // Maximum acceptable airspeed uncertainty
    double max_sensor_latency_ms;           // Maximum acceptable sensor latency
    double min_confidence_threshold;        // Minimum overall confidence required

    // Redundancy requirements
    RedundancyLevel required_aoa_redundancy;    // Required AoA redundancy level
    RedundancyLevel required_airspeed_redundancy;  // Required airspeed redundancy

    // Update rate requirements
    double min_update_rate_hz;              // Minimum data update rate
    double max_data_age_ms;                 // Maximum acceptable data age

    // Voting requirements
    VotingAlgorithm preferred_voting_algorithm;  // Preferred voting method
    double voting_threshold_percent;        // Agreement threshold for voting

    // Backup and fallback requirements
    bool require_analytical_backup;         // Whether analytical backup is required
    bool allow_single_sensor_operation;     // Whether single sensor mode is allowed
    double single_sensor_confidence_penalty;  // Confidence penalty for single sensor

    // Default constructor with DO-178C DAL A requirements
    SPSSensorFusionContract()
        : min_aoa_sensors_required(2),
          min_airspeed_sensors_required(2),
          require_pitch_rate(true),
          max_aoa_uncertainty_deg(1.0),
          max_airspeed_uncertainty_kts(3.0),
          max_sensor_latency_ms(50.0),
          min_confidence_threshold(0.7),
          required_aoa_redundancy(RedundancyLevel::TRIPLEX),
          required_airspeed_redundancy(RedundancyLevel::DUPLEX),
          min_update_rate_hz(50.0),
          max_data_age_ms(100.0),
          preferred_voting_algorithm(VotingAlgorithm::MEDIAN_SELECT),
          voting_threshold_percent(5.0),
          require_analytical_backup(true),
          allow_single_sensor_operation(true),
          single_sensor_confidence_penalty(0.3) {}
};

/**
 * @brief Contract validation result with detailed diagnostics
 */
struct SPSContractValidationResult {
    bool contract_satisfied;                // Whether contract is fully met
    std::vector<std::string> violations;    // List of contract violations
    std::vector<std::string> warnings;      // Non critical warnings
    double compliance_score;                // Overall compliance (0.0 to 1.0)
    std::chrono::steady_clock::time_point validation_time;
};

/**
 * @brief Callback type for sensor fusion data updates
 */
using SPSSensorFusionCallback = std::function<void(const SPSFusedSensorData&)>;

/**
 * @brief Callback type for contract violation notifications
 */
using SPSContractViolationCallback = std::function<void(const SPSContractValidationResult&)>;

/**
 * @brief Interface for SPS specific sensor fusion providers
 *
 * Defines the explicit contract between the Stall Protection System and
 * its sensor fusion data providers. Implementations must provide full
 * visibility into sensor selection, voting decisions, and data provenance.
 *
 * This interface ensures SPS has:
 * 1. Explicit knowledge of which sensors contributed to each value
 * 2. Visibility into voting and selection decisions
 * 3. Quality metrics specific to stall detection requirements
 * 4. Contract validation for sensor fusion requirements
 *
 * @requirement [IR-SP-01] Receive angle of attack data from the sensor fusion subsystem
 * @requirement [IR-SP-02] Receive airspeed data from the sensor fusion subsystem
 * @requirement [SR-SP-05] Redundant AoA sensing for stall detection
 * @requirement [DR-SP-04] AoA based stall warning with airspeed backup
 * @requirement [FR-SP-03] Monitor pitch rates to identify approach to stall
 *
 * DAL: A (catastrophic failure condition)
 */
class ISPSSensorFusionInterface {
public:
    virtual ~ISPSSensorFusionInterface() = default;

    /**
     * @brief Initialize the sensor fusion interface
     * @param contract The SPS sensor fusion requirements contract
     * @return Status code indicating success or failure
     */
    virtual StatusCode initialize(const SPSSensorFusionContract& contract) = 0;

    /**
     * @brief Get the current contract being used
     * @return Current sensor fusion contract
     */
    virtual SPSSensorFusionContract getContract() const = 0;

    /**
     * @brief Update the contract requirements
     * @param contract New contract requirements
     * @return Status code indicating success or failure
     */
    virtual StatusCode updateContract(const SPSSensorFusionContract& contract) = 0;

    /**
     * @brief Validate current sensor fusion state against contract
     * @return Validation result with detailed diagnostics
     */
    virtual SPSContractValidationResult validateContract() const = 0;

    /**
     * @brief Get fused sensor data with full provenance tracking
     * @return Fused sensor data with source information
     */
    virtual SPSFusedSensorData getFusedData() const = 0;

    /**
     * @brief Update sensor fusion with new raw sensor data
     * @param sensor_data Raw sensor data from all channels
     * @return Status code indicating success or failure
     */
    virtual StatusCode update(const SensorData& sensor_data) = 0;

    /**
     * @brief Update with explicit sensor status for redundancy tracking
     * @param sensor_data Raw sensor data
     * @param sensor_status Individual sensor validity status
     * @return Status code indicating success or failure
     */
    virtual StatusCode updateWithStatus(const SensorData& sensor_data,
                                        const SensorStatus& sensor_status) = 0;

    /**
     * @brief Get individual sensor channel data for a specific measurement
     * @param measurement_type Type of measurement (e.g., "aoa", "airspeed")
     * @return Vector of channel data for all sensors of that type
     */
    virtual std::vector<SPSSensorChannelData> getChannelData(
        const std::string& measurement_type) const = 0;

    /**
     * @brief Get the selection decision for a specific measurement
     * @param measurement_type Type of measurement
     * @return Selection decision record
     */
    virtual SPSSensorSelectionDecision getSelectionDecision(
        const std::string& measurement_type) const = 0;

    /**
     * @brief Check if minimum redundancy is available for SPS operation
     * @return true if minimum redundancy requirements are met
     */
    virtual bool hasMinimumRedundancy() const = 0;

    /**
     * @brief Check if backup data sources are available
     * @return true if backup sources are available
     */
    virtual bool hasBackupAvailable() const = 0;

    /**
     * @brief Get current operational mode (normal, degraded, backup)
     * @return String describing current mode
     */
    virtual std::string getOperationalMode() const = 0;

    /**
     * @brief Get voting result for AoA sensors
     * @return Voting result with full diagnostics
     */
    virtual SensorVotingAlgorithms::VotingResult getAoAVotingResult() const = 0;

    /**
     * @brief Get voting result for airspeed sensors
     * @return Voting result with full diagnostics
     */
    virtual SensorVotingAlgorithms::VotingResult getAirspeedVotingResult() const = 0;

    /**
     * @brief Force use of specific sensor source for testing or override
     * @param measurement_type Type of measurement
     * @param source Source to force
     * @param reason Reason for forcing (logged for traceability)
     * @return Status code indicating success or failure
     */
    virtual StatusCode forceSensorSource(const std::string& measurement_type,
                                         SPSSensorSource source,
                                         const std::string& reason) = 0;

    /**
     * @brief Clear any forced sensor selections
     * @return Status code indicating success or failure
     */
    virtual StatusCode clearForcedSelections() = 0;

    /**
     * @brief Register callback for data update notifications
     * @param callback Function to call when new data is available
     * @return Status code indicating success or failure
     */
    virtual StatusCode registerUpdateCallback(SPSSensorFusionCallback callback) = 0;

    /**
     * @brief Register callback for contract violation notifications
     * @param callback Function to call when contract is violated
     * @return Status code indicating success or failure
     */
    virtual StatusCode registerViolationCallback(SPSContractViolationCallback callback) = 0;

    /**
     * @brief Get fusion performance metrics for certification
     * @return Map of metric names to values
     */
    virtual std::unordered_map<std::string, double> getPerformanceMetrics() const = 0;

    /**
     * @brief Get fusion history for post-flight analysis
     * @param max_entries Maximum number of history entries to return
     * @return Vector of historical fusion data
     */
    virtual std::vector<SPSFusedSensorData> getFusionHistory(size_t max_entries) const = 0;

    /**
     * @brief Check if interface is properly initialized and ready
     * @return true if ready for operation
     */
    virtual bool isReady() const = 0;

    /**
     * @brief Get the underlying Kalman filter (if available)
     * @return Pointer to Kalman filter or nullptr
     */
    virtual KalmanFilter* getKalmanFilter() const = 0;

    /**
     * @brief Set external Kalman filter for data fusion
     * @param filter Pointer to Kalman filter
     */
    virtual void setKalmanFilter(KalmanFilter* filter) = 0;
};

/**
 * @brief Standard implementation of SPS sensor fusion interface
 *
 * Wraps existing data fusion infrastructure (KalmanFilter, SensorVotingAlgorithms)
 * with SPS specific interface and provenance tracking.
 *
 * DAL: A (catastrophic failure condition)
 */
class SPSSensorFusionProvider : public ISPSSensorFusionInterface {
public:
    SPSSensorFusionProvider();
    ~SPSSensorFusionProvider() override;

    // ISPSSensorFusionInterface implementation
    StatusCode initialize(const SPSSensorFusionContract& contract) override;
    SPSSensorFusionContract getContract() const override;
    StatusCode updateContract(const SPSSensorFusionContract& contract) override;
    SPSContractValidationResult validateContract() const override;
    SPSFusedSensorData getFusedData() const override;
    StatusCode update(const SensorData& sensor_data) override;
    StatusCode updateWithStatus(const SensorData& sensor_data,
                                const SensorStatus& sensor_status) override;
    std::vector<SPSSensorChannelData> getChannelData(
        const std::string& measurement_type) const override;
    SPSSensorSelectionDecision getSelectionDecision(
        const std::string& measurement_type) const override;
    bool hasMinimumRedundancy() const override;
    bool hasBackupAvailable() const override;
    std::string getOperationalMode() const override;
    SensorVotingAlgorithms::VotingResult getAoAVotingResult() const override;
    SensorVotingAlgorithms::VotingResult getAirspeedVotingResult() const override;
    StatusCode forceSensorSource(const std::string& measurement_type,
                                 SPSSensorSource source,
                                 const std::string& reason) override;
    StatusCode clearForcedSelections() override;
    StatusCode registerUpdateCallback(SPSSensorFusionCallback callback) override;
    StatusCode registerViolationCallback(SPSContractViolationCallback callback) override;
    std::unordered_map<std::string, double> getPerformanceMetrics() const override;
    std::vector<SPSFusedSensorData> getFusionHistory(size_t max_entries) const override;
    bool isReady() const override;
    KalmanFilter* getKalmanFilter() const override;
    void setKalmanFilter(KalmanFilter* filter) override;

private:
    // Contract and state
    SPSSensorFusionContract contract_;
    bool initialized_;
    std::string operational_mode_;

    // External data fusion components
    KalmanFilter* kalman_filter_;
    std::unique_ptr<SensorVotingAlgorithms> aoa_voting_;
    std::unique_ptr<SensorVotingAlgorithms> airspeed_voting_;

    // Current sensor channel data
    std::vector<SPSSensorChannelData> aoa_channels_;
    std::vector<SPSSensorChannelData> airspeed_channels_;
    std::vector<SPSSensorChannelData> pitch_rate_channels_;

    // Current fused data with provenance
    SPSFusedSensorData fused_data_;

    // Selection decisions
    std::unordered_map<std::string, SPSSensorSelectionDecision> selection_decisions_;

    // Voting results
    SensorVotingAlgorithms::VotingResult aoa_voting_result_;
    SensorVotingAlgorithms::VotingResult airspeed_voting_result_;

    // Forced selections (for testing/override)
    std::unordered_map<std::string, std::pair<SPSSensorSource, std::string>> forced_selections_;

    // Callbacks
    std::vector<SPSSensorFusionCallback> update_callbacks_;
    std::vector<SPSContractViolationCallback> violation_callbacks_;

    // History for analysis
    std::vector<SPSFusedSensorData> fusion_history_;
    static constexpr size_t MAX_HISTORY_SIZE = 6000;  // 2 minutes at 50Hz

    // Performance tracking
    std::unordered_map<std::string, double> performance_metrics_;
    std::chrono::steady_clock::time_point last_update_time_;

    // Thread safety
    mutable std::mutex mutex_;

    // Private helper methods
    void updateAoAChannels(const SensorData& sensor_data, const SensorStatus& sensor_status);
    void updateAirspeedChannels(const SensorData& sensor_data, const SensorStatus& sensor_status);
    void updatePitchRateChannels(const SensorData& sensor_data);
    SPSSensorSelectionDecision performAoASelection();
    SPSSensorSelectionDecision performAirspeedSelection();
    void computeFusedValues();
    void updatePerformanceMetrics(double update_duration_ms);
    void notifyCallbacks();
    void addToHistory();
    double computeOverallConfidence() const;
    SPSContractValidationResult validateContractUnlocked() const;
    bool checkContractViolations(SPSContractValidationResult& result) const;
    SPSSensorSource determineSourceType(const std::string& sensor_id) const;
};

} // namespace ap

#endif // SPS_SENSOR_FUSION_INTERFACE_H
