#ifndef FEP_REDUNDANT_MONITORING_CHANNELS_H
#define FEP_REDUNDANT_MONITORING_CHANNELS_H

#include "ap_types.h"
#include "aircraft_configuration.h"
#include "sensor_redundancy.h"
#include "sensor_voting_algorithms.h"
#include "certification.h"
#include <array>
#include <atomic>
#include <chrono>
#include <functional>
#include <limits>
#include <memory>
#include <mutex>
#include <string>
#include <unordered_map>
#include <vector>

namespace ap {

/**
 * @brief Requirement traceability for SR-FEP-04
 *
 * SR-FEP-04: The system shall implement redundant monitoring paths for critical
 * envelope parameters.
 *
 * This implementation provides dual or triple independent monitoring channels for:
 * - Speed (airspeed) monitoring
 * - Angle of Attack (AOA) monitoring
 * - Bank angle monitoring
 *
 * The system allows continued protection if the primary monitoring path fails.
 */

/**
 * @brief Monitoring channel status enumeration
 */
enum class MonitoringChannelStatus {
    ACTIVE,         // Channel is active and providing valid data
    STANDBY,        // Channel is operational but in standby mode
    DEGRADED,       // Channel is operational with reduced accuracy/reliability
    FAILED,         // Channel has failed and is not providing valid data
    MAINTENANCE     // Channel is undergoing maintenance/calibration
};

/**
 * @brief Monitoring channel health metrics
 */
struct MonitoringChannelHealth {
    MonitoringChannelStatus status = MonitoringChannelStatus::ACTIVE;
    double health_percentage = 100.0;       // Overall health (0-100%)
    double accuracy_factor = 1.0;           // Accuracy relative to nominal (1.0 = nominal)
    uint32_t consecutive_failures = 0;      // Count of consecutive failures
    uint32_t total_failures = 0;            // Total failure count since initialization
    std::chrono::steady_clock::time_point last_valid_reading;
    std::chrono::steady_clock::time_point last_failure_time;
    std::string failure_reason;             // Description of last failure
    bool self_test_passed = true;           // Built-in self-test result
};

/**
 * @brief Envelope parameter types monitored by redundant channels
 *
 * @requirement [SR-FEP-04] Redundant monitoring for critical envelope parameters
 */
enum class EnvelopeParameterType {
    AIRSPEED,       // Airspeed/speed monitoring
    AOA,            // Angle of attack monitoring
    BANK_ANGLE,     // Bank angle monitoring
    PITCH_ANGLE,    // Pitch angle monitoring (optional)
    LOAD_FACTOR     // Load factor monitoring (optional)
};

} // namespace ap

// Hash function for EnvelopeParameterType to enable use in unordered_map
namespace std {
    template<>
    struct hash<ap::EnvelopeParameterType> {
        size_t operator()(ap::EnvelopeParameterType type) const noexcept {
            return static_cast<size_t>(type);
        }
    };
}

namespace ap {

/**
 * @brief Single monitoring channel measurement
 */
struct ChannelMeasurement {
    EnvelopeParameterType parameter_type;
    int channel_id;                         // Channel identifier (0, 1, 2 for triplex)
    double value;                           // Measured value
    double uncertainty;                     // Measurement uncertainty
    bool valid;                             // Measurement validity flag
    std::chrono::steady_clock::time_point timestamp;
    double quality_factor;                  // Quality factor (0.0-1.0)
    std::string source_sensor_id;           // Source sensor identifier
    bool monitoring_only = false;
};

/**
 * @brief Voted/fused measurement result from redundant channels
 */
struct VotedMeasurement {
    EnvelopeParameterType parameter_type;
    double voted_value;                     // Final voted value
    double confidence;                      // Confidence in the voted value (0.0-1.0)
    double uncertainty;                     // Combined uncertainty
    std::vector<int> contributing_channels; // Channels that contributed to the vote
    std::vector<int> rejected_channels;     // Channels excluded from voting
    VotingAlgorithm algorithm_used;         // Voting algorithm applied
    bool valid;                             // Overall validity of the voted result
    bool degraded_operation;                // True if operating with reduced redundancy
    std::chrono::steady_clock::time_point voting_timestamp;
    std::string rejection_reason;           // Reason for channel rejections
    bool monitoring_only = false;
};

/**
 * @brief Channel discrepancy event for logging and analysis
 */
struct ChannelDiscrepancy {
    EnvelopeParameterType parameter_type;
    int channel_a_id;
    int channel_b_id;
    double channel_a_value;
    double channel_b_value;
    double discrepancy_magnitude;           // Absolute difference
    double discrepancy_percentage;          // Percentage difference
    std::chrono::steady_clock::time_point detection_time;
    std::string resolution;                 // How discrepancy was resolved
    bool protection_affected;               // Whether protection capability was affected
};

/**
 * @brief Independent observation of one channel against its configured limits
 *
 * These observations are read only and do not authorize control commands.
 */
struct EnvelopeLimitObservation {
    int channel_id = -1;
    std::string source_sensor_id;
    EnvelopeParameterType parameter_type = EnvelopeParameterType::AIRSPEED;
    double value = std::numeric_limits<double>::quiet_NaN();
    std::chrono::steady_clock::time_point timestamp{};
    bool snapshot_available = false;
    bool measurement_received = false;
    bool measurement_valid = false;
    bool measurement_stale = true;
    bool conflicting = false;
    bool lower_limit_present = false;
    bool upper_limit_present = false;
    double lower_soft_limit = 0.0;
    double lower_hard_limit = 0.0;
    double upper_soft_limit = 0.0;
    double upper_hard_limit = 0.0;
    bool warning_active = false;
    bool hard_limit_exceeded = false;
};

/**
 * @brief One fresh channel observation beyond a configured hard limit
 */
struct EnvelopeLimitAlert {
    int channel_id = -1;
    std::string source_sensor_id;
    EnvelopeParameterType parameter_type = EnvelopeParameterType::AIRSPEED;
    double value = std::numeric_limits<double>::quiet_NaN();
    std::chrono::steady_clock::time_point timestamp{};
    bool lower_limit = false;
};

/**
 * @brief Redundant monitoring channel configuration
 */
struct RedundantMonitoringConfig {
    // Channel configuration
    int num_channels = 3;                   // Number of monitoring channels (2 or 3)
    bool enable_analytical_redundancy = true; // Use analytical models as backup

    // Voting parameters
    VotingAlgorithm primary_voting_algorithm = VotingAlgorithm::MEDIAN_SELECT;
    VotingAlgorithm fallback_voting_algorithm = VotingAlgorithm::WEIGHTED_AVERAGE;
    double voting_threshold_percent = 5.0;  // Threshold for outlier detection
    double min_confidence_required = 0.7;   // Minimum confidence for valid output

    // Fault detection parameters
    double airspeed_discrepancy_threshold_kts = 5.0;   // Max allowable airspeed difference
    double aoa_discrepancy_threshold_deg = 1.0;        // Max allowable AOA difference
    double bank_angle_discrepancy_threshold_deg = 2.0; // Max allowable bank angle difference
    std::chrono::milliseconds max_fault_detection_time{100}; // Max time to detect faults

    // Degraded operation parameters
    int min_channels_for_protection = 1;    // Minimum channels for continued protection
    bool alert_on_channel_loss = true;      // Alert crew on channel loss
    bool log_all_discrepancies = true;      // Log all discrepancies for analysis

    // Timing requirements (DO-178C compliance)
    std::chrono::milliseconds max_voting_latency{10};  // Max time for voting computation
    std::chrono::milliseconds max_channel_age{50};     // Max age of channel data
};

/**
 * @brief Redundant monitoring channel statistics for certification
 */
struct RedundantMonitoringStats {
    // Channel statistics
    std::array<uint64_t, 3> channel_update_counts{0, 0, 0};
    std::array<uint64_t, 3> channel_failure_counts{0, 0, 0};
    std::array<double, 3> channel_availability_percent{100.0, 100.0, 100.0};

    // Voting statistics
    uint64_t total_votes_performed = 0;
    uint64_t votes_with_full_redundancy = 0;
    uint64_t votes_with_degraded_redundancy = 0;
    uint64_t votes_failed = 0;

    // Discrepancy statistics
    uint64_t total_discrepancies_detected = 0;
    uint64_t discrepancies_resolved_by_voting = 0;
    uint64_t discrepancies_requiring_alert = 0;
    double max_discrepancy_magnitude = 0.0;

    // Timing statistics
    double avg_voting_latency_us = 0.0;
    double max_voting_latency_us = 0.0;
    uint64_t timing_violations = 0;

    // Protection continuity
    double protection_availability_percent = 100.0;
    std::chrono::steady_clock::time_point last_protection_loss;
    std::chrono::milliseconds total_protection_loss_duration{0};
};

/**
 * @brief Single independent monitoring channel for FEP
 *
 * Represents one processing path for critical envelope parameter monitoring.
 * Each channel processes sensor data independently and produces its own
 * envelope parameter values.
 *
 * @requirement [SR-FEP-04] Independent monitoring channel implementation
 * @dal A (catastrophic failure condition)
 */
class FEPMonitoringChannel {
public:
    /**
     * @brief Constructor
     * @param channel_id Unique identifier for this channel (0, 1, or 2)
     * @param config Aircraft configuration
     */
    FEPMonitoringChannel(int channel_id, const AircraftConfiguration& config,
                         std::chrono::milliseconds max_measurement_age =
                             std::chrono::milliseconds(50));

    ~FEPMonitoringChannel() = default;

    /**
     * @brief Initialize the monitoring channel
     * @return Status code indicating success or failure
     */
    StatusCode initialize();

    /**
     * @brief Update the channel with new sensor data
     * @param state Aircraft state from this channel's sensor path
     * @return Status code indicating success or failure
     */
    StatusCode update(const AircraftState& state);

    /**
     * @brief Update one independently received critical parameter sample
     *
     * The configured source identity must match. A rejected measurement is
     * stored as invalid without failing the rest of the channel.
     */
    StatusCode updateMeasurement(EnvelopeParameterType type, double value,
                                 std::chrono::steady_clock::time_point timestamp,
                                 const std::string& source_sensor_id,
                                 bool source_valid = true);

    /**
     * @brief Invalidate one parameter after a newer invalid ARINC word
     */
    StatusCode invalidateMeasurement(EnvelopeParameterType type,
                                     std::chrono::steady_clock::time_point timestamp,
                                     const std::string& source_sensor_id);

    /**
     * @brief Bind the channel to its configured external source identity
     */
    StatusCode bindSourceIdentity(const std::string& source_sensor_id);

    /**
     * @brief Get the current measurement for a parameter type
     * @param type Parameter type to get
     * @return Channel measurement
     */
    ChannelMeasurement getMeasurement(EnvelopeParameterType type) const;

    /**
     * @brief Attempt a nonblocking snapshot of one parameter
     * @return True when the channel mutex was available and the snapshot was copied
     */
    bool tryGetMeasurement(EnvelopeParameterType type,
                           ChannelMeasurement& measurement) const;

    /**
     * @brief Get all current measurements from this channel
     * @return Vector of all channel measurements
     */
    std::vector<ChannelMeasurement> getAllMeasurements() const;

    /**
     * @brief Get channel health status
     * @return Current channel health
     */
    MonitoringChannelHealth getHealth() const;

    /**
     * @brief Get channel ID
     * @return Channel identifier
     */
    int getChannelId() const { return channel_id_; }

    /**
     * @brief Run built-in self-test
     * @return Status code indicating test result
     */
    StatusCode runSelfTest();

    /**
     * @brief Mark channel as failed
     * @param reason Reason for failure
     */
    void markFailed(const std::string& reason);

    /**
     * @brief Attempt to recover a failed channel
     * @return Status code indicating recovery success
     */
    StatusCode attemptRecovery();

    /**
     * @brief Check if channel is providing valid data
     * @return True if channel is healthy and providing valid data
     */
    bool isValid() const;

private:
    /**
     * @brief Validate measurement against expected ranges
     */
    bool validateMeasurement(EnvelopeParameterType type, double value,
                             std::chrono::steady_clock::time_point timestamp) const;

    bool updateMeasurementLocked(EnvelopeParameterType type, double value,
                                 std::chrono::steady_clock::time_point timestamp,
                                 bool source_valid, double uncertainty,
                                 const std::string& source_sensor_id, bool monitoring_only);

    /**
     * @brief Calculate measurement uncertainty
     */
    double calculateUncertainty(EnvelopeParameterType type, const AircraftState& state) const;

    /**
     * @brief Update channel health based on recent measurements
     */
    void updateHealth();

    int channel_id_;
    AircraftConfiguration config_;
    std::chrono::milliseconds max_measurement_age_;
    std::string source_sensor_id_;
    MonitoringChannelHealth health_;
    std::unordered_map<EnvelopeParameterType, ChannelMeasurement> measurements_;
    std::chrono::steady_clock::time_point last_update_time_;

    // Rate checking for fault detection
    std::unordered_map<EnvelopeParameterType, double> previous_values_;
    std::unordered_map<EnvelopeParameterType, std::chrono::steady_clock::time_point> previous_timestamps_;

    // Measurement bounds for validation
    static constexpr double MIN_AIRSPEED_KTS = 0.0;
    static constexpr double MAX_AIRSPEED_KTS = 600.0;
    static constexpr double MIN_AOA_DEG = -20.0;
    static constexpr double MAX_AOA_DEG = 40.0;
    static constexpr double MIN_BANK_ANGLE_DEG = -90.0;
    static constexpr double MAX_BANK_ANGLE_DEG = 90.0;

    // Rate limits for fault detection (deg/s or kts/s)
    static constexpr double MAX_AIRSPEED_RATE = 50.0;  // kts/s
    static constexpr double MAX_AOA_RATE = 30.0;       // deg/s
    static constexpr double MAX_BANK_RATE = 45.0;      // deg/s

    mutable std::mutex mutex_;
};

/**
 * @brief Redundant monitoring channels manager for Flight Envelope Protection
 *
 * Implements SR-FEP-04 by providing dual or triple independent monitoring channels
 * for critical envelope parameters (speed, AOA, bank angle). This system allows
 * continued flight envelope protection if the primary monitoring path fails.
 *
 * Key features:
 * - Independent processing paths for each monitoring channel
 * - Voting algorithms for fault detection and value selection
 * - Automatic failover when channels fail
 * - Continuous monitoring with configurable discrepancy thresholds
 * - DO-178C DAL A compliant implementation
 *
 * @requirement [SR-FEP-04] Redundant monitoring paths for critical FEP parameters
 * @requirement [SR-FEP-06] Maintain protection with single sensor failures
 * @requirement [FR-FEP-01] Continuous monitoring of aircraft speed
 * @requirement [FR-FEP-02] Continuous monitoring of angle-of-attack
 * @requirement [FR-FEP-03] Continuous monitoring of bank angle
 * @dal A (catastrophic failure condition)
 */
class FEPRedundantMonitoringChannels {
public:
    /**
     * @brief Constructor
     * @param config Aircraft configuration
     * @param monitoring_config Redundant monitoring configuration
     */
    FEPRedundantMonitoringChannels(const AircraftConfiguration& config,
                                   const RedundantMonitoringConfig& monitoring_config = RedundantMonitoringConfig());

    ~FEPRedundantMonitoringChannels() = default;

    /**
     * @brief Initialize all monitoring channels
     * @return Status code indicating success or failure
     */
    StatusCode initialize();

    /**
     * @brief Update all channels with sensor data
     *
     * Each channel is updated with data from its independent sensor path.
     * For systems with multiple sensor sets, pass different AircraftState
     * objects to updateChannel() for each channel. The vector must contain
     * exactly one state for every configured channel.
     *
     * @param states Vector of aircraft states, one per channel
     * @return Status code indicating success or failure
     */
    StatusCode update(const std::vector<AircraftState>& states);

    /**
     * @brief Update a specific channel with sensor data
     * @param channel_id Channel to update (0, 1, or 2)
     * @param state Aircraft state for this channel
     * @return Status code indicating success or failure
     */
    StatusCode updateChannel(int channel_id, const AircraftState& state);

    /**
     * @brief Bind one independent monitor channel to its bus source identity
     */
    StatusCode bindChannelSourceIdentity(int channel_id,
                                         const std::string& source_sensor_id);

    /**
     * @brief Update one validated, timestamped parameter without the manager lock
     */
    StatusCode updateChannelMeasurement(
        int channel_id, EnvelopeParameterType type, double value,
        std::chrono::steady_clock::time_point timestamp,
        const std::string& source_sensor_id, bool source_valid = true);

    /**
     * @brief Invalidate one parameter without failing other parameters on its channel
     */
    StatusCode invalidateChannelMeasurement(
        int channel_id, EnvelopeParameterType type,
        std::chrono::steady_clock::time_point timestamp,
        const std::string& source_sensor_id);

    /**
     * @brief Return current per channel hard limit alarms independently of FEP updates
     */
    std::vector<EnvelopeLimitAlert> getCriticalEnvelopeAlerts() const;

    /**
     * @brief Return nonblocking per channel limit and source health observations
     */
    std::vector<EnvelopeLimitObservation> getEnvelopeLimitObservations() const;

    size_t getChannelCount() const noexcept { return channels_.size(); }

    /**
     * @brief Get voted measurement for a parameter type
     *
     * Performs voting across all valid channels and returns the
     * best estimate of the parameter value.
     *
     * @param type Parameter type to get
     * @return Voted measurement result
     */
    VotedMeasurement getVotedMeasurement(EnvelopeParameterType type);

    /**
     * @brief Get all voted measurements
     * @return Vector of voted measurements for all parameter types
     */
    std::vector<VotedMeasurement> getAllVotedMeasurements();

    /**
     * @brief Get voted airspeed value
     * @return Voted airspeed in knots, or NaN if invalid
     */
    double getVotedAirspeed();

    /**
     * @brief Get voted AOA value
     * @return Voted AOA in degrees, or NaN if invalid
     */
    double getVotedAOA();

    /**
     * @brief Get voted bank angle value
     * @return Voted bank angle in degrees, or NaN if invalid
     */
    double getVotedBankAngle();

    /**
     * @brief Check if protection is available
     *
     * Returns true if sufficient channels are operational to
     * provide envelope protection.
     *
     * @return True if protection is available
     */
    bool isProtectionAvailable() const;

    /**
     * @brief Check if operating in degraded mode
     * @return True if operating with reduced redundancy
     */
    bool isDegradedOperation() const;

    /**
     * @brief Get number of active channels
     * @return Count of active, healthy channels
     */
    int getActiveChannelCount() const;

    /**
     * @brief Get health status for a specific channel
     * @param channel_id Channel identifier
     * @return Channel health status
     */
    MonitoringChannelHealth getChannelHealth(int channel_id) const;

    /**
     * @brief Get all channel health statuses
     * @return Vector of health statuses for all channels
     */
    std::vector<MonitoringChannelHealth> getAllChannelHealth() const;

    /**
     * @brief Get recent discrepancies
     * @param max_count Maximum number of discrepancies to return
     * @return Vector of recent channel discrepancies
     */
    std::vector<ChannelDiscrepancy> getRecentDiscrepancies(size_t max_count = 100) const;

    /**
     * @brief Get monitoring statistics for certification
     * @return Redundant monitoring statistics
     */
    RedundantMonitoringStats getStatistics() const;

    /**
     * @brief Run built-in self-test on all channels
     * @return Status code indicating overall test result
     */
    StatusCode runSelfTest();

    /**
     * @brief Set discrepancy callback for real-time notifications
     * @param callback Function called when discrepancy is detected
     */
    void setDiscrepancyCallback(std::function<void(const ChannelDiscrepancy&)> callback);

    /**
     * @brief Set channel failure callback
     * @param callback Function called when a channel fails
     */
    void setChannelFailureCallback(std::function<void(int channel_id, const std::string& reason)> callback);

    /**
     * @brief Generate DO-178C certification report
     * @return Formatted certification report string
     */
    std::string generateCertificationReport() const;

    /**
     * @brief Check if voting timing meets requirements
     * @return True if all voting operations meet timing constraints
     */
    bool meetsTimingRequirements() const;

    /**
     * @brief Force a channel failure for testing
     * @param channel_id Channel to fail
     * @param reason Reason for forced failure
     */
    void forceChannelFailure(int channel_id, const std::string& reason);

    /**
     * @brief Reset a failed channel
     * @param channel_id Channel to reset
     * @return Status code indicating reset success
     */
    StatusCode resetChannel(int channel_id);

private:
    /**
     * @brief Perform voting on channel measurements
     */
    VotedMeasurement performVoting(EnvelopeParameterType type,
                                   const std::vector<ChannelMeasurement>& measurements);

    /**
     * @brief Detect discrepancies between channels
     */
    void detectDiscrepancies(EnvelopeParameterType type,
                            const std::vector<ChannelMeasurement>& measurements);

    /**
     * @brief Get discrepancy threshold for parameter type
     */
    double getDiscrepancyThreshold(EnvelopeParameterType type) const;

    /**
     * @brief Update statistics after voting operation
     */
    void updateStatistics(const VotedMeasurement& result,
                         std::chrono::microseconds voting_duration);

    /**
     * @brief Log discrepancy event
     */
    void logDiscrepancy(const ChannelDiscrepancy& discrepancy);

    /**
     * @brief Check if measurement is stale
     */
    bool isMeasurementStale(const ChannelMeasurement& measurement) const;

    EnvelopeLimitObservation makeLimitObservation(
        const ChannelMeasurement& measurement, bool snapshot_available,
        std::chrono::steady_clock::time_point now) const;

    /**
     * @brief Convert channel measurements to sensor measurements for voting
     */
    std::vector<SensorMeasurement> convertToSensorMeasurements(
        const std::vector<ChannelMeasurement>& measurements) const;

    AircraftConfiguration aircraft_config_;
    RedundantMonitoringConfig monitoring_config_;
    std::vector<std::unique_ptr<FEPMonitoringChannel>> channels_;
    std::unique_ptr<SensorVotingAlgorithms> voting_algorithms_;

    // Cached voted measurements
    std::unordered_map<EnvelopeParameterType, VotedMeasurement> cached_votes_;

    // Discrepancy history
    std::vector<ChannelDiscrepancy> discrepancy_history_;
    static constexpr size_t MAX_DISCREPANCY_HISTORY = 1000;

    // Statistics
    RedundantMonitoringStats stats_;

    // Callbacks
    std::function<void(const ChannelDiscrepancy&)> discrepancy_callback_;
    std::function<void(int, const std::string&)> channel_failure_callback_;

    // Timing tracking
    std::chrono::steady_clock::time_point last_voting_time_;
    std::atomic<uint64_t> timing_violations_{0};
    std::array<std::atomic<uint64_t>, 3> independent_channel_update_counts_{{0, 0, 0}};

    mutable std::mutex mutex_;
    mutable std::mutex stats_mutex_;
};

/**
 * @brief Factory function to create redundant monitoring channels
 * @param config Aircraft configuration
 * @param num_channels Number of redundant channels (2 or 3)
 * @return Unique pointer to FEPRedundantMonitoringChannels instance
 */
std::unique_ptr<FEPRedundantMonitoringChannels> createRedundantMonitoringChannels(
    const AircraftConfiguration& config,
    int num_channels = 3);

} // namespace ap

#endif // FEP_REDUNDANT_MONITORING_CHANNELS_H
