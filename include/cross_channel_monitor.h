#ifndef CROSS_CHANNEL_MONITOR_H
#define CROSS_CHANNEL_MONITOR_H

#include "ap_types.h"
#include <atomic>
#include <chrono>
#include <mutex>
#include <string>
#include <unordered_map>
#include <vector>

namespace ap {

// Forward declaration to break circular dependency with redundancy_manager.h
struct CrossChannelData;

/**
 * @brief Parameter types for cross-channel comparison
 */
enum class ParameterType {
    CONTROL_COMMAND,    // Elevator, aileron, rudder, throttle commands
    ERROR_SIGNAL,       // Control loop error signals
    INTEGRATOR_STATE,   // Integrator states
    SENSOR_VALUE,       // Raw sensor values
    TIMING,            // Timing related parameters
    PERCENTAGE,        // Percentage values (e.g., CPU load)
    ANGLE,             // Angular values requiring special handling
    MODE_SELECTION,    // Autopilot mode selections (discrete comparison)
    MODE_TARGET,       // Mode command targets (altitude, heading, speed)
    ARMED_STATE        // Armed mode states (boolean comparison)
};

/**
 * @brief Criticality levels for parameter deviations
 */
enum class ParameterCriticality {
    NORMAL,    // Within normal bounds
    CAUTION,   // Approaching threshold
    WARNING,   // Near threshold
    CRITICAL   // Exceeds threshold
};

/**
 * @brief Critical parameter definition for monitoring
 */
struct CriticalParameter {
    int id;                          // Unique parameter ID
    std::string name;                // Parameter name
    ParameterType type;              // Parameter type
    double nominal_value;            // Expected nominal value
    double tolerance;                // Acceptable tolerance
    bool safety_critical;            // Is this parameter safety-critical?
};

/**
 * @brief Result of comparing a single parameter between channels
 */
struct ParameterComparison {
    std::string parameter_name;
    ParameterType parameter_type;
    double value_a;
    double value_b;
    double deviation;
    double threshold;
    bool within_threshold;
    ParameterCriticality criticality;
};

/**
 * @brief Result of comparing two channels
 */
struct ChannelPairComparison {
    int channel_a;
    int channel_b;
    bool channels_agree;
    double max_deviation;
    std::vector<ParameterComparison> parameter_comparisons;
    std::vector<std::string> mismatched_parameters;
};

/**
 * @brief Overall cross-channel comparison result
 */
struct CrossChannelComparisonResult {
    std::chrono::steady_clock::time_point timestamp;
    size_t channels_compared;
    bool all_channels_agree;
    double max_deviation;
    std::vector<ChannelPairComparison> pair_results;
    Milliseconds comparison_duration_ms;
};

/**
 * @brief Statistics for a specific parameter
 */
struct ParameterStatistics {
    uint64_t total_comparisons = 0;
    uint64_t threshold_violations = 0;
    double max_deviation = 0.0;
    double avg_deviation = 0.0;
    uint64_t critical_count = 0;
    uint64_t warning_count = 0;
    uint64_t caution_count = 0;
};

/**
 * @brief Statistics for a channel pair
 */
struct ChannelPairStatistics {
    uint64_t total_comparisons = 0;
    uint64_t total_mismatches = 0;
    double max_deviation = 0.0;
    double avg_deviation = 0.0;
    std::chrono::steady_clock::time_point last_mismatch_time;
};

/**
 * @brief Parameter statistics summary
 */
struct ParameterStatisticsSummary {
    std::string parameter_name;
    double violation_rate;
    double max_deviation;
    double avg_deviation;
};

/**
 * @brief Overall cross-channel monitoring statistics
 */
struct CrossChannelStatistics {
    uint64_t total_comparisons;
    uint64_t total_mismatches;
    double mismatch_rate;
    double max_deviation_detected;
    std::vector<ParameterStatisticsSummary> parameter_summaries;
};

/**
 * @brief Comparison thresholds configuration
 */
struct ComparisonThresholds {
    double control_command;      // Threshold for control commands
    double error_signal;         // Threshold for error signals
    double integrator_state;     // Threshold for integrator states
    double sensor_value;         // Threshold for sensor values
    double computation_time;     // Threshold for timing (ms)
    double cpu_load;            // Threshold for CPU load (%)

    // Mode command thresholds
    // Requirement: SR-FCC-02 Cross-check logic for mode selections
    double heading_target;       // Threshold for heading targets (degrees)
    double altitude_target;      // Threshold for altitude targets (feet)
    double speed_target;         // Threshold for speed targets (knots)
    double mach_target;          // Threshold for Mach targets
    double vertical_speed;       // Threshold for vertical speed targets (fpm)
    double flight_path_angle;    // Threshold for FPA targets (degrees)
    double bank_angle;           // Threshold for bank angle targets (degrees)
};

/**
 * @brief Enhanced cross-channel monitoring system
 * 
 * Implements comprehensive cross-channel comparison logic for the FCC
 * redundancy management system. Monitors all critical parameters between
 * redundant channels and detects discrepancies.
 * 
 * Features:
 * - Comparison of control commands, error signals, and internal states
 * - Configurable thresholds for different parameter types
 * - Statistical tracking of channel agreement/disagreement
 * - Criticality assessment of parameter deviations
 * - Performance monitoring of comparison operations
 * 
 * Requirements addressed:
 * - FCC-3.1: Cross-check logic between redundant channels
 * - FCC-3.2: Detect input data discrepancies within 100ms
 * 
 * DAL: A (critical for redundancy management)
 */
class CrossChannelMonitor {
public:
    CrossChannelMonitor();
    ~CrossChannelMonitor() = default;
    
    /**
     * @brief Initialize the cross-channel monitor
     * @return Status code indicating success or failure
     */
    StatusCode initialize();
    
    /**
     * @brief Compare critical parameters across all channels
     * @param channel_data Vector of cross-channel data from each channel
     * @param channel_ids Vector of channel IDs corresponding to the data
     * @return Comparison result with detailed mismatch information
     */
    CrossChannelComparisonResult compareChannels(
        const std::vector<CrossChannelData>& channel_data,
        const std::vector<int>& channel_ids);
    
    /**
     * @brief Get overall cross-channel statistics
     * @return Statistics structure
     */
    CrossChannelStatistics getStatistics() const;
    
    /**
     * @brief Get list of parameters currently exceeding thresholds
     * @return Vector of parameter names
     */
    std::vector<std::string> getParametersExceedingThreshold() const;
    
    /**
     * @brief Enable/disable cross-channel monitoring
     * @param enabled True to enable, false to disable
     */
    void setMonitoringEnabled(bool enabled);
    
    /**
     * @brief Update comparison thresholds
     * @param thresholds New threshold configuration
     */
    void setComparisonThresholds(const ComparisonThresholds& thresholds);
    
    /**
     * @brief Check if monitoring is currently enabled
     * @return True if enabled, false otherwise
     */
    bool isMonitoringEnabled() const { return monitoring_enabled_; }
    
    /**
     * @brief Get current comparison thresholds
     * @return Current threshold configuration
     */
    ComparisonThresholds getComparisonThresholds() const { return thresholds_; }
    
    /**
     * @brief Generate detailed comparison report
     * @return String containing formatted report
     */
    std::string generateComparisonReport() const;

private:
    /**
     * @brief Compare parameters between two channels
     * @param data_a Data from channel A
     * @param data_b Data from channel B
     * @param channel_a Channel A ID
     * @param channel_b Channel B ID
     * @return Detailed comparison result
     */
    ChannelPairComparison compareChannelPair(
        const CrossChannelData& data_a,
        const CrossChannelData& data_b,
        int channel_a,
        int channel_b);
    
    /**
     * @brief Compare a single parameter between channels
     * @param param Parameter definition
     * @param data_a Data from channel A
     * @param data_b Data from channel B
     * @param channel_a Channel A ID
     * @param channel_b Channel B ID
     * @return Parameter comparison result
     */
    ParameterComparison compareParameter(
        const CriticalParameter& param,
        const CrossChannelData& data_a,
        const CrossChannelData& data_b,
        int channel_a,
        int channel_b);
    
    /**
     * @brief Extract parameter value from cross-channel data
     * @param param Parameter definition
     * @param data Cross-channel data
     * @return Extracted parameter value
     */
    double extractParameterValue(const CriticalParameter& param, 
                                const CrossChannelData& data);
    
    /**
     * @brief Get threshold for a specific parameter
     * @param param Parameter definition
     * @return Threshold value
     */
    double getThresholdForParameter(const CriticalParameter& param);
    
    /**
     * @brief Update comparison statistics
     * @param channel_a First channel ID
     * @param channel_b Second channel ID
     * @param comparison Comparison result
     */
    void updateComparisonStatistics(int channel_a, int channel_b,
                                   const ChannelPairComparison& comparison);
    
    /**
     * @brief Initialize critical parameters list
     */
    void initializeCriticalParameters();
    
    /**
     * @brief Normalize angle difference to [-180, 180]
     * @param angle_diff Raw angle difference
     * @return Normalized angle difference
     */
    double normalizeAngleDifference(double angle_diff);
    
    // Parameter IDs
    static constexpr int PARAM_ELEVATOR_CMD = 1;
    static constexpr int PARAM_AILERON_CMD = 2;
    static constexpr int PARAM_RUDDER_CMD = 3;
    static constexpr int PARAM_THROTTLE_CMD = 4;
    static constexpr int PARAM_PITCH_ERROR = 10;
    static constexpr int PARAM_ROLL_ERROR = 11;
    static constexpr int PARAM_YAW_ERROR = 12;
    static constexpr int PARAM_ALTITUDE_ERROR = 13;
    static constexpr int PARAM_AIRSPEED_ERROR = 14;
    static constexpr int PARAM_PITCH_INTEGRATOR = 20;
    static constexpr int PARAM_ROLL_INTEGRATOR = 21;
    static constexpr int PARAM_ALTITUDE_INTEGRATOR = 22;
    static constexpr int PARAM_COMPUTATION_TIME = 30;
    static constexpr int PARAM_CPU_LOAD = 31;

    // Mode command parameter IDs
    // Requirement: SR-FCC-02 Cross-check mode commands between channels
    // Requirement: IR-FCC-05 Cross-channel communication for mode voting
    static constexpr int PARAM_ACTIVE_MODE = 40;           // AutopilotMode selection
    static constexpr int PARAM_TARGET_HEADING = 41;        // Lateral mode heading target
    static constexpr int PARAM_TARGET_TRACK = 42;          // Lateral mode track target
    static constexpr int PARAM_TARGET_BANK_ANGLE = 43;     // Lateral mode bank target
    static constexpr int PARAM_TARGET_ALTITUDE = 44;       // Vertical mode altitude target
    static constexpr int PARAM_TARGET_VERTICAL_SPEED = 45; // Vertical mode VS target
    static constexpr int PARAM_TARGET_FPA = 46;            // Vertical mode FPA target
    static constexpr int PARAM_TARGET_AIRSPEED = 47;       // Speed mode IAS target
    static constexpr int PARAM_TARGET_MACH = 48;           // Speed mode Mach target
    static constexpr int PARAM_ALTITUDE_CAPTURE_ARMED = 50; // Altitude capture armed state
    static constexpr int PARAM_APPROACH_ARMED = 51;        // Approach armed state
    static constexpr int PARAM_GLIDESLOPE_ARMED = 52;      // Glideslope armed state
    static constexpr int PARAM_LOCALIZER_ARMED = 53;       // Localizer armed state
    static constexpr int PARAM_VNAV_ARMED = 54;            // VNAV armed state
    static constexpr int PARAM_LNAV_ARMED = 55;            // LNAV armed state
    static constexpr int PARAM_MODE_TRANSITION = 56;       // Mode transition state
    static constexpr int PARAM_MODE_SEQUENCE = 57;         // Mode command sequence
    
    // Configuration
    std::atomic<bool> monitoring_enabled_;
    ComparisonThresholds thresholds_;
    Milliseconds comparison_interval_ms_;
    
    // Critical parameters list
    std::vector<CriticalParameter> critical_parameters_;
    
    // Statistics
    mutable std::mutex mutex_;
    std::atomic<uint64_t> total_comparisons_;
    std::atomic<uint64_t> total_mismatches_;
    std::atomic<double> max_deviation_detected_;
    
    std::unordered_map<std::string, ChannelPairStatistics> channel_pair_statistics_;
    std::unordered_map<std::string, ParameterStatistics> parameter_statistics_;
    
    // Comparison history
    static constexpr size_t MAX_HISTORY_SIZE = 1000;
    std::vector<CrossChannelComparisonResult> comparison_results_;
    
    // Timing
    std::chrono::steady_clock::time_point last_comparison_time_;
};

} // namespace ap

#endif // CROSS_CHANNEL_MONITOR_H