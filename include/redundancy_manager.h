#ifndef REDUNDANCY_MANAGER_H
#define REDUNDANCY_MANAGER_H

#include "ap_types.h"
#include "physical_channel_separation.h"
#include "control_laws.h"
#include "fcc_memory_protection_storage.h"
#include "certification.h"
#include "fault_detection_timing_monitor.h"
#include "channel_isolation_timing_monitor.h"
#include "channel_failover_transient_analyzer.h"
#include "transient_disruption_validator.h"
#include "failover_transient_metrics_collector.h"
#include "transient_disruption_certification_reporter.h"
#include "failover_deadline_enforcer.h"
#include "common_cause_failure_runtime_detector.h"
#include <array>
#include <atomic>
#include <chrono>
#include <memory>
#include <mutex>
#include <vector>
#include <string>
#include <unordered_map>
#include <utility>

namespace ap {

// A vote and its contributors are produced under the same channel lock.
struct FCCChannelVote {
    ControlCommands commands;
    uint64_t input_sequence = 0;
    uint32_t contributors = 0;
    int failover_count = 0;
    // Operational channels excluded by this vote. An inconclusive comparison
    // cannot attribute a fault to either channel.
    uint32_t unavailable_channels = 0U;

    static constexpr uint32_t channelBit(int channel) noexcept {
        return channel >= 0 && channel < 32 ? uint32_t{1} << channel : 0U;
    }

    bool retainGoAroundReference(const std::vector<ControlCommands>& outputs,
                                 const std::vector<int>& channels) noexcept;
    bool retainApproachReference(const ApproachReference& reference,
                                 const std::vector<ControlCommands>& outputs,
                                 const std::vector<int>& channels) noexcept;
};

/**
 * @brief Channel status for redundant channels
 */
enum class ChannelStatus {
    ACTIVE,     // Channel is active and used for control
    STANDBY,    // Channel is in standby mode
    FAILED,     // Channel has failed
    DEGRADED    // Channel is operational but degraded
};

/**
 * @brief Channel health status for fault injection testing
 * Used by FCCChannelFailoverTestScenarios for VR-FCC-04 compliance
 */
enum class ChannelHealth {
    HEALTHY,    // Channel operating normally
    DEGRADED,   // Channel has reduced capability
    FAILED,     // Channel has failed completely
    RECOVERING  // Channel is recovering from failure
};

/**
 * @brief System level health status
 * Used by FCCChannelFailoverTestScenarios for VR-FCC-04 compliance
 */
enum class SystemHealth {
    HEALTHY,    // All required channels operational
    DEGRADED,   // Operating with reduced redundancy
    CRITICAL,   // Minimum redundancy, immediate attention required
    FAILED      // Insufficient channels for safe operation
};

enum class HardwareIsolationResult {
    COMPLETED,
    RETRY,
    DEADLINE_VIOLATION
};

/**
 * @brief Mode command data for cross-channel comparison
 *
 * Contains all mode selection and command target data that must be compared
 * between redundant FCC channels to detect mode discrepancies.
 *
 * Requirement: SR-FCC-02 Cross-check logic comparing critical parameters between channels
 * Requirement: SR-FCC-03 Detect input data discrepancies within 100ms
 * Requirement: IR-FCC-05 Cross-channel communication for redundancy voting
 *
 * DAL: A (catastrophic failure condition if mode discrepancies go undetected)
 */
struct ModeCommandData {
    // Active autopilot mode selection
    AutopilotMode active_mode = AutopilotMode::NONE;

    // Lateral mode command targets
    Degrees target_heading_deg = 0.0;          // Heading hold target
    Degrees target_track_deg = 0.0;            // Track angle target (FMS)
    Degrees target_bank_angle_deg = 0.0;       // Commanded bank angle

    // Vertical mode command targets
    Feet target_altitude_ft = 0.0;             // Altitude hold/capture target
    double target_vertical_speed_fpm = 0.0;    // Vertical speed target
    Degrees target_flight_path_angle_deg = 0.0; // Flight path angle target

    // Speed mode command targets
    Knots target_airspeed_kts = 0.0;           // Speed hold target
    double target_mach_number = 0.0;           // Mach hold target

    // Armed mode states (modes waiting to capture)
    bool altitude_capture_armed = false;       // Altitude capture armed
    bool approach_armed = false;               // Approach mode armed
    bool glideslope_armed = false;             // Glideslope capture armed
    bool localizer_armed = false;              // Localizer capture armed
    bool vnav_armed = false;                   // VNAV path capture armed
    bool lnav_armed = false;                   // LNAV capture armed

    // Mode transition state
    bool mode_transition_in_progress = false;  // True during mode transitions
    AutopilotMode previous_mode = AutopilotMode::NONE;  // Previous mode for transition tracking

    // Mode command sequence for detecting missed updates
    uint32_t mode_command_sequence = 0;

    // Mode data validity
    bool mode_data_valid = true;
};

/**
 * @brief Cross-channel comparison data for fault detection
 *
 * Requirement: SR-FCC-02 Cross-check logic comparing critical parameters
 * Requirement: IR-FCC-05 Cross-channel communication between FCC channels
 */
struct CrossChannelData {
    // Control command outputs
    ControlCommands commands;

    uint64_t input_sequence = 0;

    // Intermediate computation results
    double pitch_error = 0.0;
    double roll_error = 0.0;
    double yaw_error = 0.0;
    double altitude_error = 0.0;
    double airspeed_error = 0.0;

    // Internal state variables
    double integrator_pitch = 0.0;
    double integrator_roll = 0.0;
    double integrator_altitude = 0.0;

    // Mode command data for cross-channel mode comparison
    // Requirement: IR-FCC-05 Cross-channel redundancy voting
    ModeCommandData mode_commands;

    // Processing metrics
    Milliseconds computation_time = 0.0;
    double cpu_load = 0.0;

    // Timestamp for comparison timing
    std::chrono::steady_clock::time_point timestamp;

    // Validity flags
    bool valid = true;
};

/**
 * @brief Channel failover state tracking for bumpless transfer
 */
struct ChannelFailoverState {
    int active_channel_id = -1;
    int backup_channel_id = -1;
    ControlCommands last_active_commands;
    ControlCommands last_backup_commands;
    std::chrono::steady_clock::time_point last_failover_time;
    bool failover_in_progress = false;
    Milliseconds failover_duration_ms = 0.0;
    double command_deviation_at_failover = 0.0;
    int failover_count = 0;
};

/**
 * @brief Transient disruption metrics for monitoring failover quality
 */
struct TransientDisruptionMetrics {
    double max_elevator_transient = 0.0;
    double max_aileron_transient = 0.0;
    double max_rudder_transient = 0.0;
    double max_throttle_transient = 0.0;
    Milliseconds max_disruption_duration = 0.0;
    int disruption_events_count = 0;
    std::chrono::steady_clock::time_point last_disruption_time;
    double avg_disruption_magnitude = 0.0;
};

/**
 * @brief Cross-channel disagreement statistics
 */
struct ChannelDisagreementStats {
    int total_comparisons = 0;
    int disagreements = 0;
    double max_deviation = 0.0;
    double avg_deviation = 0.0;
    std::chrono::steady_clock::time_point last_disagreement;
    
    double getDisagreementRate() const {
        return total_comparisons > 0 ? 
               static_cast<double>(disagreements) / total_comparisons : 0.0;
    }
};

/**
 * @brief Represents a redundant channel in the FCC
 * 
 * Implementation of a single processing channel within a redundant 
 * Flight Control Computer architecture.
 * 
 * DAL: A (catastrophic failure condition)
 */
class FCCChannel {
public:
    /**
     * @brief Constructor
     * @param channel_id Unique identifier for this channel
     */
    FCCChannel(int channel_id);
    FCCChannel(int channel_id, const AircraftConfiguration& config);
    FCCChannel(int channel_id,
               std::shared_ptr<const AircraftConfiguration> config);
    FCCChannel(int channel_id,
               const AircraftConfiguration& config,
               const FCCPhysicalChannelConfiguration& physical_config);
    FCCChannel(int channel_id,
               std::shared_ptr<const AircraftConfiguration> config,
               const FCCPhysicalChannelConfiguration& physical_config);
    ~FCCChannel() = default;

    void setAircraftConfiguration(const AircraftConfiguration& config);
    void setAircraftConfigurationShared(
        std::shared_ptr<const AircraftConfiguration> config);
    AircraftConfiguration getAircraftConfiguration() const;
    std::pair<const void*, size_t> getControlLawStorageRange() const;
    
    /**
     * @brief Initialize the channel
     * @return Status code indicating success or failure
     */
    StatusCode initialize();
    
    /**
     * @brief Process sensor data and generate control commands
     * @param sensor_data Input sensor data
     * @param mode Current autopilot mode
     * @return Generated control commands
     */
    ControlCommands process(const SensorData& sensor_data, AutopilotMode mode);
    ControlCommands process(const SensorData& sensor_data,
                            AutopilotMode mode,
                            const FMSGuidanceTargets& guidance);
    ControlCommands process(const SensorData& sensor_data,
                            AutopilotMode mode,
                            const FMSGuidanceTargets& guidance,
                            uint64_t input_sequence);

    void setTargets(Feet altitude, Degrees heading, double vertical_speed);
    
    /**
     * @brief Get the current channel status
     * @return Channel status
     */
    ChannelStatus getStatus() const;
    
    /**
     * @brief Set the channel status
     * @param status New channel status
     */
    void setStatus(ChannelStatus status);
    
    /**
     * @brief Get the channel ID
     * @return Channel ID
     */
    int getChannelId() const;

    FCCPhysicalChannelConfiguration getPhysicalConfiguration() const;

    bool getLastSensorData(SensorData& sensor_data, uint64_t& input_sequence) const;
    
    /**
     * @brief Get the channel health percentage
     * @return Health percentage (0-100)
     */
    double getHealth() const;
    
    /**
     * @brief Get the last cycle execution time
     * @return Last cycle time in milliseconds
     */
    Milliseconds getLastCycleTime() const;
    
    /**
     * @brief Get cross-channel comparison data
     * @return Cross-channel data for comparison
     */
    CrossChannelData getCrossChannelData() const;
    
    /**
     * @brief Set cross-channel comparison data
     * @param data Cross-channel data
     */
    void setCrossChannelData(const CrossChannelData& data);
    
    /**
     * @brief Update cross-channel comparison data after processing
     * @param sensor_data Input sensor data
     * @param commands Generated control commands
     * @param start_time Processing start time
     * @param end_time Processing end time
     */
    void updateCrossChannelData(const SensorData& sensor_data, 
                               const ControlCommands& commands,
                               const std::chrono::steady_clock::time_point& start_time,
                               const std::chrono::steady_clock::time_point& end_time);
    
    /**
     * @brief Degrade the channel health (accessible to RedundancyManager)
     * @param amount Amount to degrade (percentage points)
     */
    void degradeHealth(double amount);

private:
    void setStatusUnlocked(ChannelStatus status);

    void degradeHealthUnlocked(double amount);

    void improveHealthUnlocked(double amount);

    /**
     * @brief Validate sensor data for reasonableness
     * @param sensor_data Sensor data to validate
     * @return true if valid, false otherwise
     */
    bool validateSensorData(const SensorData& sensor_data);
    
    /**
     * @brief Validate control commands for reasonableness
     * @param commands Control commands to validate
     * @return true if valid, false otherwise
     */
    bool validateCommands(const ControlCommands& commands);
    
    /**
     * @brief Improve the channel health
     * @param amount Amount to improve (percentage points)
     */
    void improveHealth(double amount);
    
    /**
     * @brief Convert channel status to string
     * @param status Channel status to convert
     * @return String representation
     */
    std::string channelStatusToString(ChannelStatus status) const;

    // Channel identification
    int channel_id_;
    std::atomic<ChannelStatus> status_;
    std::shared_ptr<const AircraftConfiguration> aircraft_config_;
    FCCPhysicalChannelConfiguration physical_config_;
    
    // Channel health and performance metrics
    double health_percentage_ = 100.0;
    Milliseconds last_cycle_time_ = 0.0;
    
    SensorData last_sensor_data_;
    uint64_t last_input_sequence_ = 0;
    bool has_sensor_snapshot_ = false;

    Feet target_altitude_ = 0.0;
    Degrees target_heading_ = 0.0;
    double target_vertical_speed_ = 0.0;
    double target_airspeed_ = 0.0;
    bool has_target_altitude_ = false;
    bool has_target_airspeed_ = false;
    double pitch_integrator_accum_ = 0.0;
    double roll_integrator_accum_ = 0.0;
    double altitude_integrator_accum_ = 0.0;
    AutopilotMode active_mode_ = AutopilotMode::NONE;
    AutopilotMode previous_mode_ = AutopilotMode::NONE;
    
    // Cross-channel comparison data
    CrossChannelData cross_channel_data_;
    
    // Channel processing components
    std::unique_ptr<FCCProtectedObjectMemory<ControlLawManager>>
        control_law_manager_storage_;
    ControlLawManager* control_law_manager_ = nullptr;
    
    // Synchronization
    mutable std::mutex mutex_;
};

/**
 * @brief Manager for redundant channels in the FCC
 * 
 * Implements cross-checking and failover logic as per section 1.3 of the specification.
 * Provides robust redundancy management with triple-channel architecture and voting.
 * 
 * DAL: A (catastrophic failure condition)
 */
class RedundancyManager {
public:
    RedundancyManager();
    explicit RedundancyManager(const AircraftConfiguration& config);
    explicit RedundancyManager(
        std::shared_ptr<const AircraftConfiguration> config);
    ~RedundancyManager() = default;

    void setAircraftConfiguration(const AircraftConfiguration& config);
    void setAircraftConfigurationShared(
        std::shared_ptr<const AircraftConfiguration> config);
    AircraftConfiguration getAircraftConfiguration() const;
    
    /**
     * @brief Initialize the redundancy manager
     * @param num_channels Number of redundant channels to manage (default 3 for triplex)
     * @return Status code indicating success or failure
     */
    StatusCode initialize(
        int num_channels = 3,
        const std::vector<FCCPhysicalChannelConfiguration>& physical_channels = {});
    
    /**
     * @brief Process sensor data on all channels and select the best output
     * @param sensor_data Input sensor data
     * @param mode Current autopilot mode
     * @return Selected control commands based on voting algorithm
     */
    ControlCommands process(const SensorData& sensor_data, AutopilotMode mode);
    ControlCommands process(const SensorData& sensor_data,
                            AutopilotMode mode,
                            const FMSGuidanceTargets& guidance);

    std::shared_ptr<const PhysicalChannelSeparation> getChannelSeparation() const;

    bool hasIndependentPhysicalChannels() const;

    bool getChannelInputSnapshot(int channel_id,
                                 SensorData& sensor_data,
                                 uint64_t& input_sequence) const;

    bool getChannelCrossChannelData(int channel_id,
                                    CrossChannelData& channel_data) const;

    FCCPhysicalChannelConfiguration getPhysicalChannelConfiguration(int channel_id) const;

    void setTargets(Feet altitude, Degrees heading, double vertical_speed);
    
    /**
     * @brief Get the status of a specific channel
     * @param channel_id Channel ID
     * @return Channel status
     */
    ChannelStatus getChannelStatus(int channel_id) const;
    
    /**
     * @brief Check if the system is operating normally
     * @return true if the system is operating normally, false otherwise
     */
    bool isNormal() const;
    
    /**
     * @brief Get the number of active channels
     * @return Number of active channels
     */
    int getActiveChannelCount() const;

    int getChannelCount() const;
    std::vector<std::pair<const void*, size_t>> getControlLawStorageRanges() const;
    
    /**
     * @brief Get cross-channel disagreement statistics
     * @return Map of channel pair disagreement statistics
     */
    std::unordered_map<std::string, ChannelDisagreementStats> getDisagreementStats() const;
    
    /**
     * @brief Get current channel failover state
     * @return Current failover state information
     */
    ChannelFailoverState getFailoverState() const;

    int getFailoverCount() const;
    
    /**
     * @brief Get transient disruption metrics
     * @return Current transient disruption metrics
     */
    TransientDisruptionMetrics getTransientDisruptionMetrics() const;
    
    /**
     * @brief Force a channel failover for testing purposes
     * @param from_channel Source channel ID
     * @param to_channel Target channel ID
     * @return true if failover was successful, false otherwise
     */
    bool forceChannelFailover(int from_channel, int to_channel);
    
    /**
     * @brief Run built-in test for the redundancy manager
     * @return true if all tests pass, false otherwise
     */
    bool runBuiltInTest();
    
    /**
     * @brief Check if the redundancy manager is healthy
     * @return true if healthy (sufficient active channels), false otherwise
     */
    bool isHealthy() const;

    /**
     * @brief Get the ID of the currently active channel
     * @return Active channel ID, or -1 if no channel is active
     * @requirement [VR-FCC-04] For fault injection test monitoring
     */
    int getActiveChannel() const;

    /**
     * @brief Get the health status of a specific channel
     * @param channel_id Channel to query
     * @return Channel health status
     * @requirement [VR-FCC-04] For fault injection test validation
     */
    ChannelHealth getChannelHealth(int channel_id) const;

    /**
     * @brief Get overall system health status
     * @return System health status based on channel availability
     * @requirement [VR-FCC-04] For fault injection test validation
     */
    SystemHealth getSystemHealth() const;

    /**
     * @brief Restore a channel after test injection
     * @param channel_id Channel to restore
     * @requirement [VR-FCC-04] For fault injection cleanup
     */
    void restoreChannel(int channel_id);

    /**
     * @brief Report a channel failure (for test injection)
     * @param channel_id Channel that failed
     * @param reason Description of failure
     * @requirement [VR-FCC-04] For fault injection testing
     */
    void reportChannelFailure(int channel_id, const std::string& reason);

    HardwareIsolationResult synchronizeHardwareFailures(
        const std::array<TimePoint, 2>& failure_times, uint32_t contributors);

    /**
     * @brief Get fault detection timing monitor
     * @return Reference to timing monitor
     */
    const FaultDetectionTimingMonitor& getTimingMonitor() const { return timing_monitor_; }

    /**
     * @brief Get channel isolation timing monitor for SR-FCC-06 compliance
     * @return Reference to isolation timing monitor
     */
    const ChannelIsolationTimingMonitor& getIsolationTimingMonitor() const { return isolation_timing_monitor_; }

    /**
     * @brief Get channel failover transient analyzer
     * @return Reference to transient analyzer
     */
    const ChannelFailoverTransientAnalyzer& getTransientAnalyzer() const { return transient_analyzer_; }

    /**
     * @brief Get transient disruption validator
     * @return Reference to transient validator
     */
    const TransientDisruptionValidator& getTransientValidator() const { return transient_validator_; }

    /**
     * @brief Get failover transient metrics collector
     * @return Reference to metrics collector
     */
    const FailoverTransientMetricsCollector& getMetricsCollector() const { return metrics_collector_; }

    /**
     * @brief Get transient disruption certification reporter
     * @return Reference to certification reporter
     */
    const TransientDisruptionCertificationReporter& getCertificationReporter() const { return certification_reporter_; }

    /**
     * @brief Get failover deadline enforcer for SR-FCC-06 compliance
     * @return Reference to deadline enforcer
     */
    const FailoverDeadlineEnforcer& getDeadlineEnforcer() const { return deadline_enforcer_; }

    /**
     * @brief Initialize RTOS timer support for deadline enforcement
     * @param timer_interface RTOS timer interface for hardware deadline enforcement
     * @return StatusCode indicating success or failure
     * @requirement [SR-FCC-06] Real time 200ms deadline enforcement
     */
    StatusCode initializeRTOSTimerSupport(RTOSTimerInterface* timer_interface);

    /**
     * @brief Generate transient disruption certification report
     * @param output_path Path to save the report
     * @return true if report generated successfully
     */
    bool generateTransientCertificationReport(const std::string& output_path);

    /**
     * @brief Generate deadline enforcement compliance report for SR-FCC-06
     * @param output_path Path to save the report
     * @return true if report generated successfully
     */
    bool generateDeadlineEnforcementReport(const std::string& output_path);

    /**
     * @brief Get the common cause failure runtime detector
     * @return Reference to the common cause detector
     * @requirement [CR-SYS-05] Common cause failure analysis for redundant systems
     */
    CommonCauseFailureRuntimeDetector& getCommonCauseDetector() { return common_cause_detector_; }
    const CommonCauseFailureRuntimeDetector& getCommonCauseDetector() const { return common_cause_detector_; }

    /**
     * @brief Check if common cause failure is suspected based on recent failures
     * @return true if common cause failure suspected
     * @requirement [CR-SYS-05] Runtime common cause detection
     */
    bool isCommonCauseFailureSuspected() const;

    /**
     * @brief Update environmental conditions for common cause correlation
     * @param environmental_data Current environmental sensor data
     * @param environmental_health Current environmental health status
     * @requirement [CR-SYS-05] Correlation with environmental factors
     */
    void updateEnvironmentalConditionsForCommonCause(
        const std::vector<EnvironmentalSensorData>& environmental_data,
        const std::vector<EnvironmentalHealth>& environmental_health);

    /**
     * @brief Analyze common cause failures and get detected events
     * @return Vector of detected common cause failure events
     * @requirement [CR-SYS-05] Real time common cause detection
     */
    std::vector<CommonCauseFailureEvent> analyzeCommonCauseFailures();

    /**
     * @brief Generate common cause failure certification report for CR-SYS-05
     * @param output_path Path to save the report
     * @return true if report generated successfully
     */
    bool generateCommonCauseCertificationReport(const std::string& output_path);

private:
    friend class FlightControlComputer;
    int sampleChannelHealth(std::array<ChannelHealth, 4>& health, TimePoint deadline) const;
    ChannelHealth channelHealthUnlocked(int channel_id) const;
    FCCChannelVote processControlVote(const SensorData& sensor_data,
                                      AutopilotMode mode,
                                      const FMSGuidanceTargets& guidance,
                                      uint32_t allowed_channels,
                                      TimePoint deadline,
                                      bool apply_targets,
                                      const std::vector<SensorData>& channel_inputs = {});

    /**
     * @brief Cross-check control commands from different channels
     * @param commands Vector of control commands from each channel
     * @param active_channels Vector of active channel IDs
     * @return true if cross-check passes, false otherwise
     */
    bool crossCheckCommands(const std::vector<ControlCommands>& commands,
                          const std::vector<int>& active_channels);
    
    /**
     * @brief Enhanced cross-channel comparison with comprehensive parameter checking
     * @param cross_channel_data Vector of cross-channel data from each channel
     * @param active_channels Vector of active channel IDs
     * @return true if all channels agree within tolerances, false otherwise
     */
    bool performEnhancedCrossChannelComparison(
        const std::vector<CrossChannelData>& cross_channel_data,
        const std::vector<int>& active_channels);
    
    /**
     * @brief Update disagreement statistics between channel pairs
     * @param channel_a First channel ID
     * @param channel_b Second channel ID
     * @param deviation Maximum deviation found
     * @param disagreement Whether channels disagreed
     */
    void updateDisagreementStats(int channel_a, int channel_b, 
                               double deviation, bool disagreement);
    
    /**
     * @brief Check if fault detection timing meets 100ms requirement
     * @param detection_start Start time of fault detection process
     * @return true if within 100ms, false otherwise
     */
    bool checkFaultDetectionTiming(
        const std::chrono::steady_clock::time_point& detection_start) const;
    
    /**
     * @brief Perform voting on control commands from available channels
     * @param commands Vector of control commands from each channel
     * @param active_channels Vector of active channel IDs
     * @return Selected control commands based on voting algorithm
     */
    ControlCommands voteOnCommands(const std::vector<ControlCommands>& commands,
                                   const std::vector<int>& active_channels,
                                   uint32_t& contributors);
    
    /**
     * @brief Detects channel failures based on command comparison
     * @param commands Vector of control commands from each channel
     * @param active_channels Vector of active channel IDs
     */
    void detectChannelFailures(const std::vector<ControlCommands>& commands,
                            const std::vector<int>& active_channels);
    
    /**
     * @brief Update the normal operation status based on channel health
     */
    void updateNormalOperationStatus();
    void reportChannelFailureLocked(int channel_id, const std::string& reason);
    
    /**
     * @brief Convert channel status to string
     * @param status Channel status to convert
     * @return String representation
     */
    std::string channelStatusToString(ChannelStatus status) const;
    
    /**
     * @brief Perform dual-redundant selection with health weighting
     * @param commands Vector of control commands from each channel
     * @param active_channels Vector of active channel IDs
     * @return Selected control commands using health-weighted averaging
     */
    ControlCommands performDualRedundantSelection(
        const std::vector<ControlCommands>& commands,
        const std::vector<int>& active_channels);
    
    /**
     * @brief Perform enhanced dual-redundant cross-check with precise thresholds
     * @param commands Vector of control commands from each channel
     * @param active_channels Vector of active channel IDs
     * @return true if cross-check passes, false otherwise
     */
    bool performDualRedundantCrossCheck(
        const std::vector<ControlCommands>& commands,
        const std::vector<int>& active_channels);
    
    /**
     * @brief Perform comprehensive fault detection with timing verification
     * @param commands Vector of control commands from each channel
     * @param cross_channel_data Vector of cross-channel data for comparison
     * @param active_channels Vector of active channel IDs
     * @param detection_start Start time of fault detection process
     * @return true if fault detection completed within timing requirements
     */
    bool performFaultDetectionWithTiming(
        const std::vector<ControlCommands>& commands,
        const std::vector<CrossChannelData>& cross_channel_data,
        const std::vector<int>& active_channels,
        const std::chrono::steady_clock::time_point& detection_start);
    
    /**
     * @brief Perform bumpless transfer during channel failover
     * @param current_commands Commands from current active channel
     * @param new_commands Commands from new active channel
     * @param failover_start_time Start time of failover process
     * @return Smoothly transitioned control commands
     */
    ControlCommands performBumplessTransfer(
        const ControlCommands& current_commands,
        const ControlCommands& new_commands,
        const std::chrono::steady_clock::time_point& failover_start_time);
    
    /**
     * @brief Detect and handle channel failover scenarios
     * @param commands Vector of control commands from each channel
     * @param active_channels Vector of active channel IDs
     * @return true if failover was performed, false otherwise
     */
    bool detectAndHandleFailover(
        const std::vector<ControlCommands>& commands,
        const std::vector<int>& active_channels,
        ControlCommands& failover_commands,
        bool& failover_commands_available);
    
    /**
     * @brief Calculate command deviation between channels
     * @param cmd1 First set of control commands
     * @param cmd2 Second set of control commands
     * @return Maximum deviation between the commands
     */
    double calculateCommandDeviation(
        const ControlCommands& cmd1,
        const ControlCommands& cmd2) const;
    
    /**
     * @brief Update transient disruption metrics
     * @param old_commands Previous control commands
     * @param new_commands New control commands
     * @param transition_duration Duration of transition
     */
    void updateTransientDisruptionMetrics(
        const ControlCommands& old_commands,
        const ControlCommands& new_commands,
        Milliseconds transition_duration);
    
    /**
     * @brief Synchronize channel integrator states during failover
     * @param source_channel Source channel to copy from
     * @param target_channel Target channel to copy to
     */
    void synchronizeChannelStates(int source_channel, int target_channel);
    
    /**
     * @brief Validate failover timing meets <100ms requirement
     * @param failover_start Start time of failover process
     * @return true if failover completed within timing requirement
     */
    bool validateFailoverTiming(
        const std::chrono::steady_clock::time_point& failover_start) const;
    
    /**
     * @brief Perform channel failover with bumpless transfer
     * @param from_channel Source channel ID
     * @param to_channel Target channel ID
     * @param commands Current control commands from all channels
     * @param active_channels Channel IDs corresponding to the command entries
     * @return true if failover was successful, false otherwise
     */
    bool performChannelFailover(int from_channel, int to_channel, 
                               const std::vector<ControlCommands>& commands,
                               const std::vector<int>& active_channels,
                               ControlCommands& failover_commands,
                               bool& failover_commands_available);

    // Managed redundant channels
    std::shared_ptr<const AircraftConfiguration> aircraft_config_;
    std::vector<std::unique_ptr<FCCChannel>> channels_;
    std::vector<ControlCommands> vote_commands_;
    std::vector<int> vote_channels_;
    std::vector<CrossChannelData> vote_data_;
    std::atomic<uint32_t> isolated_hardware_channels_{0U};
    int num_channels_;
    
    // System status
    std::atomic<bool> normal_operation_;
    int last_reported_active_count_ = -1;
    int active_channel_id_;
    
    // Channel failover state and metrics
    ChannelFailoverState failover_state_;
    TransientDisruptionMetrics disruption_metrics_;
    
    // Cross-channel comparison data and statistics
    std::unordered_map<std::string, ChannelDisagreementStats> disagreement_stats_;
    std::chrono::steady_clock::time_point last_cross_check_time_;
    
    // Timing
    std::chrono::steady_clock::time_point last_switch_time_;
    
    // Failover control parameters
    static constexpr double TRANSIENT_DISRUPTION_THRESHOLD = 0.05; // 5% max transient
    static constexpr Milliseconds BUMPLESS_TRANSFER_TIME_MS = 50.0; // 50ms smooth transition
    static constexpr Milliseconds MAX_FAILOVER_TIME_MS = 100.0;     // 100ms max failover time
    
    // Enhanced monitoring components
    FaultDetectionTimingMonitor timing_monitor_;
    ChannelIsolationTimingMonitor isolation_timing_monitor_;
    ChannelFailoverTransientAnalyzer transient_analyzer_;
    TransientDisruptionValidator transient_validator_;
    FailoverTransientMetricsCollector metrics_collector_;
    TransientDisruptionCertificationReporter certification_reporter_;

    // SR-FCC-06 Real time deadline enforcement
    FailoverDeadlineEnforcer deadline_enforcer_;
    RTOSTimerInterface* rtos_timer_interface_;

    // CR-SYS-05 Common cause failure runtime detection
    CommonCauseFailureRuntimeDetector common_cause_detector_;

    std::shared_ptr<PhysicalChannelSeparation> channel_separation_;
    std::vector<FCCPhysicalChannelConfiguration> physical_channel_configs_;
    uint64_t input_sequence_ = 0;

    /**
     * @brief Perform emergency channel switchover when deadline is imminent
     *
     * Called by the deadline enforcer when the 180ms emergency threshold
     * is reached. Bypasses bumpless transfer and performs immediate switch.
     *
     * @param from_channel Source channel
     * @param to_channel Target channel
     * @param current_commands Current interpolated commands
     * @param target_commands Target channel commands
     * @return Final control commands after emergency completion
     * @requirement [SR-FCC-06] 200ms deadline enforcement
     */
    ControlCommands performEmergencyChannelSwitch(
        int from_channel, int to_channel,
        const ControlCommands& current_commands,
        const ControlCommands& target_commands);

    /**
     * @brief Check and enforce deadline within bumpless transfer loop
     * @param deadline_guard RAII guard for deadline enforcement
     * @param transition_start Start time of the bumpless transfer
     * @param from_commands Source channel commands
     * @param to_commands Target channel commands
     * @param current_commands Current interpolated commands (output)
     * @return True if should continue loop, false if emergency completed
     */
    bool checkAndEnforceDeadline(
        DeadlineEnforcementGuard& deadline_guard,
        const std::chrono::steady_clock::time_point& transition_start,
        const ControlCommands& from_commands,
        const ControlCommands& to_commands,
        ControlCommands& current_commands);

    // Synchronization
    mutable std::mutex mutex_;
};

} // namespace ap

// Requirement traceability for DO-178C compliance
AP_REQUIREMENT_TRACE("FCC-1.3.1", "Redundant Channel Architecture");
AP_REQUIREMENT_TRACE("FCC-1.3.2", "Cross-check logic comparing critical parameters");
AP_REQUIREMENT_TRACE("FCC-1.3.3", "Fault Detection & Isolation within 100ms");
AP_REQUIREMENT_TRACE("FCC-1.3.4", "Automatic switch to healthy channels");

#endif // REDUNDANCY_MANAGER_H
