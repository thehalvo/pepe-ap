#ifndef STALL_PROTECTION_H
#define STALL_PROTECTION_H

#include "ap_types.h"
#include "aircraft_configuration.h"
#include "flight_envelope_calculator.h"
#include "stall_configuration_schedule.h"
#include "sensor_voting_algorithms.h"
#include "sensor_redundancy.h"
#include "sps_sensor_fusion_interface.h"
#include "sps_deep_stall_threshold_specification.h"
#include "bayesian_stall_confidence_model.h"
#include "predictive_stall_detector.h"
#include "actuator_interface.h"
#include "stick_pusher_force_calibration.h"
#include "stall_protection/control_demand_units.h"
#include "sps_failure_annunciation.h"
#include "warning_system.h"
#include "stick_shaker.h"
#include <atomic>
#include <chrono>
#include <memory>
#include <map>
#include <mutex>
#include <optional>
#include <limits>
#include <string>
#include <vector>
#include <unordered_map>
#include <functional>

namespace ap {

// Forward declarations
class AoAReductionTracker;
class StallProtectionMetrics;
struct SPSTelemetrySnapshot;

// Type alias for sensor voting internal result type
using SensorVotingResult = SensorVotingAlgorithms::VotingResult;

/**
 * @brief Stall warning and protection states
 */
enum class StallProtectionState {
    NORMAL,               // Normal operation, no warnings
    APPROACHING_STALL,    // Approaching stall conditions
    STALL_WARNING,        // Stall warning active (stick shaker)
    STALL_PROTECTION,     // Active stall protection (stick pusher)
    STALLED               // Aircraft is stalled
};

constexpr bool isStallWarningAnnunciationActive(StallProtectionState state) noexcept {
    return state == StallProtectionState::STALL_WARNING ||
           state == StallProtectionState::STALL_PROTECTION ||
           state == StallProtectionState::STALLED;
}

/**
 * @brief Protection priority levels
 * Used to determine which protection system has priority when multiple are active
 */
enum class ProtectionPriority {
    NONE = 0,            // No protection active
    LOW = 1,             // Low priority protection
    MEDIUM = 2,          // Medium priority protection
    HIGH = 3,            // High priority protection 
    EMERGENCY = 4        // Emergency/critical protection (highest)
};

/**
 * @brief Protection system identifier
 */
enum class ProtectionSystem {
    NONE = 0,                 // No protection system
    STALL_PROTECTION = 1,     // Stall Protection System
    OVERSPEED_PROTECTION = 2, // Overspeed Protection
    BANK_ANGLE_PROTECTION = 3, // Bank Angle Protection
    PITCH_PROTECTION = 4,     // Pitch Protection
    LOAD_FACTOR_PROTECTION = 5, // Load Factor Protection
    UNDERSPEED_PROTECTION = 6  // Minimum speed protection
};

} // namespace ap

#include "stall_protection_metrics.h"
#include "sps_flight_data_recorder_integration.h"

namespace ap {

class WarningSystem;

/**
 * @brief Protection status information used for coordination between protection systems
 */
struct ProtectionStatus {
    ProtectionSystem system;           // Which protection system
    ProtectionPriority priority;       // Current priority level
    bool active;                       // Whether protection is active
    std::chrono::steady_clock::time_point activation_time; // When protection was activated
    std::string reason;                // Reason for protection activation
    
    // Constructor with default values
    ProtectionStatus()
        : system(ProtectionSystem::NONE),
          priority(ProtectionPriority::NONE),
          active(false),
          activation_time(std::chrono::steady_clock::now()),
          reason("") {}
};

/**
 * @brief AoA sensor voting result for SR-SP-05 compliance
 *
 * Tracks the result of triplex AoA sensor voting/cross-check operations.
 * Used by StandardSPS to ensure redundant AoA sensing for stall detection.
 *
 * @requirement [SR-SP-05] Redundant AoA sensing for stall detection
 * @requirement [SR-SIF-06] Sensor voting logic for redundant sensor inputs
 */
struct AoASensorVotingResult {
    double voted_aoa_deg = 0.0;         // Final voted AoA value in degrees
    double confidence = 0.0;            // Confidence in voted value (0.0 to 1.0)
    bool voting_valid = false;          // Whether voting produced a valid result

    // Sensor contribution tracking
    bool primary_contributed = false;    // Primary sensor contributed to vote
    bool secondary_contributed = false;  // Secondary sensor contributed to vote
    bool tertiary_contributed = false;   // Tertiary sensor contributed to vote

    // Sensor disagreement detection
    bool sensors_in_agreement = true;    // All valid sensors agree within threshold
    double max_disagreement_deg = 0.0;   // Maximum disagreement between sensors

    // The lowest reading in the agreeing set bounds corrective authority.
    double minimum_agreeing_aoa_deg = std::numeric_limits<double>::quiet_NaN();

    // Fault detection
    bool fault_detected = false;         // Sensor fault was detected
    std::string fault_description;       // Description of detected fault
    std::string rejected_sensor;         // ID of rejected sensor (if any)

    // Voting algorithm used
    VotingAlgorithm algorithm_used = VotingAlgorithm::MEDIAN_SELECT;

    // Degraded mode indicators
    bool degraded_mode = false;          // Operating in degraded sensor mode
    int valid_sensor_count = 0;          // Number of valid sensors available
    int agreeing_sensor_count = 0;       // Size of the unique agreeing sensor set

    // Timing information
    std::chrono::steady_clock::time_point voting_time;
    double voting_duration_us = 0.0;     // Time to compute vote in microseconds

    // Constructor
    AoASensorVotingResult()
        : voting_time(std::chrono::steady_clock::now()) {}
};

/**
 * @brief Stick Shaker status
 */
struct StickShakerStatus {
    bool active;                                   // Whether the shaker is active
    double intensity;                              // Intensity of the shaking (0.0 to 1.0)
    std::chrono::steady_clock::time_point start_time; // Time the shaker was activated
    StatusCode last_activation_status = StatusCode::NOT_ACTIVE;
    bool activation_failed = false;
    bool hardware_faulted = false;
    uint32_t hardware_fault_code = 0;
};

/**
 * @brief Stick Pusher status
 */
struct StickPusherStatus {
    bool active = false;                                  // Whether the pusher is active
    double force_command_normalized = 0.0;                // Normalized actuator force command (0.0 to 1.0)
    PusherForceNewtons commanded_force_newtons{};         // Calibrated physical pusher force demand in newtons
    std::chrono::steady_clock::time_point start_time{};   // Time the pusher was activated
    StatusCode last_activation_status = StatusCode::NOT_ACTIVE;
    bool activation_failed = false;
    bool hardware_faulted = false;
    uint32_t hardware_fault_code = 0;
};

/**
 * @brief Autopilot engagement status for SPS coordination
 * @requirement [FR-SP-06] Coordinate with or override autopilot pitch commands
 */
enum class AutopilotEngagementStatus {
    DISENGAGED,             // Autopilot is not engaged
    ENGAGED,                // Autopilot is engaged and operating normally
    DISCONNECT_REQUESTED,   // SPS has requested autopilot disconnect
    DISCONNECT_CONFIRMED,   // Autopilot has confirmed disconnect
    OVERRIDE_ACTIVE         // SPS is overriding autopilot commands
};

/**
 * @brief Autopilot disconnect reason for SPS coordination
 * @requirement [FR-SP-06] Coordinate with or override autopilot pitch commands
 */
enum class AutopilotDisconnectReason {
    NONE,                       // No disconnect requested
    STICK_PUSHER_ACTIVE,        // Disconnect due to stick pusher activation
    STALL_PROTECTION_ACTIVE,    // Disconnect due to active stall protection
    PILOT_OVERRIDE,             // Pilot is overriding protection
    STALL_RECOVERY,             // Disconnect for stall recovery maneuver
    SENSOR_FAILURE,             // Disconnect due to AoA sensor failure
    COORDINATION_CONFLICT       // Disconnect due to conflicting commands
};

/**
 * @brief SPS override authority levels
 * @requirement [FR-SP-06] Override autopilot pitch commands to reduce AoA
 */
enum class SPSOverrideAuthority {
    NONE,                   // No override authority
    PITCH_LIMITING,         // Can limit pitch up commands
    PITCH_OVERRIDE,         // Can override pitch commands with push commands
    FULL_PITCH_CONTROL,     // Full control of pitch axis
    EMERGENCY_OVERRIDE      // Emergency full override (stick pusher active)
};

/**
 * @brief Autopilot coordination state for SPS
 * @requirement [FR-SP-06] Coordinate with or override autopilot pitch commands
 */
struct AutopilotCoordinationState {
    // Current autopilot status
    AutopilotEngagementStatus engagement_status = AutopilotEngagementStatus::DISENGAGED;
    AutopilotMode current_mode = AutopilotMode::NONE;
    bool autopilot_pitch_command_active = false;
    double autopilot_pitch_command = 0.0;         // Current AP pitch command (degrees)

    // SPS override state
    SPSOverrideAuthority override_authority = SPSOverrideAuthority::NONE;
    bool override_active = false;
    double sps_pitch_command = 0.0;               // SPS pitch command (degrees)
    double authority_blend_factor = 0.0;          // 0.0 = full AP, 1.0 = full SPS

    // Disconnect handling
    AutopilotDisconnectReason disconnect_reason = AutopilotDisconnectReason::NONE;
    bool disconnect_pending = false;
    std::chrono::steady_clock::time_point disconnect_request_time;
    std::chrono::steady_clock::time_point disconnect_confirm_time;

    // Timing compliance
    bool disconnect_timing_compliant = true;      // Within required response time
    double disconnect_response_time_ms = 0.0;     // Actual response time

    // Coordination metrics
    size_t override_activations = 0;
    size_t disconnect_requests = 0;
    size_t disconnect_confirmations = 0;
    size_t coordination_conflicts = 0;

    // Default constructor
    AutopilotCoordinationState()
        : disconnect_request_time(std::chrono::steady_clock::now())
        , disconnect_confirm_time(std::chrono::steady_clock::now()) {}
};

/**
 * @brief Autopilot interface for SPS coordination
 * @requirement [FR-SP-06] Coordinate with or override autopilot pitch commands
 *
 * This interface allows SPS to interact with the autopilot system for
 * coordination during stall protection events.
 */
class IAutopilotInterface {
public:
    virtual ~IAutopilotInterface() = default;

    /**
     * @brief Check if autopilot is currently engaged
     * @return true if autopilot is engaged
     */
    virtual bool isAutopilotEngaged() const = 0;

    /**
     * @brief Get current autopilot mode
     * @return Current autopilot mode
     */
    virtual AutopilotMode getCurrentMode() const = 0;

    /**
     * @brief Get current autopilot pitch command
     * @return Pitch command in degrees (positive = nose up)
     */
    virtual double getAutopilotPitchCommand() const = 0;

    /**
     * @brief Request autopilot disconnect
     * @param reason Reason for disconnect request
     * @return Status code indicating success or failure
     */
    virtual StatusCode requestDisconnect(AutopilotDisconnectReason reason) = 0;

    /**
     * @brief Notify autopilot of SPS override activation
     * @param authority Override authority level being asserted
     * @param sps_pitch_command SPS pitch command being applied
     * @return Status code indicating success or failure
     */
    virtual StatusCode notifyOverrideActivation(SPSOverrideAuthority authority,
                                                 double sps_pitch_command) = 0;

    /**
     * @brief Notify autopilot of SPS override deactivation
     * @return Status code indicating success or failure
     */
    virtual StatusCode notifyOverrideDeactivation() = 0;

    /**
     * @brief Request mode change for safer operation
     * @param target_mode Recommended mode for current conditions
     * @param reason Reason for mode change request
     * @return Status code indicating success or failure
     */
    virtual StatusCode requestModeChange(AutopilotMode target_mode,
                                          const std::string& reason) = 0;
};

/**
 * @brief Callback type for autopilot status notifications
 */
using AutopilotStatusCallback = std::function<void(AutopilotEngagementStatus, AutopilotMode)>;

/**
 * @brief Stall Protection System interface
 * 
 * Defines the interface for different stall protection implementations
 * 
 * DAL: A (catastrophic failure condition)
 */
/**
 * @brief Type definition for protection coordination callback
 * Used to register callbacks for coordination between protection systems
 */
using ProtectionCoordinationCallback = std::function<void(const ProtectionStatus&)>;

/**
 * @brief Stall Protection System interface
 * 
 * Defines the interface for different stall protection implementations
 * 
 * DAL: A (catastrophic failure condition)
 */
class StallProtectionSystem {
public:
    virtual ~StallProtectionSystem() = default;
    
    /**
     * @brief Initialize the stall protection system
     * @return Status code indicating success or failure
     */
    virtual StatusCode initialize() = 0;
    
    /**
     * @brief Update the stall protection system with current aircraft state
     * @param state Current aircraft state
     * @return Status code indicating success or failure
     */
    virtual StatusCode update(const AircraftState& state) = 0;

    // Revoke corrective authority without fabricating a sensor sample.
    virtual StatusCode invalidateAoAInput() = 0;

    // Report the latest FCC update result to the stall protection status layer.
    virtual void notifyUpdateStatus(StatusCode status) { (void)status; }

    virtual bool isLastUpdateFailureIsolated() const noexcept { return false; }
    
    /**
     * @brief Apply stall protection to control commands
     * @requirement [IR-SP-05] Transmit stall protection commands to the Flight Control Computers
     * @param commands Original control commands
     * @return Protected control commands
     */
    virtual ControlCommands protectCommands(const ControlCommands& commands) = 0;
    
    /**
     * @brief Enable or disable the stall protection system
     * @param enabled true to enable, false to disable
     */
    virtual void setEnabled(bool enabled) = 0;
    
    /**
     * @brief Check if the stall protection system is enabled
     * @return true if enabled, false if disabled
     */
    virtual bool isEnabled() const = 0;
    
    /**
     * @brief Get the current stall protection state
     * @return Current stall protection state
     */
    virtual StallProtectionState getState() const = 0;
    
    /**
     * @brief Get the stick shaker status
     * @return Stick shaker status
     */
    virtual StickShakerStatus getStickShakerStatus() const = 0;
    
    /**
     * @brief Get the stick pusher status
     * @return Stick pusher status
     */
    virtual StickPusherStatus getStickPusherStatus() const = 0;

    /**
     * @brief Check whether the physical pilot override signal is active
     * @return true while valid physical override evidence is active
     */
    virtual bool isPilotOverrideDetected() const { return false; }
    
    /**
     * @brief Get the current angle of attack margin to stall
     * @return AoA margin in degrees (negative means stalled)
     */
    virtual double getAoAMargin() const = 0;
    
    /**
     * @brief Check if a stall is predicted to occur within the prediction window
     * @return true if stall is predicted, false otherwise
     */
    virtual bool isPredictedStall() const = 0;
    
    /**
     * @brief Get the predicted time to stall
     * @return Time to stall in seconds, or max double if no stall predicted
     */
    virtual double getPredictedTimeToStall() const = 0;
    
    /**
     * @brief Get the predicted angle of attack margin to stall
     * @return Predicted AoA margin in degrees
     */
    virtual double getPredictedAoAMargin() const = 0;
    
    /**
     * @brief Get the prediction confidence
     * @return Prediction confidence (0.0-1.0)
     */
    virtual double getPredictionConfidence() const = 0;

    virtual std::map<std::string, double> getPerformanceMetrics() const {
        return {};
    }
    
    /**
     * @brief Set the prediction window
     * @param window_sec Prediction window in seconds
     */
    virtual void setPredictionWindow(double window_sec) = 0;
    
    /**
     * @brief Get the current protection status
     * @return Protection status information
     */
    virtual ProtectionStatus getProtectionStatus() const = 0;

    virtual StallProtectionThresholds getThresholdsForState(
        const AircraftState&) const {
        return {};
    }

    virtual bool tryGetThresholdsForState(
        const AircraftState& state, StallProtectionThresholds& thresholds) const {
        thresholds = isEnabled() ? getThresholdsForState(state) : StallProtectionThresholds{};
        return true;
    }
    
    /**
     * @brief Register a callback for protection coordination
     * @param callback Function to call when protection status changes
     * @return Status code indicating success or failure
     */
    virtual StatusCode registerCoordinationCallback(ProtectionCoordinationCallback callback) = 0;
    
    /**
     * @brief Notify of protection activation from another system
     * This allows other protection systems to coordinate with stall protection
     * @param status Status of the other protection system
     * @return Status code indicating success or failure
     */
    virtual StatusCode notifyProtectionStatus(const ProtectionStatus& status) = 0;

    // FR-SP-06: Autopilot coordination interface

    /**
     * @brief Set the autopilot interface for coordination
     * @requirement [FR-SP-06] Coordinate with or override autopilot pitch commands
     * @param interface Pointer to autopilot interface implementation
     * @return Status code indicating success or failure
     */
    virtual StatusCode setAutopilotInterface(IAutopilotInterface* interface) = 0;

    /**
     * @brief Get current autopilot coordination state
     * @requirement [FR-SP-06] Coordinate with or override autopilot pitch commands
     * @return Current autopilot coordination state
     */
    virtual AutopilotCoordinationState getAutopilotCoordinationState() const = 0;

    /**
     * @brief Request autopilot disconnect due to stall protection
     * @requirement [FR-SP-06] Coordinate with or override autopilot pitch commands
     * @param reason Reason for disconnect request
     * @return Status code indicating success or failure
     */
    virtual StatusCode requestAutopilotDisconnect(AutopilotDisconnectReason reason) = 0;

    /**
     * @brief Get current SPS override authority level
     * @requirement [FR-SP-06] Override autopilot pitch commands to reduce AoA
     * @return Current override authority level
     */
    virtual SPSOverrideAuthority getOverrideAuthority() const = 0;

    /**
     * @brief Check if SPS is currently overriding autopilot
     * @requirement [FR-SP-06] Override autopilot pitch commands to reduce AoA
     * @return true if override is active
     */
    virtual bool isAutopilotOverrideActive() const = 0;

    /**
     * @brief Handle autopilot status update
     * @requirement [FR-SP-06] Coordinate with or override autopilot pitch commands
     * @param status New autopilot engagement status
     * @param mode Current autopilot mode
     */
    virtual void handleAutopilotStatusUpdate(AutopilotEngagementStatus status,
                                              AutopilotMode mode) = 0;

    /**
     * @brief Register callback for autopilot status notifications
     * @param callback Function to call when autopilot status changes
     * @return Status code indicating success or failure
     */
    virtual StatusCode registerAutopilotStatusCallback(AutopilotStatusCallback callback) = 0;

    // Explicit SPS sensor fusion interface
    // Provides visibility into data sources, sensor selection, and fusion decisions

    /**
     * @brief Set the SPS sensor fusion interface
     * @requirement [SR-SP-05] Redundant AoA sensing for stall detection
     * @param interface Pointer to sensor fusion interface implementation
     * @return Status code indicating success or failure
     */
    virtual StatusCode setSensorFusionInterface(ISPSSensorFusionInterface* interface) = 0;

    /**
     * @brief Get the SPS sensor fusion interface
     * @requirement [SR-SP-05] Redundant AoA sensing for stall detection
     * @return Pointer to sensor fusion interface or nullptr if not set
     */
    virtual ISPSSensorFusionInterface* getSensorFusionInterface() const = 0;

    /**
     * @brief Get fused sensor data with provenance tracking
     * @requirement [SR-SP-05] Redundant AoA sensing for stall detection
     * @return Fused sensor data with source information
     */
    virtual SPSFusedSensorData getFusedSensorData() const = 0;

    /**
     * @brief Get the current sensor fusion contract
     * @return Current contract requirements
     */
    virtual SPSSensorFusionContract getSensorFusionContract() const = 0;

    /**
     * @brief Update sensor fusion contract requirements
     * @param contract New contract requirements
     * @return Status code indicating success or failure
     */
    virtual StatusCode updateSensorFusionContract(const SPSSensorFusionContract& contract) = 0;

    /**
     * @brief Validate current sensor data against fusion contract
     * @return Validation result with detailed diagnostics
     */
    virtual SPSContractValidationResult validateSensorFusionContract() const = 0;

    /**
     * @brief Check if minimum sensor redundancy is available
     * @requirement [SR-SP-05] Redundant AoA sensing for stall detection
     * @return true if minimum redundancy requirements are met
     */
    virtual bool hasSensorRedundancy() const = 0;

    /**
     * @brief Get current sensor fusion operational mode
     * @return String describing current mode (NORMAL, DEGRADED, BACKUP)
     */
    virtual std::string getSensorFusionMode() const = 0;

    /**
     * @brief Get sensor channel data for visibility into individual sensors
     * @param measurement_type Type of measurement (e.g., "aoa", "airspeed")
     * @return Vector of channel data for all sensors of that type
     */
    virtual std::vector<SPSSensorChannelData> getSensorChannelData(
        const std::string& measurement_type) const = 0;

    /**
     * @brief Get selection decision record for a measurement type
     * @param measurement_type Type of measurement
     * @return Selection decision with provenance information
     */
    virtual SPSSensorSelectionDecision getSensorSelectionDecision(
        const std::string& measurement_type) const = 0;
};

/**
 * @brief Standard Stall Protection System implementation
 * 
 * DAL: A (catastrophic failure condition)
 */
class StandardSPS : public StallProtectionSystem {
public:
    /**
     * @brief Constructor
     * @param config Aircraft configuration
     * @param warning_system Optional pointer to warning system
     */
    explicit StandardSPS(const AircraftConfiguration& config, 
                         WarningSystem* warning_system = nullptr,
                         std::shared_ptr<StickShaker> stick_shaker = {});
    
    ~StandardSPS() override;

    static constexpr double WARNING_THRESHOLD_ACCURACY_TOLERANCE_DEG = 1.0;
    
    /**
     * @brief Initialize the stall protection system
     * @return Status code indicating success or failure
     */
    StatusCode initialize() override;

    void setHardwareRequiredAtStartup(bool required);
    StatusCode setFailureAnnunciationController(
        std::shared_ptr<SPSFailureAnnunciationController> controller);
    
    /**
     * @brief Update the stall protection system with current aircraft state
     * @param state Current aircraft state
     * @return Status code indicating success or failure
     */
    StatusCode update(const AircraftState& state) override;
    void captureFDRSnapshot(const AircraftState& state,
                            SPSTelemetrySnapshot& snapshot) const;
    StatusCode invalidateAoAInput() override;
    void notifyUpdateStatus(StatusCode status) override;
    bool isLastUpdateFailureIsolated() const noexcept override {
        return last_update_failure_isolated_.load(std::memory_order_acquire);
    }

    
    /**
     * @brief Apply stall protection to control commands
     * @param commands Original control commands
     * @return Protected control commands
     */
    ControlCommands protectCommands(const ControlCommands& commands) override;
    
    /**
     * @brief Enable or disable the stall protection system
     * @param enabled true to enable, false to disable
     */
    void setEnabled(bool enabled) override;
    
    /**
     * @brief Check if the stall protection system is enabled
     * @return true if enabled, false if disabled
     */
    bool isEnabled() const override;
    
    /**
     * @brief Get the current stall protection state
     * @return Current stall protection state
     */
    StallProtectionState getState() const override;
    
    /**
     * @brief Get the stick shaker status
     * @return Stick shaker status
     */
    StickShakerStatus getStickShakerStatus() const override;
    
    /**
     * @brief Get the stick pusher status
     * @return Stick pusher status
     */
    StickPusherStatus getStickPusherStatus() const override;
    bool isPilotOverrideDetected() const override;
    
    /**
     * @brief Get the current angle of attack margin to stall
     * @return AoA margin in degrees (negative means stalled)
     */
    double getAoAMargin() const override;

    std::map<std::string, double> getPerformanceMetrics() const override;
    
    /**
     * @brief Check if a stall is predicted to occur within the prediction window
     * @return true if stall is predicted, false otherwise
     */
    bool isPredictedStall() const override;
    
    /**
     * @brief Get the predicted time to stall
     * @return Time to stall in seconds, or max double if no stall predicted
     */
    double getPredictedTimeToStall() const override;
    
    /**
     * @brief Get the predicted angle of attack margin to stall
     * @return Predicted AoA margin in degrees
     */
    double getPredictedAoAMargin() const override;
    
    /**
     * @brief Get the prediction confidence
     * @return Prediction confidence (0.0-1.0)
     */
    double getPredictionConfidence() const override;
    
    /**
     * @brief Set the prediction window
     * @param window_sec Prediction window in seconds
     */
    void setPredictionWindow(double window_sec) override;
    
    /**
     * @brief Get the current protection status
     * @return Protection status information
     */
    ProtectionStatus getProtectionStatus() const override;
    StallProtectionThresholds getThresholdsForState(
        const AircraftState& state) const override;
    bool tryGetThresholdsForState(
        const AircraftState& state, StallProtectionThresholds& thresholds) const override;
    
    /**
     * @brief Register a callback for protection coordination
     * @param callback Function to call when protection status changes
     * @return Status code indicating success or failure
     */
    StatusCode registerCoordinationCallback(ProtectionCoordinationCallback callback) override;
    
    /**
     * @brief Notify of protection activation from another system
     * This allows other protection systems to coordinate with stall protection
     * @param status Status of the other protection system
     * @return Status code indicating success or failure
     */
    StatusCode notifyProtectionStatus(const ProtectionStatus& status) override;

    // FR-SP-06: Autopilot coordination implementation

    /**
     * @brief Set the autopilot interface for coordination
     * @requirement [FR-SP-06] Coordinate with or override autopilot pitch commands
     * @param interface Pointer to autopilot interface implementation
     * @return Status code indicating success or failure
     */
    StatusCode setAutopilotInterface(IAutopilotInterface* interface) override;

    /**
     * @brief Get current autopilot coordination state
     * @requirement [FR-SP-06] Coordinate with or override autopilot pitch commands
     * @return Current autopilot coordination state
     */
    AutopilotCoordinationState getAutopilotCoordinationState() const override;

    /**
     * @brief Request autopilot disconnect due to stall protection
     * @requirement [FR-SP-06] Coordinate with or override autopilot pitch commands
     * @param reason Reason for disconnect request
     * @return Status code indicating success or failure
     */
    StatusCode requestAutopilotDisconnect(AutopilotDisconnectReason reason) override;

    /**
     * @brief Get current SPS override authority level
     * @requirement [FR-SP-06] Override autopilot pitch commands to reduce AoA
     * @return Current override authority level
     */
    SPSOverrideAuthority getOverrideAuthority() const override;

    /**
     * @brief Check if SPS is currently overriding autopilot
     * @requirement [FR-SP-06] Override autopilot pitch commands to reduce AoA
     * @return true if override is active
     */
    bool isAutopilotOverrideActive() const override;

    /**
     * @brief Handle autopilot status update
     * @requirement [FR-SP-06] Coordinate with or override autopilot pitch commands
     * @param status New autopilot engagement status
     * @param mode Current autopilot mode
     */
    void handleAutopilotStatusUpdate(AutopilotEngagementStatus status,
                                      AutopilotMode mode) override;

    /**
     * @brief Register callback for autopilot status notifications
     * @param callback Function to call when autopilot status changes
     * @return Status code indicating success or failure
     */
    StatusCode registerAutopilotStatusCallback(AutopilotStatusCallback callback) override;

    // Explicit SPS sensor fusion interface overrides

    /**
     * @brief Set the SPS sensor fusion interface
     * @requirement [SR-SP-05] Redundant AoA sensing for stall detection
     * @param interface Pointer to sensor fusion interface implementation
     * @return Status code indicating success or failure
     */
    StatusCode setSensorFusionInterface(ISPSSensorFusionInterface* interface) override;

    /**
     * @brief Get the SPS sensor fusion interface
     * @return Pointer to sensor fusion interface or nullptr
     */
    ISPSSensorFusionInterface* getSensorFusionInterface() const override;

    /**
     * @brief Get fused sensor data with provenance tracking
     * @return Fused sensor data with source information
     */
    SPSFusedSensorData getFusedSensorData() const override;

    /**
     * @brief Get the current sensor fusion contract
     * @return Current contract requirements
     */
    SPSSensorFusionContract getSensorFusionContract() const override;

    /**
     * @brief Update sensor fusion contract requirements
     * @param contract New contract requirements
     * @return Status code indicating success or failure
     */
    StatusCode updateSensorFusionContract(const SPSSensorFusionContract& contract) override;

    /**
     * @brief Validate current sensor data against fusion contract
     * @return Validation result with diagnostics
     */
    SPSContractValidationResult validateSensorFusionContract() const override;

    /**
     * @brief Check if minimum sensor redundancy is available
     * @return true if minimum redundancy requirements are met
     */
    bool hasSensorRedundancy() const override;

    /**
     * @brief Get current sensor fusion operational mode
     * @return Mode string (NORMAL, DEGRADED, BACKUP)
     */
    std::string getSensorFusionMode() const override;

    /**
     * @brief Get sensor channel data for visibility
     * @param measurement_type Type of measurement
     * @return Vector of channel data
     */
    std::vector<SPSSensorChannelData> getSensorChannelData(
        const std::string& measurement_type) const override;

    /**
     * @brief Get selection decision for a measurement
     * @param measurement_type Type of measurement
     * @return Selection decision record
     */
    SPSSensorSelectionDecision getSensorSelectionDecision(
        const std::string& measurement_type) const override;

    /**
     * @brief Initialize sensor fusion interface with contract
     * @param contract Sensor fusion requirements contract
     * @return Status code indicating success or failure
     */
    StatusCode initializeSensorFusionInterface(const SPSSensorFusionContract& contract);

    /**
     * @brief Initialize FDR integration for direct telemetry recording
     * @requirement [DR-SP-03] Log all stall warning and stick pusher activations
     * @param fdr_interface Optional FDR interface (creates one if null)
     * @param config FDR recording configuration
     * @return Status code indicating success or failure
     */
    StatusCode initializeFDRIntegration(FlightDataRecorderInterface* fdr_interface = nullptr,
                                        const SPSFDRConfig& config = SPSFDRConfig());

    /**
     * @brief Get the FDR integration instance
     * @return Pointer to FDR integration or nullptr if not initialized
     */
    SPSFlightDataRecorderIntegration* getFDRIntegration() const;

    /**
     * @brief Check if FDR integration is active
     * @return true if FDR recording is enabled and operational
     */
    bool isFDRRecordingActive() const;

    /**
     * @brief Enable or disable FDR recording
     * @param enabled true to enable, false to disable
     */
    void setFDRRecordingEnabled(bool enabled);

    /**
     * @brief Record stall protection telemetry to FDR
     * @param state Current aircraft state
     * @return Status code indicating success or failure
     */
    StatusCode recordToFDR(const AircraftState& state);

    /**
     * @brief Get FDR recording metrics
     * @return Current FDR metrics or default if not initialized
     */
    SPSFDRMetrics getFDRMetrics() const;

    /**
     * @brief Generate FDR compliance report for certification
     * @param filepath Path to save report
     * @return Status code indicating success or failure
     */
    StatusCode generateFDRComplianceReport(const std::string& filepath) const;

    /**
     * @brief Create and initialize default sensor fusion provider
     * @return Status code indicating success or failure
     */
    StatusCode createDefaultSensorFusionProvider();

    /**
     * @brief Set the stall angle of attack
     * @param aoa Stall angle of attack in degrees
     */
    void setStallAoA(double aoa);
    
    /**
     * @brief Set the warning margin
     * @param margin Warning margin in degrees before stall
     */
    void setWarningMargin(double margin);
    
    /**
     * @brief Set the protection margin
     * @param margin Protection margin in degrees before stall
     */
    void setProtectionMargin(double margin);
    
    /**
     * @brief Enable/disable T-tail deep stall prevention
     * @param enabled true to enable T-tail mode
     */
    void setTTailMode(bool enabled) { is_t_tail_aircraft_ = enabled; }

    /**
     * @brief Check if T-tail mode is enabled
     * @return true if T-tail deep stall prevention is enabled
     */
    bool isTTailModeEnabled() const { return is_t_tail_aircraft_; }

    /**
     * @brief Configure deep stall threshold parameters
     * @param params Threshold parameter configuration
     * @return true if configuration was applied successfully
     * @requirement [DR-SP-01] Configurable stall warning thresholds
     */
    bool configureDeepStallThresholds(const DeepStallThresholdParameters& params);

    /**
     * @brief Configure for a specific T-tail variant
     * @param variant The T-tail variant to configure for
     * @return true if configuration was applied
     */
    bool configureForTTailVariant(TTailVariant variant);

    /**
     * @brief Set adaptive mode for deep stall threshold adjustment
     * @param mode The adaptive mode to use
     */
    void setDeepStallAdaptiveMode(DeepStallAdaptiveMode mode);

    /**
     * @brief Get current deep stall adaptive mode
     * @return Current adaptive mode setting
     */
    DeepStallAdaptiveMode getDeepStallAdaptiveMode() const;

    /**
     * @brief Update adaptive factors for deep stall thresholds based on flight conditions
     * @param altitude_ft Current pressure altitude
     * @param temperature_c Current outside air temperature
     * @param weight_fraction Current weight as fraction of MTOW
     * @param cg_position Current CG position as fraction of MAC
     * @param flap_position Current flap position (0.0 to 1.0)
     */
    void updateDeepStallAdaptiveFactors(double altitude_ft,
                                         double temperature_c,
                                         double weight_fraction,
                                         double cg_position,
                                         double flap_position);

    /**
     * @brief Get current effective deep stall thresholds
     * @return Current threshold parameters with adaptive adjustments
     */
    DeepStallThresholdParameters getEffectiveDeepStallThresholds() const;

    /**
     * @brief Get deep stall threshold specification for direct access
     * @return Pointer to the threshold specification (nullptr if not initialized)
     */
    DeepStallThresholdSpecification* getDeepStallThresholdSpecification();

    /**
     * @brief Get const deep stall threshold specification
     * @return Const pointer to the threshold specification
     */
    const DeepStallThresholdSpecification* getDeepStallThresholdSpecification() const;

    /**
     * @brief Check if deep stall is currently detected
     * @return true if deep stall condition is detected
     */
    bool isDeepStallDetected() const { return deep_stall_detected_; }

    /**
     * @brief Get deep stall detection result with full diagnostics
     * @return Latest detection result
     */
    DeepStallDetectionResult getDeepStallDetectionResult() const;

    /**
     * @brief Generate deep stall threshold certification report
     * @return Formatted certification report string
     */
    std::string generateDeepStallCertificationReport() const;

    /**
     * @brief Set ice contamination level
     * @param factor Ice contamination factor (0.0 = clean, 1.0 = severe icing)
     */
    void setIceContaminationFactor(double factor);
    
    /**
     * @brief Set engine thrust asymmetry
     * @param factor Asymmetry factor (0.0 = symmetric, 1.0 = one engine out)
     */
    void setThrustAsymmetryFactor(double factor);

    /**
     * @brief Check if pitch rate trend warning is active per FR-SP-03
     * @requirement [FR-SP-03] Monitor pitch rates to identify approach to stall events
     * @return true if pitch rate trend indicates potential stall approach
     */
    bool isPitchRateTrendWarningActive() const;

    /**
     * @brief Get pitch rate trend severity
     * @requirement [FR-SP-03] Independent pitch rate trend monitoring
     * @return Current pitch rate in deg/sec (filtered)
     */
    double getSustainedPitchRate() const;

    /**
     * @brief Get pitch acceleration (rate of change of pitch rate)
     * @return Pitch acceleration in deg/sec^2
     */
    double getPitchAcceleration() const;

    /**
     * @brief Configure pitch rate trend monitoring thresholds
     * @param sustained_rate_threshold Threshold for sustained rate warning (deg/sec)
     * @param acceleration_threshold Threshold for acceleration warning (deg/sec^2)
     * @param sustained_duration_sec Duration required for sustained rate (seconds)
     */
    void configurePitchRateTrendThresholds(double sustained_rate_threshold,
                                            double acceleration_threshold,
                                            double sustained_duration_sec);

    /**
     * @brief Get the latest AoA sensor voting result
     * @requirement [SR-SP-05] Redundant AoA sensing for stall detection
     * @return Most recent AoA sensor voting result
     */
    AoASensorVotingResult getAoASensorVotingResult() const;

    /**
     * @brief Get the voted AoA value from sensor voting
     * @requirement [SR-SP-05] Redundant AoA sensing for stall detection
     * @return Voted AoA value in degrees
     */
    double getVotedAoA() const;

    /**
     * @brief Get the AoA sensor voting confidence
     * @return Confidence level (0.0 to 1.0)
     */
    double getAoASensorVotingConfidence() const;

    /**
     * @brief Check if AoA sensors are in agreement
     * @requirement [SR-SIF-06] Sensor voting logic for redundant sensor inputs
     * @return true if all valid sensors agree within threshold
     */
    bool areAoASensorsInAgreement() const;

    /**
     * @brief Check if operating in degraded AoA sensor mode
     * @return true if less than full redundancy available
     */
    bool isAoASensorDegradedMode() const;

    /**
     * @brief Get the number of valid AoA sensors
     * @return Count of valid AoA sensors (0 to 3)
     */
    int getValidAoASensorCount() const;

    /**
     * @brief Configure AoA sensor voting parameters
     * @param disagreement_threshold_deg Maximum allowed disagreement (degrees)
     * @param min_sensors_required Minimum sensors for valid vote
     * @param use_conservative_near_stall Use most conservative value near stall
     */
    void configureAoASensorVoting(double disagreement_threshold_deg,
                                   int min_sensors_required,
                                   bool use_conservative_near_stall);

    /**
     * @brief Check if runtime warning threshold accuracy is within tolerance
     * @requirement [PR-SP-06] Stall warning threshold accuracy of +/- 1 degree AOA
     * @return true if warning threshold is within +/- 1 degree tolerance
     */
    bool isWarningThresholdAccuracyValid() const;

    /**
     * @brief Get the count of runtime warning threshold accuracy violations
     * @requirement [PR-SP-06] Runtime monitoring of threshold accuracy
     * @return Number of violations detected since initialization
     */
    size_t getWarningThresholdAccuracyViolationCount() const;

    /**
     * @brief Get the last computed threshold error in degrees
     * @requirement [PR-SP-06] Runtime monitoring of threshold accuracy
     * @return Last measured threshold error (negative if not yet computed)
     */
    double getLastWarningThresholdError() const;

    /**
     * @brief Get runtime warning threshold accuracy status details
     * @requirement [PR-SP-06] Runtime monitoring of threshold accuracy
     * @param[out] computed_threshold_deg The computed warning threshold in degrees
     * @param[out] specified_threshold_deg The specified warning threshold in degrees
     * @param[out] error_deg The difference between computed and specified
     * @param[out] within_tolerance Whether error is within +/- 1 degree
     * @return true if status is available (at least one check performed)
     */
    bool getWarningThresholdAccuracyStatus(double& computed_threshold_deg,
                                            double& specified_threshold_deg,
                                            double& error_deg,
                                            bool& within_tolerance) const;

    // Bayesian/Stochastic Predictive Stall Detection Confidence Modeling

    /**
     * @brief Initialize the Bayesian stall confidence model
     * @requirement [FR-SP-01] Monitor AoA with statistical confidence modeling
     * @requirement [FR-SP-02] Monitor airspeed with uncertainty quantification
     * @param hyperparams Optional hyperparameters for the Bayesian model
     * @return Status code indicating success or failure
     */
    StatusCode initializeBayesianModel(
        const BayesianModelHyperparams& hyperparams = BayesianModelHyperparams());

    /**
     * @brief Get stochastic stall prediction with credible intervals
     * @requirement [PR-SP-06] Statistical confidence for threshold accuracy
     * @return Stochastic prediction with full uncertainty quantification
     */
    StochasticStallPrediction getStochasticStallPrediction() const;

    /**
     * @brief Get stochastic prediction for specific time horizon
     * @param horizon_sec Prediction horizon in seconds
     * @return Stochastic prediction for specified horizon
     */
    StochasticStallPrediction getStochasticStallPrediction(double horizon_sec) const;

    /**
     * @brief Get current Bayesian state estimate with distributions
     * @return Bayesian state with probability distributions
     */
    BayesianStallState getBayesianStallState() const;

    /**
     * @brief Get credible interval for time to stall
     * @param confidence_level Confidence level (0.68, 0.95, or 0.99)
     * @return Credible interval for time to stall
     */
    CredibleInterval getTimeToStallCredibleInterval(double confidence_level = 0.95) const;

    /**
     * @brief Get credible interval for stall margin
     * @param confidence_level Confidence level
     * @return Credible interval for margin to stall
     */
    CredibleInterval getStallMarginCredibleInterval(double confidence_level = 0.95) const;

    /**
     * @brief Get posterior probability of stall within time window
     * @param time_window_sec Time window in seconds
     * @return Probability of stall occurring within window
     */
    double getBayesianStallProbability(double time_window_sec = 5.0) const;

    /**
     * @brief Get posterior probability of warning activation
     * @return Probability that warning should currently be active
     */
    double getBayesianWarningProbability() const;

    /**
     * @brief Update flight condition prior for Bayesian model
     * @param prior Flight condition prior parameters
     */
    void updateBayesianFlightConditionPrior(const FlightConditionPrior& prior);

    /**
     * @brief Record actual stall event for Bayesian learning
     * @param event Historical stall event data
     */
    void recordStallEventForBayesianLearning(const HistoricalStallEvent& event);

    /**
     * @brief Get Bayesian model performance metrics
     * @return Model performance metrics for certification
     */
    BayesianModelMetrics getBayesianModelMetrics() const;

    /**
     * @brief Check if Bayesian model is initialized
     * @return true if Bayesian model is ready
     */
    bool isBayesianModelInitialized() const;

    /**
     * @brief Get Bayesian model certification report
     * @return Formatted certification compliance report
     */
    std::string generateBayesianCertificationReport() const;

    /**
     * @brief Register callback for stochastic predictions
     * @param callback Function to call with predictions
     * @return Status code indicating success or failure
     */
    StatusCode registerStochasticPredictionCallback(StochasticPredictionCallback callback);

    /**
     * @brief Set Bayesian model hyperparameters
     * @param hyperparams New hyperparameters
     */
    void setBayesianHyperparameters(const BayesianModelHyperparams& hyperparams);

    /**
     * @brief Get Bayesian model hyperparameters
     * @return Current hyperparameters
     */
    BayesianModelHyperparams getBayesianHyperparameters() const;

    /**
     * @brief Enable or disable Bayesian adaptive learning
     * @param enabled Whether to enable learning
     */
    void setBayesianLearningEnabled(bool enabled);

    /**
     * @brief Check if Bayesian learning is enabled
     * @return true if learning is enabled
     */
    bool isBayesianLearningEnabled() const;

    // Public static constants for testing and external reference
    // PR-SP-05: Nuisance activation AoA margin
    static constexpr double NUISANCE_AOA_MARGIN_DEG_PUBLIC = 5.0;  // degrees below stall AoA
    static constexpr double NUISANCE_AOA_RATE_THRESHOLD_PUBLIC = 5.0;    // deg/sec

protected:
    /**
     * @brief Calculate the stall AoA based on current flight conditions
     * @param state Current aircraft state
     * @return Stall AoA in degrees
     */
    double calculateStallAoA(const AircraftState& state) const;
    
    /**
     * @brief Calculate the AoA margin to stall
     * @param state Current aircraft state
     * @return AoA margin in degrees (negative means stalled)
     */
    double calculateAoAMargin(const AircraftState& state) const;
    bool hasCorrectiveAoAAuthority() const;
    
    /**
     * @brief Calculate the predicted AoA margin to stall
     * @param state Current aircraft state
     * @return Predicted AoA margin in degrees
     */
    double calculatePredictedAoAMargin(const AircraftState& state);
    
    /**
     * @brief Update the stick shaker status
     * @param state Current aircraft state
     */
    StatusCode updateStickShaker(const AircraftState& state);
    
    /**
     * @brief Update the stick pusher status
     * @param state Current aircraft state
     */
    StatusCode updateStickPusher(const AircraftState& state);
    
    /**
     * @brief Validate stick shaker activation margin requirement (5-knot minimum)
     * @param airspeed Current airspeed in knots
     * @param stall_speed Estimated stall speed in knots
     * @return true if margin meets requirement, false otherwise
     */
    bool validateStickShakerMargin(double airspeed, double stall_speed) const;

    /**
     * @brief Validate measured warning duration before a stall
     * @param state Current aircraft state
     * @return true until a stalled state confirms a duration violation
     */
    bool validateWarningDuration(const AircraftState& state) const;
    
    /**
     * @brief Enforce 5-knot pre-stall warning margin
     * @param airspeed Current airspeed in knots
     * @param stall_speed Estimated stall speed in knots
     * @return true if margin enforcement successful
     */
    bool enforceWarningMargin(double airspeed, double stall_speed);

    /**
     * @brief Enforce the early warning threshold for the required lead time
     * @param state Current aircraft state
     * @return true when the warning threshold is satisfied
     */
    bool enforceWarningTiming(const AircraftState& state);
    
    void updatePusherEvidence(double critical_aoa, TimePoint now);
    bool isCriticalPusherCommandEligible() const;
    void recordPusherTimingViolation();
    
    /**
     * @brief Enforce 2°/second AoA reduction rate for stick pusher
     * @param state Current aircraft state
     * @param commands Control commands to modify
     * @return true if AoA reduction rate enforcement successful
     */
    bool enforceAoAReductionRate(const AircraftState& state, ControlCommands& commands);
    
    /**
     * @brief Calculate required elevator deflection for target AoA reduction rate
     * @param current_aoa Current angle of attack in degrees
     * @param target_rate Target AoA reduction rate in degrees/second
     * @param state Current aircraft state
     * @return Required elevator deflection (-1.0 to 1.0)
     */
    NormalizedElevatorCommand calculateElevatorForAoARate(
        double current_aoa,
        double target_rate,
        const AircraftState& state) const;
    
    /**
     * @brief Update warnings based on current state
     * @param previous_state Previous state for transition detection
     */
    void updateWarnings(StallProtectionState previous_state);
    StatusCode deliverPendingWarnings(std::unique_lock<std::mutex>& lock);
    
    /**
     * @brief Initialize warning configurations
     * @return Status code indicating success or failure
     */
    StatusCode initializeWarnings();

    bool enabled_;
    StallProtectionState state_;
    AircraftState current_state_;
    
    double base_stall_aoa_;       // Base stall AoA in degrees
    double warning_margin_;       // Warning margin in degrees before stall
    double protection_margin_;    // Protection margin in degrees before stall
    double aoa_margin_;           // Current AoA margin to stall
    bool stall_aoa_overridden_{false};
    bool warning_margin_overridden_{false};
    bool protection_margin_overridden_{false};
    
    StickShakerStatus stick_shaker_;
    StickPusherStatus stick_pusher_;
    
    // Filter for AoA margin to prevent flapping
    double filtered_aoa_margin_;
    bool filtered_margin_initialized_{false};
    
    // Predictive stall detection
    bool predicted_stall_;
    double predicted_aoa_margin_;
    double predicted_time_to_stall_sec_;
    double prediction_confidence_;
    double prediction_window_sec_;
    
    // Aircraft configuration
    AircraftConfiguration aircraft_config_;
    
    // Warning system
    WarningSystem* warning_system_;
    bool warnings_initialized_;
    using WarningContext = std::unordered_map<std::string, std::string>;
    std::map<std::string, std::optional<WarningContext>> pending_warnings_;
    bool delivering_warnings_ = false;
    bool warning_delivery_failed_ = false;
    
    // Stall detector
    std::unique_ptr<PredictiveStallDetector> stall_detector_;
    
    // Data fusion for prediction
    KalmanFilter* kalman_filter_;
    
    // Flight envelope calculator for configuration-based calculations
    std::unique_ptr<FlightEnvelopeCalculator> envelope_calculator_;
    
    // Protection coordination
    ProtectionStatus protection_status_;
    std::vector<ProtectionCoordinationCallback> coordination_callbacks_;
    std::vector<ProtectionStatus> other_protection_systems_;

    // FR-SP-06: Autopilot coordination members
    IAutopilotInterface* autopilot_interface_;
    AutopilotCoordinationState autopilot_coordination_state_;
    std::vector<AutopilotStatusCallback> autopilot_status_callbacks_;

    // Autopilot override timing constants
    static constexpr double AUTOPILOT_DISCONNECT_TIMEOUT_MS = 200.0;   // Max time to confirm disconnect
    static constexpr double OVERRIDE_BLEND_RATE = 0.1;                  // Authority transfer rate per update
    static constexpr double PILOT_OVERRIDE_FORCE_THRESHOLD = 0.7;       // Force threshold for pilot override
    static constexpr double PUSHER_OVERRIDE_INHIBIT_FORCE_THRESHOLD = 0.5;

    /**
     * @brief Determine appropriate override authority based on SPS state
     * @requirement [FR-SP-06] Override autopilot pitch commands to reduce AoA
     * @return Override authority level for current state
     */
    SPSOverrideAuthority determineOverrideAuthority() const;

    /**
     * @brief Update autopilot coordination based on current SPS state
     * @requirement [FR-SP-06] Coordinate with or override autopilot pitch commands
     */
    void updateAutopilotCoordination();

    /**
     * @brief Apply SPS override to autopilot pitch commands
     * @requirement [FR-SP-06] Override autopilot pitch commands to reduce AoA
     * @param commands Control commands to modify
     * @return Commands with SPS override applied
     */
    ControlCommands applyAutopilotOverride(const ControlCommands& commands);

    /**
     * @brief Handle pilot override of SPS commands
     * @requirement [DR-SP-02] Stick pusher force limits to allow pilot override
     * @param pilot_force Current pilot control force
     */
    void handlePilotOverride(double pilot_force);
    bool refreshPusherPermission();

    /**
     * @brief Notify registered callbacks of autopilot status change
     * @param status New engagement status
     * @param mode New autopilot mode
     */
    void notifyAutopilotStatusCallbacks(AutopilotEngagementStatus status, AutopilotMode mode);

    /**
     * @brief Determine the current protection priority based on state
     * @return Priority level for current state
     */
    ProtectionPriority determineCurrentPriority() const;
    
    /**
     * @brief Update protection status and notify registered callbacks
     */
    void updateProtectionStatus();
    
    /**
     * @brief Handle coordination with other protection systems
     * @param commands Control commands to coordinate
     * @param state Current aircraft state
     * @return Coordinated control commands
     */
    ControlCommands coordinateWithOtherProtections(
        const ControlCommands& commands, const AircraftState& state);
    
    /**
     * @brief Determine if stall protection should take priority
     * @param other_status Status of another protection system
     * @return true if stall protection has priority, false otherwise
     */
    bool hasProtectionPriority(const ProtectionStatus& other_status) const;

    mutable std::chrono::steady_clock::time_point warning_start_time_;
    mutable bool warning_duration_tracked_;
    
    struct PusherEvidence {
        TimePoint first_critical_sample{};
        TimePoint latest_sample{};
        double measured_aoa_deg = 0.0;
        std::array<std::string, 3> contributor_sensor_ids{};
        bool timing_violation_reported = false;
    } pusher_evidence_;

    // Timing enforcement parameters
    static constexpr double MIN_WARNING_MARGIN_KNOTS = 5.0;  // 5-knot margin requirement
    static constexpr double MIN_WARNING_DURATION_SEC = 3.0;   // Three second warning requirement
    static constexpr double WARNING_SAMPLE_PERIOD_SEC = 0.02;
    static constexpr double APPROACH_WARNING_HYSTERESIS_DEG = 0.5;
    static constexpr double APPROACH_WARNING_HYSTERESIS_KTS = 2.0;
    static constexpr double MAX_PUSHER_ACTIVATION_SEC = 1.0;  // 1-second pusher activation
    static constexpr double TARGET_AOA_REDUCTION_RATE = 2.0;  // 2°/second AoA reduction
    
    // Nuisance prevention parameters
    static constexpr double NUISANCE_FILTER_TIME_CONSTANT = 2.0;  // seconds
    static constexpr double NUISANCE_AOA_RATE_THRESHOLD = 5.0;    // deg/sec
    static constexpr double NUISANCE_TURBULENCE_THRESHOLD = 0.3;  // g-force variation

    // PR-SP-05: Nuisance activation AoA margin
    // Defines the minimum AoA margin below stall AoA at which stick pusher activation
    // is considered a nuisance activation. The stick pusher shall not activate more
    // than this margin below the actual stall AoA.
    // Corresponds to NUISANCE_THRESHOLD_AOA in TLA+ specification (StallProtection.tla)
    // and NUISANCE_THRESHOLD in PRISM model (stall_protection_reliability.pm).
    // @requirement [PR-SP-05] No nuisance activations more than 5 degrees AoA below actual stall
    static constexpr double NUISANCE_AOA_MARGIN_DEG = 5.0;  // degrees below stall AoA
    
    // Enforcement violation tracking
    mutable size_t margin_violations_;
    mutable bool warning_margin_violation_logged_{false};
    mutable size_t warning_timing_violations_;
    mutable size_t pusher_timing_violations_;
    mutable size_t aoa_rate_violations_;

    // PR-SP-06: Runtime warning threshold accuracy enforcement
    // Continuously monitors that stall warnings activate within +/- 1 degree of specified threshold
    mutable size_t warning_threshold_accuracy_violations_;
    mutable double last_computed_warning_threshold_deg_;
    mutable double last_specified_warning_threshold_deg_;
    mutable double last_threshold_error_deg_;
    mutable bool warning_threshold_accuracy_valid_;
    mutable std::chrono::steady_clock::time_point last_accuracy_check_time_;
    
    // Previous state for rate calculations
    AircraftState previous_state_;
    std::chrono::steady_clock::time_point previous_update_time_;
    bool previous_state_valid_;
    double observed_aoa_rate_deg_per_sec_;
    
    // Measured warning duration tracking
    struct WarningDurationTracker {
        std::chrono::steady_clock::time_point start_time;
        std::chrono::steady_clock::time_point last_state_timestamp;
        std::chrono::steady_clock::time_point last_wall_time;
        double accumulated_duration_sec;
        bool active;
        bool duration_violation_recorded;
        StallProtectionState warning_level;
    } warning_duration_tracker_;
    
    // Nuisance prevention state
    struct NuisancePreventionState {
        double filtered_aoa_rate;          // deg/sec
        double filtered_pitch_rate;        // deg/sec
        double turbulence_level;           // g-force variation
        double activation_confidence;      // 0.0 to 1.0
        std::chrono::steady_clock::time_point last_activation_time;
        std::chrono::steady_clock::time_point last_turbulence_time;
        size_t rapid_activation_count;
        bool warning_candidate_active;
        bool in_turbulence;
    } nuisance_prevention_;
    
    // Pitch rate integration state
    double pitch_rate_contribution_;       // Contribution to AoA prediction
    double integrated_pitch_effect_;       // Integrated effect on AoA margin

    // Independent pitch rate trend monitoring for FR-SP-03
    // Provides standalone stall warning trigger based on pitch rate trends
    // independent of AoA based detection
    struct PitchRateTrendMonitor {
        // Pitch rate history for trend analysis
        static constexpr size_t PITCH_RATE_HISTORY_SIZE = 20;
        std::vector<double> pitch_rate_history;           // deg/sec samples
        std::vector<std::chrono::steady_clock::time_point> pitch_rate_times;

        // Trend detection state
        double pitch_rate_trend;              // Rate of change of pitch rate (deg/sec^2)
        double sustained_pitch_rate;          // Filtered sustained pitch rate
        double peak_pitch_rate;               // Maximum pitch rate in window
        double pitch_rate_integral;           // Integrated pitch rate over window

        // Warning trigger state
        bool trend_warning_active;            // Independent trend warning triggered
        bool sustained_rate_warning;          // Sustained high rate warning
        bool acceleration_warning;            // Rapid pitch acceleration warning
        std::chrono::steady_clock::time_point warning_start_time;
        double warning_duration_sec;          // Duration warning has been active

        // Detection thresholds (configurable per aircraft)
        double sustained_rate_threshold;      // deg/sec threshold for sustained warning
        double acceleration_threshold;        // deg/sec^2 threshold for acceleration warning
        double trend_window_sec;              // Time window for trend analysis
        double sustained_duration_threshold;  // Duration for sustained rate detection

        // Default constructor
        PitchRateTrendMonitor()
            : pitch_rate_trend(0.0),
              sustained_pitch_rate(0.0),
              peak_pitch_rate(0.0),
              pitch_rate_integral(0.0),
              trend_warning_active(false),
              sustained_rate_warning(false),
              acceleration_warning(false),
              warning_start_time(std::chrono::steady_clock::now()),
              warning_duration_sec(0.0),
              sustained_rate_threshold(4.0),      // 4 deg/sec nose up
              acceleration_threshold(3.0),        // 3 deg/sec^2 pitch acceleration
              trend_window_sec(2.0),              // 2 second analysis window
              sustained_duration_threshold(1.0)   // 1 second sustained
        {
            pitch_rate_history.reserve(PITCH_RATE_HISTORY_SIZE);
            pitch_rate_times.reserve(PITCH_RATE_HISTORY_SIZE);
        }
    } pitch_rate_trend_monitor_;
    
    // Deep stall prevention for T-tail aircraft per DR-SP-01
    bool is_t_tail_aircraft_;              // Whether aircraft has T-tail configuration
    bool deep_stall_detected_;             // Current deep stall status
    std::unique_ptr<DeepStallThresholdSpecification> deep_stall_specification_;  // Configurable threshold specification
    mutable DeepStallDetectionResult last_deep_stall_result_;  // Latest detection result
    
    // Ice contamination adjustment factors
    double ice_contamination_factor_;      // Factor for ice effect on stall (0.0 = no ice, 1.0 = severe)
    double ice_stall_speed_increase_;      // Stall speed increase due to ice (percentage)
    double ice_stall_aoa_reduction_;       // Stall AoA reduction due to ice (degrees)
    
    // Multi-engine asymmetry handling
    double thrust_asymmetry_factor_;       // Factor for engine-out conditions
    double rudder_effectiveness_factor_;   // Reduced rudder effectiveness at high AoA
    
    // Approach phase optimization
    bool approach_phase_active_;           // Whether in approach phase
    double approach_phase_margin_factor_;  // Additional margin for approach
    
    mutable std::mutex mutex_;
    
private:
    friend class StandardSPSTestAccess;

    StallProtectionThresholds thresholdsForStateLocked(const AircraftState& state) const;

    StatusCode releaseStickShaker();
    StatusCode releaseDisabledDevices(std::unique_lock<std::mutex>& lock);
    StatusCode activateStickShaker(const AircraftState& state,
                                   double intensity,
                                   double stall_speed);
    void handleShakerHardwareStatus(const ActuatorStatus& status);
    void handlePusherHardwareStatus(const ActuatorStatus& status);
    void reportSPSFailure(SPSFailureMode mode, const std::string& detail);
    void clearSPSFailure(SPSFailureMode mode);

    /**
     * @brief Calculate the AoA margin that starts the minimum duration warning
     * @return AoA margin required for the configured warning lead time
     */
    double calculateWarningLeadMargin() const;

    /**
     * @brief Track elapsed warning time from aircraft state timestamps
     * @param state Current aircraft state
     */
    void trackWarningDuration(const AircraftState& state);

    /**
     * @brief Validate warning threshold accuracy at runtime per PR-SP-06
     * @requirement [PR-SP-06] Stall warning threshold accuracy of +/- 1 degree AOA
     * @param state Current aircraft state
     * @return true if warning threshold is within +/- 1 degree tolerance
     *
     * This method continuously monitors that the stall warning activates within
     * +/- 1 degree of the specified threshold across varying flight conditions
     * and aircraft configurations. Violations are logged and counted for
     * certification compliance reporting.
     */
    bool validateWarningThresholdAccuracy(const AircraftState& state);

    /**
     * @brief Detect deep stall condition for T-tail aircraft
     * @param state Current aircraft state
     * @return true if deep stall detected
     */
    bool detectDeepStall(const AircraftState& state) const;
    
    /**
     * @brief Calculate ice contamination adjustments
     * @param base_stall_aoa Base stall angle of attack
     * @param base_stall_speed Base stall speed
     * @return Pair of adjusted stall AoA and stall speed
     */
    std::pair<double, double> applyIceContaminationAdjustments(double base_stall_aoa, double base_stall_speed) const;
    
    /**
     * @brief Handle multi-engine asymmetric thrust conditions
     * @param commands Control commands to adjust
     * @param state Current aircraft state
     * @return Adjusted control commands
     */
    ControlCommands handleAsymmetricThrust(const ControlCommands& commands, const AircraftState& state) const;
    
    /**
     * @brief Apply approach phase optimizations
     * @param state Current aircraft state
     */
    void updateApproachPhaseStatus(const AircraftState& state);
    
    /**
     * @brief Check for nuisance activation conditions
     * @param state Current aircraft state
     * @return true if conditions indicate potential nuisance activation
     */
    bool detectNuisanceConditions(const AircraftState& state);
    
    /**
     * @brief Update nuisance prevention filters
     * @param state Current aircraft state
     */
    void updateNuisancePrevention(const AircraftState& state);
    
    /**
     * @brief Calculate pitch rate contribution to AoA trend
     * @param state Current aircraft state
     * @return Predicted AoA change rate due to pitch motion
     */
    double calculatePitchRateContribution(const AircraftState& state) const;
    
    /**
     * @brief Integrate pitch rate into stall margin calculation
     * @param state Current aircraft state
     * @param base_margin Current AoA margin without pitch rate effect
     * @return Adjusted AoA margin accounting for pitch rate
     */
    double integratePitchRateEffect(const AircraftState& state, double base_margin);

    /**
     * @brief Update independent pitch rate trend monitoring per FR-SP-03
     * @requirement [FR-SP-03] Monitor pitch rates to identify approach to stall events
     * @param state Current aircraft state
     */
    void updatePitchRateTrendMonitor(const AircraftState& state);

    /**
     * @brief Detect approach to stall based on pitch rate trends independent of AoA
     * @requirement [FR-SP-03] Independent pitch rate trend monitoring
     * @param state Current aircraft state
     * @return true if pitch rate trend indicates approach to stall condition
     */
    bool detectPitchRateTrendWarning(const AircraftState& state) const;

    /**
     * @brief Calculate pitch rate acceleration (rate of change of pitch rate)
     * @param state Current aircraft state
     * @return Pitch acceleration in deg/sec^2
     */
    double calculatePitchAcceleration(const AircraftState& state) const;

    /**
     * @brief Check if pitch rate has been sustained above threshold
     * @return true if sustained high pitch rate detected
     */
    bool isSustainedHighPitchRate() const;

    /**
     * @brief Get the pitch rate trend warning severity level
     * @return Protection state based on pitch rate trend analysis
     */
    StallProtectionState getPitchRateTrendSeverity() const;

    // Hardware interface members
    std::unique_ptr<class StickPusherInterface> stick_pusher_hw_;
    std::shared_ptr<StickShaker> stick_shaker_controller_;
    bool stick_shaker_initialized_{false};
    bool pilot_override_detected_{false};
    bool hardware_interfaces_initialized_;
    bool pusher_hardware_initialized_{false};
    std::atomic<bool> pusher_deactivation_pending_{false};
    bool hardware_required_at_startup_{false};
    std::shared_ptr<SPSFailureAnnunciationController> failure_annunciation_controller_;
    std::atomic<int> shaker_hardware_health_{static_cast<int>(ActuatorHealth::UNKNOWN)};
    std::atomic<int> pusher_hardware_health_{static_cast<int>(ActuatorHealth::UNKNOWN)};
    std::atomic<uint32_t> shaker_hardware_fault_code_{0};
    std::atomic<uint32_t> pusher_hardware_fault_code_{0};
    std::atomic<bool> shaker_hardware_fault_latched_{false};
    std::atomic<bool> pusher_hardware_fault_latched_{false};
    std::atomic<int> shaker_monitor_failure_mode_{static_cast<int>(SPSFailureMode::NONE)};
    std::atomic<int> pusher_monitor_failure_mode_{static_cast<int>(SPSFailureMode::NONE)};
    std::atomic<bool> last_update_failure_isolated_{false};

    bool aoa_degraded_mode_logged_{false};
    int aoa_degraded_sensor_count_{-1};

    // AoA sensor voting members per SR-SP-05
    // @requirement [SR-SP-05] Redundant AoA sensing for stall detection
    std::unique_ptr<SensorVotingAlgorithms> aoa_sensor_voter_;
    AoASensorVotingResult aoa_voting_result_;

    // Explicit SPS sensor fusion interface
    // Provides visibility into data sources, sensor selection, and fusion decisions
    // @requirement [SR-SP-05] Redundant AoA sensing for stall detection
    // @requirement [DR-SP-04] AoA based stall warning with airspeed backup
    std::shared_ptr<ISPSSensorFusionInterface> sensor_fusion_interface_;
    SPSSensorFusionContract sensor_fusion_contract_;
    bool sensor_fusion_interface_active_;
    bool sensor_fusion_failure_logged_;

    // AoA sensor voting configuration
    struct AoASensorVotingConfig {
        double disagreement_threshold_deg = 2.0;  // Max disagreement for valid vote
        int min_sensors_required = 2;             // Minimum sensors for valid vote
        bool use_conservative_near_stall = true;  // Use highest AoA near stall
        double near_stall_margin_deg = 3.0;       // Margin defining "near stall"

        AoASensorVotingConfig() = default;
    } aoa_voting_config_;

    /**
     * @brief Perform AoA sensor voting and cross-check
     * @requirement [SR-SP-05] Redundant AoA sensing for stall detection
     * @param state Current aircraft state with sensor readings
     * @return Voting result with voted AoA value
     */
    AoASensorVotingResult performAoASensorVoting(const AircraftState& state);

    bool validateAoASensorCrossCheck(const std::vector<SensorMeasurement>& measurements,
                                     AoASensorVotingResult& result) const;

    /**
     * @brief Build sensor measurements from aircraft state for voting
     * @param state Current aircraft state
     * @return Vector of sensor measurements for voting algorithm
     */
    std::vector<SensorMeasurement> buildAoASensorMeasurements(const AircraftState& state) const;

    /**
     * @brief Handle AoA sensor disagreement detected during voting
     * @param result Voting result with disagreement
     * @param state Current aircraft state
     */
    void handleAoASensorDisagreement(const AoASensorVotingResult& result,
                                      const AircraftState& state);

    /**
     * @brief Determine if near stall condition for conservative voting
     * @param state Current aircraft state
     * @return true if aircraft is near stall condition
     */
    bool isNearStallCondition(const AircraftState& state) const;

    StickShakerStatus stickShakerStatusLocked() const;
    StickPusherStatus stickPusherStatusLocked() const;
    void fillFDRSnapshotLocked(const AircraftState& state,
                               SPSTelemetrySnapshot& snapshot) const;

    // Force calibration system
    std::unique_ptr<class StickPusherForceCalibration> force_calibration_;

    // AoA reduction rate tracking for certification compliance
    std::unique_ptr<AoAReductionTracker> aoa_reduction_tracker_;

    // Stall protection metrics for certification reporting
    std::shared_ptr<StallProtectionMetrics> metrics_;
    double last_warning_time_ms_ = std::numeric_limits<double>::quiet_NaN();
    double last_pusher_response_time_ms_ = std::numeric_limits<double>::quiet_NaN();
    double last_update_time_ms_ = std::numeric_limits<double>::quiet_NaN();
    std::optional<double> last_pusher_activation_latency_ms_;
    size_t total_update_count_ = 0;
    size_t warning_activation_count_ = 0;
    size_t pusher_activation_count_ = 0;

    // FDR integration for direct telemetry recording per DR-SP-03
    std::unique_ptr<SPSFlightDataRecorderIntegration> fdr_integration_;

    // Bayesian/stochastic predictive stall detection confidence model
    // Provides probabilistic confidence modeling with credible intervals
    // @requirement [FR-SP-01] Monitor AoA with statistical confidence modeling
    // @requirement [FR-SP-02] Monitor airspeed with uncertainty quantification
    // @requirement [PR-SP-06] Statistical confidence for threshold accuracy
    std::unique_ptr<BayesianStallConfidenceModel> bayesian_model_;
    bool bayesian_model_initialized_;

    /**
     * @brief Update Bayesian model with current state
     * @param state Current aircraft state
     */
    void updateBayesianModel(const AircraftState& state);

    // Configuration-specific stall characteristics
    StallConfigurationData current_config_data_;
    ForceGradient base_force_gradient_;
    double last_force_gradient_flap_position_{0.0};
    bool last_force_gradient_gear_extended_{false};
    bool force_gradient_configuration_valid_{false};
    
    /**
     * @brief Initialize hardware interfaces
     * @return Status code indicating success or failure
     */
    StatusCode initializeHardwareInterfaces();
    
    /**
     * @brief Update configuration-specific stall characteristics
     * @param state Current aircraft state
     */
    void updateConfigurationData(const AircraftState& state);
    
    /**
     * @brief Get stall data for current configuration
     * @param flap_position Flap position in degrees
     * @param gear_extended Whether gear is extended
     * @return Configuration-specific stall data
     */
    StallConfigurationData getConfigurationStallData(double flap_position, bool gear_extended) const;

    // Airspeed backup stall warning members for DR-SP-04
    /**
     * @brief Airspeed backup stall warning state
     * @requirement [DR-SP-04] AoA based stall warning with airspeed backup
     *
     * Tracks airspeed degradation trends to activate stall warning
     * when all AOA sensors are declared invalid.
     */
    struct AirspeedBackupWarningState {
        bool active = false;                  // Airspeed backup mode active
        bool warning_triggered = false;       // Warning triggered via airspeed backup
        double airspeed_rate_kts_per_sec = 0.0; // Current airspeed rate of change
        double filtered_airspeed_rate = 0.0;  // Low-pass filtered airspeed rate
        double accumulated_deceleration = 0.0; // Total deceleration accumulated
        double time_in_backup_mode_sec = 0.0; // Time operating in backup mode
        std::chrono::steady_clock::time_point backup_mode_start_time;
        std::chrono::steady_clock::time_point last_airspeed_sample_time;
        double last_airspeed_kts = 0.0;       // Previous airspeed sample
        bool last_airspeed_valid = false;     // Previous sample was valid

        // Airspeed history for trend analysis
        static constexpr size_t AIRSPEED_HISTORY_SIZE = 50;
        std::vector<double> airspeed_history;
        std::vector<std::chrono::steady_clock::time_point> airspeed_time_history;
    };

    AirspeedBackupWarningState airspeed_backup_state_;

    // Airspeed backup warning thresholds (per DR-SP-04)
    static constexpr double AIRSPEED_DECEL_WARNING_THRESHOLD_KTS_PER_SEC = -3.0;  // Rapid decel
    static constexpr double AIRSPEED_STALL_MARGIN_KTS = 15.0;   // Margin above estimated stall
    static constexpr double AIRSPEED_RATE_FILTER_ALPHA = 0.3;   // Low-pass filter coefficient
    static constexpr double MIN_AIRSPEED_FOR_BACKUP_KTS = 60.0; // Min airspeed for valid backup

    bool hasUsableBackupAirspeed(const AircraftState& state) const;

    /**
     * @brief Check if airspeed backup stall warning should be activated
     * @param state Current aircraft state
     * @return true if airspeed backup warning should activate
     */
    bool evaluateAirspeedBackupWarning(const AircraftState& state);

    /**
     * @brief Update airspeed backup warning state
     * @param state Current aircraft state
     */
    void updateAirspeedBackupWarning(const AircraftState& state,
                                     bool aoa_value_unavailable);

    /**
     * @brief Calculate airspeed rate of change
     * @param state Current aircraft state
     * @return Airspeed rate in knots per second
     */
    double calculateAirspeedRate(const AircraftState& state);

    /**
     * @brief Estimate stall speed based on configuration (used when AOA unavailable)
     * @param state Current aircraft state
     * @return Estimated stall speed in knots
     */
    double estimateStallSpeedFromConfiguration(const AircraftState& state) const;

    /**
     * @brief Calculate airspeed trend using linear regression
     * @return Predicted airspeed rate based on trend analysis
     */
    double calculateAirspeedTrend() const;

    /**
     * @brief Check if all AOA sensors are invalid
     * @param state Current aircraft state
     * @return true if all AOA sensors are declared invalid
     */
    bool areAllAoASensorsInvalid(const AircraftState& state) const;
};

/**
 * @brief Airspeed-based backup stall warning calculator
 *
 * @requirement [DR-SP-04] AoA based stall warning with airspeed backup
 *
 * Provides stall warning capability based solely on airspeed degradation
 * trends when all AOA sensors are declared invalid. Uses multiple methods
 * to detect approach-to-stall conditions:
 * 1. Airspeed rate of change (rapid deceleration)
 * 2. Proximity to estimated stall speed
 * 3. Airspeed trend extrapolation
 *
 * DAL: A (safety-critical fallback mechanism)
 */
class AirspeedBackupStallWarningCalculator {
public:
    /**
     * @brief Result of airspeed backup warning evaluation
     */
    struct WarningResult {
        bool warning_active = false;        // Whether warning should be active
        double confidence = 0.0;            // Confidence level (0.0-1.0)
        double estimated_margin_kts = 0.0;  // Estimated margin to stall speed
        double airspeed_rate = 0.0;         // Current airspeed rate
        double time_to_estimated_stall = std::numeric_limits<double>::max();
        std::string trigger_reason;         // Reason for warning activation
    };

    /**
     * @brief Evaluate airspeed-based stall warning
     * @param current_airspeed Current indicated airspeed in knots
     * @param estimated_stall_speed Estimated stall speed for configuration
     * @param airspeed_rate Current airspeed rate of change (kts/sec)
     * @param airspeed_trend Predicted airspeed trend from history
     * @return Warning evaluation result
     */
    static WarningResult evaluate(
        double current_airspeed,
        double estimated_stall_speed,
        double airspeed_rate,
        double airspeed_trend);

    /**
     * @brief Calculate stall speed estimate from weight and configuration
     * @param weight_kg Aircraft weight in kg
     * @param flap_position_deg Flap position in degrees
     * @param gear_extended Whether gear is extended
     * @param altitude_ft Current altitude in feet
     * @param clean_stall_speed_kts Clean configuration stall speed
     * @return Estimated stall speed for current configuration
     */
    static double estimateStallSpeed(
        double weight_kg,
        double flap_position_deg,
        bool gear_extended,
        double altitude_ft,
        double clean_stall_speed_kts);

    // Warning thresholds
    static constexpr double MARGIN_WARNING_THRESHOLD_KTS = 15.0;  // Warning margin
    static constexpr double MARGIN_CRITICAL_THRESHOLD_KTS = 8.0;  // Critical margin
    static constexpr double DECEL_WARNING_THRESHOLD_KTS_S = -3.0; // Decel warning
    static constexpr double DECEL_CRITICAL_THRESHOLD_KTS_S = -5.0; // Critical decel
    static constexpr double TIME_TO_STALL_WARNING_SEC = 5.0;      // Time warning
    static constexpr double TIME_TO_STALL_CRITICAL_SEC = 3.0;     // Time critical
};

/**
 * @brief Factory function to create SPS instance
 * @param config Aircraft configuration
 * @param warning_system Optional pointer to warning system
 * @return Unique pointer to SPS instance
 */
std::unique_ptr<StallProtectionSystem> createSPS(const AircraftConfiguration& config,
                                               WarningSystem* warning_system = nullptr,
                                               std::shared_ptr<StickShaker> stick_shaker = {});

/**
 * @brief Factory function to create predictive stall detector
 * @return Unique pointer to predictive stall detector
 */
/**
 * @brief Factory function to create stick pusher
 * @return Unique pointer to stick pusher
 */
std::unique_ptr<class StickPusher> createStickPusher();

} // namespace ap

#endif // STALL_PROTECTION_H
