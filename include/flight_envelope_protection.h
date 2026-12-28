#ifndef FLIGHT_ENVELOPE_PROTECTION_H
#define FLIGHT_ENVELOPE_PROTECTION_H

#include "ap_types.h"
#include "aircraft_configuration.h"
#include "flight_envelope_calculator.h"
#include "fep_redundant_monitoring_channels.h"
#include "fep_degraded_mode_controller.h"
#include "stall_protection.h"
#include "fep_recovery_trajectory_optimizer.h"
#include <array>
#include <atomic>
#include <chrono>
#include <functional>
#include <iomanip>
#include <limits>
#include <memory>
#include <mutex>
#include <sstream>
#include <string>
#include <utility>
#include <unordered_map>
#include <unordered_set>
#include <vector>

// Forward declarations
namespace ap {
class WarningSystem;
class StickShaker;
class ExternalWarningInterface;
class PilotOverrideManager;
class FEPBankAngleCoordinator;
class FEPLoadFactorCoordinator;
class FEPPitchCoordinator;
class FEPInterventionLogic;
class FEPOverspeedPitchCalculator;
class FEPAoAResponseModel;
class FEPRecoveryTrajectoryOptimizer;
class FEPDynamicMarginAdjuster;
struct DynamicMargins;
class FEPWarningCoordinator;
class PitchAuthorityReserveEnforcer;
class FlightDataRecorderInterface;
class FEPFlightDataLogger;
struct ProtectionStates;
struct HysteresisConfiguration;
    struct ProtectionStatus;
    struct FEPCautionLightState;
    using ProtectionCoordinationCallback = std::function<void(const ProtectionStatus&)>;
}

/**
 * @brief Aircraft configuration change data for IR-FEP-05 interface
 *
 * This structure represents real-time aircraft configuration changes that affect
 * envelope protection limits. Instead of passive polling, systems use this to
 * actively notify FEP of configuration changes.
 *
 * DAL: A (configuration affects protection limits)
 * Requirement: IR-FEP-05
 */
struct AircraftConfigurationChangeData {
    bool flaps_extended = false;
    double flap_position_deg = 0.0;
    int flap_detent = 0;

    bool gear_extended = false;
    bool gear_locked = false;
    bool gear_in_transit = false;

    bool slats_extended = false;
    double slat_position_deg = 0.0;

    bool speedbrakes_deployed = false;
    double speedbrake_position_pct = 0.0;

    double weight_kg = 0.0;
    double cg_position_pct = 25.0;

    std::chrono::steady_clock::time_point timestamp;
    uint32_t sequence_number = 0;
    bool valid = false;

    AircraftConfigurationChangeData() : timestamp(std::chrono::steady_clock::now()) {}
};

/**
 * @brief Configuration change type enumeration for IR-FEP-05
 */
enum class ConfigurationChangeType {
    FLAP_POSITION,
    GEAR_STATE,
    SLAT_POSITION,
    SPEEDBRAKE_STATE,
    WEIGHT_CG,
    MULTIPLE
};

/**
 * @brief Configuration change event for callback notification
 */
struct ConfigurationChangeEvent {
    ConfigurationChangeType change_type;
    AircraftConfigurationChangeData previous_config;
    AircraftConfigurationChangeData new_config;
    std::chrono::steady_clock::time_point event_time;
    std::string description;
    bool requires_limit_recalculation = true;
};

using AircraftConfigurationChangeCallback = std::function<void(const ConfigurationChangeEvent&)>;

namespace ap {

/**
 * @brief Flight envelope limit types
 */
enum class LimitType {
    MIN_SPEED,          // Minimum airspeed limit
    MAX_SPEED,          // Maximum airspeed (VMO)
    MAX_AOA,            // Maximum angle of attack
    MIN_AOA,            // Minimum angle of attack
    MAX_BANK_ANGLE,     // Maximum bank angle
    MAX_PITCH_UP,       // Maximum pitch up angle
    MAX_PITCH_DOWN,     // Maximum pitch down angle
    MAX_LOAD_FACTOR,    // Maximum load factor (g)
    MIN_LOAD_FACTOR     // Minimum load factor (g)
};

constexpr size_t FEP_LIMIT_TYPE_COUNT =
    static_cast<size_t>(LimitType::MIN_LOAD_FACTOR) + 1;
static_assert(FEP_LIMIT_TYPE_COUNT <= std::numeric_limits<uint16_t>::digits);

constexpr uint16_t interventionLimitBit(LimitType type) {
    return static_cast<uint16_t>(1U << static_cast<size_t>(type));
}

/**
 * @brief Flight envelope limit structure
 */
struct EnvelopeLimit {
    LimitType type;
    double soft_limit;     // Warning/soft limit
    double hard_limit;     // Hard limit (will trigger override)
    double current_value;  // Current value
    bool approaching;      // Approaching limit flag
    bool exceeding;        // Exceeding limit flag
    std::string name;      // Limit name
};

struct FEPInterventionTimingRecord {
    uint64_t event_id = 0;
    TimePoint detected_at{};
    TimePoint delivered_at{};
    double response_time_ms = std::numeric_limits<double>::quiet_NaN();
    uint64_t failed_delivery_attempts = 0;
    bool active = false;
    bool delivered = false;
    bool timing_violation = false;
};

struct FEPInterventionDeliveryToken {
    uint16_t limit_mask = 0;
    std::array<uint64_t, FEP_LIMIT_TYPE_COUNT> event_ids{};
};

// Command authority and delivery evidence belong to the same observation.
struct FEPCommandDecision {
    ControlCommands commands{};
    ProtectionStatus highest_priority{};
    uint16_t active_limits = 0;
    uint16_t applied_limits = 0;
    FEPInterventionDeliveryToken delivery{};
    std::vector<EnvelopeLimit> limits;
    bool enabled = false;
    ProtectionStatus highest_non_bank_priority{};
};

struct FEPInterventionTimingEvidence {
    std::array<FEPInterventionTimingRecord, FEP_LIMIT_TYPE_COUNT> latest_by_limit{};
    uint64_t detected_events = 0;
    uint64_t delivered_events = 0;
    uint64_t evaluated_events = 0;
    uint64_t failed_delivery_attempts = 0;
    uint64_t timing_violations = 0;
    uint64_t pending_events = 0;
    double latest_response_time_ms = std::numeric_limits<double>::quiet_NaN();
    double maximum_response_time_ms = 0.0;
    static constexpr double budget_ms = 200.0;
};

/**
 * @brief Flight envelope protection override actions
 */
enum class ProtectionAction {
    NONE,                  // No action
    WARNING,               // Warning only
    LIMIT_CONTROL_RANGE,   // Limit control surface range
    FULL_OVERRIDE          // Override with protective action
};

/**
 * @brief Flight Envelope Protection interface
 * 
 * Defines the interface for different FEP implementations
 * 
 * DAL: A (catastrophic failure condition)
 */
class FlightEnvelopeProtection {
public:
    virtual ~FlightEnvelopeProtection() = default;
    
    /**
     * @brief Initialize the FEP
     * @return Status code indicating success or failure
     */
    virtual StatusCode initialize() = 0;
    
    /**
     * @brief Update the FEP with current aircraft state
     * @param state Current aircraft state
     * @return Status code indicating success or failure
     */
    virtual StatusCode update(const AircraftState& state) = 0;

    /**
     * @brief Update FEP from a validated fused state publication
     * @param publication Validated publication from the independent state publisher
     * @return Status code indicating success or failure
     */
    virtual StatusCode updateFromValidatedPublication(
        const AircraftStatePublication& publication) {
        return update(publication.state);
    }

    // A validated partial sample may sustain monitoring only.
    virtual StatusCode updateFromAirspeedBackup(const AircraftState& state) {
        return update(state);
    }

    /**
     * @brief Check whether updates are supplied by an independent publication producer
     */
    virtual bool usesExternalPublicationUpdates() const { return false; }

    /**
     * @brief Check whether protection was evaluated from the requested state sample
     */
    virtual bool isProtectionStateCurrentFor(const AircraftState&) const { return false; }

    virtual void setCoordinatedStallThresholds(
        const StallProtectionThresholds&) {}
    
    /**
     * @brief Apply FEP to control commands
     * @param commands Original control commands
     * @return Protected control commands
     */
    virtual ControlCommands protectCommands(const ControlCommands& commands) = 0;
    virtual FEPCommandDecision evaluateCommand(const ControlCommands& commands);
    
    /**
     * @brief Enable or disable the FEP
     * @param enabled true to enable, false to disable
     */
    virtual void setEnabled(bool enabled) = 0;
    
    /**
     * @brief Check if the FEP is enabled
     * @return true if enabled, false if disabled
     */
    virtual bool isEnabled() const = 0;
    
    /**
     * @brief Check if any protection is active
     * @return true if any protection is active, false otherwise
     */
    virtual bool isProtectionActive() const = 0;
    
    /**
     * @brief Get all current envelope limits
     * @return Vector of envelope limits
     */
    virtual std::vector<EnvelopeLimit> getLimits() const = 0;

    virtual StatusCode setFlightDataRecorder(
        std::shared_ptr<FlightDataRecorderInterface>) {
        return StatusCode::ERROR_NOT_SUPPORTED;
    }

    virtual std::pair<size_t, size_t> getTimingComplianceStats() const {
        return {0, 0};
    }

    virtual double getLastResponseTimeMs() const {
        return std::numeric_limits<double>::quiet_NaN();
    }

    virtual uint16_t getLastAppliedProtectionLimitMask() const { return 0; }
    virtual FEPInterventionDeliveryToken getInterventionDeliveryToken(uint16_t) const {
        return {};
    }
    virtual void recordInterventionDeliveryAttempt(
        const FEPInterventionDeliveryToken&, TimePoint, bool) {}
    virtual FEPInterventionTimingEvidence getInterventionTimingEvidence() const {
        return {};
    }

    virtual double getLastAoAControlErrorDegrees() const {
        return std::numeric_limits<double>::quiet_NaN();
    }
    
    /**
     * @brief Get the protection status for a specific limit type
     * @param type Limit type to get status for
     * @return Protection status information
     */
    virtual ProtectionStatus getProtectionStatus(LimitType type) const = 0;

    virtual FEPWarningCoordinator* getWarningCoordinator() { return nullptr; }
    virtual FEPDegradedModeController* getDegradedModeController() { return nullptr; }
    
    /**
     * @brief Register a callback for protection coordination
     * @param callback Function to call when protection status changes
     * @return Status code indicating success or failure
     */
    virtual StatusCode registerCoordinationCallback(ProtectionCoordinationCallback callback) = 0;
    
    /**
     * @brief Notify of protection activation from another system
     * This allows other protection systems to coordinate with FEP
     * @param status Status of the other protection system
     * @return Status code indicating success or failure
     */
    virtual StatusCode notifyProtectionStatus(const ProtectionStatus& status) = 0;

    /**
     * @brief Receive aircraft configuration change notification (IR-FEP-05)
     *
     * This method provides an explicit interface for receiving real-time
     * aircraft configuration updates, replacing passive state polling.
     * Configuration changes trigger immediate limit recalculation.
     *
     * @param config_data New aircraft configuration data
     * @return Status code indicating success or failure
     *
     * Requirement: IR-FEP-05 (Aircraft Configuration Change Interface)
     * Timing: Must process change within 100ms per FR-FEP-01
     */
    virtual StatusCode onAircraftConfigurationChange(
        const AircraftConfigurationChangeData& config_data) = 0;

    /**
     * @brief Register callback for aircraft configuration change events (IR-FEP-05)
     *
     * Allows other systems to be notified when FEP receives configuration changes,
     * enabling coordinated response across protection systems.
     *
     * @param callback Function to call when configuration changes
     * @return Status code indicating success or failure
     *
     * Requirement: IR-FEP-05
     */
    virtual StatusCode registerConfigurationChangeCallback(
        AircraftConfigurationChangeCallback callback) = 0;

    /**
     * @brief Get current aircraft configuration state (IR-FEP-05)
     *
     * @return Current configuration data as tracked by FEP
     */
    virtual AircraftConfigurationChangeData getCurrentConfiguration() const = 0;

    /**
     * @brief Check if configuration change interface is active (IR-FEP-05)
     *
     * @return True if configuration change interface is receiving updates
     */
    virtual bool isConfigurationChangeInterfaceActive() const = 0;
};

/**
 * @brief Standard Flight Envelope Protection implementation
 * 
 * DAL: A (catastrophic failure condition)
 */
class StandardFEP : public FlightEnvelopeProtection {
public:
    static constexpr double MAX_RECOVERY_TIME_SEC = 5.0;
    using RecoveryClock = std::function<std::chrono::steady_clock::time_point()>;

    /**
     * @brief Constructor
     * @param config Aircraft configuration
     * @param warning_system Optional pointer to warning system for coordinated alerts
     * @param recovery_clock Optional monotonic clock for recovery deadline measurements
     */
    explicit StandardFEP(const AircraftConfiguration& config,
                        WarningSystem* warning_system = nullptr,
                        RecoveryClock recovery_clock = {},
                        std::shared_ptr<StickShaker> stick_shaker = {});
    
    ~StandardFEP() override;
    
    /**
     * @brief Initialize the FEP
     * @return Status code indicating success or failure
     */
    StatusCode initialize() override;
    
    /**
     * @brief Update the FEP with current aircraft state
     * @param state Current aircraft state
     * @return Status code indicating success or failure
     */
    StatusCode update(const AircraftState& state) override;

    StatusCode updateFromValidatedPublication(
        const AircraftStatePublication& publication) override;
    void setCoordinatedStallThresholds(
        const StallProtectionThresholds& thresholds) override;
    StatusCode updateFromAirspeedBackup(const AircraftState& state) override;
    bool usesExternalPublicationUpdates() const override;
    bool isProtectionStateCurrentFor(const AircraftState& state) const override;
    
    /**
     * @brief Apply FEP to control commands
     * @param commands Original control commands
     * @return Protected control commands
     */
    ControlCommands protectCommands(const ControlCommands& commands) override;
    FEPCommandDecision evaluateCommand(const ControlCommands& commands) override;
    
    /**
     * @brief Enable or disable the FEP
     * @param enabled true to enable, false to disable
     */
    void setEnabled(bool enabled) override;
    
    /**
     * @brief Check if the FEP is enabled
     * @return true if enabled, false if disabled
     */
    bool isEnabled() const override;
    
    /**
     * @brief Check if any protection is active
     * @return true if any protection is active, false otherwise
     */
    bool isProtectionActive() const override;
    
    /**
     * @brief Get all current envelope limits
     * @return Vector of envelope limits
     */
    std::vector<EnvelopeLimit> getLimits() const override;

    StatusCode setFlightDataRecorder(
        std::shared_ptr<FlightDataRecorderInterface> fdr_interface) override;
    
    /**
     * @brief Get the protection status for a specific limit type
     * @param type Limit type to get status for
     * @return Protection status information
     */
    ProtectionStatus getProtectionStatus(LimitType type) const override;
    FEPWarningCoordinator* getWarningCoordinator() override;
    
    /**
     * @brief Register a callback for protection coordination
     * @param callback Function to call when protection status changes
     * @return Status code indicating success or failure
     */
    StatusCode registerCoordinationCallback(ProtectionCoordinationCallback callback) override;
    
    /**
     * @brief Notify of protection activation from another system
     * This allows other protection systems to coordinate with FEP
     * @param status Status of the other protection system
     * @return Status code indicating success or failure
     */
    StatusCode notifyProtectionStatus(const ProtectionStatus& status) override;

    /**
     * @brief Receive aircraft configuration change notification (IR-FEP-05)
     *
     * This method provides an explicit interface for receiving real-time
     * aircraft configuration updates, replacing passive state polling.
     * Configuration changes trigger immediate limit recalculation.
     *
     * @param config_data New aircraft configuration data
     * @return Status code indicating success or failure
     *
     * Requirement: IR-FEP-05 (Aircraft Configuration Change Interface)
     */
    StatusCode onAircraftConfigurationChange(
        const AircraftConfigurationChangeData& config_data) override;

    /**
     * @brief Register callback for aircraft configuration change events (IR-FEP-05)
     * @param callback Function to call when configuration changes
     * @return Status code indicating success or failure
     */
    StatusCode registerConfigurationChangeCallback(
        AircraftConfigurationChangeCallback callback) override;

    /**
     * @brief Get current aircraft configuration state (IR-FEP-05)
     * @return Current configuration data as tracked by FEP
     */
    AircraftConfigurationChangeData getCurrentConfiguration() const override;

    /**
     * @brief Check if configuration change interface is active (IR-FEP-05)
     * @return True if configuration change interface is receiving updates
     */
    bool isConfigurationChangeInterfaceActive() const override;

    /**
     * @brief Get configuration change statistics for certification (IR-FEP-05)
     * @return Pair of (total changes received, changes processed within timing requirement)
     */
    std::pair<size_t, size_t> getConfigurationChangeStats() const;

    /**
     * @brief Generate IR-FEP-05 configuration interface compliance report
     * @return DO-178C certification report for configuration change interface
     */
    std::string getConfigurationInterfaceComplianceReport() const;

    /**
     * @brief Set a specific envelope limit
     * @param type Limit type
     * @param soft_limit Soft limit value
     * @param hard_limit Hard limit value
     */
    void setLimit(LimitType type, double soft_limit, double hard_limit);
    
    /**
     * @brief Set VMO overspeed prevention margin (DO-178C Section 4.2)
     * @param margin_knots Margin in knots below VMO to trigger prevention
     */
    StatusCode setVMOOverspeedMargin(double margin_knots);
    
    /**
     * @brief Get timing compliance statistics
     * @return Pair of (violations, total_interventions)
     */
    std::pair<size_t, size_t> getTimingComplianceStats() const override;

    double getLastResponseTimeMs() const override;

    uint16_t getLastAppliedProtectionLimitMask() const override;
    FEPInterventionDeliveryToken getInterventionDeliveryToken(
        uint16_t limit_mask) const override;
    void recordInterventionDeliveryAttempt(
        const FEPInterventionDeliveryToken& token,
        TimePoint attempted_at,
        bool accepted) override;
    FEPInterventionTimingEvidence getInterventionTimingEvidence() const override;

    double getLastAoAControlErrorDegrees() const override;

    /**
     * @brief Get optimal recovery trajectory from current state
     * @return Optimal recovery trajectory (empty if not in recovery mode)
     */
    RecoveryTrajectory getOptimalRecoveryTrajectory() const;

    /**
     * @brief Check whether recovery handling is active
     * @return True while recovery is attempted, including when no feasible trajectory is available
     */
    bool isRecoveryTrajectoryActive() const;

    /**
     * @brief Check whether the deadline recovery action is active
     * @return True while deadline recovery response remains active
     */
    bool isRecoveryDeadlineActionActive() const;

    /**
     * @brief Check whether the current or most recent recovery missed its deadline
     *
     * @return True if recovery timeout occurred
     *
     * Requirement: PR-FEP-06 (5 second recovery timing constraint)
     */
    bool wasRecoveryTimeoutTriggered() const;

    /**
     * @brief Get count of recovery timeout occurrences (PR-FEP-06)
     *
     * Returns the number of recovery episodes that missed the deadline.
     *
     * @return Number of recovery timeout events
     *
     * Requirement: PR-FEP-06
     */
    size_t getRecoveryTimeoutCount() const;

    /**
     * @brief Get elapsed recovery time in seconds
     *
     * Returns the time elapsed since recovery mode was activated.
     * Returns 0.0 if recovery is not active.
     *
     * @return Elapsed recovery time in seconds
     */
    double getRecoveryElapsedTime() const;

    /**
     * @brief Enable or disable dynamic margin adjustment
     * @param enabled True to enable dynamic margins, false for fixed margins
     */
    void setDynamicMarginsEnabled(bool enabled);

    /**
     * @brief Check if dynamic margin adjustment is enabled
     * @return True if dynamic margins are enabled
     */
    bool isDynamicMarginsEnabled() const;

    /**
     * @brief Get current dynamic margins
     * @return Current margin values (may be dynamically adjusted)
     */
    std::string getDynamicMarginReport() const;

    /**
     * @brief Get FEP warning coordinator timing certification report
     * @return DO-178C certification report for warning timing
     */
    std::string getWarningTimingCertificationReport() const;

    /**
     * @brief Check if FEP warning coordinator is timing compliant
     * @return True if all warnings meet timing requirements
     */
    bool isWarningTimingCompliant() const;

    /**
     * @brief Get caution light state from FEP warning coordinator
     * @return Current caution light states
     */
    struct FEPCautionLightState getCautionLightState() const;

    /**
     * @brief Get redundant monitoring channels for SR-FEP-04 compliance
     * @return Pointer to redundant monitoring channels, or nullptr if not initialized
     */
    FEPRedundantMonitoringChannels* getRedundantMonitoring();

    /**
     * @brief Get a lifetime safe handle for independent monitor consumers
     */
    std::shared_ptr<FEPRedundantMonitoringChannels> getRedundantMonitoringHandle();

    /**
     * @brief Check if redundant monitoring is available
     * @return True if redundant monitoring channels are operational
     */
    bool isRedundantMonitoringAvailable() const;

    // Read without waiting for the protection writer or a coordinator.
    bool hasCurrentMonitoringUpdate() const;

    /**
     * @brief Get redundant monitoring certification report
     * @return DO-178C certification report for redundant monitoring channels
     */
    std::string getRedundantMonitoringCertificationReport() const;

    /**
     * @brief Enable or disable redundant monitoring channels
     * @param enabled True to enable, false to disable
     */
    void setRedundantMonitoringEnabled(bool enabled);

    /**
     * @brief Update redundant monitoring channels with sensor data
     * @param states Vector of aircraft states from independent sensor paths
     * @return Status code indicating success or failure
     */
    StatusCode updateRedundantMonitoring(const std::vector<AircraftState>& states);

    /**
     * @brief Get degraded mode controller for SR-FEP-06 compliance
     * @return Pointer to degraded mode controller, or nullptr if not initialized
     */
    FEPDegradedModeController* getDegradedModeController() override;

    /**
     * @brief Check if FEP is operating in degraded mode
     * @return True if any sensor has failed but protection continues
     */
    bool isInDegradedMode() const;

    /**
     * @brief Get degraded mode state summary
     * @return Current degraded mode state
     */
    FEPDegradedModeState getDegradedModeState() const;

    /**
     * @brief Get fused sensor values from degraded mode controller
     * @return Best available sensor values considering sensor failures
     */
    FEPFusedSensorValues getFusedSensorValues() const;

    /**
     * @brief Generate SR-FEP-06 degraded mode certification report
     * @return DO-178C certification report for degraded mode operation
     */
    std::string getDegradedModeCertificationReport() const;

    /**
     * @brief Configure hysteresis deadband for pitch authority reserve enforcement
     * @param config Hysteresis configuration parameters
     * @return True if configuration is valid and was applied
     *
     * Provides FEP system level control over the hysteresis deadband used
     * in pitch authority reserve enforcement per DR-FEP-02.
     *
     * Requirement: DR-FEP-02 (Hysteresis in protection activation/deactivation)
     */
    bool configureHysteresis(const HysteresisConfiguration& config);

    /**
     * @brief Set hysteresis entry and exit offsets for pitch authority reserve
     * @param entry_offset_pct Entry threshold offset below minimum reserve (percentage)
     * @param exit_offset_pct Exit threshold offset above minimum reserve (percentage)
     * @return True if offsets are valid and were applied
     *
     * Simplified API for configuring deadband control at the FEP system level.
     *
     * Requirement: DR-FEP-02 (Hysteresis in protection activation/deactivation)
     */
    bool setHysteresis(double entry_offset_pct, double exit_offset_pct);

    /**
     * @brief Get current hysteresis configuration
     * @return Current hysteresis configuration for pitch authority reserve
     */
    HysteresisConfiguration getHysteresis() const;

    /**
     * @brief Get the pitch authority reserve enforcer
     * @return Pointer to pitch authority reserve enforcer, or nullptr if not initialized
     */
    PitchAuthorityReserveEnforcer* getPitchAuthorityReserveEnforcer();

    /**
     * @brief Check if pitch authority reserve enforcement is enabled
     * @return True if pitch authority reserve enforcement is operational
     */
    bool isPitchAuthorityEnforcementEnabled() const;

    /**
     * @brief Enable or disable pitch authority reserve enforcement
     * @param enabled True to enable, false to disable
     */
    void setPitchAuthorityEnforcementEnabled(bool enabled);

    /**
     * @brief Get the load factor coordinator
     * @return Pointer to load factor coordinator, or nullptr if not initialized
     */
    FEPLoadFactorCoordinator* getLoadFactorCoordinator();

    /**
     * @brief Check if load factor protection is active
     * @return True if load factor protection is currently engaged
     */
    bool isLoadFactorProtectionActive() const;

    /**
     * @brief Enable or disable load factor coordination
     * @param enabled True to enable, false to disable
     */
    void setLoadFactorCoordinationEnabled(bool enabled);

    /**
     * @brief Get load factor coordinator certification report
     * @return DO-178C certification report for load factor coordination
     */
    std::string getLoadFactorCertificationReport() const;

    /**
     * @brief Get the pitch coordinator for cross system pitch protection
     * @return Pointer to pitch coordinator, or nullptr if not initialized
     */
    FEPPitchCoordinator* getPitchCoordinator();

    /**
     * @brief Check if pitch coordination is active
     * @return True if pitch coordination is currently engaged
     */
    bool isPitchCoordinationActive() const;

    /**
     * @brief Enable or disable pitch coordination
     * @param enabled True to enable, false to disable
     */
    void setPitchCoordinationEnabled(bool enabled);

    /**
     * @brief Get pitch coordinator certification report
     * @return DO-178C certification report for pitch coordination
     */
    std::string getPitchCoordinationCertificationReport() const;

protected:
    /**
     * @brief Apply coordinated bank angle protections
     * @param commands Control commands to modify
     * @param state Current aircraft state
     */
    void applyCoordinatedBankProtection(
        ControlCommands& commands,
        const AircraftState& state,
        std::vector<LimitType>* applied_limits = nullptr);
    
    /**
     * @brief Get current protection states for coordination
     */
    ProtectionStates getCurrentProtectionStates() const;

private:
    /**
     * @brief Validate AoA control accuracy according to DO-178C Section 4.2 (+/- 0.5 degree requirement)
     * @param original Original commands
     * @param protected Protected commands
     */
    void validateAoAControlAccuracy(const ControlCommands& original, const ControlCommands& protected_cmds);
    
    /**
     * @brief Apply configurable VMO overspeed prevention
     * @param commands Control commands to protect
     * @param state Current aircraft state
     */
    void applyConfigurableVMOPrevention(
        ControlCommands& commands,
        const AircraftState& state,
        std::vector<LimitType>* applied_limits = nullptr);
    
    /**
     * @brief Update a specific limit with the current aircraft state
     * @param limit Limit to update
     * @param state Current aircraft state
     */
    void updateLimit(EnvelopeLimit& limit, const AircraftState& state);
    void refreshInterventionLimits();
    
    /**
     * @brief Apply protections for airspeed
     * @param commands Control commands to protect
     * @param state Current aircraft state
     */
    void applyAirspeedProtections(
        ControlCommands& commands,
        const AircraftState& state,
        std::vector<LimitType>* applied_limits = nullptr);
    
    /**
     * @brief Apply protections for angle of attack
     * @param commands Control commands to protect
     * @param state Current aircraft state
     */
    void applyAoAProtections(
        ControlCommands& commands,
        const AircraftState& state,
        std::vector<LimitType>* applied_limits = nullptr);
    
    /**
     * @brief Apply protections for bank angle
     * @param commands Control commands to protect
     * @param state Current aircraft state
     */
    void applyBankAngleProtections(
        ControlCommands& commands,
        const AircraftState& state,
        std::vector<LimitType>* applied_limits = nullptr);
    
    /**
     * @brief Apply protections for pitch angle
     * @param commands Control commands to protect
     * @param state Current aircraft state
     */
    void applyPitchAngleProtections(
        ControlCommands& commands,
        const AircraftState& state,
        std::vector<LimitType>* applied_limits = nullptr);
    
    /**
     * @brief Apply protections for load factor
     * @param commands Control commands to protect
     * @param state Current aircraft state
     */
    void applyLoadFactorProtections(
        ControlCommands& commands,
        const AircraftState& state,
        std::vector<LimitType>* applied_limits = nullptr);

    /**
     * @brief Convert limit type to protection system enum
     * @param type Limit type
     * @return Corresponding protection system
     */
    ProtectionSystem limitTypeToProtectionSystem(LimitType type) const;
    
    /**
     * @brief Determine priority level for a limit based on its state
     * @param limit Envelope limit
     * @return Priority level
     */
    ProtectionPriority determinePriorityForLimit(const EnvelopeLimit& limit) const;
    
    /**
     * @brief Update protection status for a limit and notify callbacks
     * @param limit Envelope limit that changed state
     */
    void updateProtectionStatus(const EnvelopeLimit& limit);
    
    /**
     * @brief Coordinate protection with other systems
     * @param commands Control commands to protect
     * @param state Current aircraft state
     * @return Coordinated control commands
     */
    ControlCommands coordinateWithOtherProtections(
        const ControlCommands& commands, const AircraftState& state);
    
    /**
     * @brief Determine if FEP should have priority for a limit
     * @param limit The limit being checked
     * @param other_status Status of another protection system
     * @return true if FEP has priority, false otherwise
     */
    bool hasProtectionPriority(const EnvelopeLimit& limit, const ProtectionStatus& other_status) const;
    
    /**
     * @brief Initialize FEP warning system integration
     * @return Status code indicating success or failure
     */
    StatusCode initializeFEPWarnings();
    
    /**
     * @brief Activate or deactivate stick shaker based on envelope state
     * @param state Current aircraft state
     * @param limit Envelope limit being protected
     * @return Status code indicating success or failure
     */
    StatusCode updateStickShaker(
        const AircraftState& state, const DynamicEnvelopeLimits& dynamic_limits);
    
    /**
     * @brief Update visual warning systems (caution lights, displays)
     * @param limits Vector of current envelope limits
     * @return Status code indicating success or failure
     */
    StatusCode updateVisualWarnings(const std::vector<EnvelopeLimit>& limits);
    
    /**
     * @brief Process pilot override inputs and coordinate with FEP
     * @param commands Original control commands
     * @param pilot_inputs Direct pilot control inputs
     * @return Blended control commands considering override state
     */
    ControlCommands processPilotOverrideCoordination(const ControlCommands& commands,
                                                    const ControlCommands& pilot_inputs);
    
    /**
     * @brief Handle smooth transition when pilot overrides FEP
     * @param fep_commands FEP protected commands
     * @param pilot_commands Direct pilot commands
     * @param blend_factor Transition blend factor (0.0=FEP, 1.0=pilot)
     * @return Smoothly blended control commands
     */
    ControlCommands blendCommandsForTransition(const ControlCommands& fep_commands,
                                              const ControlCommands& pilot_commands,
                                              double blend_factor);

    /**
     * @brief Determine the type of configuration change between two states (IR-FEP-05)
     * @param previous Previous configuration state
     * @param current Current configuration state
     * @return Type of configuration change detected
     */
    ConfigurationChangeType determineConfigurationChangeType(
        const AircraftConfigurationChangeData& previous,
        const AircraftConfigurationChangeData& current);

    /**
     * @brief Generate human readable description of configuration change (IR-FEP-05)
     * @param previous Previous configuration state
     * @param current Current configuration state
     * @return Description string for logging and reporting
     */
    std::string generateConfigurationChangeDescription(
        const AircraftConfigurationChangeData& previous,
        const AircraftConfigurationChangeData& current);

protected:
    std::atomic<bool> enabled_;
    AircraftState current_state_;
    std::vector<EnvelopeLimit> limits_;
    std::vector<EnvelopeLimit> intervention_limits_;
    AircraftConfiguration aircraft_config_;

    bool isProtectionApplied(const ControlCommands& original, const ControlCommands& protected_cmds) const;
    bool isProtectionActiveUnlocked() const;

private:
    enum class RecoveryWarningAction { NONE, ACTIVATE, CLEAR };
    StatusCode updateState(const AircraftState& state);
    DynamicMargins calculateDynamicMarginsForState(const AircraftState& state);
    void applyCoordinatedStallThresholds(DynamicEnvelopeLimits& limits) const;
    void refreshDynamicLimits(const DynamicEnvelopeLimits& dynamic_limits);
    RecoveryWarningAction updateRecoveryMonitoring(bool new_state_observed);
    void dispatchRecoveryWarning();

    void applyRecoveryDeadlineAction(
        ControlCommands& commands,
        std::vector<LimitType>* applied_limits);
    WarningSystem* warning_system_;  // Warning system for coordinated alerts
    std::unique_ptr<FlightEnvelopeCalculator> envelope_calculator_;  // Dynamic envelope calculator
    std::unique_ptr<FEPBankAngleCoordinator> bank_angle_coordinator_;  // Bank angle protection coordinator
    std::unique_ptr<FEPLoadFactorCoordinator> load_factor_coordinator_;  // Load factor protection coordinator
    std::unique_ptr<FEPPitchCoordinator> pitch_coordinator_;  // Pitch protection coordinator for cross system coordination
    std::unique_ptr<FEPInterventionLogic> intervention_logic_;  // Enhanced intervention logic manager
    std::unique_ptr<FEPOverspeedPitchCalculator> fep_overspeed_calculator_;  // Overspeed pitch command calculator
    std::unique_ptr<FEPAoAResponseModel> aoa_response_model_;
    std::unique_ptr<FEPRecoveryTrajectoryOptimizer> recovery_trajectory_optimizer_;  // Recovery trajectory optimization
    std::unique_ptr<FEPDynamicMarginAdjuster> dynamic_margin_adjuster_;  // Dynamic margin adjustment based on flight conditions
    std::shared_ptr<FEPRedundantMonitoringChannels> redundant_monitoring_;  // Redundant monitoring channels per SR-FEP-04
    std::unique_ptr<FEPDegradedModeController> degraded_mode_controller_;  // Degraded mode controller per SR-FEP-06
    std::unique_ptr<PitchAuthorityReserveEnforcer> pitch_authority_enforcer_;  // Pitch authority reserve enforcer per DR-FEP-02
    std::unique_ptr<FEPFlightDataLogger> fdr_logger_;
    std::unordered_set<LimitType> fdr_logged_activation_limits_;
    FEPInterventionTimingEvidence intervention_timing_{};
    uint16_t last_applied_protection_limit_mask_{0};
    uint64_t next_intervention_event_id_{1};
    bool pitch_authority_enforcement_enabled_;  // Enable flag for pitch authority enforcement

    // Protection coordination
    std::vector<ProtectionCoordinationCallback> coordination_callbacks_;
    std::vector<ProtectionStatus> other_protection_systems_;
    std::unordered_map<LimitType, ProtectionStatus> protection_statuses_;
    std::unordered_map<LimitType, LimitRange> custom_limit_overrides_;
    StallProtectionThresholds coordinated_stall_thresholds_{};
    
    // Timing measurements for certification
    std::chrono::steady_clock::time_point last_update_time_;
    std::atomic<double> last_aoa_control_error_deg_;
    
    // Physical warning systems integration
    std::shared_ptr<StickShaker> stick_shaker_;
    std::unique_ptr<ExternalWarningInterface> external_warning_;  // Master caution/warning lights
    std::unique_ptr<PilotOverrideManager> pilot_override_manager_;  // Pilot override coordination
    std::unique_ptr<FEPWarningCoordinator> fep_warning_coordinator_;  // FEP warning coordination system

    // Warning state tracking (deprecated - now handled by FEPWarningCoordinator)
    bool visual_warnings_active_;
    bool overspeed_warning_active_;
    bool vmo_protection_active_;
    bool bank_coordination_log_active_{false};
    bool aoa_accuracy_log_active_{false};
    bool physical_stall_warning_active_{false};
    std::chrono::steady_clock::time_point last_warning_update_;
    std::atomic<TimePoint> last_monitored_sample_{TimePoint{}};
    
    // Pilot override state
    bool pilot_override_active_;
    double pilot_override_blend_factor_;  // 0.0 = full FEP, 1.0 = full pilot

    // Recovery trajectory optimization state
    bool recovery_trajectory_active_;
    bool recovery_monitor_active_{false};
    RecoveryTrajectory current_recovery_trajectory_;
    std::chrono::steady_clock::time_point recovery_start_time_;
    std::chrono::steady_clock::time_point recovery_trajectory_start_time_;
    std::chrono::steady_clock::time_point recovery_sample_time_;
    RecoveryClock recovery_clock_;

    // PR-FEP-06: Recovery runtime timeout enforcement
    bool recovery_timeout_occurred_;
    bool recovery_deadline_action_active_{false};
    std::atomic<size_t> recovery_timeout_count_{0};

    // Dynamic margin adjustment state
    bool dynamic_margins_enabled_;

    // IR-FEP-05: Aircraft Configuration Change Interface state
    AircraftConfigurationChangeData current_configuration_;
    AircraftConfigurationChangeData previous_configuration_;
    std::vector<AircraftConfigurationChangeCallback> configuration_change_callbacks_;
    std::chrono::steady_clock::time_point last_configuration_update_;
    std::atomic<bool> configuration_interface_active_{false};
    std::atomic<size_t> configuration_changes_received_{0};
    std::atomic<size_t> configuration_changes_processed_in_time_{0};
    uint32_t configuration_sequence_number_{0};
    static constexpr uint32_t CONFIG_CHANGE_TIMING_REQUIREMENT_MS = 100;

    std::mutex recovery_warning_dispatch_mutex_;
    mutable std::mutex writer_guard_mutex_;
    mutable std::mutex mutex_;
    std::atomic<bool> external_publication_updates_{false};
    uint64_t last_external_publication_sequence_{0};
    TimePoint last_external_publication_timestamp_{};
    TimePoint last_airspeed_backup_timestamp_{};
    AircraftState last_external_publication_state_{};
};

/**
 * @brief Factory function to create FEP instance
 * @param config Aircraft configuration
 * @return Unique pointer to FEP instance
 */
std::unique_ptr<FlightEnvelopeProtection> createFEP(
    const AircraftConfiguration& config, std::shared_ptr<StickShaker> stick_shaker = {});

} // namespace ap

#endif // FLIGHT_ENVELOPE_PROTECTION_H
