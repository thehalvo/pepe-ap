#ifndef FEP_WARNING_COORDINATOR_H
#define FEP_WARNING_COORDINATOR_H

#include "ap_types.h"
#include "warning_system.h"
#include "external_warning_interface.h"
#include "stall_protection.h"
#include "flight_envelope_protection.h"
#include <chrono>
#include <memory>
#include <string>
#include <vector>
#include <array>
#include <mutex>

namespace ap {

/**
 * @brief FEP warning types for explicit alerting
 *
 * Defines specific warning types for each flight envelope protection mode
 * per DO-178C Section 4.1 requirements
 */
enum class FEPWarningType {
    NONE,                      // No warning active
    OVERSPEED_APPROACHING,     // Approaching VMO (amber caution)
    OVERSPEED_CRITICAL,        // At or exceeding VMO (red warning)
    STALL_APPROACHING,         // Approaching stall AoA (amber caution)
    STALL_CRITICAL,            // At stall AoA - stick shaker (red warning)
    BANK_ANGLE_EXCESSIVE,      // Excessive bank angle (amber caution)
    BANK_ANGLE_CRITICAL,       // Critical bank angle (red warning)
    PITCH_UP_EXCESSIVE,        // Excessive pitch up (amber caution)
    PITCH_DOWN_EXCESSIVE,      // Excessive pitch down (amber caution)
    LOAD_FACTOR_HIGH,          // High load factor (amber caution)
    LOAD_FACTOR_CRITICAL,      // Critical load factor (red warning)
    ENVELOPE_MULTIPLE_LIMITS,  // Multiple limits active (red warning)
    STICK_SHAKER_ACTIVE,
    UNDERSPEED_APPROACHING,    // Approaching minimum speed (amber caution)
    UNDERSPEED_CRITICAL        // Below minimum speed (red warning)
};

/**
 * @brief FEP warning state with timing and coordination info
 */
struct FEPWarningState {
    FEPWarningType type;
    bool active;
    std::chrono::steady_clock::time_point activation_time;
    std::chrono::steady_clock::time_point visual_displayed_time;
    std::chrono::steady_clock::time_point aural_played_time;
    std::chrono::milliseconds visual_latency{0};
    std::chrono::milliseconds aural_latency{0};
    bool timing_compliant;
    bool stick_shaker_active;
    bool caution_light_active;
    std::string limit_name;
    double current_value;
    double limit_value;
};

/**
 * @brief Stick shaker activation reason
 */
enum class StickShakerReason {
    NONE,                          // Stick shaker not active
    STALL_WARNING,                 // Primary: Stall AoA warning
    OVERSPEED_STALL_RISK,          // During overspeed recovery with stall risk
    HIGH_AOA_BANK_ANGLE,           // High AoA during excessive bank angle
    LOAD_FACTOR_STALL_RISK,        // High load factor with stall risk
    MULTIPLE_ENVELOPE_LIMITS,      // Multiple envelope limits with stall risk
    STALL_PROTECTION
};

/**
 * @brief Stick shaker coordination state
 */
struct StickShakerCoordinationState {
    bool active;
    StickShakerReason primary_reason;
    std::vector<StickShakerReason> contributing_reasons;
    double intensity;
    std::chrono::steady_clock::time_point activation_time;
    std::chrono::milliseconds response_time{0};
    bool timing_compliant;
    ActuatorHealth hardware_health = ActuatorHealth::UNKNOWN;
    uint32_t fault_code = 0;
};

/**
 * @brief Master caution light states for FEP
 */
struct FEPCautionLightState {
    bool master_warning_active;         // Master warning light (red)
    bool master_caution_active;         // Master caution light (amber)
    bool overspeed_light_active;        // Overspeed caution
    bool underspeed_light_active = false; // Underspeed caution
    bool stall_warning_light_active;    // Stall warning light
    bool envelope_protection_light_active; // Envelope protection active light
    bool bank_angle_light_active;       // Bank angle caution
    bool load_factor_light_active;      // Load factor caution
    std::chrono::steady_clock::time_point last_update;
    std::chrono::milliseconds update_latency{0};
    bool timing_compliant;
};

/**
 * @brief FEP Warning Coordinator
 *
 * Centralizes management of all FEP visual and aural warnings including:
 * - Stick shaker activation for multiple envelope conditions
 * - Explicit caution light states for each protection mode
 * - Aural alert coordination and timing validation
 * - 200ms intervention timing requirement enforcement (DO-178C Section 4.2)
 *
 * DAL: A (catastrophic failure condition - part of FEP)
 */
class FEPWarningCoordinator {
public:
    /**
     * @brief Constructor
     * @param warning_system Pointer to warning system
     * @param external_warning Pointer to external warning interface
     * @param stick_shaker Pointer to stick shaker hardware
     */
    FEPWarningCoordinator(WarningSystem* warning_system,
                         ExternalWarningInterface* external_warning,
                         StickShaker* stick_shaker);

    ~FEPWarningCoordinator() = default;

    /**
     * @brief Initialize the warning coordinator
     * @return Status code indicating success or failure
     */
    StatusCode initialize();

    /**
     * @brief Update warnings based on current envelope limits
     * @param limits Current envelope limits from FEP
     * @param state Current aircraft state
     * @param shaker_enabled Allow FEP to request the shaker while continuing other alerts
     * @return Status code indicating success or failure
     */
    StatusCode updateWarnings(const std::vector<EnvelopeLimit>& limits,
                             const AircraftState& state, bool shaker_enabled = true,
                             const DynamicEnvelopeLimits* dynamic_limits = nullptr);

    /**
     * @brief Coordinate stick shaker activation across multiple envelope conditions
     * @param limits Current envelope limits
     * @param state Current aircraft state
     * @return Status code indicating success or failure
     */
    StatusCode coordinateStickShaker(const std::vector<EnvelopeLimit>& limits,
                                    const AircraftState& state,
                                    const DynamicEnvelopeLimits* dynamic_limits = nullptr);

    /**
     * @brief Update explicit caution lights for FEP envelope states
     * @param limits Current envelope limits
     * @return Status code indicating success or failure
     */
    StatusCode updateCautionLights(const std::vector<EnvelopeLimit>& limits);

    /**
     * @brief Activate aural warning for specific FEP condition
     * @param type Warning type to activate
     * @param limit Associated envelope limit
     * @return Status code indicating success or failure
     */
    StatusCode activateAuralWarning(FEPWarningType type, const EnvelopeLimit& limit);

    /**
     * @brief Deactivate aural warning
     * @param type Warning type to deactivate
     * @return Status code indicating success or failure
     */
    StatusCode deactivateAuralWarning(FEPWarningType type);

    /**
     * @brief Get current FEP warning states
     * @return Vector of active warning states
     */
    std::vector<FEPWarningState> getActiveWarnings() const;

    /**
     * @brief Get stick shaker coordination state
     * @return Current stick shaker coordination state
     */
    StickShakerCoordinationState getStickShakerState() const;

    /**
     * @brief Get caution light states
     * @return Current caution light states
     */
    FEPCautionLightState getCautionLightState() const;

    /**
     * @brief Check if all warnings meet 200ms timing requirement
     * @return true if compliant, false otherwise
     */
    bool isTimingCompliant() const;

    /**
     * @brief Get timing compliance statistics for certification
     * @return Pair of (violations, total_activations)
     */
    std::pair<size_t, size_t> getTimingComplianceStats() const;

    /**
     * @brief Generate DO-178C certification report for warning timing
     * @return Certification report string
     */
    std::string generateTimingCertificationReport() const;

    /**
     * @brief Generate report of all warning activations for flight test
     * @return Flight test report string
     */
    std::string generateWarningActivationReport() const;

private:
    StatusCode activateAuralWarningUnlocked(FEPWarningType type, const EnvelopeLimit& limit);
    StatusCode deactivateAuralWarningUnlocked(FEPWarningType type);

    /**
     * @brief Determine FEP warning type from envelope limit
     * @param limit Envelope limit
     * @return Warning type
     */
    FEPWarningType determineWarningType(const EnvelopeLimit& limit) const;

    /**
     * @brief Check if stick shaker should activate for this limit
     * @param limit Envelope limit
     * @param state Current aircraft state
     * @return true if stick shaker should activate
     */
    bool shouldActivateStickShaker(const EnvelopeLimit& limit,
                                  const AircraftState& state,
                                  const std::vector<EnvelopeLimit>& limits,
                                  const DynamicEnvelopeLimits* dynamic_limits) const;

    /**
     * @brief Determine stick shaker reason from envelope state
     * @param limits Active envelope limits
     * @param state Current aircraft state
     * @return Stick shaker activation reason
     */
    StickShakerReason determineStickShakerReason(
        const std::vector<EnvelopeLimit>& limits,
        const AircraftState& state) const;

    /**
     * @brief Calculate stick shaker intensity based on envelope state
     * @param limits Active envelope limits
     * @param state Current aircraft state
     * @return Intensity value (0.0 to 1.0)
     */
    double calculateStickShakerIntensity(const std::vector<EnvelopeLimit>& limits,
                                        const AircraftState& state,
                                        const DynamicEnvelopeLimits* dynamic_limits) const;

    /**
     * @brief Update master caution/warning light state
     * @param warning_type Type of warning to process
     * @param active Whether the warning is active
     * @return Status code indicating success or failure
     */
    StatusCode updateMasterLights(FEPWarningType warning_type, bool active);

    /**
     * @brief Validate warning activation timing against 200ms requirement
     * @param warning_state Warning state to validate
     * @return true if timing compliant
     */
    bool validateWarningTiming(FEPWarningState& warning_state);

    /**
     * @brief Record timing violation for certification tracking
     * @param warning_type Type of warning that violated timing
     * @param actual_latency_ms Actual latency measured
     * @param required_latency_ms Required latency per DO-178C
     */
    void recordTimingViolation(FEPWarningType warning_type,
                              int64_t actual_latency_ms,
                              int64_t required_latency_ms);

    /**
     * @brief Register FEP-specific warning configurations
     * @return Status code indicating success or failure
     */
    StatusCode registerWarningConfigurations();

    StatusCode coordinateStickShakerUnlocked(const std::vector<EnvelopeLimit>& limits,
                                             const AircraftState& state,
                                             const DynamicEnvelopeLimits* dynamic_limits);

    StatusCode updateCautionLightsUnlocked(const std::vector<EnvelopeLimit>& limits,
                                           const AircraftState* state = nullptr);

    /**
     * @brief Get warning ID string from type
     * @param type Warning type
     * @return Warning ID string
     */
    std::string getWarningId(FEPWarningType type) const;

    /**
     * @brief Get warning message from type
     * @param type Warning type
     * @param limit Associated envelope limit
     * @return Warning message string
     */
    std::string getWarningMessage(FEPWarningType type, const EnvelopeLimit& limit) const;

    /**
     * @brief Get warning priority from type
     * @param type Warning type
     * @return Warning priority
     */
    WarningPriority getWarningPriority(FEPWarningType type) const;

    // System interfaces
    WarningSystem* warning_system_;
    ExternalWarningInterface* external_warning_;
    StickShaker* stick_shaker_;

    // State tracking
    static constexpr size_t warning_count =
        static_cast<size_t>(FEPWarningType::UNDERSPEED_CRITICAL) + 1U;
    std::array<FEPWarningState, warning_count> warning_states_{};
    StickShakerCoordinationState stick_shaker_state_;
    FEPCautionLightState caution_light_state_;

    // Timing compliance tracking
    std::atomic<size_t> timing_violations_;
    std::atomic<size_t> total_warning_activations_;
    std::atomic<size_t> stick_shaker_activations_;
    std::atomic<size_t> caution_light_activations_;

    // Certification data
    struct TimingViolationRecord {
        FEPWarningType warning_type;
        std::chrono::steady_clock::time_point timestamp;
        int64_t actual_latency_ms;
        int64_t required_latency_ms;
        std::string details;
    };
    std::vector<TimingViolationRecord> timing_violation_history_;

    // DO-178C Section 4.2: 200ms intervention timing requirement
    static constexpr int64_t MAX_INTERVENTION_TIME_MS = 200;
    static constexpr int64_t MAX_VISUAL_DISPLAY_TIME_MS = 500;
    static constexpr int64_t MAX_AURAL_ALERT_TIME_MS = 200;

    mutable std::mutex mutex_;
    bool initialized_;
};

} // namespace ap

#endif // FEP_WARNING_COORDINATOR_H
