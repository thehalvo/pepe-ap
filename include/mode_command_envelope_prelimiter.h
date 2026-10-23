#ifndef MODE_COMMAND_ENVELOPE_PRELIMITER_H
#define MODE_COMMAND_ENVELOPE_PRELIMITER_H

#include "ap_types.h"
#include "mode_command_structure.h"
#include "flight_envelope_calculator.h"
#include "aircraft_configuration.h"
#include <chrono>
#include <memory>
#include <mutex>
#include <vector>
#include <functional>
#include <atomic>

namespace ap {

/**
 * @brief Pre-limiting action result indicating what action was taken
 *
 * Requirement: PR-AFDM-06 (Limit mode command outputs to remain within safe envelope)
 */
enum class PreLimitAction : uint8_t {
    NO_LIMIT_REQUIRED,       // Command within limits, no modification needed
    SOFT_LIMIT_APPLIED,      // Command clamped to soft limit with margin
    HARD_LIMIT_APPLIED,      // Command clamped to hard limit
    RATE_LIMIT_APPLIED,      // Rate of change limited
    COMBINED_LIMIT_APPLIED,  // Multiple limits applied simultaneously
    COMMAND_REJECTED         // Command exceeds safe limits and was rejected
};

/**
 * @brief Pre-limit configuration for a specific parameter type
 */
struct PreLimitConfiguration {
    double soft_limit_positive = 0.0;    // Positive soft limit (warning threshold)
    double soft_limit_negative = 0.0;    // Negative soft limit (warning threshold)
    double hard_limit_positive = 0.0;    // Positive hard limit (cannot exceed)
    double hard_limit_negative = 0.0;    // Negative hard limit (cannot exceed)
    double rate_limit_positive = 0.0;    // Maximum positive rate of change per second
    double rate_limit_negative = 0.0;    // Maximum negative rate of change per second
    double margin_percent = 10.0;        // Safety margin as percentage of limit
    bool enabled = true;                 // Enable/disable this limit
    std::string parameter_name;          // Name for logging
};

/**
 * @brief Result of pre-limiting operation with detailed information
 */
struct PreLimitResult {
    PreLimitAction action = PreLimitAction::NO_LIMIT_REQUIRED;
    double original_value = 0.0;
    double limited_value = 0.0;
    double applied_limit = 0.0;
    std::string parameter_name;
    std::string limit_reason;
    std::chrono::steady_clock::time_point timestamp;
    bool limit_active = false;
};

/**
 * @brief Aggregated pre-limit results for a complete mode command
 */
struct ModeCommandPreLimitResults {
    PreLimitResult pitch_result;
    PreLimitResult roll_result;
    PreLimitResult bank_result;
    PreLimitResult vertical_speed_result;
    PreLimitResult speed_result;
    bool any_limit_applied = false;
    size_t total_limits_applied = 0;
    std::chrono::steady_clock::time_point timestamp;
    uint32_t sequence_number = 0;
};

/**
 * @brief Configuration for envelope pre-limiter margins based on flight phase
 */
struct FlightPhaseMargins {
    FlightPhase phase = FlightPhase::CRUISE;
    double pitch_margin_percent = 5.0;
    double bank_margin_percent = 5.0;
    double roll_rate_margin_dps = 5.0;   // Additional roll rate margin
    double speed_margin_kts = 10.0;      // Additional speed margin
    bool use_reduced_limits = false;     // Use more conservative limits
};

/**
 * @brief Callback for pre-limit event notification
 */
using PreLimitCallback = std::function<void(const ModeCommandPreLimitResults&)>;

/**
 * @brief Mode Command Envelope Pre-Limiter
 *
 * Provides secondary envelope protection at the mode command generation level
 * before commands reach the Flight Envelope Protection (FEP) system.
 *
 * This implements PR-AFDM-06: limit mode command outputs to remain within safe
 * flight envelope parameters including bank angle, pitch angle, and speed constraints.
 *
 * DAL: B (mode management software per SR-AFDM-01)
 *
 * Requirement: PR-AFDM-06 (Limit mode command outputs within safe envelope)
 * Requirement: SR-AFDM-03 (Prevent simultaneous engagement of conflicting modes)
 * Requirement: FR-AFDM-05 (No abrupt or contradictory control commands)
 */
class ModeCommandEnvelopePrelimiter {
public:
    /**
     * @brief Constructor with aircraft configuration
     * @param config Aircraft configuration for limit calculation
     */
    explicit ModeCommandEnvelopePrelimiter(const AircraftConfiguration& config);

    /**
     * @brief Destructor
     */
    ~ModeCommandEnvelopePrelimiter() = default;

    /**
     * @brief Initialize the pre-limiter
     * @return StatusCode indicating success or failure
     */
    StatusCode initialize();

    /**
     * @brief Update pre-limiter with current aircraft state
     * @param state Current aircraft state for dynamic limit calculation
     * @return StatusCode indicating success or failure
     */
    StatusCode update(const AircraftState& state);

    /**
     * @brief Pre-limit a lateral mode command (heading, LNAV)
     * @param command Lateral mode command to pre-limit
     * @param state Current aircraft state
     * @return Pre-limited lateral mode command
     */
    LateralModeCommand preLimitLateralCommand(
        const LateralModeCommand& command,
        const AircraftState& state);

    /**
     * @brief Pre-limit a vertical mode command (altitude, VNAV, VS)
     * @param command Vertical mode command to pre-limit
     * @param state Current aircraft state
     * @return Pre-limited vertical mode command
     */
    VerticalModeCommand preLimitVerticalCommand(
        const VerticalModeCommand& command,
        const AircraftState& state);

    /**
     * @brief Pre-limit a speed mode command
     * @param command Speed mode command to pre-limit
     * @param state Current aircraft state
     * @return Pre-limited speed mode command
     */
    SpeedModeCommand preLimitSpeedCommand(
        const SpeedModeCommand& command,
        const AircraftState& state);

    /**
     * @brief Pre-limit a go-around command
     * @param command Go-around command to pre-limit
     * @param state Current aircraft state
     * @return Pre-limited go-around command
     */
    GoAroundCommand preLimitGoAroundCommand(
        const GoAroundCommand& command,
        const AircraftState& state);

    /**
     * @brief Pre-limit an approach mode command
     * @param command Approach mode command to pre-limit
     * @param state Current aircraft state
     * @return Pre-limited approach mode command
     */
    ApproachModeCommand preLimitApproachCommand(
        const ApproachModeCommand& command,
        const AircraftState& state);

    /**
     * @brief Get the last pre-limit results
     * @return Last pre-limit operation results
     */
    ModeCommandPreLimitResults getLastPreLimitResults() const;

    /**
     * @brief Enable or disable pre-limiting
     * @param enabled True to enable, false to disable
     */
    void setEnabled(bool enabled);

    /**
     * @brief Check if pre-limiting is enabled
     * @return True if enabled
     */
    bool isEnabled() const;

    /**
     * @brief Set flight phase specific margins
     * @param margins Flight phase margin configuration
     */
    bool setFlightPhaseMargins(const FlightPhaseMargins& margins);

    /**
     * @brief Get current flight phase margins
     * @return Current flight phase margins
     */
    FlightPhaseMargins getFlightPhaseMargins() const;

    /**
     * @brief Configure pitch pre-limits
     * @param config Pitch limit configuration
     */
    void configurePitchLimits(const PreLimitConfiguration& config);

    /**
     * @brief Configure bank/roll pre-limits
     * @param config Bank limit configuration
     */
    void configureBankLimits(const PreLimitConfiguration& config);

    /**
     * @brief Configure speed pre-limits
     * @param config Speed limit configuration
     */
    void configureSpeedLimits(const PreLimitConfiguration& config);

    /**
     * @brief Register callback for pre-limit events
     * @param callback Callback function
     */
    void registerPreLimitCallback(PreLimitCallback callback);

    /**
     * @brief Get pre-limit statistics
     * @return Pair of (limits applied count, total commands processed)
     */
    std::pair<size_t, size_t> getStatistics() const;

    /**
     * @brief Reset pre-limit statistics
     */
    void resetStatistics();

    /**
     * @brief Generate DO-178C compliance report
     * @return Compliance report string
     */
    std::string generateComplianceReport() const;

    /**
     * @brief Get current dynamic envelope limits
     * @return Current dynamic envelope limits from calculator
     */
    DynamicEnvelopeLimits getCurrentEnvelopeLimits() const;

private:
    friend class ModeCommandEnvelopePrelimiterFactory;

    /**
     * @brief Pre-limit a single value within configured bounds
     * @param value Value to limit
     * @param config Limit configuration
     * @param previous_value Previous value for rate limiting
     * @param dt Time delta for rate limiting
     * @return Pre-limit result
     */
    PreLimitResult preLimitValue(
        double value,
        const PreLimitConfiguration& config,
        double previous_value,
        double dt);

    /**
     * @brief Calculate dynamic limits based on aircraft state
     * @param state Current aircraft state
     */
    void calculateDynamicLimits(const AircraftState& state);

    /**
     * @brief Apply rate limiting to value change
     * @param current Current value
     * @param target Target value
     * @param max_rate Maximum rate of change per second
     * @param dt Time delta in seconds
     * @return Rate limited value
     */
    double applyRateLimit(double current, double target, double max_rate, double dt);

    /**
     * @brief Clamp value within hard limits
     * @param value Value to clamp
     * @param min_limit Minimum limit
     * @param max_limit Maximum limit
     * @return Clamped value
     */
    double clampToLimits(double value, double min_limit, double max_limit);

    /**
     * @brief Notify callbacks of pre-limit event
     * @param results Pre-limit results to notify
     */
    void notifyCallbacks(const ModeCommandPreLimitResults& results);

    /**
     * @brief Update pre-limit configuration based on flight phase
     * @param phase Current flight phase
     */
    bool updateForFlightPhase(FlightPhase phase);

    AircraftConfiguration aircraft_config_;
    std::unique_ptr<FlightEnvelopeCalculator> envelope_calculator_;

    PreLimitConfiguration pitch_config_;
    PreLimitConfiguration bank_config_;
    PreLimitConfiguration roll_rate_config_;
    PreLimitConfiguration vertical_speed_config_;
    PreLimitConfiguration speed_config_;

    FlightPhaseMargins current_phase_margins_;
    DynamicEnvelopeLimits current_envelope_limits_;
    bool approach_configuration_required_ = false;
    bool approach_margins_authoritative_ = false;
    bool phase_margins_available_ = true;

    ModeCommandPreLimitResults last_results_;
    std::vector<PreLimitCallback> callbacks_;

    std::atomic<bool> enabled_;
    std::atomic<size_t> limits_applied_count_;
    std::atomic<size_t> commands_processed_count_;

    double previous_pitch_command_ = 0.0;
    double previous_bank_command_ = 0.0;
    double previous_roll_rate_command_ = 0.0;
    double previous_vs_command_ = 0.0;
    double previous_speed_command_ = 0.0;
    bool has_previous_pitch_command_ = false;
    bool has_previous_bank_command_ = false;
    bool has_previous_vs_command_ = false;
    bool has_previous_speed_command_ = false;

    std::chrono::steady_clock::time_point last_update_time_;
    uint32_t sequence_counter_ = 0;

    mutable std::mutex mutex_;

    static constexpr double DEFAULT_PITCH_SOFT_LIMIT_DEG = 20.0;
    static constexpr double DEFAULT_PITCH_HARD_LIMIT_DEG = 25.0;
    static constexpr double DEFAULT_BANK_SOFT_LIMIT_DEG = 30.0;
    static constexpr double DEFAULT_BANK_HARD_LIMIT_DEG = 35.0;
    static constexpr double DEFAULT_ROLL_RATE_LIMIT_DPS = 15.0;
    static constexpr double DEFAULT_VS_LIMIT_FPM = 3000.0;
    static constexpr double DEFAULT_PITCH_RATE_LIMIT_DPS = 5.0;
    static constexpr double DEFAULT_SAFETY_MARGIN_PCT = 10.0;
};

/**
 * @brief Factory for creating configured pre-limiters
 */
class ModeCommandEnvelopePrelimiterFactory {
public:
    /**
     * @brief Create a DAL A configured pre-limiter for safety critical operations
     * @param config Aircraft configuration
     * @return Configured pre-limiter with conservative limits
     */
    static std::unique_ptr<ModeCommandEnvelopePrelimiter> createDALAConfigured(
        const AircraftConfiguration& config);

    /**
     * @brief Create a DAL B configured pre-limiter for mode management
     * @param config Aircraft configuration
     * @return Configured pre-limiter with standard limits
     */
    static std::unique_ptr<ModeCommandEnvelopePrelimiter> createDALBConfigured(
        const AircraftConfiguration& config);

    /**
     * @brief Create a pre-limiter with approach mode specific configuration
     * @param config Aircraft configuration
     * @return Configured pre-limiter for approach operations
     */
    static std::unique_ptr<ModeCommandEnvelopePrelimiter> createApproachConfigured(
        const AircraftConfiguration& config);

    /**
     * @brief Create a pre-limiter with go-around specific configuration
     * @param config Aircraft configuration
     * @return Configured pre-limiter for go-around operations
     */
    static std::unique_ptr<ModeCommandEnvelopePrelimiter> createGoAroundConfigured(
        const AircraftConfiguration& config);
};

} // namespace ap

#endif // MODE_COMMAND_ENVELOPE_PRELIMITER_H
