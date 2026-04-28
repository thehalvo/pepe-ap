#ifndef FEP_LOAD_FACTOR_COORDINATOR_H
#define FEP_LOAD_FACTOR_COORDINATOR_H

#include "ap_types.h"
#include "aircraft_configuration.h"
#include "stall_protection.h"
#include <chrono>
#include <memory>
#include <mutex>
#include <deque>
#include <atomic>
#include <functional>

namespace ap {

class FlightEnvelopeProtection;

/**
 * @brief Load factor intervention trigger conditions
 */
struct LoadFactorTrigger {
    bool positive_limit_approaching;    // Approaching max positive g
    bool positive_limit_exceeded;       // Exceeded max positive g
    bool negative_limit_approaching;    // Approaching max negative g
    bool negative_limit_exceeded;       // Exceeded max negative g
    double current_load_factor;         // Current Nz in g
    double positive_limit;              // Max positive g limit
    double negative_limit;              // Max negative g limit (negative value)
    double margin_to_limit;             // Smallest margin to any limit
    double rate_of_change;              // G rate of change (g/sec)
};

/**
 * @brief Load factor hysteresis configuration per DR-FEP-02
 */
struct LoadFactorHysteresisConfig {
    double entry_threshold_pct;         // Percentage of limit to enter protection
    double exit_threshold_pct;          // Percentage of limit to exit protection
    double min_protection_duration_ms;  // Minimum time in protection state
    double rate_limit_g_per_sec;        // Maximum rate of limit change

    bool isValid() const {
        return entry_threshold_pct > 0.0 && entry_threshold_pct <= 1.0 &&
               exit_threshold_pct > 0.0 && exit_threshold_pct < entry_threshold_pct &&
               min_protection_duration_ms >= 0.0 &&
               rate_limit_g_per_sec > 0.0;
    }
};

/**
 * @brief Load factor protection intervention type
 */
enum class LoadFactorInterventionType {
    NONE,                       // No intervention
    PITCH_LIMITING,             // Limit pitch commands
    CONTROL_SURFACE_LIMITING,   // Limit control surface deflection
    FULL_OVERRIDE               // Full autopilot override
};

/**
 * @brief Load factor coordination event for certification logging
 */
struct LoadFactorCoordinationEvent {
    std::chrono::steady_clock::time_point timestamp;
    LoadFactorTrigger trigger;
    LoadFactorInterventionType intervention;
    double commanded_pitch_limit;
    double actual_load_factor;
    bool protection_active;
    std::string reason;
};

/**
 * @brief FEP Load Factor Coordinator
 *
 * Dedicated coordinator for load factor monitoring and protection.
 * Provides structural protection by preventing excessive g loading.
 * Coordinates with other FEP systems to ensure safe flight envelope.
 *
 * DAL: A (catastrophic failure condition per SR-FEP-01)
 *
 * Requirements implemented:
 * - FR-FEP-05: Intervene when aircraft approaches safe operating limits
 * - PR-FEP-05: Protection response shall not induce structural loads exceeding limit
 * - DR-FEP-02: Implement hysteresis in protection activation/deactivation
 * - DR-FEP-03: Log all protection activations with timestamps
 */
class FEPLoadFactorCoordinator {
public:
    /**
     * @brief Protection status for external coordination
     */
    struct CoordinatorStatus {
        bool active;
        LoadFactorInterventionType intervention_type;
        double current_load_factor;
        double target_load_factor;
        double time_in_protection;
        std::string protection_reason;
        std::chrono::steady_clock::time_point activation_time;
        ProtectionPriority priority;
    };

    /**
     * @brief Performance metrics for certification
     */
    struct PerformanceMetrics {
        size_t total_activations;
        size_t positive_g_interventions;
        size_t negative_g_interventions;
        double average_intervention_time;
        double max_intervention_time;
        double max_positive_g_recorded;
        double max_negative_g_recorded;
        size_t timing_violations;
        double intervention_rate_pct;
    };

    /**
     * @brief Load factor history entry for analysis
     */
    struct LoadFactorSample {
        std::chrono::steady_clock::time_point timestamp;
        double load_factor;
        double rate_of_change;
        bool protection_active;
    };

    /**
     * @brief Constructor
     * @param config Aircraft configuration with load factor limits
     * @param fep Optional FEP system for coordination callbacks
     */
    explicit FEPLoadFactorCoordinator(const AircraftConfiguration& config,
                                      FlightEnvelopeProtection* fep = nullptr);

    ~FEPLoadFactorCoordinator() = default;

    /**
     * @brief Initialize the coordinator
     * @return Status code indicating success or failure
     */
    StatusCode initialize();

    /**
     * @brief Update coordination logic with current aircraft state
     * @param state Current aircraft state
     * @param dt Time delta in seconds
     * @return Status code indicating success or failure
     */
    StatusCode update(const AircraftState& state, double dt);

    /**
     * @brief Check if load factor intervention is required
     * @param state Current aircraft state
     * @return Load factor trigger conditions
     */
    LoadFactorTrigger checkInterventionRequired(const AircraftState& state) const;

    /**
     * @brief Activate load factor protection
     * @param trigger Trigger conditions that caused activation
     * @return Status code indicating success or failure
     */
    StatusCode activateProtection(const LoadFactorTrigger& trigger);

    /**
     * @brief Deactivate load factor protection
     * @return Status code indicating success or failure
     */
    StatusCode deactivateProtection();

    /**
     * @brief Apply load factor protection to pitch commands
     * @param commanded_pitch Original commanded pitch rate (deg/sec)
     * @param state Current aircraft state
     * @return Protected pitch rate command (deg/sec)
     */
    double applyProtection(double commanded_pitch, const AircraftState& state);

    /**
     * @brief Get pitch limit based on current load factor state
     * @param state Current aircraft state
     * @return Maximum allowed pitch rate (deg/sec)
     */
    double getPitchLimit(const AircraftState& state) const;

    /**
     * @brief Check if protection is currently active
     * @return true if load factor protection is active
     */
    bool isProtectionActive() const;

    /**
     * @brief Get current protection status
     * @return Current coordinator status
     */
    CoordinatorStatus getStatus() const;

    /**
     * @brief Get protection status in standard format for FEP coordination
     * @return ProtectionStatus structure for inter-system coordination
     */
    ProtectionStatus getProtectionStatusForCoordination() const;

    /**
     * @brief Configure load factor limits
     * @param max_positive Maximum positive load factor (g)
     * @param max_negative Maximum negative load factor (g, should be negative)
     * @return Status code indicating success or failure
     */
    StatusCode setLoadFactorLimits(double max_positive, double max_negative);

    /**
     * @brief Configure protection margins
     * @param positive_margin Margin below positive limit to trigger (g)
     * @param negative_margin Margin above negative limit to trigger (g)
     * @return Status code indicating success or failure
     */
    StatusCode setProtectionMargins(double positive_margin, double negative_margin);

    /**
     * @brief Configure hysteresis per DR-FEP-02
     * @param config Hysteresis configuration
     * @return Status code indicating success or failure
     */
    StatusCode setHysteresisConfig(const LoadFactorHysteresisConfig& config);

    /**
     * @brief Get current hysteresis configuration
     * @return Current hysteresis configuration
     */
    LoadFactorHysteresisConfig getHysteresisConfig() const;

    /**
     * @brief Enable or disable the coordinator
     * @param enabled true to enable, false to disable
     */
    void setEnabled(bool enabled);

    /**
     * @brief Check if coordinator is enabled
     * @return true if enabled
     */
    bool isEnabled() const;

    /**
     * @brief Get performance metrics for certification
     * @return Performance metrics structure
     */
    PerformanceMetrics getMetrics() const;

    /**
     * @brief Get load factor history for analysis
     * @return Deque of load factor samples
     */
    const std::deque<LoadFactorSample>& getLoadFactorHistory() const;

    /**
     * @brief Get coordination event history for certification
     * @return Vector of coordination events
     */
    const std::vector<LoadFactorCoordinationEvent>& getEventHistory() const;

    /**
     * @brief Generate DO-178C certification report
     * @return Certification report string
     */
    std::string generateCertificationReport() const;

    /**
     * @brief Register callback for protection status changes
     * @param callback Function to call on status change
     */
    void registerStatusCallback(std::function<void(const CoordinatorStatus&)> callback);

    /**
     * @brief Check if timing requirements are being met (200ms per PR-FEP-01)
     * @return true if compliant
     */
    bool isTimingCompliant() const;

    /**
     * @brief Get timing compliance statistics
     * @return Pair of (violations, total_updates)
     */
    std::pair<size_t, size_t> getTimingComplianceStats() const;

private:
    /**
     * @brief Calculate load factor rate of change
     * @param current_nz Current load factor
     * @param dt Time delta
     * @return Rate of change in g/sec
     */
    double calculateRateOfChange(double current_nz, double dt);

    /**
     * @brief Determine intervention type based on trigger
     * @param trigger Current trigger conditions
     * @return Appropriate intervention type
     */
    LoadFactorInterventionType determineInterventionType(
        const LoadFactorTrigger& trigger) const;

    /**
     * @brief Check if recovery conditions are met for deactivation
     * @param state Current aircraft state
     * @return true if safe to deactivate
     */
    bool checkRecoveryConditions(const AircraftState& state) const;

    /**
     * @brief Apply hysteresis logic per DR-FEP-02
     * @param raw_limit Raw computed limit
     * @param is_activation true if checking for activation, false for deactivation
     * @return Limit with hysteresis applied
     */
    double applyHysteresis(double raw_limit, bool is_activation) const;

    /**
     * @brief Update protection timer
     * @param dt Time delta
     */
    void updateProtectionTimer(double dt);

    /**
     * @brief Log coordination event for certification per DR-FEP-03
     * @param event Event to log
     */
    void logCoordinationEvent(const LoadFactorCoordinationEvent& event);

    /**
     * @brief Validate timing requirements against 200ms threshold
     * @param start_time Start time of update cycle
     * @return true if timing met
     */
    bool validateTimingRequirements(std::chrono::steady_clock::time_point start_time) const;

    /**
     * @brief Add sample to load factor history
     * @param sample Sample to add
     */
    void addToHistory(const LoadFactorSample& sample);

    /**
     * @brief Notify registered callbacks of status change
     */
    void notifyStatusChange();

    /**
     * @brief Calculate pitch limit for given g margin
     * @param g_margin Available g margin
     * @param state Current aircraft state
     * @return Pitch rate limit in deg/sec
     */
    double calculatePitchLimitForGMargin(double g_margin, const AircraftState& state) const;

    // Configuration
    const AircraftConfiguration& aircraft_config_;
    FlightEnvelopeProtection* fep_;
    double max_positive_g_;
    double max_negative_g_;
    double positive_margin_;
    double negative_margin_;
    LoadFactorHysteresisConfig hysteresis_config_;

    // State
    std::atomic<bool> enabled_;
    std::atomic<bool> protection_active_;
    LoadFactorTrigger last_trigger_;
    CoordinatorStatus current_status_;
    LoadFactorInterventionType current_intervention_;
    std::chrono::steady_clock::time_point protection_start_time_;
    double time_in_protection_;
    double last_load_factor_;
    std::chrono::steady_clock::time_point last_update_time_;

    // History and logging
    std::deque<LoadFactorSample> load_factor_history_;
    std::vector<LoadFactorCoordinationEvent> event_history_;
    static constexpr size_t MAX_HISTORY_SIZE = 1000;
    static constexpr size_t MAX_EVENT_HISTORY_SIZE = 500;

    // Metrics
    std::atomic<size_t> total_activations_;
    std::atomic<size_t> positive_g_interventions_;
    std::atomic<size_t> negative_g_interventions_;
    std::atomic<size_t> timing_violations_;
    std::atomic<size_t> total_updates_;
    double total_intervention_time_;
    double max_intervention_time_;
    double max_positive_g_recorded_;
    double max_negative_g_recorded_;

    // Callbacks
    std::vector<std::function<void(const CoordinatorStatus&)>> status_callbacks_;

    // DO-178C timing requirement: 200ms max intervention time per PR-FEP-01
    static constexpr int64_t MAX_INTERVENTION_TIME_MS = 200;

    // Thread safety
    mutable std::mutex mutex_;
};

} // namespace ap

#endif // FEP_LOAD_FACTOR_COORDINATOR_H
