#ifndef FEP_SPEED_INTERVENTION_COORDINATOR_H
#define FEP_SPEED_INTERVENTION_COORDINATOR_H

#include "ap_types.h"
#include "flight_envelope_protection.h"
#include "speed_intervention_system.h"
#include "speed_intervention_autopilot_integration.h"
#include <memory>
#include <mutex>
#include <chrono>
#include <atomic>

namespace ap {

/**
 * @brief Speed intervention trigger conditions for FEP
 */
struct SpeedInterventionTrigger {
    bool overspeed_approaching;     // Approaching VMO/MMO
    bool overspeed_exceeded;        // Exceeded VMO/MMO
    bool underspeed_approaching;    // Approaching stall speed
    bool underspeed_exceeded;       // Below minimum speed
    Knots current_speed;
    Knots vmo;                     // Maximum operating speed
    Knots mmo_equivalent;          // MMO converted to IAS
    Knots vstall_warning;          // Stall warning speed
    Knots vmin_operating;          // Minimum operating speed
    double margin_to_limit;        // Smallest margin to any limit
};

/**
 * @brief FEP Speed Intervention Coordinator
 * 
 * Coordinates speed intervention between FEP and autopilot systems
 * Ensures smooth transitions and protection priorities
 * 
 * DAL: A (catastrophic failure condition)
 */
class FEPSpeedInterventionCoordinator {
public:
    /**
     * @brief Constructor
     * @param fep Flight envelope protection system
     * @param speed_system Speed intervention system
     * @param ap_integration Autopilot integration
     */
    FEPSpeedInterventionCoordinator(
        FlightEnvelopeProtection* fep,
        std::shared_ptr<SpeedInterventionSystem> speed_system,
        std::shared_ptr<SpeedInterventionAutopilotIntegration> ap_integration);
    
    /**
     * @brief Initialize the coordinator
     * @return Status code
     */
    StatusCode initialize();
    
    /**
     * @brief Update coordination logic
     * @param state Current aircraft state
     * @param dt Time delta
     * @return Status code
     */
    StatusCode update(const AircraftState& state, double dt);
    
    /**
     * @brief Check if speed intervention is required
     * @param state Current aircraft state
     * @return Speed intervention trigger conditions
     */
    SpeedInterventionTrigger checkInterventionRequired(const AircraftState& state) const;
    
    /**
     * @brief Activate speed protection
     * @param trigger Trigger conditions
     * @return Status code
     */
    StatusCode activateSpeedProtection(const SpeedInterventionTrigger& trigger);
    
    /**
     * @brief Deactivate speed protection
     * @return Status code
     */
    StatusCode deactivateSpeedProtection();
    
    /**
     * @brief Check if protection is active
     * @return true if speed protection is active
     */
    bool isProtectionActive() const;
    
    struct ProtectionStatusData {
        bool active;
        SpeedInterventionMode intervention_mode;
        Knots target_speed;
        Knots current_speed;
        double time_in_protection;
        std::string protection_reason;
        std::chrono::steady_clock::time_point activation_time;
    };

    /**
     * @brief Get protection status
     * @return Protection status structure
     */
    ProtectionStatusData getProtectionStatus() const;
    
    /**
     * @brief Set speed protection margins
     * @param overspeed_margin Margin below VMO to trigger (knots)
     * @param underspeed_margin Margin above stall to trigger (knots)
     * @return Status code
     */
    StatusCode setProtectionMargins(Knots overspeed_margin, Knots underspeed_margin);
    
    /**
     * @brief Enable/disable coordinator
     * @param enabled true to enable
     */
    void setEnabled(bool enabled);
    
    struct PerformanceMetricsData {
        size_t total_activations;
        size_t overspeed_interventions;
        size_t underspeed_interventions;
        double average_intervention_time;
        double max_intervention_time;
        size_t timing_violations;
    };

    /**
     * @brief Get performance metrics
     * @return Metrics structure
     */
    PerformanceMetricsData getMetrics() const;

private:
    struct SpeedLimitsData {
        Knots vmo;
        Knots mmo_ias;
        Knots vne;
        Knots vstall_warning;
        Knots vstall_1g;
        Knots vmin_operating;
    };

    /**
     * @brief Calculate speed limits based on current configuration
     * @param state Current aircraft state
     * @return Speed limits structure
     */
    SpeedLimitsData calculateSpeedLimits(const AircraftState& state) const;
    
    /**
     * @brief Determine protection target speed
     * @param trigger Trigger conditions
     * @return Target speed for protection
     */
    Knots determineProtectionTargetSpeed(const SpeedInterventionTrigger& trigger) const;
    
    /**
     * @brief Check recovery conditions
     * @param state Current aircraft state
     * @return true if recovery conditions met
     */
    bool checkRecoveryConditions(const AircraftState& state) const;
    
    /**
     * @brief Update protection timer
     * @param dt Time delta
     */
    void updateProtectionTimer(double dt);
    
    /**
     * @brief Log protection event for certification
     * @param event_type Type of event
     * @param details Event details
     */
    void logProtectionEvent(const std::string& event_type, const std::string& details);
    
    /**
     * @brief Validate timing requirements
     * @param start_time Start time of operation
     * @return true if timing requirements met
     */
    bool validateTimingRequirements(std::chrono::steady_clock::time_point start_time) const;
    
    // Member variables
    FlightEnvelopeProtection* fep_;
    std::shared_ptr<SpeedInterventionSystem> speed_system_;
    std::shared_ptr<SpeedInterventionAutopilotIntegration> ap_integration_;
    
    // State
    std::atomic<bool> enabled_;
    std::atomic<bool> protection_active_;
    SpeedInterventionTrigger last_trigger_;
    ProtectionStatusData protection_status_;
    std::chrono::steady_clock::time_point protection_start_time_;
    double time_in_protection_;
    
    // Configuration
    Knots overspeed_margin_;
    Knots underspeed_margin_;
    
    // Metrics
    std::atomic<size_t> total_activations_;
    std::atomic<size_t> overspeed_interventions_;
    std::atomic<size_t> underspeed_interventions_;
    std::atomic<size_t> timing_violations_;
    double total_intervention_time_;
    double max_intervention_time_;
    
    // Thread safety
    mutable std::mutex mutex_;
};

} // namespace ap

#endif // FEP_SPEED_INTERVENTION_COORDINATOR_H