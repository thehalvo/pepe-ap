#ifndef ENHANCED_STALL_PROTECTION_H
#define ENHANCED_STALL_PROTECTION_H

#include "stall_protection.h"
#include "stall_protection_metrics.h"
#include "flight_envelope_protection.h"
#include <memory>
#include <queue>

namespace ap {

/**
 * @brief Enhanced Stall Protection System with full certification compliance
 * 
 * This class extends StandardSPS with:
 * - Formal 5-knot/AoA margin validation above stall speed
 * - 2°/second AoA reduction rate enforcement tracking
 * - Complete nuisance activation metrics collection
 * - Formal coordination verification with FEP system
 * 
 * DAL: A (catastrophic failure condition)
 */
class EnhancedStallProtection : public StandardSPS {
public:
    /**
     * @brief Constructor
     * @param config Aircraft configuration
     * @param warning_system Pointer to warning system
     * @param fep Pointer to flight envelope protection system
     */
    explicit EnhancedStallProtection(const AircraftConfiguration& config,
                                    WarningSystem* warning_system,
                                    FlightEnvelopeProtection* fep);
    
    ~EnhancedStallProtection() override = default;
    
    /**
     * @brief Initialize enhanced stall protection
     * @return Status code indicating success or failure
     */
    StatusCode initialize() override;
    
    /**
     * @brief Update with enhanced tracking and validation
     * @param state Current aircraft state
     * @return Status code indicating success or failure
     */
    StatusCode update(const AircraftState& state) override;
    
    /**
     * @brief Apply protection with enhanced enforcement
     * @param commands Original control commands
     * @return Protected control commands
     */
    ControlCommands protectCommands(const ControlCommands& commands) override;
    
    /**
     * @brief Get stall protection metrics
     * @return Shared pointer to metrics instance
     */
    std::shared_ptr<StallProtectionMetrics> getMetrics() const { return metrics_; }
    
    /**
     * @brief Generate certification compliance report
     * @return Formatted compliance report
     */
    std::string generateComplianceReport() const;
    
    /**
     * @brief Check if system meets all certification requirements
     * @return true if all requirements are met
     */
    bool meetsCertificationRequirements() const;
    
    /**
     * @brief Enable enhanced certification tracking
     * @param enabled true to enable, false to disable
     */
    void setCertificationTrackingEnabled(bool enabled) { certification_tracking_enabled_ = enabled; }
    
    /**
     * @brief Register FEP coordination verification
     * @param fep Flight envelope protection system
     * @return Status code indicating success or failure
     */
    StatusCode registerFEPCoordination(FlightEnvelopeProtection* fep);
    
private:
    /**
     * @brief Perform formal margin validation
     * @param state Current aircraft state
     * @return Validation event for metrics
     */
    MarginValidationEvent performFormalMarginValidation(const AircraftState& state);
    
    /**
     * @brief Track and enforce AoA reduction rate
     * @param state Current aircraft state
     * @param commands Control commands to modify
     * @return AoA reduction event for metrics
     */
    AoAReductionEvent trackAndEnforceAoAReduction(const AircraftState& state, ControlCommands& commands);
    
    /**
     * @brief Detect and record nuisance activations
     * @param state Current aircraft state
     */
    void detectAndRecordNuisance(const AircraftState& state);
    
    /**
     * @brief Verify coordination with FEP system
     * @param commands Original commands
     * @param protected_commands Protected commands
     * @return Coordination event for metrics
     */
    FEPCoordinationEvent verifyFEPCoordination(const ControlCommands& commands,
                                              const ControlCommands& protected_commands);
    
    /**
     * @brief Update certification metrics
     * @param state Current aircraft state
     */
    void updateCertificationMetrics(const AircraftState& state);
    
    /**
     * @brief Calculate enhanced stall speed with all factors
     * @param state Current aircraft state
     * @return Estimated stall speed in knots
     */
    double calculateEnhancedStallSpeed(const AircraftState& state) const;
    
    /**
     * @brief Apply formal margin enforcement
     * @param state Current aircraft state
     * @param commands Control commands to modify
     * @return true if enforcement was applied
     */
    bool applyFormalMarginEnforcement(const AircraftState& state, ControlCommands& commands);
    
    /**
     * @brief Validate timing requirements in real-time
     * @param state Current aircraft state
     * @return true if all timing requirements are met
     */
    bool validateTimingRequirements(const AircraftState& state);
    
    // Enhanced components
    std::shared_ptr<StallProtectionMetrics> metrics_;
    std::unique_ptr<AoAReductionTracker> aoa_tracker_;
    FlightEnvelopeProtection* fep_system_;
    
    // Flight history for nuisance detection
    std::deque<AircraftState> flight_history_;
    static constexpr size_t FLIGHT_HISTORY_SIZE = 100; // 10 seconds at 10Hz
    
    // Current activation tracking
    struct CurrentActivation {
        bool active;
        std::chrono::steady_clock::time_point start_time;
        StallProtectionState initial_state;
        double initial_aoa;
        double initial_airspeed;
        double initial_margin;
        std::string trigger_reason;
    } current_activation_;
    
    // Certification tracking flags
    bool certification_tracking_enabled_;
    bool formal_margin_validation_active_;
    bool aoa_reduction_tracking_active_;
    bool fep_coordination_active_;
    
    // Enhanced timing trackers
    struct EnhancedTimingTracker {
        std::chrono::steady_clock::time_point warning_activation_time;
        std::chrono::steady_clock::time_point protection_activation_time;
        std::chrono::steady_clock::time_point pusher_activation_time;
        double accumulated_warning_time;
        double time_to_protection;
        double time_to_pusher;
        bool warning_timing_validated;
        bool pusher_timing_validated;
    } timing_tracker_;
    
    // Formal margin validation state
    struct MarginValidationState {
        double last_validated_margin_knots;
        double last_validated_margin_aoa;
        double required_margin_knots;
        double required_margin_aoa;
        bool margin_adequate;
        std::chrono::steady_clock::time_point last_validation_time;
        size_t consecutive_violations;
    } margin_validation_state_;
    
    // FEP coordination state
    struct FEPCoordinationState {
        bool coordination_active;
        ProtectionStatus last_fep_status;
        std::chrono::steady_clock::time_point last_coordination_time;
        double command_authority_factor;
        bool priority_conflict_detected;
    } fep_coordination_state_;
    
    // Performance counters for certification
    struct CertificationCounters {
        size_t total_updates;
        size_t margin_validations_performed;
        size_t margin_violations_detected;
        size_t aoa_reductions_tracked;
        size_t aoa_rate_targets_met;
        size_t fep_coordinations_performed;
        size_t timing_requirements_met;
        size_t nuisance_activations_detected;
    } cert_counters_;
};

/**
 * @brief Factory function to create enhanced stall protection system
 * @param config Aircraft configuration
 * @param warning_system Pointer to warning system
 * @param fep Pointer to flight envelope protection system
 * @return Unique pointer to enhanced SPS instance
 */
std::unique_ptr<EnhancedStallProtection> createEnhancedSPS(
    const AircraftConfiguration& config,
    WarningSystem* warning_system,
    FlightEnvelopeProtection* fep);

} // namespace ap

#endif // ENHANCED_STALL_PROTECTION_H