#ifndef FEP_BANK_ANGLE_COORDINATOR_H
#define FEP_BANK_ANGLE_COORDINATOR_H

#include "ap_types.h"
#include "aircraft_configuration.h"
#include "fep_conflict_resolution_specification.h"
#include <memory>
#include <vector>
#include <map>
#include <deque>
#include <mutex>
#include <chrono>

namespace ap {

/**
 * @brief Protection states from various FEP subsystems
 */
struct ProtectionStates {
    bool stall_protection_active = false;
    bool overspeed_protection_active = false;
    bool load_factor_protection_active = false;
    bool pitch_protection_active = false;
    
    double stall_margin = 0.0;      // Degrees AoA to stall
    double overspeed_margin = 0.0;  // Knots to VMO
    double g_margin = 0.0;          // G's to limit
};

/**
 * @brief Bank angle protection coordination system
 * 
 * Coordinates bank angle limits across multiple envelope protections
 * to prevent conflicting commands and ensure safety.
 * 
 * DO-178C DAL A certified component
 */
class FEPBankAngleCoordinator {
public:
    /**
     * @brief Protection types that can affect bank angle
     */
    enum class ProtectionType {
        STALL,
        OVERSPEED,
        LOAD_FACTOR,
        BANK_ANGLE,
        PITCH_ATTITUDE
    };
    
    /**
     * @brief Active protection information
     */
    struct ActiveProtection {
        ProtectionType type;
        double activation_level;  // 0.0 to 1.0
        int priority;            // 1 = highest
    };
    
    /**
     * @brief Protection conflict information
     */
    struct ProtectionConflict {
        ProtectionType type1;
        ProtectionType type2;
        enum ConflictSeverity {
            LOW,
            MEDIUM,
            HIGH
        } severity;
        std::string description;
    };
    
    /**
     * @brief Conflict resolution strategy
     */
    struct ConflictResolution {
        enum ResolutionStrategy {
            MOST_CONSERVATIVE,
            PRIORITY_BASED,
            BALANCED
        } strategy;
        
        double bank_limit_adjustment;
        std::vector<std::string> additional_actions;
    };
    
    /**
     * @brief Bank coordination result
     */
    struct BankCoordinationResult {
        std::chrono::steady_clock::time_point timestamp;
        
        // Input state
        double original_bank_limit;
        double current_bank_angle;
        
        // Coordination results
        double coordinated_bank_limit;
        std::vector<ActiveProtection> active_protections;
        std::map<ProtectionType, double> applied_limits;
        
        // Conflict handling
        std::vector<ProtectionConflict> conflicts_detected;
        ConflictResolution conflict_resolution;
        
        // Effectiveness
        double coordination_effectiveness;  // 0.0 to 1.0
        bool coordination_applied;
    };
    
    /**
     * @brief Constructor
     */
    explicit FEPBankAngleCoordinator(const AircraftConfiguration& config);
    
    /**
     * @brief Initialize the coordinator
     */
    StatusCode initialize();
    
    /**
     * @brief Coordinate bank angle protection with other systems
     * 
     * @param state Current aircraft state
     * @param protection_states States of all protection systems
     * @param requested_bank_limit Original bank angle limit
     * @return Coordinated bank angle result
     */
    BankCoordinationResult coordinateBankProtection(
        const AircraftState& state,
        const ProtectionStates& protection_states,
        double requested_bank_limit);
    
    /**
     * @brief Get coordination history
     */
    const std::deque<BankCoordinationResult>& getCoordinationHistory() const {
        return coordination_history_;
    }
    
    /**
     * @brief Generate coordination report for certification
     */
    bool generateCoordinationReport(const std::string& filepath);
    
    /**
     * @brief Check if coordinator is active
     */
    bool isCoordinationActive() const { return coordination_active_; }
    
    /**
     * @brief Enable/disable coordination
     */
    void setCoordinationActive(bool active) { coordination_active_ = active; }

    /**
     * @brief Get the conflict resolution specification
     * @return Reference to conflict resolution specification
     */
    const ConflictResolutionSpecification& getConflictResolutionSpecification() const {
        return *conflict_resolution_spec_;
    }

    /**
     * @brief Configure conflict resolution specification
     * @param spec Conflict resolution specification configuration
     * @return Status code
     */
    StatusCode configureConflictResolution(const ConflictResolutionSpecification& spec);

    /**
     * @brief Configure authority blending
     * @param config Authority blending configuration
     * @return Status code
     */
    StatusCode configureAuthorityBlending(const AuthorityBlendingConfiguration& config);

    /**
     * @brief Get current authority blending configuration
     * @return Authority blending configuration
     */
    AuthorityBlendingConfiguration getAuthorityBlendingConfiguration() const;

    /**
     * @brief Get conflict resolution statistics for certification
     * @return Conflict resolution statistics
     */
    ConflictResolutionStatistics getConflictResolutionStatistics() const;

    /**
     * @brief Check if conflict resolution meets certification criteria
     * @return True if certification compliant
     */
    bool meetsCertificationCriteria() const;

    /**
     * @brief Generate conflict resolution certification report
     * @return Formatted certification report
     */
    std::string generateConflictResolutionReport() const;

private:
    // Configuration
    const AircraftConfiguration& aircraft_config_;
    double normal_bank_limit_;
    double stall_bank_limit_;
    double overspeed_bank_limit_;
    double high_g_bank_limit_;
    
    // Protection priorities (1 = highest)
    std::map<ProtectionType, int> protection_priorities_;
    
    // State
    bool coordination_active_;
    bool dal_a_certified_;
    std::deque<BankCoordinationResult> coordination_history_;
    
    // Conflict tracking
    struct ConflictEvent {
        std::chrono::steady_clock::time_point timestamp;
        std::vector<ProtectionConflict> conflicts;
        ConflictResolution resolution;
        AircraftState state_snapshot;
    };
    std::vector<ConflictEvent> conflict_events_;
    
    // Statistics
    size_t total_coordinations_;
    size_t conflict_resolutions_;
    
    // Thread safety
    mutable std::mutex mutex_;

    // Conflict resolution specification (formal mathematical specification)
    std::unique_ptr<ConflictResolutionSpecification> conflict_resolution_spec_;

    // Internal methods
    std::vector<ActiveProtection> identifyActiveProtections(
        const AircraftState& state,
        const ProtectionStates& protection_states);
    
    std::map<ProtectionType, double> calculateProtectionLimits(
        const AircraftState& state,
        const ProtectionStates& protection_states);
    
    double applyCoordinationLogic(
        double requested_limit,
        const std::map<ProtectionType, double>& protection_limits,
        const std::vector<ActiveProtection>& active_protections);
    
    std::vector<ProtectionConflict> detectConflicts(
        const std::vector<ActiveProtection>& active_protections);
    
    ConflictResolution resolveConflicts(
        const std::vector<ProtectionConflict>& conflicts,
        const AircraftState& state);
    
    double calculateStallActivationLevel(const AircraftState& state);
    double calculateOverspeedActivationLevel(const AircraftState& state);
    double calculateLoadFactorActivationLevel(const AircraftState& state);
    
    double calculateBankForLoadFactor(const AircraftState& state, double available_g);
    double applySmoothTransition(double new_limit);
    double calculateEffectiveness(double original_limit, double coordinated_limit, size_t active_count);

    void addToHistory(const BankCoordinationResult& result);

    std::string protectionTypeToString(ProtectionType type);
    std::string getCurrentTimestamp();
    AircraftState getCurrentState();

    ConflictType mapToConflictType(const ProtectionConflict& conflict) const;
    ConflictSeverityLevel mapToSeverityLevel(const ProtectionConflict& conflict) const;
    std::map<std::string, double> buildActivationLevelMap(
        const std::vector<ActiveProtection>& active_protections) const;
    std::map<std::string, double> buildProtectionLimitMap(
        const std::map<ProtectionType, double>& protection_limits) const;
    std::map<std::string, int> buildPriorityMap(
        const std::vector<ActiveProtection>& active_protections) const;
};

} // namespace ap

#endif // FEP_BANK_ANGLE_COORDINATOR_H