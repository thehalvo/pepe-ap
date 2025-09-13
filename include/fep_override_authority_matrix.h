#ifndef FEP_OVERRIDE_AUTHORITY_MATRIX_H
#define FEP_OVERRIDE_AUTHORITY_MATRIX_H

#include "ap_types.h"
#include <chrono>
#include <deque>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

namespace ap {

/**
 * @brief FEP protection types for override authority
 */
enum class ProtectionType {
    STALL,
    OVERSPEED,
    LOAD_FACTOR,
    BANK_ANGLE,
    PITCH_ATTITUDE,
    SOFT_LIMITS
};

/**
 * @brief Authority levels for protections
 */
enum class AuthorityLevel {
    NONE = 0,
    LOW = 1,        // 50N threshold
    MEDIUM = 2,     // 100N threshold  
    HIGH = 3,       // 150N threshold
    MAXIMUM = 4     // 200N threshold
};

/**
 * @brief Active protection information
 */
struct ActiveProtection {
    ProtectionType type;
    double activation_level;  // 0.0 to 1.0
    std::chrono::steady_clock::time_point activation_time;
};

/**
 * @brief Protection authority configuration
 */
struct ProtectionAuthority {
    ProtectionType protection_type;
    int priority;                      // 1 = highest
    AuthorityLevel authority_level;
    double override_force_threshold;   // Newtons
    int transition_time_ms;            // Time required for override
    double blend_rate;                 // Transition smoothness factor
    std::string rationale;             // Certification rationale
};

/**
 * @brief Override calculation result
 */
struct OverrideCalculation {
    std::chrono::steady_clock::time_point timestamp;
    
    // Input conditions
    double pilot_force;                        // Newtons
    std::chrono::milliseconds force_duration;
    
    // Calculated authority
    ProtectionType governing_protection;
    AuthorityLevel total_authority;
    double effective_threshold;
    bool override_permitted;
    double blend_factor;  // 0.0 = full FEP, 1.0 = full pilot
    
    // Special conditions
    bool emergency_override_active = false;
    bool multiple_critical = false;
};

/**
 * @brief Conflict resolution strategy
 */
enum class ResolutionStrategy {
    NO_CONFLICT,
    HIGHEST_PRIORITY,
    STRUCTURAL_PRIORITY,
    BALANCED_AUTHORITY,
    PILOT_OVERRIDE
};

/**
 * @brief Authority conflict resolution
 */
struct ConflictResolution {
    std::chrono::steady_clock::time_point timestamp;
    ResolutionStrategy strategy;
    ProtectionType winning_protection;
    double authority_adjustment;  // Multiplier for threshold
    std::string special_handling;
};

/**
 * @brief FEP Override Authority Matrix
 * 
 * Manages protection priorities and pilot override thresholds
 * according to DO-178C requirements.
 * 
 * DAL A certified component
 */
class FEPOverrideAuthorityMatrix {
public:
    /**
     * @brief Constructor - initializes default authority matrix
     */
    FEPOverrideAuthorityMatrix();
    
    /**
     * @brief Calculate override authority for current conditions
     * 
     * @param active_protections Currently active protections
     * @param pilot_force Force applied by pilot (Newtons)
     * @param force_duration How long force has been applied
     * @return Override calculation result
     */
    OverrideCalculation calculateOverrideAuthority(
        const std::vector<ActiveProtection>& active_protections,
        double pilot_force,
        std::chrono::milliseconds force_duration);
    
    /**
     * @brief Resolve authority conflicts between protections
     * 
     * @param conflicting_protections Protections with conflicting commands
     * @return Conflict resolution strategy
     */
    ConflictResolution resolveAuthorityConflict(
        const std::vector<ActiveProtection>& conflicting_protections);
    
    /**
     * @brief Get authority configuration for a protection type
     */
    ProtectionAuthority getAuthority(ProtectionType type) const {
        std::lock_guard<std::mutex> lock(mutex_);
        auto it = authority_matrix_.find(type);
        if (it != authority_matrix_.end()) {
            return it->second;
        }
        return ProtectionAuthority{};
    }
    
    /**
     * @brief Get force threshold for a protection type
     */
    double getForceThreshold(ProtectionType type) const {
        std::lock_guard<std::mutex> lock(mutex_);
        auto it = force_thresholds_.find(type);
        if (it != force_thresholds_.end()) {
            return it->second;
        }
        return 0.0;
    }
    
    /**
     * @brief Update authority matrix (for configuration)
     */
    bool updateAuthorityMatrix(ProtectionType type, 
                              const ProtectionAuthority& new_authority);
    
    /**
     * @brief Get calculation history
     */
    const std::deque<OverrideCalculation>& getCalculationHistory() const {
        return calculation_history_;
    }
    
    /**
     * @brief Generate certification report
     */
    bool generateAuthorityReport(const std::string& filepath);
    
    /**
     * @brief Check if matrix is initialized and certified
     */
    bool isCertified() const { return dal_a_certified_; }
    
private:
    // Authority configuration
    std::map<ProtectionType, ProtectionAuthority> authority_matrix_;
    std::map<ProtectionType, double> force_thresholds_;
    std::map<ProtectionType, int> transition_times_;
    
    // State tracking
    bool matrix_initialized_;
    bool dal_a_certified_;
    std::deque<OverrideCalculation> calculation_history_;
    
    // Conflict tracking
    struct ConflictEvent {
        std::chrono::steady_clock::time_point timestamp;
        std::vector<ActiveProtection> protections;
        ConflictResolution resolution;
    };
    std::vector<ConflictEvent> conflict_history_;
    
    // Thread safety
    mutable std::mutex mutex_;
    
    // Internal methods
    void initializeDefaultMatrix();
    void addToHistory(const OverrideCalculation& calculation);
    
    // Utility methods
    std::string protectionTypeToString(ProtectionType type);
    std::string authorityLevelToString(AuthorityLevel level);
    std::string resolutionStrategyToString(ResolutionStrategy strategy);
    std::string getCurrentTimestamp();
};

} // namespace ap

#endif // FEP_OVERRIDE_AUTHORITY_MATRIX_H