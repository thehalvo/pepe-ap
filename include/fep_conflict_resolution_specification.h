#ifndef FEP_CONFLICT_RESOLUTION_SPECIFICATION_H
#define FEP_CONFLICT_RESOLUTION_SPECIFICATION_H

#include "ap_types.h"
#include "certification.h"
#include <chrono>
#include <string>
#include <map>
#include <vector>
#include <memory>
#include <mutex>
#include <optional>
#include <cmath>

namespace ap {

/**
 * @brief Conflict type classification for multi protection scenarios
 *
 * Per DO-178C DAL A and ARP4754A system safety requirements,
 * conflicts between simultaneous protections must be explicitly
 * categorized to ensure deterministic resolution behavior.
 */
enum class ConflictType {
    NONE,                           // No conflict present
    COFFIN_CORNER,                  // Stall plus overspeed (most severe)
    HIGH_G_STALL,                   // Load factor plus stall risk
    HIGH_G_OVERSPEED,               // Load factor plus overspeed risk
    TRIPLE_PROTECTION,              // Three or more protections active
    AUTHORITY_COMPETITION,          // Multiple protections competing for same axis
    HYSTERESIS_OVERLAP              // Protection entry/exit band overlap
};

/**
 * @brief Conflict severity level with explicit numerical weights
 *
 * Severity levels are assigned numerical weights for mathematical
 * combination per SR-FEP-05 no false protection activations requirement.
 */
enum class ConflictSeverityLevel {
    CRITICAL = 4,                   // Weight 4: Immediate maximum intervention
    HIGH = 3,                       // Weight 3: Aggressive intervention
    MEDIUM = 2,                     // Weight 2: Moderate intervention
    LOW = 1,                        // Weight 1: Minimal intervention
    NONE = 0                        // Weight 0: No intervention required
};

/**
 * @brief Authority blending method specification
 *
 * Defines the mathematical method for combining multiple protection
 * commands when they affect the same control axis.
 */
enum class AuthorityBlendingMethod {
    MOST_RESTRICTIVE,               // Take minimum limit (safest)
    WEIGHTED_AVERAGE,               // Priority weighted blend
    PRIORITY_CASCADE,               // Highest priority dominates
    PROPORTIONAL_MARGIN,            // Blend proportional to margin to limit
    SEVERITY_SCALED                 // Blend by conflict severity
};

/**
 * @brief Mathematical model for authority combination
 *
 * Specifies the mathematical function used to combine multiple
 * authority adjustments into a single coordinated value.
 */
enum class AuthorityCombinationModel {
    LINEAR_SUPERPOSITION,           // Sum of weighted adjustments
    GEOMETRIC_MEAN,                 // Sqrt(product) of adjustments
    HARMONIC_BLEND,                 // 1 / sum(1/adjustment)
    EXPONENTIAL_DECAY,              // Sum with exponential decay by priority
    MIN_MAX_ENVELOPE                // Bounded by min/max of all adjustments
};

/**
 * @brief Protection authority weight specification
 *
 * Defines the authority weight for each protection type when
 * calculating blended commands per FR-FEP-05 and FR-FEP-06.
 */
struct ProtectionAuthorityWeight {
    std::string protection_id;              // Protection identifier
    double base_weight;                     // Base authority weight (0.0 to 1.0)
    double activation_scaling_exponent;     // Exponent for activation level scaling
    double priority_boost_factor;           // Multiplier applied for high priority
    double margin_sensitivity;              // How sensitive weight is to margin

    double computeEffectiveWeight(double activation_level, double margin_to_limit) const {
        double activation_term = std::pow(activation_level, activation_scaling_exponent);
        double margin_term = 1.0 / (1.0 + margin_sensitivity * margin_to_limit);
        return base_weight * activation_term * margin_term * priority_boost_factor;
    }
};

/**
 * @brief Bank angle adjustment specification
 *
 * Mathematically specified bank angle adjustment for a given
 * conflict type, replacing hardcoded values.
 *
 * The adjustment is computed as:
 *   adjustment = base_adjustment_deg + (severity_factor * severity_weight)
 *                                     + (activation_factor * activation_level)
 *                                     - (margin_recovery * margin_to_limit)
 */
struct BankAngleAdjustmentSpecification {
    std::string requirement_id;             // Associated requirement
    ConflictType conflict_type;             // Type of conflict
    ConflictSeverityLevel severity;         // Severity level

    double base_adjustment_deg;             // Base adjustment in degrees
    double severity_factor_deg;             // Additional degrees per severity level
    double activation_factor_deg;           // Degrees per 0.1 activation level
    double margin_recovery_deg;             // Degrees recovered per unit margin

    double min_adjustment_deg;              // Minimum adjustment (never less than)
    double max_adjustment_deg;              // Maximum adjustment (never more than)

    std::string rationale;                  // Certification rationale

    double computeAdjustment(double activation_level, double margin_to_limit) const {
        double severity_weight = static_cast<double>(severity);
        double raw_adjustment = base_adjustment_deg
                              + (severity_factor_deg * severity_weight)
                              + (activation_factor_deg * activation_level)
                              - (margin_recovery_deg * margin_to_limit);

        return std::max(min_adjustment_deg, std::min(max_adjustment_deg, raw_adjustment));
    }

    bool isValid() const {
        return min_adjustment_deg <= max_adjustment_deg &&
               base_adjustment_deg >= min_adjustment_deg &&
               base_adjustment_deg <= max_adjustment_deg;
    }
};

/**
 * @brief Authority blending configuration
 *
 * Complete specification for how protection authorities are
 * blended when multiple protections are active per FR-FEP-09.
 */
struct AuthorityBlendingConfiguration {
    AuthorityBlendingMethod method;
    AuthorityCombinationModel combination_model;

    double blending_rate_limit_deg_per_sec;     // Rate limit for blending changes
    double activation_threshold;                 // Min activation to include in blend
    double dominance_threshold;                  // Activation level for single dominance

    std::map<std::string, ProtectionAuthorityWeight> protection_weights;

    double priority_exponent;                    // Exponent for priority weighting
    double margin_influence_factor;              // How much margin affects blend

    double computeBlendedLimit(
        const std::map<std::string, double>& protection_limits,
        const std::map<std::string, double>& activation_levels,
        const std::map<std::string, int>& priorities) const {

        if (protection_limits.empty()) return 0.0;

        switch (method) {
            case AuthorityBlendingMethod::MOST_RESTRICTIVE: {
                double min_limit = std::numeric_limits<double>::max();
                for (const auto& [id, limit] : protection_limits) {
                    auto act_it = activation_levels.find(id);
                    if (act_it != activation_levels.end() && act_it->second >= activation_threshold) {
                        min_limit = std::min(min_limit, limit);
                    }
                }
                return min_limit != std::numeric_limits<double>::max() ? min_limit : 0.0;
            }

            case AuthorityBlendingMethod::WEIGHTED_AVERAGE: {
                double weighted_sum = 0.0;
                double weight_total = 0.0;

                for (const auto& [id, limit] : protection_limits) {
                    auto weight_it = protection_weights.find(id);
                    auto act_it = activation_levels.find(id);
                    auto pri_it = priorities.find(id);

                    if (weight_it != protection_weights.end() &&
                        act_it != activation_levels.end() &&
                        act_it->second >= activation_threshold) {

                        double effective_weight = weight_it->second.computeEffectiveWeight(
                            act_it->second, 0.0);

                        if (pri_it != priorities.end()) {
                            effective_weight *= std::pow(1.0 / pri_it->second, priority_exponent);
                        }

                        weighted_sum += limit * effective_weight;
                        weight_total += effective_weight;
                    }
                }

                return weight_total > 0.0 ? weighted_sum / weight_total : 0.0;
            }

            case AuthorityBlendingMethod::PRIORITY_CASCADE: {
                int highest_priority = std::numeric_limits<int>::max();
                double dominant_limit = 0.0;

                for (const auto& [id, limit] : protection_limits) {
                    auto pri_it = priorities.find(id);
                    auto act_it = activation_levels.find(id);

                    if (pri_it != priorities.end() &&
                        act_it != activation_levels.end() &&
                        act_it->second >= dominance_threshold &&
                        pri_it->second < highest_priority) {
                        highest_priority = pri_it->second;
                        dominant_limit = limit;
                    }
                }

                return dominant_limit;
            }

            case AuthorityBlendingMethod::SEVERITY_SCALED:
            case AuthorityBlendingMethod::PROPORTIONAL_MARGIN:
            default:
                return computeBlendedLimitMostRestrictive(protection_limits, activation_levels);
        }
    }

private:
    double computeBlendedLimitMostRestrictive(
        const std::map<std::string, double>& protection_limits,
        const std::map<std::string, double>& activation_levels) const {

        double min_limit = std::numeric_limits<double>::max();
        for (const auto& [id, limit] : protection_limits) {
            auto act_it = activation_levels.find(id);
            if (act_it != activation_levels.end() && act_it->second >= activation_threshold) {
                min_limit = std::min(min_limit, limit);
            }
        }
        return min_limit != std::numeric_limits<double>::max() ? min_limit : 0.0;
    }
};

/**
 * @brief Conflict resolution result
 */
struct ConflictResolutionResult {
    ConflictType conflict_type;
    ConflictSeverityLevel severity;

    double computed_adjustment_deg;
    double applied_adjustment_deg;
    double blended_limit_deg;

    std::string resolution_rationale;
    std::vector<std::string> applied_protections;

    std::map<std::string, double> protection_contributions;

    bool certification_compliant;
    std::string requirement_trace;
    std::chrono::steady_clock::time_point resolution_time;
};

/**
 * @brief Conflict resolution statistics for certification
 */
struct ConflictResolutionStatistics {
    size_t total_conflicts_resolved;
    std::map<ConflictType, size_t> conflicts_by_type;
    std::map<ConflictSeverityLevel, size_t> conflicts_by_severity;

    double average_adjustment_deg;
    double max_adjustment_deg;
    double min_adjustment_deg;

    size_t total_blending_operations;
    double average_blending_effectiveness;

    bool meets_certification_criteria;
    std::string certification_status;
};

/**
 * @brief Pre-defined conflict resolution constants
 *
 * These values replace the hardcoded adjustments in FEPBankAngleCoordinator
 * with formally specified, traceable parameters per DO-178C DAL A.
 *
 * Per ARP4754A, all safety critical parameters must have documented
 * rationale and traceability to system requirements.
 */
struct CriticalConflictResolutionConstants {
    static constexpr double COFFIN_CORNER_BASE_ADJUSTMENT_DEG = -8.0;
    static constexpr double COFFIN_CORNER_SEVERITY_FACTOR_DEG = -0.5;
    static constexpr double COFFIN_CORNER_ACTIVATION_FACTOR_DEG = -4.0;
    static constexpr double COFFIN_CORNER_MIN_ADJUSTMENT_DEG = -15.0;
    static constexpr double COFFIN_CORNER_MAX_ADJUSTMENT_DEG = -5.0;

    static constexpr double HIGH_SEVERITY_BASE_ADJUSTMENT_DEG = -12.0;
    static constexpr double HIGH_SEVERITY_SEVERITY_FACTOR_DEG = -1.0;
    static constexpr double HIGH_SEVERITY_ACTIVATION_FACTOR_DEG = -3.0;
    static constexpr double HIGH_SEVERITY_MIN_ADJUSTMENT_DEG = -20.0;
    static constexpr double HIGH_SEVERITY_MAX_ADJUSTMENT_DEG = -8.0;

    static constexpr double MEDIUM_SEVERITY_BASE_ADJUSTMENT_DEG = -4.0;
    static constexpr double MEDIUM_SEVERITY_SEVERITY_FACTOR_DEG = -0.5;
    static constexpr double MEDIUM_SEVERITY_ACTIVATION_FACTOR_DEG = -1.0;
    static constexpr double MEDIUM_SEVERITY_MIN_ADJUSTMENT_DEG = -10.0;
    static constexpr double MEDIUM_SEVERITY_MAX_ADJUSTMENT_DEG = -2.0;

    static constexpr double LOW_SEVERITY_BASE_ADJUSTMENT_DEG = -2.0;
    static constexpr double LOW_SEVERITY_SEVERITY_FACTOR_DEG = -0.25;
    static constexpr double LOW_SEVERITY_ACTIVATION_FACTOR_DEG = -0.5;
    static constexpr double LOW_SEVERITY_MIN_ADJUSTMENT_DEG = -5.0;
    static constexpr double LOW_SEVERITY_MAX_ADJUSTMENT_DEG = 0.0;

    static constexpr double MARGIN_RECOVERY_FACTOR_DEG_PER_UNIT = 0.5;

    static constexpr double LOAD_FACTOR_BASE_WEIGHT = 1.0;
    static constexpr double STALL_BASE_WEIGHT = 0.9;
    static constexpr double OVERSPEED_BASE_WEIGHT = 0.8;
    static constexpr double BANK_ANGLE_BASE_WEIGHT = 0.6;
    static constexpr double PITCH_ATTITUDE_BASE_WEIGHT = 0.5;

    static constexpr double BLENDING_RATE_LIMIT_DEG_PER_SEC = 5.0;
    static constexpr double ACTIVATION_THRESHOLD = 0.1;
    static constexpr double DOMINANCE_THRESHOLD = 0.8;
    static constexpr double PRIORITY_EXPONENT = 0.5;

    static constexpr double ABSOLUTE_MINIMUM_BANK_LIMIT_DEG = 15.0;
};

/**
 * @brief Conflict Resolution Specification Manager
 *
 * Manages conflict resolution specifications for FEP multi-protection
 * scenarios per DO-178C DAL A, ARP4754A, and system safety assessment.
 *
 * This class replaces hardcoded conflict resolution values with:
 * 1. Mathematically specified adjustment formulas
 * 2. Formal authority blending specifications
 * 3. Multi-protection combination rules
 * 4. Certification evidence generation
 *
 * Per FR-FEP-05: "The system shall intervene when the aircraft
 * approaches or exceeds safe operating limits."
 *
 * Per FR-FEP-06: "The system shall override or limit autopilot
 * control inputs when detecting impending stall, overspeed, or
 * overbank conditions."
 *
 * Per FR-FEP-09: "The system shall provide graduated protection
 * response proportional to proximity to envelope limits."
 */
class ConflictResolutionSpecification {
public:
    /**
     * @brief Constructor
     * @param dal_level Certification level (default DAL A)
     */
    explicit ConflictResolutionSpecification(
        CertificationLevel dal_level = CertificationLevel::DAL_A);

    ~ConflictResolutionSpecification() = default;

    /**
     * @brief Initialize with default conflict resolution specifications
     * @return Status code
     */
    StatusCode initializeDefaultSpecifications();

    /**
     * @brief Register a bank angle adjustment specification
     * @param spec Adjustment specification
     * @return Status code
     */
    StatusCode registerAdjustmentSpecification(const BankAngleAdjustmentSpecification& spec);

    /**
     * @brief Get adjustment specification for conflict type
     * @param conflict_type Conflict type
     * @param severity Severity level
     * @return Optional specification if registered
     */
    std::optional<BankAngleAdjustmentSpecification> getAdjustmentSpecification(
        ConflictType conflict_type,
        ConflictSeverityLevel severity) const;

    /**
     * @brief Configure authority blending
     * @param config Blending configuration
     * @return Status code
     */
    StatusCode configureAuthorityBlending(const AuthorityBlendingConfiguration& config);

    /**
     * @brief Get current authority blending configuration
     * @return Authority blending configuration
     */
    AuthorityBlendingConfiguration getAuthorityBlendingConfiguration() const;

    /**
     * @brief Compute bank angle adjustment for conflict
     *
     * Mathematical specification:
     *   adjustment = base + (severity_factor * severity_weight)
     *              + (activation_factor * activation_level)
     *              - (margin_recovery * margin_to_limit)
     *
     * Bounded by [min_adjustment, max_adjustment]
     *
     * @param conflict_type Type of conflict
     * @param severity Severity level
     * @param activation_level Activation level (0.0 to 1.0)
     * @param margin_to_limit Margin to nearest limit
     * @return Computed adjustment in degrees
     */
    double computeAdjustment(
        ConflictType conflict_type,
        ConflictSeverityLevel severity,
        double activation_level,
        double margin_to_limit) const;

    /**
     * @brief Compute blended bank limit from multiple protections
     *
     * Combines protection limits according to configured blending
     * method and authority weights.
     *
     * @param protection_limits Map of protection ID to limit
     * @param activation_levels Map of protection ID to activation level
     * @param priorities Map of protection ID to priority (1 = highest)
     * @return Blended bank limit in degrees
     */
    double computeBlendedLimit(
        const std::map<std::string, double>& protection_limits,
        const std::map<std::string, double>& activation_levels,
        const std::map<std::string, int>& priorities) const;

    /**
     * @brief Resolve conflict and compute final adjustment
     * @param conflict_type Type of conflict
     * @param activation_levels Map of protection ID to activation level
     * @param protection_limits Map of protection ID to limit
     * @param priorities Map of protection ID to priority
     * @return Conflict resolution result
     */
    ConflictResolutionResult resolveConflict(
        ConflictType conflict_type,
        const std::map<std::string, double>& activation_levels,
        const std::map<std::string, double>& protection_limits,
        const std::map<std::string, int>& priorities);

    /**
     * @brief Classify conflict type from active protections
     * @param active_protections Set of active protection IDs
     * @param activation_levels Map of protection ID to activation level
     * @return Detected conflict type
     */
    ConflictType classifyConflict(
        const std::vector<std::string>& active_protections,
        const std::map<std::string, double>& activation_levels) const;

    /**
     * @brief Determine conflict severity
     * @param conflict_type Type of conflict
     * @param activation_levels Map of protection ID to activation level
     * @return Severity level
     */
    ConflictSeverityLevel determineSeverity(
        ConflictType conflict_type,
        const std::map<std::string, double>& activation_levels) const;

    /**
     * @brief Get resolution statistics
     * @return Resolution statistics for certification
     */
    ConflictResolutionStatistics getStatistics() const;

    /**
     * @brief Check if specifications meet certification criteria
     * @return True if compliant
     */
    bool meetsCertificationCriteria() const;

    /**
     * @brief Generate certification evidence report
     * @return Formatted certification report
     */
    std::string generateCertificationReport() const;

    /**
     * @brief Export specifications to file
     * @param filename Output filename
     * @param format Output format ("CSV", "JSON", "XML")
     * @return Status code
     */
    StatusCode exportSpecification(
        const std::string& filename,
        const std::string& format = "CSV") const;

    /**
     * @brief Reset statistics
     */
    void resetStatistics();

    /**
     * @brief Get pre-configured coffin corner adjustment specification
     * @return Coffin corner bank angle adjustment specification
     */
    static BankAngleAdjustmentSpecification getCoffinCornerSpecification();

    /**
     * @brief Get pre-configured high severity adjustment specification
     * @return High severity bank angle adjustment specification
     */
    static BankAngleAdjustmentSpecification getHighSeveritySpecification();

    /**
     * @brief Get pre-configured medium severity adjustment specification
     * @return Medium severity bank angle adjustment specification
     */
    static BankAngleAdjustmentSpecification getMediumSeveritySpecification();

    /**
     * @brief Get pre-configured low severity adjustment specification
     * @return Low severity bank angle adjustment specification
     */
    static BankAngleAdjustmentSpecification getLowSeveritySpecification();

    /**
     * @brief Get default authority blending configuration
     * @return Default blending configuration
     */
    static AuthorityBlendingConfiguration getDefaultBlendingConfiguration();

    /**
     * @brief Convert conflict type to string
     * @param type Conflict type
     * @return String representation
     */
    static std::string conflictTypeToString(ConflictType type);

    /**
     * @brief Convert severity level to string
     * @param severity Severity level
     * @return String representation
     */
    static std::string severityToString(ConflictSeverityLevel severity);

private:
    void updateStatistics(const ConflictResolutionResult& result);

    double computeAdjustmentUnlocked(
        ConflictType conflict_type,
        ConflictSeverityLevel severity,
        double activation_level,
        double margin_to_limit) const;

    bool meetsCertificationCriteriaUnlocked() const;
    std::string generateCertificationReportUnlocked() const;

    std::string generateSpecificationKey(
        ConflictType conflict_type,
        ConflictSeverityLevel severity) const;

    double computeMaxActivation(
        const std::map<std::string, double>& activation_levels) const;

    double computeAverageActivation(
        const std::map<std::string, double>& activation_levels) const;

    CertificationLevel dal_level_;

    std::map<std::string, BankAngleAdjustmentSpecification> adjustment_specifications_;
    AuthorityBlendingConfiguration blending_config_;

    ConflictResolutionStatistics statistics_;
    std::vector<ConflictResolutionResult> resolution_history_;

    mutable std::mutex mutex_;

    static constexpr size_t MAX_HISTORY_SIZE = 10000;
};

} // namespace ap

AP_REQUIREMENT_TRACE("FR-FEP-05",
    "Conflict resolution specification for multi protection intervention");
AP_REQUIREMENT_TRACE("FR-FEP-06",
    "Authority blending for stall, overspeed, overbank override");
AP_REQUIREMENT_TRACE("FR-FEP-09",
    "Graduated protection response with mathematically specified adjustments");
AP_REQUIREMENT_TRACE("SR-FEP-05",
    "Conflict resolution prevents false protection activations");
AP_REQUIREMENT_TRACE("DR-FEP-02",
    "Hysteresis overlap handling in conflict resolution");

#endif // FEP_CONFLICT_RESOLUTION_SPECIFICATION_H
