#ifndef FEP_HAZARD_MAPPER_H
#define FEP_HAZARD_MAPPER_H

#include "ap_types.h"
#include "flight_envelope_protection.h"
#include "hazard_analysis_mapper.h"
#include <string>
#include <vector>
#include <map>
#include <memory>
#include <mutex>
#include <chrono>

namespace ap {

/**
 * @brief Hazard categories from ARP4754A
 */
enum class HazardCategory {
    CATASTROPHIC,  // Failure may cause deaths
    HAZARDOUS,     // Failure may cause serious injuries
    MAJOR,         // Failure may cause passenger discomfort
    MINOR          // Failure may cause passenger inconvenience
};

/**
 * @brief Types of protective interventions
 */
enum class InterventionType {
    PITCH_UP_COMMAND,
    PITCH_DOWN_COMMAND,
    ROLL_COMMAND,
    THROTTLE_COMMAND,
    WARNING_ONLY,
    COMBINED
};

/**
 * @brief Protection types in FEP
 */
enum class ProtectionType {
    SPEED_PROTECTION,
    AOA_PROTECTION,
    BANK_PROTECTION,
    PITCH_PROTECTION,
    LOAD_PROTECTION,
    SYSTEM_MONITOR,
    GENERAL_ENVELOPE
};

/**
 * @brief Hazard definition structure
 */
struct HazardDefinition {
    std::string hazard_id;
    std::string description;
    HazardCategory category;
    std::vector<LimitType> associated_limits;
    std::string consequence;
};

/**
 * @brief Protective intervention details
 */
struct ProtectionIntervention {
    LimitType limit_type;
    InterventionType intervention_type;
    std::string intervention_description;
    std::string effectiveness_metric;
    bool protection_active = false;
};

/**
 * @brief Hazard to protection mapping
 */
struct ProtectionMapping {
    std::string hazard_id;
    std::string hazard_description;
    HazardCategory hazard_category;
    ProtectionType protection_type;
    std::vector<ProtectionIntervention> protective_interventions;
    std::string intervention_strategy;
    std::string verification_method;
};

/**
 * @brief Intervention effectiveness result
 */
struct InterventionResult {
    double effectiveness = 0.0;
    double response_time_ms = 0.0;
    double speed_margin = 0.0;
    double aoa_accuracy = 0.0;
    bool criteria_met = false;
};

/**
 * @brief FEP Hazard Analysis Mapper
 * 
 * Maps hazards to protective interventions in the Flight Envelope Protection system
 * according to DO-178C/ARP4754A requirements
 * 
 * DAL: A (catastrophic failure condition)
 */
class FEPHazardMapper {
public:
    /**
     * @brief Constructor
     * @param hazard_mapper System hazard analysis mapper
     * @param fep Flight envelope protection system
     */
    FEPHazardMapper(std::shared_ptr<autopilot::safety::HazardAnalysisMapper> hazard_mapper,
                    std::shared_ptr<FlightEnvelopeProtection> fep);
    
    /**
     * @brief Initialize the hazard mapper
     * @return Status code
     */
    StatusCode initialize();
    
    /**
     * @brief Get hazard mapping for a specific hazard
     * @param hazard_id Hazard identifier
     * @return Protection mapping
     */
    ProtectionMapping getHazardMapping(const std::string& hazard_id) const;
    
    /**
     * @brief Get all hazards associated with a limit type
     * @param limit Limit type
     * @return Vector of hazard IDs
     */
    std::vector<std::string> getHazardsForLimit(LimitType limit) const;
    
    /**
     * @brief Validation result structure
     */
    struct ValidationResult {
        bool is_complete = false;
        bool meets_dal_a = false;
        size_t total_hazards = 0;
        size_t mapped_hazards = 0;
        double coverage_percentage = 0.0;
        std::vector<std::string> missing_mappings;
        std::vector<std::string> incomplete_interventions;
        std::vector<int> unmapped_protections;
    };
    
    /**
     * @brief Validate mapping completeness
     * @return Validation result
     */
    ValidationResult validateMappingCompleteness();
    
    /**
     * @brief Verify intervention effectiveness for a hazard
     * @param hazard_id Hazard identifier
     * @param result Intervention result data
     * @return true if intervention was effective
     */
    bool verifyInterventionEffectiveness(
        const std::string& hazard_id,
        const InterventionResult& result);
    
    /**
     * @brief Generate hazard mapping report
     * @param filepath Path for report file
     * @return true if successful
     */
    bool generateHazardMappingReport(const std::string& filepath);
    
    /**
     * @brief Check if mapper is DAL-A certified
     * @return true if certified
     */
    bool isDALACertified() const { return dal_a_certified_; }
    
    /**
     * @brief Get unmapped hazards
     * @return Vector of unmapped hazard IDs
     */
    std::vector<std::string> getUnmappedHazards() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return unmapped_hazards_;
    }

private:
    /**
     * @brief Intervention record for history tracking
     */
    struct InterventionRecord {
        std::chrono::steady_clock::time_point timestamp;
        std::string hazard_id;
        bool intervention_successful;
        double performance_metric;
    };
    
    /**
     * @brief Initialize hazard definitions
     */
    void initializeHazardDefinitions();
    
    /**
     * @brief Perform hazard to protection mapping
     */
    StatusCode performHazardMapping();
    
    /**
     * @brief Determine protection type from limits
     */
    ProtectionType determineProtectionType(const std::vector<LimitType>& limits);
    
    /**
     * @brief Create intervention strategy description
     */
    std::string createInterventionStrategy(
        const std::vector<ProtectionIntervention>& interventions);
    
    /**
     * @brief Define verification method for hazard
     */
    std::string defineVerificationMethod(const HazardDefinition& hazard);
    
    /**
     * @brief Convert enum to string helpers
     */
    std::string hazardCategoryToString(HazardCategory category);
    std::string protectionTypeToString(ProtectionType type);
    std::string interventionTypeToString(InterventionType type);
    std::string limitTypeToString(LimitType type);
    
    /**
     * @brief Get current timestamp as string
     */
    std::string getCurrentTimestamp();
    
    std::shared_ptr<autopilot::safety::HazardAnalysisMapper> hazard_mapper_;
    std::shared_ptr<FlightEnvelopeProtection> fep_;
    
    mutable std::mutex mutex_;
    std::vector<HazardDefinition> hazard_definitions_;
    std::map<std::string, ProtectionMapping> hazard_to_protection_mappings_;
    std::map<LimitType, std::vector<std::string>> protection_to_hazard_mappings_;
    std::vector<std::string> unmapped_hazards_;
    std::vector<InterventionRecord> intervention_history_;
    
    bool mapping_complete_;
    bool dal_a_certified_;
};

} // namespace ap

#endif // FEP_HAZARD_MAPPER_H