#ifndef FEP_ARP4754A_MAPPING_H
#define FEP_ARP4754A_MAPPING_H

#include "ap_types.h"
#include "system_safety_assessment.h"
#include "hazard_analysis_mapper.h"
#include "fep_hazard_mapper.h"
#include <string>
#include <vector>
#include <map>
#include <memory>
#include <chrono>

namespace ap {

/**
 * @brief ARP4754A compliance data for FEP hazards
 */
struct ARP4754AComplianceData {
    std::string hazard_id;
    std::string arp4754a_section;                    // Applicable ARP4754A section
    safety::FailureConditionCategory failure_category; // ARP4754A failure category
    std::string failure_condition_id;               // FHA failure condition ID
    double probability_requirement;                  // Required probability per flight hour
    certification::DesignAssuranceLevel dal_level;   // Allocated DAL
    std::vector<std::string> ssa_references;        // System Safety Assessment refs
    std::vector<std::string> pssa_references;       // Preliminary SSA refs
    std::vector<std::string> cca_references;        // Common Cause Analysis refs
    bool compliance_verified = false;
    std::string verification_evidence;
};

/**
 * @brief FEP protection effectiveness metrics for ARP4754A
 */
struct ProtectionEffectivenessMetrics {
    std::string hazard_id;
    double mitigation_effectiveness = 0.0;    // Percentage of hazard mitigated
    double response_time_ms = 0.0;           // Time to activate protection
    double residual_risk_probability = 0.0;   // Remaining risk after protection
    bool meets_arp4754a_requirements = false;
    std::chrono::steady_clock::time_point last_verified;
};

/**
 * @brief System integration mapping for FEP
 */
struct SystemIntegrationMapping {
    std::string fep_hazard_id;
    std::vector<std::string> affected_systems;       // Aircraft systems affected
    std::vector<std::string> interface_hazards;      // Hazards at interfaces
    std::vector<std::string> integration_requirements; // ARP4754A integration reqs
    std::string integration_verification_method;
    bool integration_verified = false;
};

/**
 * @brief FEP ARP4754A Hazard Analysis Mapping
 *
 * Enhanced mapping between FEP hazards and ARP4754A system-level
 * hazard analysis requirements, providing full traceability
 *
 * DAL: A (catastrophic failure condition)
 */
class FEP_ARP4754A_Mapping {
public:
    /**
     * @brief Constructor
     * @param fep_mapper FEP hazard mapper
     * @param system_mapper System-level hazard mapper
     * @param ssa System safety assessment
     */
    FEP_ARP4754A_Mapping(
        std::shared_ptr<FEPHazardMapper> fep_mapper,
        std::shared_ptr<autopilot::safety::HazardAnalysisMapper> system_mapper,
        std::shared_ptr<safety::SystemSafetyAssessment> ssa);

    /**
     * @brief Initialize ARP4754A mapping
     * @return Status code
     */
    StatusCode initialize();

    /**
     * @brief Map FEP hazard to ARP4754A requirements
     * @param fep_hazard_id FEP hazard identifier
     * @param compliance_data ARP4754A compliance information
     * @return true if mapping successful
     */
    bool mapToARP4754A(const std::string& fep_hazard_id,
                       const ARP4754AComplianceData& compliance_data);

    /**
     * @brief Get ARP4754A compliance data for a hazard
     * @param fep_hazard_id FEP hazard identifier
     * @return Compliance data
     */
    ARP4754AComplianceData getComplianceData(const std::string& fep_hazard_id) const;

    /**
     * @brief Update protection effectiveness metrics
     * @param metrics Protection effectiveness data
     * @return true if update successful
     */
    bool updateEffectivenessMetrics(const ProtectionEffectivenessMetrics& metrics);

    /**
     * @brief Map system integration requirements
     * @param mapping System integration mapping data
     * @return true if mapping successful
     */
    bool mapSystemIntegration(const SystemIntegrationMapping& mapping);

    /**
     * @brief Validation result structure
     */
    struct ValidationResult {
        bool complete_mapping = false;
        bool arp4754a_compliant = false;
        size_t total_fep_hazards = 0;
        size_t mapped_to_arp4754a = 0;
        size_t verified_mitigations = 0;
        std::vector<std::string> missing_arp4754a_mappings;
        std::vector<std::string> incomplete_ssa_references;
        std::vector<std::string> unverified_integrations;
        double overall_compliance_percentage = 0.0;
    };

    /**
     * @brief Validate ARP4754A mapping completeness
     * @return Validation result
     */
    ValidationResult validateARP4754AMapping();

    /**
     * @brief Perform system-level hazard integration
     * @return true if integration successful
     */
    bool performSystemLevelIntegration();

    /**
     * @brief Generate ARP4754A compliance report
     * @param filepath Path for report file
     * @return true if successful
     */
    bool generateARP4754AComplianceReport(const std::string& filepath);

    /**
     * @brief Generate system integration report
     * @param filepath Path for report file
     * @return true if successful
     */
    bool generateSystemIntegrationReport(const std::string& filepath);

    /**
     * @brief Check if fully ARP4754A compliant
     * @return true if compliant
     */
    bool isARP4754ACompliant() const { return arp4754a_compliant_; }

    /**
     * @brief Get unmapped hazards
     * @return Vector of unmapped FEP hazard IDs
     */
    std::vector<std::string> getUnmappedHazards() const;

private:
    /**
     * @brief Create default ARP4754A mappings
     */
    void createDefaultMappings();

    /**
     * @brief Map FEP hazard category to ARP4754A category
     */
    safety::FailureConditionCategory mapToARP4754ACategory(HazardCategory fep_category);

    /**
     * @brief Determine DAL level from failure category
     */
    certification::DesignAssuranceLevel determineDalLevel(
        safety::FailureConditionCategory category);

    /**
     * @brief Create system-level hazard from FEP hazard
     */
    bool createSystemHazard(const std::string& fep_hazard_id,
                           const ARP4754AComplianceData& compliance);

    /**
     * @brief Verify hazard mitigation effectiveness
     */
    bool verifyMitigationEffectiveness(const std::string& hazard_id);

    /**
     * @brief Check interface hazard propagation
     */
    std::vector<std::string> checkInterfaceHazards(const std::string& hazard_id);

    /**
     * @brief Get current timestamp string
     */
    std::string getCurrentTimestamp() const;

    std::shared_ptr<FEPHazardMapper> fep_mapper_;
    std::shared_ptr<autopilot::safety::HazardAnalysisMapper> system_mapper_;
    std::shared_ptr<safety::SystemSafetyAssessment> ssa_;

    std::map<std::string, ARP4754AComplianceData> arp4754a_mappings_;
    std::map<std::string, ProtectionEffectivenessMetrics> effectiveness_metrics_;
    std::map<std::string, SystemIntegrationMapping> system_integrations_;

    bool mapping_initialized_;
    bool arp4754a_compliant_;
    bool system_integration_complete_;
};

} // namespace ap

#endif // FEP_ARP4754A_MAPPING_H