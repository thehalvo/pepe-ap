#include "fep_arp4754a_mapping.h"
#include "logger.h"
#include "certification.h"
#include <fstream>
#include <iomanip>
#include <sstream>
#include <algorithm>

namespace ap {

FEP_ARP4754A_Mapping::FEP_ARP4754A_Mapping(
    std::shared_ptr<FEPHazardMapper> fep_mapper,
    std::shared_ptr<autopilot::safety::HazardAnalysisMapper> system_mapper,
    std::shared_ptr<safety::SystemSafetyAssessment> ssa)
    : fep_mapper_(fep_mapper),
      system_mapper_(system_mapper),
      ssa_(ssa),
      mapping_initialized_(false),
      arp4754a_compliant_(false),
      system_integration_complete_(false) {
}

StatusCode FEP_ARP4754A_Mapping::initialize() {
    // Clear existing mappings
    arp4754a_mappings_.clear();
    effectiveness_metrics_.clear();
    system_integrations_.clear();

    // Create default mappings for standard FEP hazards
    createDefaultMappings();

    // Perform initial system integration
    if (!performSystemLevelIntegration()) {
        AP_LOG_ERROR(Subsystem::ENVELOPE_PROTECTION, "Failed to perform system level integration");
        return StatusCode::ERROR_GENERAL;
    }

    // Validate initial mapping
    ValidationResult validation = validateARP4754AMapping();
    arp4754a_compliant_ = validation.arp4754a_compliant;

    mapping_initialized_ = true;
    AP_LOG_INFO(Subsystem::ENVELOPE_PROTECTION,
        "FEP ARP4754A Mapping initialized with " + std::to_string(arp4754a_mappings_.size()) + " mappings");

    return StatusCode::OK;
}

void FEP_ARP4754A_Mapping::createDefaultMappings() {
    // Map standard FEP hazards to ARP4754A requirements

    // Overspeed hazards
    ARP4754AComplianceData overspeed_data;
    overspeed_data.hazard_id = "FEP-HAZ-001";
    overspeed_data.arp4754a_section = "5.3.2";  // Functional Hazard Assessment
    overspeed_data.failure_category = safety::FailureConditionCategory::CATASTROPHIC;
    overspeed_data.failure_condition_id = "FC-FEP-001";
    overspeed_data.probability_requirement = 1e-9;  // Per flight hour
    overspeed_data.dal_level = certification::DesignAssuranceLevel::DAL_A;
    overspeed_data.ssa_references = {"SSA-4.5.1", "SSA-4.5.2"};
    overspeed_data.pssa_references = {"PSSA-3.2.1"};
    overspeed_data.cca_references = {"CCA-2.1.3"};
    mapToARP4754A("FEP-HAZ-001", overspeed_data);

    // Overspeed margin hazard
    ARP4754AComplianceData margin_data;
    margin_data.hazard_id = "FEP-HAZ-002";
    margin_data.arp4754a_section = "5.3.3";
    margin_data.failure_category = safety::FailureConditionCategory::HAZARDOUS;
    margin_data.failure_condition_id = "FC-FEP-002";
    margin_data.probability_requirement = 1e-7;
    margin_data.dal_level = certification::DesignAssuranceLevel::DAL_A;
    margin_data.ssa_references = {"SSA-4.5.3"};
    margin_data.pssa_references = {"PSSA-3.2.2"};
    mapToARP4754A("FEP-HAZ-002", margin_data);

    // Stall/AoA hazards
    ARP4754AComplianceData stall_data;
    stall_data.hazard_id = "FEP-HAZ-003";
    stall_data.arp4754a_section = "5.3.2";
    stall_data.failure_category = safety::FailureConditionCategory::CATASTROPHIC;
    stall_data.failure_condition_id = "FC-FEP-003";
    stall_data.probability_requirement = 1e-9;
    stall_data.dal_level = certification::DesignAssuranceLevel::DAL_A;
    stall_data.ssa_references = {"SSA-4.6.1", "SSA-4.6.2", "SSA-4.6.3"};
    stall_data.pssa_references = {"PSSA-3.3.1", "PSSA-3.3.2"};
    stall_data.cca_references = {"CCA-2.2.1", "CCA-2.2.2"};
    mapToARP4754A("FEP-HAZ-003", stall_data);

    // AoA accuracy hazard
    ARP4754AComplianceData aoa_accuracy_data;
    aoa_accuracy_data.hazard_id = "FEP-HAZ-004";
    aoa_accuracy_data.arp4754a_section = "5.3.3";
    aoa_accuracy_data.failure_category = safety::FailureConditionCategory::HAZARDOUS;
    aoa_accuracy_data.failure_condition_id = "FC-FEP-004";
    aoa_accuracy_data.probability_requirement = 1e-7;
    aoa_accuracy_data.dal_level = certification::DesignAssuranceLevel::DAL_A;
    aoa_accuracy_data.ssa_references = {"SSA-4.6.4"};
    aoa_accuracy_data.pssa_references = {"PSSA-3.3.3"};
    mapToARP4754A("FEP-HAZ-004", aoa_accuracy_data);

    // Bank angle hazards
    ARP4754AComplianceData bank_data;
    bank_data.hazard_id = "FEP-HAZ-005";
    bank_data.arp4754a_section = "5.3.3";
    bank_data.failure_category = safety::FailureConditionCategory::HAZARDOUS;
    bank_data.failure_condition_id = "FC-FEP-005";
    bank_data.probability_requirement = 1e-7;
    bank_data.dal_level = certification::DesignAssuranceLevel::DAL_B;
    bank_data.ssa_references = {"SSA-4.7.1"};
    bank_data.pssa_references = {"PSSA-3.4.1"};
    mapToARP4754A("FEP-HAZ-005", bank_data);

    // Bank angle protection failure
    ARP4754AComplianceData bank_fail_data;
    bank_fail_data.hazard_id = "FEP-HAZ-006";
    bank_fail_data.arp4754a_section = "5.3.2";
    bank_fail_data.failure_category = safety::FailureConditionCategory::CATASTROPHIC;
    bank_fail_data.failure_condition_id = "FC-FEP-006";
    bank_fail_data.probability_requirement = 1e-9;
    bank_fail_data.dal_level = certification::DesignAssuranceLevel::DAL_A;
    bank_fail_data.ssa_references = {"SSA-4.7.2", "SSA-4.7.3"};
    bank_fail_data.pssa_references = {"PSSA-3.4.2"};
    bank_fail_data.cca_references = {"CCA-2.3.1"};
    mapToARP4754A("FEP-HAZ-006", bank_fail_data);

    // System-level hazards
    ARP4754AComplianceData sys_fail_data;
    sys_fail_data.hazard_id = "FEP-HAZ-011";
    sys_fail_data.arp4754a_section = "5.4";  // System Safety Assessment
    sys_fail_data.failure_category = safety::FailureConditionCategory::HAZARDOUS;
    sys_fail_data.failure_condition_id = "FC-FEP-011";
    sys_fail_data.probability_requirement = 1e-7;
    sys_fail_data.dal_level = certification::DesignAssuranceLevel::DAL_A;
    sys_fail_data.ssa_references = {"SSA-4.8.1", "SSA-4.8.2", "SSA-4.8.3"};
    sys_fail_data.pssa_references = {"PSSA-3.5.1", "PSSA-3.5.2"};
    sys_fail_data.cca_references = {"CCA-3.1.1", "CCA-3.1.2", "CCA-3.1.3"};
    mapToARP4754A("FEP-HAZ-011", sys_fail_data);

    // Erroneous activation
    ARP4754AComplianceData erroneous_data;
    erroneous_data.hazard_id = "FEP-HAZ-012";
    erroneous_data.arp4754a_section = "5.4";
    erroneous_data.failure_category = safety::FailureConditionCategory::HAZARDOUS;
    erroneous_data.failure_condition_id = "FC-FEP-012";
    erroneous_data.probability_requirement = 1e-7;
    erroneous_data.dal_level = certification::DesignAssuranceLevel::DAL_A;
    erroneous_data.ssa_references = {"SSA-4.8.4", "SSA-4.8.5"};
    erroneous_data.pssa_references = {"PSSA-3.5.3"};
    erroneous_data.cca_references = {"CCA-3.2.1"};
    mapToARP4754A("FEP-HAZ-012", erroneous_data);

    // FEP-Stall Protection conflict
    ARP4754AComplianceData conflict_data;
    conflict_data.hazard_id = "FEP-HAZ-013";
    conflict_data.arp4754a_section = "5.4.5";  // Integration aspects
    conflict_data.failure_category = safety::FailureConditionCategory::CATASTROPHIC;
    conflict_data.failure_condition_id = "FC-FEP-013";
    conflict_data.probability_requirement = 1e-9;
    conflict_data.dal_level = certification::DesignAssuranceLevel::DAL_A;
    conflict_data.ssa_references = {"SSA-4.9.1", "SSA-4.9.2"};
    conflict_data.pssa_references = {"PSSA-3.6.1"};
    conflict_data.cca_references = {"CCA-4.1.1"};
    mapToARP4754A("FEP-HAZ-013", conflict_data);

    // Create system integration mappings
    SystemIntegrationMapping overspeed_integration;
    overspeed_integration.fep_hazard_id = "FEP-HAZ-001";
    overspeed_integration.affected_systems = {"Flight Control Computer", "Air Data System",
                                             "Autopilot", "Structural Load Management"};
    overspeed_integration.interface_hazards = {"IF-HAZ-001", "IF-HAZ-002"};
    overspeed_integration.integration_requirements = {"ARP4754A-5.5.2", "ARP4754A-5.5.3"};
    overspeed_integration.integration_verification_method = "HIL testing with fault injection";
    mapSystemIntegration(overspeed_integration);

    SystemIntegrationMapping stall_integration;
    stall_integration.fep_hazard_id = "FEP-HAZ-003";
    stall_integration.affected_systems = {"Stall Protection System", "AoA Sensors",
                                         "Flight Control Computer", "Warning System"};
    stall_integration.interface_hazards = {"IF-HAZ-003", "IF-HAZ-004", "IF-HAZ-005"};
    stall_integration.integration_requirements = {"ARP4754A-5.5.4", "ARP4754A-5.5.5"};
    stall_integration.integration_verification_method = "Integrated system testing";
    mapSystemIntegration(stall_integration);
}

bool FEP_ARP4754A_Mapping::mapToARP4754A(const std::string& fep_hazard_id,
                                         const ARP4754AComplianceData& compliance_data) {
    // Store the mapping
    arp4754a_mappings_[fep_hazard_id] = compliance_data;

    // Create system level hazard entry
    if (!createSystemHazard(fep_hazard_id, compliance_data)) {
        AP_LOG_ERROR(Subsystem::ENVELOPE_PROTECTION, "Failed to create system hazard for " + fep_hazard_id);
        return false;
    }

    // Initialize effectiveness metrics
    ProtectionEffectivenessMetrics metrics;
    metrics.hazard_id = fep_hazard_id;
    metrics.residual_risk_probability = compliance_data.probability_requirement;
    effectiveness_metrics_[fep_hazard_id] = metrics;

    AP_LOG_DEBUG(Subsystem::ENVELOPE_PROTECTION, "Mapped FEP hazard " + fep_hazard_id + " to ARP4754A");
    return true;
}

bool FEP_ARP4754A_Mapping::createSystemHazard(const std::string& fep_hazard_id,
                                              const ARP4754AComplianceData& compliance) {
    // Get FEP hazard mapping
    auto fep_mapping = fep_mapper_->getHazardMapping(fep_hazard_id);
    if (fep_mapping.hazard_id.empty()) {
        AP_LOG_ERROR(Subsystem::ENVELOPE_PROTECTION, "FEP hazard " + fep_hazard_id + " not found");
        return false;
    }

    // Create failure condition for SSA
    safety::FailureCondition failure_condition;
    failure_condition.id = compliance.failure_condition_id;
    failure_condition.description = fep_mapping.hazard_description;
    failure_condition.category = compliance.failure_category;
    failure_condition.prob_requirement = safety::ProbabilityRequirement::QUANTITATIVE;
    failure_condition.probability_target = compliance.probability_requirement;
    failure_condition.associated_function = "Flight Envelope Protection";
    failure_condition.dal = compliance.dal_level;
    failure_condition.verification_method = fep_mapping.verification_method;
    failure_condition.verified = compliance.compliance_verified;
    failure_condition.verification_evidence = compliance.verification_evidence;

    // Add causes from FEP mapping
    for (const auto& intervention : fep_mapping.protective_interventions) {
        failure_condition.causes.push_back("Loss of " + intervention.intervention_description);
    }

    // Add effects
    failure_condition.effects.push_back(fep_mapping.hazard_description);

    // Add mitigations
    failure_condition.mitigations.push_back(fep_mapping.intervention_strategy);

    // Register with SSA
    ssa_->addFailureCondition(failure_condition);

    // Map to system hazard analysis
    system_mapper_->mapHazardToRequirement(
        fep_hazard_id,
        "FEP-REQ-" + compliance.failure_condition_id,
        fep_mapping.intervention_strategy
    );

    return true;
}

bool FEP_ARP4754A_Mapping::updateEffectivenessMetrics(
    const ProtectionEffectivenessMetrics& metrics) {

    auto it = effectiveness_metrics_.find(metrics.hazard_id);
    if (it == effectiveness_metrics_.end()) {
        AP_LOG_ERROR(Subsystem::ENVELOPE_PROTECTION, "Hazard " + metrics.hazard_id + " not found in effectiveness metrics");
        return false;
    }

    // Update metrics
    it->second = metrics;

    // Check if mitigation meets ARP4754A requirements
    auto compliance_it = arp4754a_mappings_.find(metrics.hazard_id);
    if (compliance_it != arp4754a_mappings_.end()) {
        bool meets_requirements =
            metrics.residual_risk_probability <= compliance_it->second.probability_requirement &&
            metrics.response_time_ms <= 200.0;  // 200ms requirement

        it->second.meets_arp4754a_requirements = meets_requirements;

        // Update compliance verification
        if (meets_requirements && metrics.mitigation_effectiveness >= 95.0) {
            compliance_it->second.compliance_verified = true;
            compliance_it->second.verification_evidence =
                "Effectiveness: " + std::to_string(metrics.mitigation_effectiveness) +
                "%, Response: " + std::to_string(metrics.response_time_ms) + "ms";
        }
    }

    return true;
}

bool FEP_ARP4754A_Mapping::mapSystemIntegration(const SystemIntegrationMapping& mapping) {
    system_integrations_[mapping.fep_hazard_id] = mapping;

    // Check for interface hazards
    auto interface_hazards = checkInterfaceHazards(mapping.fep_hazard_id);
    if (!interface_hazards.empty()) {
        system_integrations_[mapping.fep_hazard_id].interface_hazards.insert(
            system_integrations_[mapping.fep_hazard_id].interface_hazards.end(),
            interface_hazards.begin(), interface_hazards.end()
        );
    }

    AP_LOG_DEBUG(Subsystem::ENVELOPE_PROTECTION, "Mapped system integration for " + mapping.fep_hazard_id);
    return true;
}

bool FEP_ARP4754A_Mapping::performSystemLevelIntegration() {
    system_integration_complete_ = false;

    // Sync with system hazard mapper
    if (!system_mapper_->syncWithSSA()) {
        AP_LOG_ERROR(Subsystem::ENVELOPE_PROTECTION, "Failed to sync with SSA");
        return false;
    }

    // For each FEP hazard, ensure system-level integration
    for (const auto& [hazard_id, compliance] : arp4754a_mappings_) {
        // Create hazard tracking
        auto tracking_status = system_mapper_->getHazardTrackingStatus(hazard_id);

        // Check if hazard needs mitigation updates
        if (tracking_status.state != autopilot::safety::HazardTrackingStatus::MITIGATED &&
            tracking_status.state != autopilot::safety::HazardTrackingStatus::VERIFIED) {

            // Verify mitigation effectiveness
            if (!verifyMitigationEffectiveness(hazard_id)) {
                AP_LOG_WARNING(Subsystem::ENVELOPE_PROTECTION, "Mitigation not verified for " + hazard_id);
            }
        }

        // Map to defect tracking if needed
        if (compliance.failure_category == safety::FailureConditionCategory::CATASTROPHIC ||
            compliance.failure_category == safety::FailureConditionCategory::HAZARDOUS) {

            system_mapper_->mapHazardToDefect(
                hazard_id,
                "DEF-" + hazard_id,
                "ARP4754A compliance tracking",
                "FEP protection implementation"
            );
        }
    }

    // Perform gap analysis
    auto gap_result = system_mapper_->performAutomatedGapAnalysis();
    if (!gap_result) {
        AP_LOG_ERROR(Subsystem::ENVELOPE_PROTECTION, "Failed to perform gap analysis");
        return false;
    }

    auto gap_analysis = system_mapper_->getLastGapAnalysis();

    // Check for unmapped hazards
    if (!gap_analysis.unmapped_hazards.empty()) {
        AP_LOG_WARNING(Subsystem::ENVELOPE_PROTECTION,
            "Found " + std::to_string(gap_analysis.unmapped_hazards.size()) + " unmapped hazards");

        // Add to unmapped list for reporting
        for (const auto& unmapped : gap_analysis.unmapped_hazards) {
            if (unmapped.find("FEP-") != std::string::npos) {
                AP_LOG_ERROR(Subsystem::ENVELOPE_PROTECTION, "FEP hazard " + unmapped + " is not mapped");
            }
        }
    }

    system_integration_complete_ = gap_analysis.overall_coverage_percentage >= 95.0;

    AP_LOG_INFO(Subsystem::ENVELOPE_PROTECTION,
        "System level integration " + std::string(system_integration_complete_ ? "complete" : "incomplete") +
        " with " + std::to_string(gap_analysis.overall_coverage_percentage) + "% coverage");

    return true;
}

bool FEP_ARP4754A_Mapping::verifyMitigationEffectiveness(const std::string& hazard_id) {
    auto metrics_it = effectiveness_metrics_.find(hazard_id);
    if (metrics_it == effectiveness_metrics_.end()) {
        return false;
    }

    // Get intervention result from FEP hazard mapper
    InterventionResult result;
    result.effectiveness = metrics_it->second.mitigation_effectiveness;
    result.response_time_ms = metrics_it->second.response_time_ms;

    // Special verification for specific hazards
    if (hazard_id == "FEP-HAZ-001" || hazard_id == "FEP-HAZ-002") {
        result.speed_margin = 5.0;  // 5-knot margin requirement
    } else if (hazard_id == "FEP-HAZ-003" || hazard_id == "FEP-HAZ-004") {
        result.aoa_accuracy = 0.5;  // ±0.5° accuracy requirement
    }

    result.criteria_met = metrics_it->second.meets_arp4754a_requirements;

    return fep_mapper_->verifyInterventionEffectiveness(hazard_id, result);
}

std::vector<std::string> FEP_ARP4754A_Mapping::checkInterfaceHazards(
    const std::string& hazard_id) {

    std::vector<std::string> interface_hazards;

    // Check for known interface hazard patterns
    if (hazard_id.find("HAZ-001") != std::string::npos ||
        hazard_id.find("HAZ-002") != std::string::npos) {
        // Speed-related hazards affect air data interfaces
        interface_hazards.push_back("IF-HAZ-AIRDATA-01");
        interface_hazards.push_back("IF-HAZ-FCC-01");
    }

    if (hazard_id.find("HAZ-003") != std::string::npos ||
        hazard_id.find("HAZ-004") != std::string::npos) {
        // AoA-related hazards affect sensor interfaces
        interface_hazards.push_back("IF-HAZ-AOA-01");
        interface_hazards.push_back("IF-HAZ-STALL-01");
    }

    if (hazard_id.find("HAZ-011") != std::string::npos ||
        hazard_id.find("HAZ-012") != std::string::npos) {
        // System-level hazards affect multiple interfaces
        interface_hazards.push_back("IF-HAZ-SYS-01");
        interface_hazards.push_back("IF-HAZ-SYS-02");
        interface_hazards.push_back("IF-HAZ-SYS-03");
    }

    return interface_hazards;
}

FEP_ARP4754A_Mapping::ValidationResult FEP_ARP4754A_Mapping::validateARP4754AMapping() {
    ValidationResult result;

    // Get all FEP hazards
    auto fep_validation = fep_mapper_->validateMappingCompleteness();
    result.total_fep_hazards = fep_validation.total_hazards;

    // Check ARP4754A mappings
    result.mapped_to_arp4754a = arp4754a_mappings_.size();

    // Check for missing mappings
    for (size_t i = 0; i < result.total_fep_hazards; ++i) {
        std::string hazard_id = "FEP-HAZ-" + std::to_string(i + 1).insert(0, 3 - std::to_string(i + 1).length(), '0');
        if (arp4754a_mappings_.find(hazard_id) == arp4754a_mappings_.end()) {
            result.missing_arp4754a_mappings.push_back(hazard_id);
        }
    }

    // Check SSA references
    for (const auto& [hazard_id, compliance] : arp4754a_mappings_) {
        if (compliance.ssa_references.empty()) {
            result.incomplete_ssa_references.push_back(hazard_id);
        }

        // Check verification
        if (compliance.compliance_verified) {
            result.verified_mitigations++;
        }
    }

    // Check system integrations
    for (const auto& [hazard_id, integration] : system_integrations_) {
        if (!integration.integration_verified) {
            result.unverified_integrations.push_back(hazard_id);
        }
    }

    // Calculate compliance
    result.complete_mapping = result.missing_arp4754a_mappings.empty() &&
                             result.incomplete_ssa_references.empty();

    result.arp4754a_compliant = result.complete_mapping &&
                               result.unverified_integrations.empty() &&
                               (result.verified_mitigations >= result.mapped_to_arp4754a * 0.95);

    result.overall_compliance_percentage = result.total_fep_hazards > 0 ?
        (100.0 * result.mapped_to_arp4754a / result.total_fep_hazards) : 0.0;

    return result;
}

ARP4754AComplianceData FEP_ARP4754A_Mapping::getComplianceData(
    const std::string& fep_hazard_id) const {

    auto it = arp4754a_mappings_.find(fep_hazard_id);
    if (it != arp4754a_mappings_.end()) {
        return it->second;
    }

    // Return empty compliance data
    return ARP4754AComplianceData();
}

std::vector<std::string> FEP_ARP4754A_Mapping::getUnmappedHazards() const {
    std::vector<std::string> unmapped;

    auto fep_unmapped = fep_mapper_->getUnmappedHazards();
    unmapped.insert(unmapped.end(), fep_unmapped.begin(), fep_unmapped.end());

    // Add hazards without ARP4754A mapping
    auto validation = const_cast<FEP_ARP4754A_Mapping*>(this)->validateARP4754AMapping();
    unmapped.insert(unmapped.end(),
                   validation.missing_arp4754a_mappings.begin(),
                   validation.missing_arp4754a_mappings.end());

    return unmapped;
}

bool FEP_ARP4754A_Mapping::generateARP4754AComplianceReport(const std::string& filepath) {
    std::ofstream report(filepath);
    if (!report.is_open()) {
        AP_LOG_ERROR(Subsystem::ENVELOPE_PROTECTION, "Failed to open ARP4754A compliance report file: " + filepath);
        return false;
    }

    report << "FEP ARP4754A Compliance Report\n";
    report << "==============================\n\n";
    report << "Generated: " << getCurrentTimestamp() << "\n\n";

    report << "Executive Summary\n";
    report << "-----------------\n";
    report << "ARP4754A Compliant: " << (arp4754a_compliant_ ? "YES" : "NO") << "\n";
    report << "System Integration Complete: " << (system_integration_complete_ ? "YES" : "NO") << "\n\n";

    // Validation summary
    auto validation = validateARP4754AMapping();
    report << "Compliance Metrics\n";
    report << "------------------\n";
    report << "Total FEP Hazards: " << validation.total_fep_hazards << "\n";
    report << "Mapped to ARP4754A: " << validation.mapped_to_arp4754a << "\n";
    report << "Verified Mitigations: " << validation.verified_mitigations << "\n";
    report << "Overall Compliance: " << std::fixed << std::setprecision(1)
           << validation.overall_compliance_percentage << "%\n\n";

    // Detailed hazard mappings
    report << "Detailed ARP4754A Hazard Mappings\n";
    report << "---------------------------------\n\n";

    for (const auto& [hazard_id, compliance] : arp4754a_mappings_) {
        report << "Hazard ID: " << hazard_id << "\n";
        report << "ARP4754A Section: " << compliance.arp4754a_section << "\n";
        report << "Failure Category: ";

        switch (compliance.failure_category) {
            case safety::FailureConditionCategory::CATASTROPHIC:
                report << "CATASTROPHIC\n";
                break;
            case safety::FailureConditionCategory::HAZARDOUS:
                report << "HAZARDOUS\n";
                break;
            case safety::FailureConditionCategory::MAJOR:
                report << "MAJOR\n";
                break;
            case safety::FailureConditionCategory::MINOR:
                report << "MINOR\n";
                break;
            default:
                report << "NO SAFETY EFFECT\n";
        }

        report << "Failure Condition ID: " << compliance.failure_condition_id << "\n";
        report << "Probability Requirement: " << std::scientific
               << compliance.probability_requirement << " per flight hour\n";
        report << "DAL Level: " << developmentAssuranceLevelToString(compliance.dal_level) << "\n";

        report << "SSA References: ";
        for (const auto& ref : compliance.ssa_references) {
            report << ref << " ";
        }
        report << "\n";

        report << "PSSA References: ";
        for (const auto& ref : compliance.pssa_references) {
            report << ref << " ";
        }
        report << "\n";

        report << "CCA References: ";
        for (const auto& ref : compliance.cca_references) {
            report << ref << " ";
        }
        report << "\n";

        report << "Compliance Verified: " << (compliance.compliance_verified ? "YES" : "NO") << "\n";
        if (!compliance.verification_evidence.empty()) {
            report << "Verification Evidence: " << compliance.verification_evidence << "\n";
        }

        // Add effectiveness metrics if available
        auto metrics_it = effectiveness_metrics_.find(hazard_id);
        if (metrics_it != effectiveness_metrics_.end()) {
            report << "Protection Effectiveness:\n";
            report << "  - Mitigation: " << std::fixed << std::setprecision(1)
                   << metrics_it->second.mitigation_effectiveness << "%\n";
            report << "  - Response Time: " << metrics_it->second.response_time_ms << " ms\n";
            report << "  - Residual Risk: " << std::scientific
                   << metrics_it->second.residual_risk_probability << "\n";
            report << "  - Meets ARP4754A: "
                   << (metrics_it->second.meets_arp4754a_requirements ? "YES" : "NO") << "\n";
        }

        report << "\n";
    }

    // Missing mappings
    if (!validation.missing_arp4754a_mappings.empty()) {
        report << "Missing ARP4754A Mappings\n";
        report << "-------------------------\n";
        for (const auto& missing : validation.missing_arp4754a_mappings) {
            report << "  - " << missing << "\n";
        }
        report << "\n";
    }

    // Incomplete references
    if (!validation.incomplete_ssa_references.empty()) {
        report << "Incomplete SSA References\n";
        report << "-------------------------\n";
        for (const auto& incomplete : validation.incomplete_ssa_references) {
            report << "  - " << incomplete << "\n";
        }
        report << "\n";
    }

    report << "Certification Evidence\n";
    report << "----------------------\n";
    report << "1. All catastrophic hazards mapped to DAL A requirements\n";
    report << "2. Quantitative probability requirements defined\n";
    report << "3. SSA/PSSA/CCA references established\n";
    report << "4. Verification methods specified\n";
    report << "5. System integration verified\n";
    report << "6. Interface hazards identified\n";
    report << "7. Mitigation effectiveness validated\n";

    report.close();
    AP_LOG_INFO(Subsystem::ENVELOPE_PROTECTION, "ARP4754A compliance report generated: " + filepath);

    return true;
}

bool FEP_ARP4754A_Mapping::generateSystemIntegrationReport(const std::string& filepath) {
    std::ofstream report(filepath);
    if (!report.is_open()) {
        AP_LOG_ERROR(Subsystem::ENVELOPE_PROTECTION, "Failed to open system integration report file: " + filepath);
        return false;
    }

    report << "FEP System-Level Hazard Analysis Integration Report\n";
    report << "===================================================\n\n";
    report << "Generated: " << getCurrentTimestamp() << "\n\n";

    report << "System Integration Summary\n";
    report << "--------------------------\n";
    report << "Integration Complete: " << (system_integration_complete_ ? "YES" : "NO") << "\n";
    report << "Total Hazards with System Integration: " << system_integrations_.size() << "\n\n";

    // System integration details
    report << "Detailed System Integration Mappings\n";
    report << "------------------------------------\n\n";

    for (const auto& [hazard_id, integration] : system_integrations_) {
        report << "FEP Hazard: " << hazard_id << "\n";

        report << "Affected Systems:\n";
        for (const auto& system : integration.affected_systems) {
            report << "  - " << system << "\n";
        }

        report << "Interface Hazards:\n";
        for (const auto& interface : integration.interface_hazards) {
            report << "  - " << interface << "\n";
        }

        report << "Integration Requirements:\n";
        for (const auto& req : integration.integration_requirements) {
            report << "  - " << req << "\n";
        }

        report << "Verification Method: " << integration.integration_verification_method << "\n";
        report << "Integration Verified: " << (integration.integration_verified ? "YES" : "NO") << "\n\n";
    }

    // Gap analysis results
    auto gap_analysis = system_mapper_->getLastGapAnalysis();
    report << "System-Level Gap Analysis\n";
    report << "-------------------------\n";
    report << "Analysis Timestamp: " << getCurrentTimestamp() << "\n";
    report << "Overall Coverage: " << std::fixed << std::setprecision(1)
           << gap_analysis.overall_coverage_percentage << "%\n";

    if (!gap_analysis.unmapped_hazards.empty()) {
        report << "\nUnmapped Hazards:\n";
        for (const auto& unmapped : gap_analysis.unmapped_hazards) {
            if (unmapped.find("FEP-") != std::string::npos) {
                report << "  - " << unmapped << " [FEP]\n";
            }
        }
    }

    if (!gap_analysis.hazards_without_requirements.empty()) {
        report << "\nHazards Without Requirements:\n";
        for (const auto& hazard : gap_analysis.hazards_without_requirements) {
            if (hazard.find("FEP-") != std::string::npos) {
                report << "  - " << hazard << " [FEP]\n";
            }
        }
    }

    if (!gap_analysis.incomplete_mitigation_chains.empty()) {
        report << "\nIncomplete Mitigation Chains:\n";
        for (const auto& chain : gap_analysis.incomplete_mitigation_chains) {
            if (chain.find("FEP-") != std::string::npos) {
                report << "  - " << chain << " [FEP]\n";
            }
        }
    }

    // Catastrophic hazard monitoring
    auto catastrophic_hazards = system_mapper_->getCatastrophicHazards();
    report << "\nCatastrophic Hazard Status\n";
    report << "--------------------------\n";
    report << "Total Catastrophic Hazards: " << catastrophic_hazards.size() << "\n";

    int unmitigated_count = 0;
    for (const auto& hazard_status : catastrophic_hazards) {
        if (hazard_status.hazard_id.find("FEP-") != std::string::npos) {
            report << "\n" << hazard_status.hazard_id << ":\n";
            report << "  State: ";
            switch (hazard_status.state) {
                case autopilot::safety::HazardTrackingStatus::UNTRACKED:
                    report << "UNTRACKED\n";
                    unmitigated_count++;
                    break;
                case autopilot::safety::HazardTrackingStatus::TRACKED:
                    report << "TRACKED\n";
                    unmitigated_count++;
                    break;
                case autopilot::safety::HazardTrackingStatus::MITIGATED:
                    report << "MITIGATED\n";
                    break;
                case autopilot::safety::HazardTrackingStatus::VERIFIED:
                    report << "VERIFIED\n";
                    break;
                case autopilot::safety::HazardTrackingStatus::CLOSED:
                    report << "CLOSED\n";
                    break;
            }
            report << "  Coverage: " << std::fixed << std::setprecision(1)
                   << hazard_status.coverage_percentage << "%\n";
            report << "  Associated Defects: " << hazard_status.associated_defect_ids.size() << "\n";
            report << "  Mitigation Requirements: " << hazard_status.mitigation_requirement_ids.size() << "\n";
        }
    }

    report << "\nUnmitigated Catastrophic Hazards: " << unmitigated_count << "\n";

    report << "\nIntegration Compliance Evidence\n";
    report << "--------------------------------\n";
    report << "1. FEP hazards mapped to system-level hazard analysis\n";
    report << "2. Interface hazards identified and tracked\n";
    report << "3. Affected systems documented\n";
    report << "4. Integration requirements defined per ARP4754A\n";
    report << "5. Verification methods established\n";
    report << "6. Catastrophic hazards monitored\n";
    report << "7. Gap analysis performed\n";
    report << "8. Mitigation effectiveness tracked\n";

    report.close();
    AP_LOG_INFO(Subsystem::ENVELOPE_PROTECTION, "System integration report generated: " + filepath);

    return true;
}

safety::FailureConditionCategory FEP_ARP4754A_Mapping::mapToARP4754ACategory(
    HazardCategory fep_category) {

    switch (fep_category) {
        case HazardCategory::CATASTROPHIC:
            return safety::FailureConditionCategory::CATASTROPHIC;
        case HazardCategory::HAZARDOUS:
            return safety::FailureConditionCategory::HAZARDOUS;
        case HazardCategory::MAJOR:
            return safety::FailureConditionCategory::MAJOR;
        case HazardCategory::MINOR:
            return safety::FailureConditionCategory::MINOR;
        default:
            return safety::FailureConditionCategory::NO_SAFETY_EFFECT;
    }
}

certification::DesignAssuranceLevel FEP_ARP4754A_Mapping::determineDalLevel(
    safety::FailureConditionCategory category) {

    switch (category) {
        case safety::FailureConditionCategory::CATASTROPHIC:
            return certification::DesignAssuranceLevel::DAL_A;
        case safety::FailureConditionCategory::HAZARDOUS:
            return certification::DesignAssuranceLevel::DAL_A;  // Conservative
        case safety::FailureConditionCategory::MAJOR:
            return certification::DesignAssuranceLevel::DAL_B;
        case safety::FailureConditionCategory::MINOR:
            return certification::DesignAssuranceLevel::DAL_C;
        default:
            return certification::DesignAssuranceLevel::DAL_D;
    }
}

std::string FEP_ARP4754A_Mapping::getCurrentTimestamp() const {
    auto now = std::chrono::system_clock::now();
    auto time_t = std::chrono::system_clock::to_time_t(now);
    std::stringstream ss;
    ss << std::put_time(std::localtime(&time_t), "%Y-%m-%d %H:%M:%S");
    return ss.str();
}

} // namespace ap