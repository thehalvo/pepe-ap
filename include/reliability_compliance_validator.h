#ifndef RELIABILITY_COMPLIANCE_VALIDATOR_H
#define RELIABILITY_COMPLIANCE_VALIDATOR_H

#include <chrono>
#include <cstdint>
#include <map>
#include <string>
#include <vector>
#include <optional>
#include "ap_types.h"
#include "component_operational_hours_tracker.h"
#include "fleet_reliability_database.h"

// Reliability Compliance Validator
// DO-178C Level: DAL A (Critical for certification evidence)
// Requirements Traceability: General Acceptance & Certification - Long-term reliability validation
// Purpose: Validate that accumulated operational hours and failure rates meet certification requirements
// Standards: DO-178C (DAL A), ARP4754A, DO-160G, AC 25.1309-1A

namespace ap {

// Certification standard types
enum class CertificationStandard {
    DO_178C,           // Software Considerations in Airborne Systems
    ARP4754A,          // Guidelines for Development of Civil Aircraft and Systems
    DO_160G,           // Environmental Conditions and Test Procedures
    DO_254,            // Design Assurance for Airborne Electronic Hardware
    AC_25_1309_1A,     // System Design and Analysis
    EASA_CS_25,        // European Certification Specifications
    FAA_PART_25        // FAA Airworthiness Standards
};

// Development Assurance Level
enum class DevelopmentAssuranceLevel {
    DAL_A,     // Catastrophic - 1e-9 per flight hour
    DAL_B,     // Hazardous - 1e-7 per flight hour
    DAL_C,     // Major - 1e-5 per flight hour
    DAL_D,     // Minor - 1e-3 per flight hour
    DAL_E      // No safety effect
};

// Compliance requirement definition
struct ComplianceRequirement {
    std::string requirement_id;              // E.g., "DO-178C-A-3.1"
    std::string requirement_text;
    CertificationStandard standard;
    DevelopmentAssuranceLevel dal;

    // Quantitative limits (if applicable)
    std::optional<double> max_failure_rate_per_million_hours;
    std::optional<uint64_t> minimum_test_hours_ms;
    std::optional<uint32_t> minimum_test_cycles;
    std::optional<double> minimum_reliability;

    // Qualitative requirements
    bool requires_mtbf_validation;
    bool requires_weibull_analysis;
    bool requires_trend_analysis;
    bool requires_failure_mode_analysis;

    // Compliance status
    bool validated;
    std::string validation_evidence;
    std::chrono::system_clock::time_point validation_date;

    // Constructor
    ComplianceRequirement()
        : standard(CertificationStandard::DO_178C),
          dal(DevelopmentAssuranceLevel::DAL_A),
          requires_mtbf_validation(false),
          requires_weibull_analysis(false),
          requires_trend_analysis(false),
          requires_failure_mode_analysis(false),
          validated(false) {}
};

// Validation result for a single requirement
struct RequirementValidationResult {
    std::string requirement_id;
    bool passed;
    std::string status_message;
    std::vector<std::string> evidence_references;
    std::optional<double> measured_value;
    std::optional<double> required_value;
    std::optional<double> margin;             // Ratio of measured to required (>1.0 is good)

    RequirementValidationResult()
        : passed(false) {}
};

// Component-level compliance assessment
struct ComponentComplianceAssessment {
    std::string component_type;
    DevelopmentAssuranceLevel assigned_dal;

    // Operational hours validation
    uint64_t accumulated_operational_hours_ms;
    uint64_t minimum_required_hours_ms;
    bool sufficient_operational_hours;

    // Failure rate validation
    double observed_failure_rate_per_million_hours;
    double maximum_allowed_failure_rate_per_million_hours;
    bool failure_rate_compliant;
    double failure_rate_margin;

    // MTBF validation
    double observed_mtbf_hours;
    double minimum_required_mtbf_hours;
    bool mtbf_compliant;

    // Reliability prediction validation
    double predicted_reliability_at_mission_time;
    double minimum_required_reliability;
    bool reliability_compliant;

    // Weibull analysis
    std::optional<double> weibull_shape_parameter;
    std::optional<double> weibull_scale_parameter;
    std::string wear_out_assessment;         // "INFANT_MORTALITY", "USEFUL_LIFE", "WEAR_OUT"

    // Trend analysis
    bool failure_rate_trend_stable;
    std::string trend_assessment;

    // Overall compliance
    bool all_requirements_met;
    std::vector<std::string> requirements_not_met;
    std::vector<std::string> requirements_marginal;   // Within 10% of limit

    // Constructor
    ComponentComplianceAssessment()
        : assigned_dal(DevelopmentAssuranceLevel::DAL_A),
          accumulated_operational_hours_ms(0),
          minimum_required_hours_ms(0),
          sufficient_operational_hours(false),
          observed_failure_rate_per_million_hours(0.0),
          maximum_allowed_failure_rate_per_million_hours(0.0),
          failure_rate_compliant(false),
          failure_rate_margin(0.0),
          observed_mtbf_hours(0.0),
          minimum_required_mtbf_hours(0.0),
          mtbf_compliant(false),
          predicted_reliability_at_mission_time(0.0),
          minimum_required_reliability(0.0),
          reliability_compliant(false),
          wear_out_assessment("USEFUL_LIFE"),
          failure_rate_trend_stable(true),
          trend_assessment("STABLE"),
          all_requirements_met(false) {}
};

// System-level compliance report
struct SystemComplianceReport {
    std::chrono::system_clock::time_point report_date;
    std::string system_name;                  // E.g., "Autopilot System"

    // Overall system assessment
    uint64_t total_system_operational_hours_ms;
    uint32_t total_components_assessed;
    uint32_t components_compliant;
    uint32_t components_non_compliant;

    // Component assessments
    std::map<std::string, ComponentComplianceAssessment> component_assessments;

    // System-level failure rates by severity
    double catastrophic_failure_rate;         // Must be <1e-9 per FH
    double hazardous_failure_rate;            // Must be <1e-7 per FH
    double major_failure_rate;                // Must be <1e-5 per FH

    bool catastrophic_compliant;
    bool hazardous_compliant;
    bool major_compliant;

    // Statistical confidence
    double statistical_confidence_level;      // E.g., 0.95 for 95% confidence
    std::string confidence_assessment;

    // Certification readiness
    bool ready_for_type_certification;
    bool ready_for_production_approval;
    std::vector<std::string> blocking_issues;
    std::vector<std::string> advisory_notes;

    // Validation results by requirement
    std::vector<RequirementValidationResult> requirement_validation_results;

    // Constructor
    SystemComplianceReport()
        : total_system_operational_hours_ms(0),
          total_components_assessed(0),
          components_compliant(0),
          components_non_compliant(0),
          catastrophic_failure_rate(0.0),
          hazardous_failure_rate(0.0),
          major_failure_rate(0.0),
          catastrophic_compliant(false),
          hazardous_compliant(false),
          major_compliant(false),
          statistical_confidence_level(0.95),
          confidence_assessment("INSUFFICIENT_DATA"),
          ready_for_type_certification(false),
          ready_for_production_approval(false) {}
};

// Certification evidence package
struct CertificationEvidencePackage {
    std::string package_id;
    std::chrono::system_clock::time_point generation_date;

    // Traceability
    std::vector<std::string> requirements_list;
    std::map<std::string, std::vector<std::string>> requirement_to_evidence_map;

    // Reliability data files
    std::vector<std::string> operational_hours_data_files;
    std::vector<std::string> failure_rate_data_files;
    std::vector<std::string> trend_analysis_files;
    std::vector<std::string> weibull_analysis_files;

    // Compliance statements
    std::vector<std::string> compliance_statements;
    std::vector<std::string> deviations;
    std::vector<std::string> justifications;

    // Review and approval
    std::optional<std::string> reviewer_name;
    std::optional<std::chrono::system_clock::time_point> review_date;
    std::optional<std::string> approval_authority;
    std::optional<std::chrono::system_clock::time_point> approval_date;

    bool package_complete;
};

// Main Reliability Compliance Validator class
class ReliabilityComplianceValidator {
public:
    // Constructor
    ReliabilityComplianceValidator();

    // Initialization
    StatusCode initialize(
        const ComponentOperationalHoursTracker* hours_tracker,
        const FleetReliabilityDatabase* fleet_database
    );

    StatusCode shutdown();

    // Requirements management
    StatusCode loadRequirements(const std::string& requirements_file);

    StatusCode addRequirement(const ComplianceRequirement& requirement);

    StatusCode removeRequirement(const std::string& requirement_id);

    std::vector<ComplianceRequirement> getRequirements(
        CertificationStandard standard = CertificationStandard::DO_178C
    ) const;

    // Component DAL assignment
    StatusCode assignComponentDAL(
        const std::string& component_type,
        DevelopmentAssuranceLevel dal
    );

    DevelopmentAssuranceLevel getComponentDAL(
        const std::string& component_type
    ) const;

    // Compliance validation
    RequirementValidationResult validateRequirement(
        const std::string& requirement_id,
        const std::string& component_type
    ) const;

    ComponentComplianceAssessment assessComponentCompliance(
        const std::string& component_type
    ) const;

    SystemComplianceReport assessSystemCompliance() const;

    // Specific validation functions
    bool validateMinimumOperationalHours(
        const std::string& component_type,
        uint64_t minimum_hours_ms
    ) const;

    bool validateFailureRate(
        const std::string& component_type,
        double maximum_rate_per_million_hours
    ) const;

    bool validateMTBF(
        const std::string& component_type,
        double minimum_mtbf_hours
    ) const;

    bool validateReliability(
        const std::string& component_type,
        double minimum_reliability,
        uint64_t mission_time_ms
    ) const;

    bool validateFailureRateTrend(
        const std::string& component_type
    ) const;

    // ARP4754A severity-based validation
    bool validateCatastrophicFailureRate(
        double flight_hours,
        uint32_t catastrophic_failures
    ) const;  // Must be <1e-9

    bool validateHazardousFailureRate(
        double flight_hours,
        uint32_t hazardous_failures
    ) const;  // Must be <1e-7

    bool validateMajorFailureRate(
        double flight_hours,
        uint32_t major_failures
    ) const;  // Must be <1e-5

    // Statistical confidence assessment
    double calculateStatisticalConfidence(
        uint32_t failures,
        uint64_t total_hours_ms
    ) const;

    std::string assessConfidenceLevel(
        uint32_t failures,
        uint64_t total_hours_ms
    ) const;

    // Weibull analysis for wear-out detection
    std::string assessWearOutPhase(
        double weibull_shape_parameter
    ) const;

    bool detectEarlyWearOut(
        const std::string& component_type
    ) const;

    // Certification evidence generation
    CertificationEvidencePackage generateEvidencePackage(
        const std::string& package_id
    ) const;

    StatusCode exportComplianceReport(
        const std::string& output_file_path
    ) const;

    StatusCode exportEvidencePackage(
        const std::string& output_directory,
        const std::string& package_id
    ) const;

    // Certification readiness assessment
    bool isReadyForTypeCertification() const;

    bool isReadyForProductionApproval() const;

    std::vector<std::string> getBlockingIssues() const;

    // Gap analysis
    std::vector<std::string> identifyComplianceGaps() const;

    std::map<std::string, uint64_t> calculateRequiredAdditionalHours() const;

    // Traceability
    std::map<std::string, std::vector<std::string>> getRequirementTraceability() const;

    StatusCode linkEvidenceToRequirement(
        const std::string& requirement_id,
        const std::string& evidence_reference
    );

    // Periodic compliance monitoring
    StatusCode runPeriodicComplianceCheck();

    void setComplianceAlertCallback(
        std::function<void(const std::string&)> callback
    );

private:
    // Data sources
    const ComponentOperationalHoursTracker* hours_tracker_;
    const FleetReliabilityDatabase* fleet_database_;

    // Requirements database
    std::vector<ComplianceRequirement> requirements_;
    std::map<std::string, std::vector<std::string>> evidence_links_;

    // Component DAL assignments
    std::map<std::string, DevelopmentAssuranceLevel> component_dal_assignments_;

    // State
    bool initialized_;

    // Callbacks
    std::optional<std::function<void(const std::string&)>> compliance_alert_callback_;

    // Helper methods
    double getMaxFailureRateForDAL(DevelopmentAssuranceLevel dal) const;

    uint64_t getMinimumHoursForDAL(DevelopmentAssuranceLevel dal) const;

    double getMinimumMTBFForDAL(DevelopmentAssuranceLevel dal) const;

    double getMinimumReliabilityForDAL(DevelopmentAssuranceLevel dal) const;

    std::string dalToString(DevelopmentAssuranceLevel dal) const;

    std::string standardToString(CertificationStandard standard) const;

    bool validateAgainstDAL(
        const std::string& component_type,
        DevelopmentAssuranceLevel dal
    ) const;

    RequirementValidationResult createValidationResult(
        const std::string& requirement_id,
        bool passed,
        const std::string& message,
        double measured = 0.0,
        double required = 0.0
    ) const;
};

// Utility functions
std::string certificationStandardToString(CertificationStandard standard);
std::string developmentAssuranceLevelToString(DevelopmentAssuranceLevel dal);

}  // namespace ap

#endif  // RELIABILITY_COMPLIANCE_VALIDATOR_H
