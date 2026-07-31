#pragma once

#include "aural_alert_system.h"
#include "aural_alert_timing_validator.h"
#include "ap_types.h"
#include <string>
#include <vector>
#include <map>
#include <memory>
#include <chrono>

namespace ap {

/**
 * @brief Certification evidence item for aural alerts
 */
struct AuralAlertCertificationEvidenceItem {
    std::string evidence_id;
    std::string requirement_id;
    std::string description;
    std::string test_procedure;
    std::string test_result;
    bool passed;
    std::chrono::steady_clock::time_point test_time;
    std::map<std::string, std::string> supporting_data;
};

/**
 * @brief DO-178C requirement mapping for aural alerts
 */
struct DO178CRequirementMapping {
    std::string requirement_id;
    std::string section;
    std::string description;
    std::vector<std::string> verification_methods;
    std::vector<std::string> evidence_items;
    bool satisfied;
};

/**
 * @brief Aural Alert Certification Evidence Generator
 *
 * Generates comprehensive certification evidence for aural alert system
 * compliance with DO-178C requirements. Produces all necessary documentation
 * and test evidence for certification authorities.
 *
 * Key features:
 * - DO-178C Section 2.2 compliance evidence
 * - Timing requirement verification
 * - Mode annunciation evidence
 * - Test procedure documentation
 * - Traceability matrix generation
 * - Compliance summary reports
 *
 * DAL: A (certification evidence is critical for safety approval)
 */
class AuralAlertCertificationEvidence {
public:
    /**
     * @brief Constructor
     */
    AuralAlertCertificationEvidence();

    ~AuralAlertCertificationEvidence();

    /**
     * @brief Initialize with aural alert system components
     * @param alert_system Aural alert system
     * @param timing_validator Timing validator
     * @return Status code indicating success or failure
     */
    StatusCode initialize(std::shared_ptr<AuralAlertSystem> alert_system,
                         std::shared_ptr<AuralAlertTimingValidator> timing_validator);

    /**
     * @brief Generate complete certification evidence package
     * @return Status code indicating success or failure
     */
    StatusCode generateCertificationPackage();

    /**
     * @brief Verify DO-178C Section 2.2 requirements
     * @return Verification results with evidence
     */
    std::vector<AuralAlertCertificationEvidenceItem> verifySection2_2Requirements();

    /**
     * @brief Generate timing compliance evidence
     * @return Timing evidence items
     */
    std::vector<AuralAlertCertificationEvidenceItem> generateTimingEvidence();

    /**
     * @brief Generate mode annunciation evidence
     * @return Mode annunciation evidence items
     */
    std::vector<AuralAlertCertificationEvidenceItem> generateModeAnnunciationEvidence();

    /**
     * @brief Generate aural alert integration evidence
     * @return Integration evidence items
     */
    std::vector<AuralAlertCertificationEvidenceItem> generateIntegrationEvidence();

    /**
     * @brief Create requirements traceability matrix
     * @return Traceability matrix as formatted string
     */
    std::string generateTraceabilityMatrix();

    /**
     * @brief Generate compliance summary report
     * @return Formatted compliance report
     */
    std::string generateComplianceSummary();

    /**
     * @brief Export certification evidence to file
     * @param directory Output directory for evidence files
     * @return Status code indicating success or failure
     */
    StatusCode exportEvidencePackage(const std::string& directory);

    /**
     * @brief Get DO-178C requirement mappings
     * @return Vector of requirement mappings
     */
    std::vector<DO178CRequirementMapping> getRequirementMappings() const;

    /**
     * @brief Check if all requirements are satisfied
     * @return True if all requirements met
     */
    bool areAllRequirementsSatisfied() const;

    /**
     * @brief Get unsatisfied requirements
     * @return Vector of unsatisfied requirement IDs
     */
    std::vector<std::string> getUnsatisfiedRequirements() const;

    /**
     * @brief Generate test procedure document
     * @param requirement_id Requirement to generate procedure for
     * @return Test procedure document
     */
    std::string generateTestProcedure(const std::string& requirement_id);

    /**
     * @brief Record test execution result
     * @param evidence Test evidence to record
     * @return Status code indicating success or failure
     */
    StatusCode recordTestResult(const AuralAlertCertificationEvidenceItem& evidence);

private:
    /**
     * @brief Initialize DO-178C requirement mappings
     */
    void initializeRequirementMappings();

    /**
     * @brief Verify timing requirement
     * @param requirement_id Requirement identifier
     * @param max_latency_ms Maximum allowed latency
     * @param priority Alert priority to test
     * @return Certification evidence
     */
    AuralAlertCertificationEvidenceItem verifyTimingRequirement(
        const std::string& requirement_id,
        double max_latency_ms,
        AuralAlertPriority priority);

    /**
     * @brief Verify mode coverage requirement
     * @return Certification evidence
     */
    AuralAlertCertificationEvidenceItem verifyModeCoverage();

    /**
     * @brief Verify priority handling requirement
     * @return Certification evidence
     */
    AuralAlertCertificationEvidenceItem verifyPriorityHandling();

    /**
     * @brief Generate evidence file
     * @param filename Output filename
     * @param content File content
     * @return Status code
     */
    StatusCode generateEvidenceFile(const std::string& filename,
                                   const std::string& content);

    /**
     * @brief Format evidence item
     * @param evidence Evidence to format
     * @return Formatted string
     */
    std::string formatEvidence(const AuralAlertCertificationEvidenceItem& evidence) const;

    /**
     * @brief Calculate compliance percentage
     * @return Compliance percentage (0-100)
     */
    double calculateCompliancePercentage() const;

    // System components
    std::shared_ptr<AuralAlertSystem> aural_alert_system_;
    std::shared_ptr<AuralAlertTimingValidator> timing_validator_;

    // Evidence storage
    std::vector<AuralAlertCertificationEvidenceItem> collected_evidence_;
    std::vector<DO178CRequirementMapping> requirement_mappings_;

    // State
    bool initialized_;
    std::string evidence_directory_;
    std::chrono::steady_clock::time_point generation_time_;
};

/**
 * @brief Factory function to create certification evidence generator
 * @return Unique pointer to certification evidence generator
 */
std::unique_ptr<AuralAlertCertificationEvidence> createAuralAlertCertificationEvidence();

} // namespace ap