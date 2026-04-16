#ifndef CERTIFICATION_PACKAGE_GENERATOR_H
#define CERTIFICATION_PACKAGE_GENERATOR_H

#include <string>
#include <vector>
#include <map>
#include <memory>
#include <chrono>
#include <filesystem>
#include "certification.h"
#include "requirements_traceability_matrix.h"
#include "structural_coverage_analyzer.h"
#include "ssa_artifact_generator_complete.h"
#include "issue_anomaly_tracker.h"
#include "issue_anomaly_log_generator.h"
#include "software_configuration_index_generator.h"
#include "software_accomplishment_summary_generator.h"
#include "object_file_package_generator.h"
#include "source_file_package_generator.h"
#include "hil_test_coverage_reporter.h"
#include "flight_test_compliance_documentation.h"
#include "formal_timing_verification_reporter.h"

namespace ap {
namespace certification {

/**
 * @brief Certification deliverable type
 */
enum class DeliverableType {
    PLANS,                    // Development and verification plans
    STANDARDS,               // Coding standards and guidelines
    REQUIREMENTS,            // Requirements documents
    DESIGN,                  // Design documents
    SOURCE_CODE,             // Source code and build files
    VERIFICATION_CASES,      // Test cases and procedures
    VERIFICATION_RESULTS,    // Test results and coverage
    SAFETY_ASSESSMENT,       // FHA, PSSA, SSA documents
    CONFIGURATION_INDEX,     // Configuration management
    ACCOMPLISHMENT_SUMMARY   // Final certification summary
};

/**
 * @brief Certification deliverable record
 */
struct CertificationDeliverable {
    std::string deliverable_id;
    std::string title;
    DeliverableType type;
    std::string file_path;
    std::string version;
    std::chrono::system_clock::time_point last_updated;
    std::string status; // draft, review, approved, submitted
    std::string approver;
    bool is_required_for_dal;
    std::vector<std::string> dependencies;
    std::string compliance_reference; // DO-178C section
};

/**
 * @brief Certification package configuration
 */
struct CertificationPackageConfig {
    std::string project_name;
    std::string project_version;
    std::string aircraft_type;
    std::string certification_basis;
    DesignAssuranceLevel dal_level;
    std::string applicant_name;
    std::string certification_authority; // FAA, EASA, etc.
    std::chrono::system_clock::time_point submission_date;
    std::string output_directory;
    bool include_source_code;
    bool generate_index;
    bool create_zip_archive;
};

/**
 * @brief Certification readiness status
 */
struct CertificationReadinessStatus {
    // Overall readiness
    double overall_readiness_percent;
    bool ready_for_submission;
    
    // Component readiness
    std::map<DeliverableType, double> readiness_by_type;
    std::map<std::string, bool> deliverable_status;
    
    // Issues and gaps
    std::vector<std::string> missing_deliverables;
    std::vector<std::string> incomplete_deliverables;
    std::vector<std::string> blocking_issues;
    
    // Metrics
    size_t total_deliverables;
    size_t completed_deliverables;
    size_t approved_deliverables;
    size_t open_issues;
    size_t critical_issues;
};

/**
 * @brief Complete Certification Package Generator
 * 
 * Assembles all certification artifacts into a complete deliverable package
 * for submission to certification authorities (FAA/EASA) per DO-178C.
 */
class CertificationPackageGenerator {
public:
    CertificationPackageGenerator();
    ~CertificationPackageGenerator();
    
    /**
     * @brief Initialize with package configuration
     * @param config Package configuration
     * @return Status code
     */
    StatusCode initialize(const CertificationPackageConfig& config);
    
    /**
     * @brief Register certification deliverable
     * @param deliverable Deliverable record
     * @return Status code
     */
    StatusCode registerDeliverable(const CertificationDeliverable& deliverable);
    
    /**
     * @brief Import deliverables from manifest
     * @param manifest_file Manifest file path
     * @return Number of deliverables imported
     */
    size_t importDeliverablesFromManifest(const std::string& manifest_file);
    
    /**
     * @brief Check certification readiness
     * @return Readiness status
     */
    CertificationReadinessStatus checkReadiness() const;
    
    /**
     * @brief Generate complete certification package
     * @return true if successful
     */
    bool generateCertificationPackage();
    
    /**
     * @brief Generate package index/table of contents
     * @param output_file Output file path
     * @return true if successful
     */
    bool generatePackageIndex(const std::string& output_file);
    
    /**
     * @brief Generate certification checklist
     * @param output_file Output file path
     * @return true if successful
     */
    bool generateCertificationChecklist(const std::string& output_file);
    
    /**
     * @brief Generate accomplishment summary
     * @param output_file Output file path
     * @return true if successful
     */
    bool generateAccomplishmentSummary(const std::string& output_file);
    
    /**
     * @brief Generate submittal letter
     * @param output_file Output file path
     * @return true if successful
     */
    bool generateSubmittalLetter(const std::string& output_file);

    /**
     * @brief Generate Issue and Anomaly Log (CR-DEL-04)
     *
     * Generates the formal DO-178C Issue and Anomaly Log deliverable.
     * Per CR-DEL-04, this log must demonstrate no open catastrophic
     * or hazardous defects exist at release.
     *
     * @param output_dir Output directory for log files
     * @return true if successful and log is compliant
     */
    bool generateIssueAndAnomalyLog(const std::string& output_dir);

    /**
     * @brief Generate Software Configuration Index (CR-DEL-05)
     *
     * Generates the formal DO-178C Software Configuration Index deliverable.
     * Per CR-DEL-05, this index documents all software components and their
     * versions as the definitive inventory of the certified software product.
     *
     * @param output_dir Output directory for SCI files
     * @return true if successful and SCI is complete
     */
    bool generateSoftwareConfigurationIndex(const std::string& output_dir);

    /**
     * @brief Generate Software Accomplishment Summary (CR-DEL-06)
     *
     * Generates the formal DO-178C Software Accomplishment Summary deliverable.
     * Per CR-DEL-06, the SAS is the primary certification document submitted to
     * authorities summarizing how software development and verification processes
     * satisfied all applicable DO-178C objectives for the assigned DAL.
     *
     * @param output_dir Output directory for SAS files
     * @return true if successful and SAS demonstrates full compliance
     */
    bool generateSoftwareAccomplishmentSummary(const std::string& output_dir);

    /**
     * @brief Generate Object File Package (DO-178C OFP)
     *
     * Generates the formal DO-178C Object File Package deliverable.
     * The OFP provides the complete inventory of all compiled object code
     * and executable files that comprise the certified software load,
     * including integrity verification (SHA-256 hashes), build environment
     * documentation, and load image manifests.
     *
     * @param output_dir Output directory for OFP files
     * @return true if successful and OFP is complete
     */
    bool generateObjectFilePackage(const std::string& output_dir);

    /**
     * @brief Generate Source File Package (DO-178C SFP)
     *
     * Generates the formal DO-178C Source File Package deliverable.
     * The SFP provides the complete inventory of all source code files
     * that comprise the certified software, including integrity verification,
     * coding standards compliance evidence, complexity metrics, and
     * requirements traceability at the file and function level.
     *
     * @param output_dir Output directory for SFP files
     * @return true if successful and SFP is complete
     */
    bool generateSourceFilePackage(const std::string& output_dir);

    /**
     * @brief Validate package completeness
     * @return Vector of validation issues
     */
    std::vector<std::string> validatePackageCompleteness() const;
    
    /**
     * @brief Create certification archive
     * @param archive_name Archive file name
     * @return true if successful
     */
    bool createCertificationArchive(const std::string& archive_name);
    
    /**
     * @brief Integration with other certification tools
     */
    void integrateRTM(std::shared_ptr<RequirementsTraceabilityMatrix> rtm);
    void integrateCoverageAnalyzer(std::shared_ptr<StructuralCoverageAnalyzer> coverage);
    void integrateSSAGenerator(std::shared_ptr<safety::SSAArtifactGeneratorComplete> ssa);
    void integrateIssueTracker(std::shared_ptr<IssueAnomalyTracker> issues);
    void integrateIssueLogGenerator(std::shared_ptr<IssueAndAnomalyLogGenerator> log_generator);
    void integrateSCIGenerator(std::shared_ptr<SoftwareConfigurationIndexGenerator> sci_generator);
    void integrateSASGenerator(std::shared_ptr<SoftwareAccomplishmentSummaryGenerator> sas_generator);
    void integrateOFPGenerator(std::shared_ptr<ObjectFilePackageGenerator> ofp_generator);
    void integrateSFPGenerator(std::shared_ptr<SourceFilePackageGenerator> sfp_generator);
    void integrateHILReporter(std::shared_ptr<test::HILTestCoverageReporter> hil);
    void integrateFlightTest(std::shared_ptr<flight_test::FlightTestComplianceDocumentation> flight);
    void integrateTimingVerification(std::shared_ptr<FormalTimingVerificationReporter> timing);
    
    /**
     * @brief Get deliverables by type
     * @param type Deliverable type
     * @return Vector of deliverable IDs
     */
    std::vector<std::string> getDeliverablesByType(DeliverableType type) const;
    
    /**
     * @brief Get missing deliverables for DAL
     * @param dal Design assurance level
     * @return Vector of missing deliverable titles
     */
    std::vector<std::string> getMissingDeliverablesForDAL(DesignAssuranceLevel dal) const;

private:
    // Configuration
    CertificationPackageConfig config_;
    std::chrono::system_clock::time_point package_generation_date_;
    
    // Deliverables
    std::map<std::string, CertificationDeliverable> deliverables_;
    std::map<DeliverableType, std::vector<std::string>> deliverables_by_type_;
    
    // Tool integrations
    std::shared_ptr<RequirementsTraceabilityMatrix> rtm_;
    std::shared_ptr<StructuralCoverageAnalyzer> coverage_analyzer_;
    std::shared_ptr<safety::SSAArtifactGeneratorComplete> ssa_generator_;
    std::shared_ptr<IssueAnomalyTracker> issue_tracker_;
    std::shared_ptr<IssueAndAnomalyLogGenerator> issue_log_generator_;
    std::shared_ptr<SoftwareConfigurationIndexGenerator> sci_generator_;
    std::shared_ptr<SoftwareAccomplishmentSummaryGenerator> sas_generator_;
    std::shared_ptr<ObjectFilePackageGenerator> ofp_generator_;
    std::shared_ptr<SourceFilePackageGenerator> sfp_generator_;
    std::shared_ptr<test::HILTestCoverageReporter> hil_reporter_;
    std::shared_ptr<flight_test::FlightTestComplianceDocumentation> flight_test_;
    std::shared_ptr<FormalTimingVerificationReporter> timing_verifier_;
    
    // Helper methods
    bool createPackageStructure();
    bool copyDeliverablesToPackage();
    bool generateMetadataFiles();
    std::string formatDeliverableType(DeliverableType type) const;
    std::string generateHTMLHeader(const std::string& title) const;
    
    // Validation helpers
    bool validateDeliverable(const CertificationDeliverable& deliverable) const;
    bool checkDependencies(const CertificationDeliverable& deliverable) const;
    std::vector<std::string> getRequiredDeliverablesForDAL(DesignAssuranceLevel dal) const;
    
    // Report generation helpers
    void generateExecutiveSummary(std::ofstream& file) const;
    void generateDeliverablesList(std::ofstream& file) const;
    void generateComplianceMatrix(std::ofstream& file) const;
    void generateApprovalSection(std::ofstream& file) const;
};

/**
 * @brief DO-178C deliverable templates
 */
class DO178CDeliverableTemplates {
public:
    /**
     * @brief Get standard deliverables list for DAL
     * @param dal Design assurance level
     * @return Vector of standard deliverables
     */
    static std::vector<CertificationDeliverable> getStandardDeliverables(
        DesignAssuranceLevel dal);
    
    /**
     * @brief Create software development plan template
     * @param project_name Project name
     * @param dal_level DAL level
     * @return Plan content
     */
    static std::string createSoftwareDevelopmentPlan(
        const std::string& project_name,
        DesignAssuranceLevel dal_level);
    
    /**
     * @brief Create verification plan template
     * @param project_name Project name
     * @param dal_level DAL level
     * @return Plan content
     */
    static std::string createVerificationPlan(
        const std::string& project_name,
        DesignAssuranceLevel dal_level);
    
    /**
     * @brief Create configuration management plan
     * @param project_name Project name
     * @return Plan content
     */
    static std::string createConfigurationManagementPlan(
        const std::string& project_name);
    
    /**
     * @brief Create software accomplishment summary
     * @param config Package configuration
     * @param status Readiness status
     * @return Summary content
     */
    static std::string createAccomplishmentSummary(
        const CertificationPackageConfig& config,
        const CertificationReadinessStatus& status);
};

/**
 * @brief Certification package utilities
 */
class CertificationPackageUtils {
public:
    /**
     * @brief Validate DO-178C compliance for package
     * @param package_dir Package directory
     * @param dal_level DAL level
     * @return Validation results
     */
    static std::vector<std::string> validateDO178CCompliance(
        const std::string& package_dir,
        DesignAssuranceLevel dal_level);
    
    /**
     * @brief Create certification roadmap
     * @param current_status Current status
     * @param target_date Target submission date
     * @param output_file Output file path
     * @return true if successful
     */
    static bool createCertificationRoadmap(
        const CertificationReadinessStatus& current_status,
        const std::chrono::system_clock::time_point& target_date,
        const std::string& output_file);
    
    /**
     * @brief Generate DER review package
     * @param package_generator Package generator instance
     * @param output_dir Output directory
     * @return true if successful
     */
    static bool generateDERReviewPackage(
        const CertificationPackageGenerator& package_generator,
        const std::string& output_dir);
    
    /**
     * @brief Create submittal checklist
     * @param authority Certification authority (FAA/EASA)
     * @param dal_level DAL level
     * @return Checklist content
     */
    static std::string createSubmittalChecklist(
        const std::string& authority,
        DesignAssuranceLevel dal_level);
};

} // namespace certification
} // namespace ap

#endif // CERTIFICATION_PACKAGE_GENERATOR_H