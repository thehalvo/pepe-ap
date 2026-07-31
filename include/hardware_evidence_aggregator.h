#ifndef HARDWARE_EVIDENCE_AGGREGATOR_H
#define HARDWARE_EVIDENCE_AGGREGATOR_H

/**
 * @file hardware_evidence_aggregator.h
 * @brief DO-254 Hardware Evidence Aggregation for Certification Submission
 *
 * This component provides automated aggregation of all hardware verification
 * evidence for DO-254 certification submission. It collects test results,
 * pass/fail records, design artifacts, compliance evidence, and generates
 * certification ready evidence packages.
 *
 * Requirements Addressed:
 * - CR-HW-01: Custom hardware boards shall align with DO-254 guidelines for Level A/B
 * - CR-HW-02: Hardware requirements shall be traceable to system requirements
 * - CR-HW-03: Hardware design verification shall demonstrate compliance
 * - CR-DEL-01: Requirements Traceability Matrix showing coverage
 * - CR-DEL-02: Structural Coverage Analysis Report
 * - CR-DEL-03: System Safety Assessment artifacts
 * - CR-DEL-04: Issue/Anomaly Log with no open catastrophic/hazardous defects
 *
 * Evidence Types Aggregated:
 * - Hardware test execution results
 * - Pass/fail evidence records
 * - Design verification reports
 * - Requirements traceability matrices
 * - Signal integrity measurements
 * - Timing compliance data
 * - Environmental qualification evidence
 * - Fault injection test results
 */

#include "ap_types.h"
#include "hardware_compliance_tracker.h"
#include "hardware_verification_test_executor.h"
#include "certification_evidence_database.h"
#include <string>
#include <vector>
#include <map>
#include <memory>
#include <chrono>
#include <functional>
#include <mutex>
#include <optional>
#include <set>

namespace ap {
namespace hardware {
namespace evidence {

/**
 * @brief Evidence category for DO-254 compliance
 */
enum class DO254EvidenceCategory {
    HARDWARE_REQUIREMENTS,       // PHAC/Hardware Requirements
    HARDWARE_DESIGN,            // Conceptual and detailed design
    HDL_CODE,                   // HDL source code artifacts
    VERIFICATION_PROCEDURES,    // Test procedures and methods
    VERIFICATION_RESULTS,       // Test execution results
    COVERAGE_ANALYSIS,          // Code/requirements coverage
    SAFETY_ASSESSMENT,          // Hardware safety analysis
    CONFIGURATION_MANAGEMENT,   // CM records
    PROCESS_ASSURANCE,          // Process compliance evidence
    ACCOMPLISHMENT_SUMMARY      // Final certification summary
};

/**
 * @brief Evidence item status
 */
enum class EvidenceItemStatus {
    COLLECTED,                  // Evidence collected
    VALIDATED,                  // Evidence validated
    APPROVED,                   // Evidence approved
    REJECTED,                   // Evidence rejected
    PENDING_REVIEW,             // Awaiting review
    SUPERSEDED,                 // Replaced by newer version
    ARCHIVED                    // No longer active
};

/**
 * @brief Evidence file record
 */
struct EvidenceFileRecord {
    std::string file_id;
    std::string file_path;
    std::string original_filename;
    std::string file_hash;
    size_t file_size_bytes;
    std::string mime_type;
    std::chrono::system_clock::time_point created_date;
    std::chrono::system_clock::time_point collected_date;
    std::string collected_by;
    EvidenceItemStatus status;
    std::string description;
    DO254EvidenceCategory category;
    std::vector<std::string> linked_requirements;
    std::vector<std::string> linked_tests;
    std::string approval_signature;
    std::chrono::system_clock::time_point approval_date;
    std::map<std::string, std::string> metadata;
};

/**
 * @brief Pass/fail evidence record
 */
struct PassFailRecord {
    std::string record_id;
    std::string test_id;
    std::string test_name;
    std::string component_id;
    std::string requirement_id;

    // Execution details
    std::chrono::system_clock::time_point execution_time;
    std::string executed_by;
    std::string witnessed_by;
    std::string test_station_id;
    verification::TestEnvironment environment;

    // Result
    bool passed;
    std::string result_status;
    std::string failure_reason;
    double pass_percentage;

    // Measurements
    struct Measurement {
        std::string name;
        std::string unit;
        double value;
        double min_limit;
        double max_limit;
        bool within_limits;
    };
    std::vector<Measurement> measurements;

    // Evidence links
    std::vector<std::string> evidence_file_ids;
    std::vector<std::string> screenshot_paths;
    std::vector<std::string> log_file_paths;

    // Approval
    bool approved;
    std::string approver;
    std::chrono::system_clock::time_point approval_date;
    std::string approval_notes;

    // Anomalies
    std::vector<std::string> anomaly_ids;
    bool has_open_anomalies;
};

/**
 * @brief Hardware component evidence summary
 */
struct ComponentEvidenceSummary {
    std::string component_id;
    std::string component_name;
    std::string part_number;
    HardwareDAL dal_level;
    HardwareComplianceStatus compliance_status;

    // Test evidence
    int total_test_cases;
    int passed_test_cases;
    int failed_test_cases;
    int blocked_test_cases;
    double test_pass_rate;

    // Requirements coverage
    int total_requirements;
    int verified_requirements;
    int unverified_requirements;
    double requirements_coverage_percent;
    std::vector<std::string> unverified_requirement_ids;

    // Evidence completeness
    std::map<DO254EvidenceCategory, int> evidence_by_category;
    int total_evidence_files;
    int approved_evidence_files;
    int pending_evidence_files;
    double evidence_approval_rate;

    // Issues
    int total_anomalies;
    int open_anomalies;
    int closed_anomalies;
    bool has_catastrophic_anomalies;
    bool has_hazardous_anomalies;

    // Certification readiness
    bool meets_dal_requirements;
    bool certification_ready;
    std::vector<std::string> certification_gaps;
    std::chrono::system_clock::time_point last_update;
};

/**
 * @brief Certification evidence package
 */
struct HardwareCertificationEvidencePackage {
    std::string package_id;
    std::string package_name;
    std::string version;
    std::chrono::system_clock::time_point generation_date;
    std::string generated_by;

    // Package contents
    std::vector<EvidenceFileRecord> evidence_files;
    std::vector<PassFailRecord> pass_fail_records;
    std::vector<ComponentEvidenceSummary> component_summaries;

    // Summary statistics
    int total_components;
    int compliant_components;
    int total_tests;
    int passed_tests;
    int total_requirements;
    int verified_requirements;
    int total_evidence_files;
    int approved_evidence_files;

    // Compliance status
    bool meets_do254_requirements;
    HardwareDAL highest_dal_level;
    std::vector<std::string> compliance_findings;
    std::vector<std::string> open_items;

    // Package files
    std::string package_directory;
    std::string index_file;
    std::string summary_report;
    std::string traceability_matrix;

    // Approval
    bool approved;
    std::string approver;
    std::chrono::system_clock::time_point approval_date;
    std::string approval_comments;
};

using CertificationEvidencePackage = HardwareCertificationEvidencePackage;

/**
 * @brief Aggregator configuration
 */
struct EvidenceAggregatorConfig {
    // Output configuration
    std::string output_directory;
    std::string evidence_archive_directory;
    std::string reports_directory;

    // Evidence collection
    bool auto_collect_test_results = true;
    bool auto_collect_design_artifacts = true;
    bool auto_collect_coverage_data = true;
    bool include_intermediate_files = false;

    // Validation options
    bool validate_file_integrity = true;
    bool validate_timestamps = true;
    bool validate_signatures = true;
    bool require_approval_signatures = true;

    // DAL compliance
    HardwareDAL minimum_dal = HardwareDAL::LEVEL_B;
    bool enforce_dal_requirements = true;

    // Reporting
    bool generate_html_reports = true;
    bool generate_json_summaries = true;
    bool generate_traceability_matrix = true;
    bool generate_coverage_report = true;

    // Archive settings
    bool create_zip_archive = true;
    bool include_checksums = true;
    int retention_days = 3650;
};

/**
 * @brief Hardware Evidence Aggregator
 *
 * Aggregates all hardware verification evidence from various sources and
 * generates certification ready evidence packages for DO-254 submission.
 */
class HardwareEvidenceAggregator {
public:
    HardwareEvidenceAggregator();
    ~HardwareEvidenceAggregator();

    /**
     * @brief Initialize the evidence aggregator
     * @param config Aggregator configuration
     * @param compliance_tracker Optional compliance tracker
     * @param evidence_database Optional evidence database
     * @return Status code
     */
    StatusCode initialize(
        const EvidenceAggregatorConfig& config,
        std::shared_ptr<HardwareComplianceTracker> compliance_tracker = nullptr,
        std::shared_ptr<certification::CertificationEvidenceDatabase> evidence_database = nullptr);

    /**
     * @brief Shutdown the aggregator
     * @return Status code
     */
    StatusCode shutdown();

    // Evidence Collection

    /**
     * @brief Collect evidence file
     * @param source_path Source file path
     * @param category Evidence category
     * @param description Description
     * @param collected_by Collector name
     * @return Evidence file record
     */
    EvidenceFileRecord collectEvidenceFile(
        const std::string& source_path,
        DO254EvidenceCategory category,
        const std::string& description,
        const std::string& collected_by);

    /**
     * @brief Collect test result as evidence
     * @param test_result Test case result
     * @return Pass/fail record
     */
    PassFailRecord collectTestResult(
        const verification::HardwareTestCaseResult& test_result);

    /**
     * @brief Collect test suite results
     * @param suite_result Suite result
     * @return List of pass/fail records
     */
    std::vector<PassFailRecord> collectSuiteResults(
        const verification::HardwareTestSuiteResult& suite_result);

    /**
     * @brief Import evidence from directory
     * @param directory Directory path
     * @param category Evidence category
     * @param collector Collector name
     * @return Number of files imported
     */
    int importEvidenceFromDirectory(
        const std::string& directory,
        DO254EvidenceCategory category,
        const std::string& collector);

    /**
     * @brief Import test results from directory
     * @param directory Directory containing result files
     * @return Number of results imported
     */
    int importTestResultsFromDirectory(const std::string& directory);

    // Evidence Management

    /**
     * @brief Update evidence status
     * @param file_id Evidence file ID
     * @param status New status
     * @param notes Status notes
     * @return Status code
     */
    StatusCode updateEvidenceStatus(
        const std::string& file_id,
        EvidenceItemStatus status,
        const std::string& notes = "");

    /**
     * @brief Approve evidence file
     * @param file_id Evidence file ID
     * @param approver Approver name
     * @param signature Digital signature
     * @return Status code
     */
    StatusCode approveEvidence(
        const std::string& file_id,
        const std::string& approver,
        const std::string& signature);

    /**
     * @brief Link evidence to requirement
     * @param file_id Evidence file ID
     * @param requirement_id Requirement ID
     * @return Status code
     */
    StatusCode linkEvidenceToRequirement(
        const std::string& file_id,
        const std::string& requirement_id);

    /**
     * @brief Link evidence to test
     * @param file_id Evidence file ID
     * @param test_id Test ID
     * @return Status code
     */
    StatusCode linkEvidenceToTest(
        const std::string& file_id,
        const std::string& test_id);

    // Evidence Retrieval

    /**
     * @brief Get evidence file by ID
     * @param file_id File ID
     * @return Evidence record if found
     */
    std::optional<EvidenceFileRecord> getEvidenceFile(const std::string& file_id) const;

    /**
     * @brief Get pass/fail record by ID
     * @param record_id Record ID
     * @return Pass/fail record if found
     */
    std::optional<PassFailRecord> getPassFailRecord(const std::string& record_id) const;

    /**
     * @brief Get evidence for component
     * @param component_id Component ID
     * @return List of evidence files
     */
    std::vector<EvidenceFileRecord> getEvidenceForComponent(
        const std::string& component_id) const;

    /**
     * @brief Get evidence for requirement
     * @param requirement_id Requirement ID
     * @return List of evidence files
     */
    std::vector<EvidenceFileRecord> getEvidenceForRequirement(
        const std::string& requirement_id) const;

    /**
     * @brief Get evidence by category
     * @param category Evidence category
     * @return List of evidence files
     */
    std::vector<EvidenceFileRecord> getEvidenceByCategory(
        DO254EvidenceCategory category) const;

    /**
     * @brief Get pass/fail records for component
     * @param component_id Component ID
     * @return List of pass/fail records
     */
    std::vector<PassFailRecord> getPassFailRecordsForComponent(
        const std::string& component_id) const;

    // Component Evidence Summary

    /**
     * @brief Generate component evidence summary
     * @param component_id Component ID
     * @return Evidence summary
     */
    ComponentEvidenceSummary generateComponentSummary(const std::string& component_id);

    /**
     * @brief Generate all component summaries
     * @return List of component summaries
     */
    std::vector<ComponentEvidenceSummary> generateAllComponentSummaries();

    // Evidence Package Generation

    /**
     * @brief Generate certification evidence package
     * @param package_name Package name
     * @param component_ids Components to include
     * @param generated_by Generator name
     * @return Certification package
     */
    CertificationEvidencePackage generateCertificationPackage(
        const std::string& package_name,
        const std::vector<std::string>& component_ids,
        const std::string& generated_by);

    /**
     * @brief Generate complete evidence package for all components
     * @param package_name Package name
     * @param generated_by Generator name
     * @return Certification package
     */
    CertificationEvidencePackage generateCompleteEvidencePackage(
        const std::string& package_name,
        const std::string& generated_by);

    /**
     * @brief Export evidence package to directory
     * @param package Evidence package
     * @param output_directory Output directory
     * @return Status code
     */
    StatusCode exportEvidencePackage(
        const CertificationEvidencePackage& package,
        const std::string& output_directory);

    /**
     * @brief Create evidence package archive
     * @param package Evidence package
     * @param archive_path Output archive path
     * @return Status code
     */
    StatusCode createEvidenceArchive(
        const CertificationEvidencePackage& package,
        const std::string& archive_path);

    // Report Generation

    /**
     * @brief Generate HTML evidence report
     * @param package Evidence package
     * @param output_path Output file path
     * @return Status code
     */
    StatusCode generateHTMLReport(
        const CertificationEvidencePackage& package,
        const std::string& output_path);

    /**
     * @brief Generate JSON evidence summary
     * @param package Evidence package
     * @param output_path Output file path
     * @return Status code
     */
    StatusCode generateJSONSummary(
        const CertificationEvidencePackage& package,
        const std::string& output_path);

    /**
     * @brief Generate requirements traceability matrix
     * @param component_ids Components to include
     * @param output_path Output file path
     * @return Status code
     */
    StatusCode generateTraceabilityMatrix(
        const std::vector<std::string>& component_ids,
        const std::string& output_path);

    /**
     * @brief Generate pass/fail summary report
     * @param component_id Component ID
     * @param output_path Output file path
     * @return Status code
     */
    StatusCode generatePassFailSummary(
        const std::string& component_id,
        const std::string& output_path);

    /**
     * @brief Generate evidence coverage report
     * @param output_path Output file path
     * @return Status code
     */
    StatusCode generateCoverageReport(const std::string& output_path);

    // Validation

    /**
     * @brief Validate evidence completeness
     * @param component_id Component ID
     * @param dal Required DAL level
     * @return List of missing evidence
     */
    std::vector<std::string> validateEvidenceCompleteness(
        const std::string& component_id,
        HardwareDAL dal);

    /**
     * @brief Validate evidence integrity
     * @param file_id Evidence file ID
     * @return True if integrity verified
     */
    bool validateEvidenceIntegrity(const std::string& file_id);

    /**
     * @brief Validate all evidence integrity
     * @return List of files with integrity issues
     */
    std::vector<std::string> validateAllEvidenceIntegrity();

    /**
     * @brief Check certification readiness
     * @param component_id Component ID
     * @param dal Required DAL level
     * @return True if certification ready
     */
    bool checkCertificationReadiness(
        const std::string& component_id,
        HardwareDAL dal);

    // Statistics

    /**
     * @brief Get evidence statistics
     * @return Map of statistic name to value
     */
    std::map<std::string, double> getEvidenceStatistics() const;

    /**
     * @brief Get pass rate for component
     * @param component_id Component ID
     * @return Pass rate percentage
     */
    double getComponentPassRate(const std::string& component_id) const;

    /**
     * @brief Get requirements coverage for component
     * @param component_id Component ID
     * @return Coverage percentage
     */
    double getRequirementsCoverage(const std::string& component_id) const;

private:
    // Initialization state
    bool initialized_;
    EvidenceAggregatorConfig config_;
    std::shared_ptr<HardwareComplianceTracker> compliance_tracker_;
    std::shared_ptr<certification::CertificationEvidenceDatabase> evidence_database_;

    // Evidence storage
    mutable std::mutex evidence_mutex_;
    std::map<std::string, EvidenceFileRecord> evidence_files_;
    std::map<std::string, PassFailRecord> pass_fail_records_;

    // Component tracking
    mutable std::mutex component_mutex_;
    std::set<std::string> tracked_components_;
    std::map<std::string, std::vector<std::string>> component_evidence_;
    std::map<std::string, std::vector<std::string>> component_tests_;

    // Requirements tracking
    mutable std::mutex requirements_mutex_;
    std::map<std::string, std::vector<std::string>> requirement_evidence_;
    std::map<std::string, std::vector<std::string>> requirement_tests_;

    // Package tracking
    mutable std::mutex packages_mutex_;
    std::map<std::string, CertificationEvidencePackage> packages_;

    // Internal helper methods
    std::string generateUniqueId(const std::string& prefix) const;
    std::string formatTimestamp(std::chrono::system_clock::time_point tp) const;
    std::string calculateFileHash(const std::string& file_path) const;
    size_t getFileSize(const std::string& file_path) const;
    std::string getMimeType(const std::string& file_path) const;
    std::string categoryToString(DO254EvidenceCategory category) const;
    std::string statusToString(EvidenceItemStatus status) const;
    std::string dalToString(HardwareDAL dal) const;

    // File operations
    StatusCode copyFileToEvidence(
        const std::string& source_path,
        const std::string& dest_path) const;
    StatusCode createDirectory(const std::string& path) const;
    StatusCode writeToFile(const std::string& content, const std::string& path) const;

    // Report generation helpers
    std::string generateHTMLReportContent(const CertificationEvidencePackage& package) const;
    std::string generateJSONContent(const CertificationEvidencePackage& package) const;
    std::string generateTraceabilityMatrixContent(
        const std::vector<std::string>& component_ids) const;
    std::string generatePassFailSummaryContent(const std::string& component_id) const;
    std::string generateCoverageReportContent() const;

    // Evidence aggregation helpers
    void aggregateComponentEvidence(
        const std::string& component_id,
        CertificationEvidencePackage& package);
    void calculatePackageStatistics(CertificationEvidencePackage& package);
    void validatePackageCompleteness(CertificationEvidencePackage& package);
};

/**
 * @brief Factory for creating hardware evidence aggregators
 */
class HardwareEvidenceAggregatorFactory {
public:
    /**
     * @brief Create aggregator for DAL A certification
     * @param output_directory Output directory
     * @return Configured aggregator
     */
    static std::unique_ptr<HardwareEvidenceAggregator> createDALAAggregator(
        const std::string& output_directory);

    /**
     * @brief Create aggregator for DAL B certification
     * @param output_directory Output directory
     * @return Configured aggregator
     */
    static std::unique_ptr<HardwareEvidenceAggregator> createDALBAggregator(
        const std::string& output_directory);

    /**
     * @brief Create aggregator with full integration
     * @param output_directory Output directory
     * @param compliance_tracker Compliance tracker
     * @param evidence_database Evidence database
     * @return Configured aggregator
     */
    static std::unique_ptr<HardwareEvidenceAggregator> createIntegratedAggregator(
        const std::string& output_directory,
        std::shared_ptr<HardwareComplianceTracker> compliance_tracker,
        std::shared_ptr<certification::CertificationEvidenceDatabase> evidence_database);
};

} // namespace evidence
} // namespace hardware
} // namespace ap

#endif // HARDWARE_EVIDENCE_AGGREGATOR_H
