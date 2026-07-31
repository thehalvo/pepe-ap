#pragma once

#include <string>
#include <map>
#include <vector>
#include <memory>
#include <chrono>
#include <mutex>
#include <functional>
#include <json/json.h>
#include <sqlite3.h>
#include "ap_types.h"

namespace ap {
namespace certification {

/**
 * @brief Centralized Certification Evidence Database
 *
 * This system provides a centralized repository for all certification evidence
 * required for DO-178C compliance. It manages test results, coverage data,
 * requirements traceability, and verification evidence in a structured,
 * queryable format.
 *
 * Features:
 * - SQLite-based storage for reliability and querying
 * - Hierarchical evidence organization
 * - Automated evidence collection from test runs
 * - Traceability between requirements, tests, and results
 * - Report generation for certification audits
 * - Evidence integrity verification
 * - Version control integration
 *
 * DO-178C Compliance:
 * - Supports all verification objectives (A-1 through A-9)
 * - Maintains evidence for all DAL levels
 * - Provides audit trail for all changes
 */

// Forward declarations
class EvidenceItem;
class EvidenceQuery;
class CertificationReport;

/**
 * @brief Types of certification evidence
 */
enum class EvidenceType {
    REQUIREMENT,              // Software requirement
    DESIGN,                  // Design document
    SOURCE_CODE,             // Source code artifact
    TEST_CASE,              // Test case definition
    TEST_RESULT,            // Test execution result
    COVERAGE_DATA,          // Code coverage data
    REVIEW_RECORD,          // Review/inspection record
    ANALYSIS_RESULT,        // Static/dynamic analysis
    TRACE_LINK,             // Traceability link
    VERIFICATION_RESULT,    // Verification activity result
    CONFIGURATION_ITEM,     // Configuration management item
    PROBLEM_REPORT,         // Problem/defect report
    CHANGE_RECORD,          // Change control record
    COMPLIANCE_FINDING      // Compliance assessment finding
};

/**
 * @brief Evidence status
 */
enum class EvidenceStatus {
    DRAFT,              // In preparation
    SUBMITTED,          // Submitted for review
    IN_REVIEW,          // Under review
    APPROVED,           // Approved and accepted
    REJECTED,           // Rejected, needs rework
    SUPERSEDED,         // Replaced by newer version
    ARCHIVED            // Archived, no longer active
};

/**
 * @brief DO-178C objective mapping
 */
enum class DO178CObjective {
    A1_HLR,             // High-Level Requirements
    A2_LLR,             // Low-Level Requirements
    A3_ARCH,            // Software Architecture
    A4_SOURCE,          // Source Code
    A5_INTEGRATION,     // Integration Process
    A6_VERIFICATION,    // Verification Process
    A7_CONFIG,          // Configuration Management
    A8_QA,              // Quality Assurance
    A9_CERTIFICATION    // Certification Liaison
};

/**
 * @brief Evidence metadata
 */
struct EvidenceMetadata {
    std::string artifact_id;
    std::string title;
    std::string description;
    EvidenceType type;
    EvidenceStatus status;
    std::string version;

    // Ownership and approval
    std::string created_by;
    std::string reviewed_by;
    std::string approved_by;
    std::chrono::system_clock::time_point created_date;
    std::chrono::system_clock::time_point modified_date;
    std::chrono::system_clock::time_point approved_date;

    // Classification
    std::string dal_level;          // A, B, C, D
    std::string project_phase;      // Planning, Development, Verification, etc.
    std::vector<DO178CObjective> objectives;
    std::vector<std::string> tags;

    // File information
    std::string file_path;
    std::string file_hash;
    size_t file_size;
    std::string mime_type;
};

/**
 * @brief Evidence item in the database
 */
class EvidenceItem {
public:
    EvidenceItem(const std::string& artifact_id);

    // Metadata access
    const std::string& getArtifactId() const { return metadata_.artifact_id; }
    const EvidenceMetadata& getMetadata() const { return metadata_; }
    void setMetadata(const EvidenceMetadata& metadata) { metadata_ = metadata; }

    // Content management
    void setContent(const std::string& content);
    void setContentFromFile(const std::string& file_path);
    std::string getContent() const { return content_; }

    // Attributes
    void setAttribute(const std::string& key, const std::string& value);
    std::string getAttribute(const std::string& key) const;
    std::map<std::string, std::string> getAllAttributes() const { return attributes_; }

    // Relationships
    void addRelationship(const std::string& type, const std::string& target_id);
    std::vector<std::string> getRelationships(const std::string& type) const;

    // History
    void addHistoryEntry(const std::string& action, const std::string& user,
                        const std::string& comment);
    std::vector<std::tuple<std::chrono::system_clock::time_point, std::string,
                          std::string, std::string>> getHistory() const { return history_; }

    // Validation
    bool validate() const;
    std::vector<std::string> getValidationErrors() const { return validation_errors_; }

    // Serialization
    Json::Value toJson() const;
    static std::unique_ptr<EvidenceItem> fromJson(const Json::Value& json);

private:
    EvidenceMetadata metadata_;
    std::string content_;
    std::map<std::string, std::string> attributes_;
    std::map<std::string, std::vector<std::string>> relationships_;
    std::vector<std::tuple<std::chrono::system_clock::time_point,
                          std::string, std::string, std::string>> history_;
    mutable std::vector<std::string> validation_errors_;
};

/**
 * @brief Query builder for evidence searches
 */
class EvidenceQuery {
public:
    EvidenceQuery();

    // Filter by type
    EvidenceQuery& whereType(EvidenceType type);
    EvidenceQuery& whereTypeIn(const std::vector<EvidenceType>& types);

    // Filter by status
    EvidenceQuery& whereStatus(EvidenceStatus status);
    EvidenceQuery& whereStatusIn(const std::vector<EvidenceStatus>& statuses);

    // Filter by metadata
    EvidenceQuery& whereCreatedBy(const std::string& user);
    EvidenceQuery& whereApprovedBy(const std::string& user);
    EvidenceQuery& whereDALLevel(const std::string& dal);
    EvidenceQuery& whereObjective(DO178CObjective objective);
    EvidenceQuery& whereTag(const std::string& tag);

    // Filter by dates
    EvidenceQuery& whereCreatedAfter(std::chrono::system_clock::time_point date);
    EvidenceQuery& whereCreatedBefore(std::chrono::system_clock::time_point date);
    EvidenceQuery& whereModifiedAfter(std::chrono::system_clock::time_point date);

    // Filter by relationships
    EvidenceQuery& whereRelatedTo(const std::string& artifact_id,
                                 const std::string& relationship_type = "");

    // Filter by attributes
    EvidenceQuery& whereAttribute(const std::string& key, const std::string& value);
    EvidenceQuery& whereAttributeLike(const std::string& key, const std::string& pattern);

    // Text search
    EvidenceQuery& whereContentContains(const std::string& text);
    EvidenceQuery& whereTitleContains(const std::string& text);

    // Ordering
    EvidenceQuery& orderByCreatedDate(bool ascending = true);
    EvidenceQuery& orderByModifiedDate(bool ascending = true);
    EvidenceQuery& orderByTitle(bool ascending = true);

    // Pagination
    EvidenceQuery& limit(int limit);
    EvidenceQuery& offset(int offset);

    // Build SQL
    std::string buildSQL() const;
    std::vector<std::string> getBindParameters() const { return bind_params_; }

private:
    std::vector<std::string> where_clauses_;
    std::vector<std::string> bind_params_;
    std::string order_clause_;
    int limit_{-1};
    int offset_{0};

    void addWhereClause(const std::string& clause, const std::string& param = "");
};

/**
 * @brief Certification evidence database manager
 */
class CertificationEvidenceDatabase {
    friend class EvidenceCollector;

public:
    CertificationEvidenceDatabase();
    ~CertificationEvidenceDatabase();

    // Database management
    StatusCode initialize(const std::string& db_path);
    StatusCode createDatabase();
    StatusCode openDatabase(const std::string& db_path);
    void closeDatabase();
    bool isOpen() const { return db_ != nullptr; }

    // Evidence management
    StatusCode addEvidence(const EvidenceItem& item);
    StatusCode updateEvidence(const EvidenceItem& item);
    StatusCode deleteEvidence(const std::string& artifact_id);
    std::unique_ptr<EvidenceItem> getEvidence(const std::string& artifact_id) const;

    // Bulk operations
    StatusCode importEvidence(const std::string& import_file);
    StatusCode exportEvidence(const std::string& export_file,
                             const EvidenceQuery& query = EvidenceQuery());

    // Querying
    std::vector<std::unique_ptr<EvidenceItem>> queryEvidence(
        const EvidenceQuery& query) const;

    int countEvidence(const EvidenceQuery& query) const;

    // Relationships
    StatusCode addRelationship(const std::string& from_id,
                              const std::string& to_id,
                              const std::string& relationship_type);

    StatusCode removeRelationship(const std::string& from_id,
                                 const std::string& to_id,
                                 const std::string& relationship_type);

    std::vector<std::string> getRelatedEvidence(const std::string& artifact_id,
                                               const std::string& relationship_type = "") const;

    // Traceability
    std::vector<std::string> traceForward(const std::string& artifact_id) const;
    std::vector<std::string> traceBackward(const std::string& artifact_id) const;

    struct TraceabilityPath {
        std::vector<std::string> artifact_ids;
        std::vector<std::string> relationship_types;
    };

    std::vector<TraceabilityPath> findAllPaths(const std::string& from_id,
                                               const std::string& to_id) const;

    // Coverage analysis
    struct CoverageStatistics {
        std::map<EvidenceType, int> evidence_by_type;
        std::map<EvidenceStatus, int> evidence_by_status;
        std::map<std::string, int> evidence_by_dal;
        std::map<DO178CObjective, int> evidence_by_objective;

        int total_evidence{0};
        int approved_evidence{0};
        int pending_review{0};

        double approval_rate{0.0};
        std::vector<std::string> missing_evidence;
    };

    CoverageStatistics analyzeCoverage() const;
    CoverageStatistics analyzeCoverageForObjective(DO178CObjective objective) const;

    // Compliance checking
    struct ComplianceStatus {
        bool compliant{false};
        std::map<DO178CObjective, bool> objective_compliance;
        std::vector<std::string> compliance_gaps;
        std::vector<std::string> recommendations;
        double compliance_score{0.0};
    };

    ComplianceStatus checkCompliance(const std::string& dal_level) const;

    // Report generation
    StatusCode generateEvidenceReport(const std::string& output_file,
                                     const std::string& report_type = "full") const;

    StatusCode generateTraceabilityMatrix(const std::string& output_file) const;

    StatusCode generateComplianceReport(const std::string& output_file,
                                       const std::string& dal_level) const;

    // Evidence validation
    struct ValidationResult {
        bool valid{true};
        std::map<std::string, std::vector<std::string>> errors_by_artifact;
        std::vector<std::string> orphaned_artifacts;
        std::vector<std::string> missing_approvals;
        std::vector<std::string> expired_evidence;
    };

    ValidationResult validateDatabase() const;

    // Maintenance
    StatusCode archiveOldEvidence(std::chrono::system_clock::time_point before_date);
    StatusCode purgeArchivedEvidence();
    StatusCode optimizeDatabase();

    struct DatabaseStatistics {
        int total_artifacts{0};
        int total_relationships{0};
        int64_t database_size_bytes{0};
        std::chrono::system_clock::time_point last_modified;
        std::string database_version;
    };

    DatabaseStatistics getDatabaseStatistics() const;

    // Change notification
    using ChangeCallback = std::function<void(const std::string& artifact_id,
                                             const std::string& change_type)>;

    void registerChangeCallback(ChangeCallback callback);
    void unregisterChangeCallback();

    // Backup and restore
    StatusCode backupDatabase(const std::string& backup_path) const;
    StatusCode restoreDatabase(const std::string& backup_path);

    // Integration hooks
    void setFileStoragePath(const std::string& path) { file_storage_path_ = path; }
    void setAutoApproval(bool enabled) { auto_approval_enabled_ = enabled; }

private:
    sqlite3* db_{nullptr};
    std::string db_path_;
    std::string file_storage_path_;
    bool auto_approval_enabled_{false};

    mutable std::mutex db_mutex_;
    ChangeCallback change_callback_;

    // Database schema creation
    StatusCode createTables();
    StatusCode createIndices();
    StatusCode createTriggers();

    // SQL execution helpers
    StatusCode executeSQL(const std::string& sql);
    StatusCode executeSQLWithParams(const std::string& sql,
                                   const std::vector<std::string>& params);

    // Evidence operations
    StatusCode insertEvidence(const EvidenceItem& item);
    StatusCode updateEvidenceRecord(const EvidenceItem& item);
    std::unique_ptr<EvidenceItem> loadEvidenceFromRow(sqlite3_stmt* stmt) const;

    // File operations
    StatusCode storeFile(const std::string& artifact_id,
                        const std::string& file_path);
    std::string getStoredFilePath(const std::string& artifact_id) const;

    // Notification
    void notifyChange(const std::string& artifact_id,
                     const std::string& change_type);

    // Utility methods
    std::string escapeSQL(const std::string& input) const;
    std::string generateArtifactId() const;
    bool isValidDALLevel(const std::string& dal) const;
};

/**
 * @brief Evidence collector for automatic evidence gathering
 */
class EvidenceCollector {
public:
    EvidenceCollector(CertificationEvidenceDatabase* database);

    // Test evidence collection
    StatusCode collectTestEvidence(const std::string& test_id,
                                  const std::string& test_name,
                                  bool test_passed,
                                  const std::string& test_output);

    StatusCode collectCoverageEvidence(const std::string& component,
                                      double line_coverage,
                                      double branch_coverage,
                                      double mcdc_coverage,
                                      const std::string& coverage_file);

    // Requirements evidence
    StatusCode collectRequirementEvidence(const std::string& req_id,
                                         const std::string& req_text,
                                         const std::string& source_doc);

    StatusCode linkRequirementToTest(const std::string& req_id,
                                    const std::string& test_id);

    // Code evidence
    StatusCode collectSourceCodeEvidence(const std::string& file_path,
                                        const std::string& version,
                                        const std::string& review_status);

    StatusCode collectCodeReviewEvidence(const std::string& review_id,
                                        const std::string& code_artifact_id,
                                        const std::string& reviewer,
                                        const std::vector<std::string>& findings);

    // Analysis evidence
    StatusCode collectStaticAnalysisEvidence(const std::string& tool_name,
                                            const std::string& component,
                                            const std::vector<std::string>& findings);

    StatusCode collectDynamicAnalysisEvidence(const std::string& analysis_type,
                                             const std::string& component,
                                             const Json::Value& results);

    // Problem reports
    StatusCode collectProblemReport(const std::string& pr_id,
                                   const std::string& description,
                                   const std::string& severity,
                                   const std::string& status);

    StatusCode linkProblemReportToArtifact(const std::string& pr_id,
                                          const std::string& artifact_id);

    // Batch collection
    StatusCode collectFromTestRun(const std::string& test_run_id,
                                 const std::string& test_results_file);

    StatusCode collectFromBuildSystem(const std::string& build_id,
                                     const std::string& build_log_file);

    // Configuration
    void setAutoApproval(bool enabled) { auto_approval_ = enabled; }
    void setDefaultReviewer(const std::string& reviewer) { default_reviewer_ = reviewer; }

private:
    CertificationEvidenceDatabase* database_;
    bool auto_approval_{false};
    std::string default_reviewer_;

    // Helper methods
    EvidenceMetadata createMetadata(EvidenceType type,
                                   const std::string& title,
                                   const std::string& dal_level = "A");

    StatusCode createAndStoreEvidence(const EvidenceMetadata& metadata,
                                     const std::string& content,
                                     const std::map<std::string, std::string>& attributes = {});
};

/**
 * @brief Evidence report generator
 */
class EvidenceReportGenerator {
public:
    EvidenceReportGenerator(const CertificationEvidenceDatabase* database);

    // Standard reports
    StatusCode generateSummaryReport(const std::string& output_file);
    StatusCode generateDetailedReport(const std::string& output_file,
                                     const EvidenceQuery& filter = EvidenceQuery());
    StatusCode generateComplianceMatrix(const std::string& output_file,
                                       const std::string& dal_level);
    StatusCode generateTraceabilityReport(const std::string& output_file);

    // Custom reports
    StatusCode generateObjectiveReport(const std::string& output_file,
                                      DO178CObjective objective);
    StatusCode generatePhaseReport(const std::string& output_file,
                                  const std::string& project_phase);
    StatusCode generateReviewStatusReport(const std::string& output_file);

    // Export formats
    StatusCode exportToHTML(const std::string& output_file,
                           const std::string& report_type);
    StatusCode exportToExcel(const std::string& output_file,
                            const std::string& report_type);
    StatusCode exportToPDF(const std::string& output_file,
                          const std::string& report_type);

    // Report templates
    void setReportTemplate(const std::string& template_file);
    void setCompanyInfo(const std::string& company_name,
                       const std::string& project_name);

private:
    const CertificationEvidenceDatabase* database_;
    std::string template_file_;
    std::string company_name_;
    std::string project_name_;

    // Report generation helpers
    Json::Value generateReportData(const std::string& report_type);
    void generateHTMLFromTemplate(const Json::Value& data,
                                 const std::string& output_file);
    void addSummaryStatistics(Json::Value& report);
    void addComplianceAssessment(Json::Value& report,
                                const std::string& dal_level);
};

/**
 * @brief Evidence integrity verifier
 */
class EvidenceIntegrityVerifier {
public:
    EvidenceIntegrityVerifier(CertificationEvidenceDatabase* database);

    // Integrity checks
    bool verifyFileIntegrity(const std::string& artifact_id);
    bool verifyAllFileIntegrity();

    // Consistency checks
    std::vector<std::string> findOrphanedRelationships();
    std::vector<std::string> findMissingRequirements();
    std::vector<std::string> findUntracedTests();

    // Completeness checks
    std::vector<std::string> findMissingEvidence(const std::string& dal_level);
    std::vector<std::string> findIncompleteApprovals();
    std::vector<std::string> findExpiredEvidence(int days_until_expiry);

    // Fix issues
    StatusCode repairOrphanedRelationships();
    StatusCode updateFileHashes();
    StatusCode archiveExpiredEvidence();

    // Generate integrity report
    StatusCode generateIntegrityReport(const std::string& output_file);

private:
    CertificationEvidenceDatabase* database_;

    std::string calculateFileHash(const std::string& file_path);
    bool isEvidenceComplete(const EvidenceItem& item);
};

} // namespace certification
} // namespace ap