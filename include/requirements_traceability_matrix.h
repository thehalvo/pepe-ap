#ifndef REQUIREMENTS_TRACEABILITY_MATRIX_H
#define REQUIREMENTS_TRACEABILITY_MATRIX_H

#include <string>
#include <vector>
#include <map>
#include <set>
#include <memory>
#include <chrono>
#include <fstream>
#include <json/json.h>
#include "ap_types.h"
#include "certification.h"

namespace ap {
namespace certification {

class IssueAnomalyTracker;

/**
 * @brief Requirement type classification
 */
enum class RequirementType {
    SYSTEM_LEVEL,         // High-level system requirements
    SOFTWARE_HIGH_LEVEL,  // Software high-level requirements
    SOFTWARE_LOW_LEVEL,   // Software low-level requirements
    DERIVED,              // Derived requirements
    INTERFACE,            // Interface requirements
    SAFETY,               // Safety requirements
    PERFORMANCE,          // Performance requirements
    ENVIRONMENTAL         // Environmental requirements
};

/**
 * @brief Requirement verification method
 */
enum class VerificationMethod {
    INSPECTION,           // Code inspection
    ANALYSIS,             // Static analysis
    TEST,                 // Dynamic testing
    DEMONSTRATION,        // System demonstration
    SIMILARITY,           // Similarity to verified system
    FORMAL_PROOF          // Formal verification
};

/**
 * @brief Requirement implementation status
 */
enum class RequirementStatus {
    NOT_IMPLEMENTED,      // Not yet implemented
    IN_PROGRESS,          // Implementation in progress
    IMPLEMENTED,          // Implemented but not verified
    VERIFIED,             // Implemented and verified
    DEFERRED,             // Deferred to future release
    DELETED               // Requirement deleted
};

/**
 * @brief Requirement record with full traceability information
 */
struct RequirementRecord {
    std::string id;                                    // Unique requirement ID
    std::string title;                                 // Requirement title
    std::string description;                           // Full requirement text
    RequirementType type;                              // Requirement classification
    DesignAssuranceLevel dal;                          // DAL allocation
    RequirementStatus status;                          // Current status
    std::string rationale;                             // Requirement rationale
    std::string source;                                // Source document/standard
    std::string version;                               // Requirement version
    std::chrono::system_clock::time_point created;     // Creation timestamp
    std::chrono::system_clock::time_point modified;    // Last modification
    
    // Traceability links
    std::set<std::string> parent_requirements;         // Higher-level requirements
    std::set<std::string> child_requirements;          // Lower-level requirements
    std::set<std::string> implementing_components;     // Code components
    std::set<std::string> test_cases;                  // Verification test cases
    std::set<std::string> verification_evidence;       // Verification artifacts
    
    // Implementation details
    std::map<std::string, std::string> implementation_files;  // File:line mappings
    std::vector<VerificationMethod> verification_methods;      // How verified
    
    // Compliance tracking
    bool is_mandatory;                                 // Mandatory for certification
    bool affects_safety;                               // Safety-critical requirement
    std::string compliance_notes;                      // Compliance observations
};

/**
 * @brief Traceability link between entities
 */
struct TraceabilityLink {
    std::string source_id;                             // Source entity ID
    std::string source_type;                           // Source entity type
    std::string target_id;                             // Target entity ID
    std::string target_type;                           // Target entity type
    std::string link_type;                             // Link relationship type
    std::string rationale;                             // Link rationale
    bool bidirectional;                                // Bidirectional trace
    std::chrono::system_clock::time_point created;    // Link creation time
};

/**
 * @brief RTM coverage statistics
 */
struct RTMCoverageStatistics {
    size_t total_requirements = 0;
    size_t implemented_requirements = 0;
    size_t verified_requirements = 0;
    size_t untraced_requirements = 0;
    size_t orphaned_implementations = 0;
    double implementation_coverage = 0.0;
    double verification_coverage = 0.0;
    double bidirectional_coverage = 0.0;
    double implementation_percentage = 0.0;
    double verification_percentage = 0.0;

    std::map<RequirementType, size_t> requirements_by_type;
    std::map<RequirementStatus, size_t> requirements_by_status;
    std::map<DesignAssuranceLevel, size_t> requirements_by_dal;

    size_t mandatory_requirements = 0;
    size_t mandatory_verified = 0;
    size_t safety_requirements = 0;
    size_t safety_verified = 0;
};

/**
 * @brief Requirements Traceability Matrix Generator
 * 
 * Provides comprehensive requirements traceability for DO-178C compliance,
 * including bidirectional tracing between requirements, design, code, and tests.
 */
class RequirementsTraceabilityMatrix {
public:
    RequirementsTraceabilityMatrix();
    ~RequirementsTraceabilityMatrix();

    /**
     * @brief Configure RTM with initial capacity
     * @param estimated_requirements Estimated number of requirements
     * @param estimated_code_files Estimated number of code files
     */
    void configure(size_t estimated_requirements, size_t estimated_code_files);

    /**
     * @brief Scan a source code file for requirement traces
     * @param file_path Path to the source file
     * @return Number of traces found
     */
    size_t scanCodeFile(const std::string& file_path);

    /**
     * @brief Scan a test file for requirement traces
     * @param file_path Path to the test file
     * @return Number of traces found
     */
    size_t scanTestFile(const std::string& file_path);

    /**
     * @brief Generate RTM statistics (alias for calculateCoverageStatistics)
     */
    RTMCoverageStatistics generateStatistics() const;
    
    /**
     * @brief Initialize RTM with project configuration
     * @param project_name Project name
     * @param certification_basis Certification basis (e.g., "DO-178C DAL A")
     * @return Status code
     */
    StatusCode initialize(const std::string& project_name, 
                         const std::string& certification_basis);
    
    /**
     * @brief Import requirements from various sources
     */
    StatusCode importRequirementsFromDOORS(const std::string& doors_export);
    StatusCode importRequirementsFromExcel(const std::string& excel_file);
    StatusCode importRequirementsFromJSON(const std::string& json_file);
    StatusCode importRequirementsFromMarkdown(const std::string& md_directory);
    
    /**
     * @brief Add or update requirement
     * @param requirement Requirement record
     * @return Status code
     */
    StatusCode addRequirement(const RequirementRecord& requirement);
    StatusCode updateRequirement(const std::string& req_id, 
                                const RequirementRecord& updated);
    
    /**
     * @brief Create traceability links
     */
    StatusCode linkRequirementToCode(const std::string& req_id, 
                                    const std::string& file_path, 
                                    int line_number);
    StatusCode linkRequirementToTest(const std::string& req_id, 
                                    const std::string& test_id);
    StatusCode linkRequirementToRequirement(const std::string& parent_id, 
                                           const std::string& child_id);
    StatusCode linkRequirementToVerificationEvidence(const std::string& req_id, 
                                                    const std::string& evidence_path);
    
    /**
     * @brief Scan codebase for requirement traces
     * @param root_path Root directory to scan
     * @return Number of traces found
     */
    size_t scanCodebaseForTraces(const std::string& root_path);
    
    /**
     * @brief Validate traceability completeness
     */
    std::vector<std::string> findUntracedRequirements() const;
    std::vector<std::string> findOrphanedCode() const;
    std::vector<std::string> findMissingTests() const;
    std::vector<std::string> findBrokenLinks() const;
    
    /**
     * @brief Generate RTM reports
     */
    bool generateRTMReport(const std::string& output_file, 
                          const std::string& format = "HTML");
    bool generateRTMSpreadsheet(const std::string& excel_file);
    bool generateDO178CTraceabilityReport(const std::string& output_file);
    bool generateRequirementsCoverageReport(const std::string& output_file);
    
    /**
     * @brief Get coverage statistics
     * @return RTM coverage statistics
     */
    RTMCoverageStatistics calculateCoverageStatistics() const;
    
    /**
     * @brief Check DO-178C compliance
     * @return Compliance issues found
     */
    std::vector<std::string> checkDO178CCompliance() const;
    
    /**
     * @brief Export/Import RTM data
     */
    StatusCode exportToJSON(const std::string& json_file) const;
    StatusCode importFromJSON(const std::string& json_file);
    
    /**
     * @brief Get specific requirement
     * @param req_id Requirement ID
     * @return Requirement record
     */
    std::optional<RequirementRecord> getRequirement(const std::string& req_id) const;
    
    /**
     * @brief Get requirements by various criteria
     */
    std::vector<RequirementRecord> getRequirementsByType(RequirementType type) const;
    std::vector<RequirementRecord> getRequirementsByStatus(RequirementStatus status) const;
    std::vector<RequirementRecord> getRequirementsByDAL(DesignAssuranceLevel dal) const;
    std::vector<RequirementRecord> getSafetyRequirements() const;
    std::vector<RequirementRecord> getMandatoryRequirements() const;

    /**
     * @brief Get all requirements
     * @return All requirement records
     */
    std::vector<RequirementRecord> getAllRequirements() const;

    /**
     * @brief Get traceability information
     */
    std::vector<std::string> getImplementingFiles(const std::string& req_id) const;

    /**
     * @brief Get code references for a requirement (alias for getImplementingFiles)
     */
    std::vector<std::string> getCodeReferences(const std::string& req_id) const;

    /**
     * @brief Get test references for a requirement (alias for getVerifyingTests)
     */
    std::vector<std::string> getTestReferences(const std::string& req_id) const;
    std::vector<std::string> getVerifyingTests(const std::string& req_id) const;
    std::vector<std::string> getChildRequirements(const std::string& req_id) const;
    std::vector<std::string> getParentRequirements(const std::string& req_id) const;
    
    /**
     * @brief Generate certification evidence
     * @param output_dir Output directory for evidence files
     * @return true if successful
     */
    bool generateCertificationEvidence(const std::string& output_dir);
    
    /**
     * @brief Integration with other tools
     */
    void integrateWithIssueTracker(std::shared_ptr<IssueAnomalyTracker> tracker);
    void integrateWithTestManager(const std::string& test_db_path);
    void integrateWithCoverageAnalyzer(const std::string& coverage_db_path);

private:
    // Internal data structures
    std::map<std::string, RequirementRecord> requirements_;
    std::vector<TraceabilityLink> traceability_links_;
    std::map<std::string, std::set<std::string>> code_to_requirements_;
    std::map<std::string, std::set<std::string>> test_to_requirements_;
    
    // Configuration
    std::string project_name_;
    std::string certification_basis_;
    std::chrono::system_clock::time_point last_update_;
    
    // External integrations
    std::shared_ptr<IssueAnomalyTracker> issue_tracker_;
    std::string test_db_path_;
    std::string coverage_db_path_;
    
    // Helper methods
    void parseCodeFile(const std::string& file_path);
    std::string extractRequirementTrace(const std::string& line) const;
    bool validateRequirementId(const std::string& req_id) const;
    std::string generateTraceabilityReport(const RequirementRecord& req) const;
    std::string formatRequirementType(RequirementType type) const;
    std::string formatRequirementStatus(RequirementStatus status) const;
    std::string formatVerificationMethod(VerificationMethod method) const;
    
    // Report generation helpers
    std::string generateHTMLReport() const;
    std::string generateMarkdownReport() const;
    std::string generateJSONReport() const;
    void generateExcelReport(std::ofstream& file) const;
    
    // Validation helpers
    bool hasCompleteTraceability(const RequirementRecord& req) const;
    bool hasVerificationEvidence(const RequirementRecord& req) const;
    bool meetsDALRequirements(const RequirementRecord& req) const;
};

/**
 * @brief RTM Report Generator for various formats
 */
class RTMReportGenerator {
public:
    /**
     * @brief Generate executive summary
     * @param rtm RTM instance
     * @param output_file Output file path
     * @return true if successful
     */
    static bool generateExecutiveSummary(const RequirementsTraceabilityMatrix& rtm,
                                       const std::string& output_file);
    
    /**
     * @brief Generate detailed traceability report
     * @param rtm RTM instance
     * @param output_file Output file path
     * @param include_rationale Include requirement rationales
     * @return true if successful
     */
    static bool generateDetailedReport(const RequirementsTraceabilityMatrix& rtm,
                                     const std::string& output_file,
                                     bool include_rationale = true);
    
    /**
     * @brief Generate compliance matrix for certification
     * @param rtm RTM instance
     * @param output_file Output file path
     * @param standard Compliance standard (e.g., "DO-178C")
     * @return true if successful
     */
    static bool generateComplianceMatrix(const RequirementsTraceabilityMatrix& rtm,
                                       const std::string& output_file,
                                       const std::string& standard);
    
    /**
     * @brief Generate gap analysis report
     * @param rtm RTM instance
     * @param output_file Output file path
     * @return true if successful
     */
    static bool generateGapAnalysis(const RequirementsTraceabilityMatrix& rtm,
                                  const std::string& output_file);
};

} // namespace certification
} // namespace ap

#endif // REQUIREMENTS_TRACEABILITY_MATRIX_H