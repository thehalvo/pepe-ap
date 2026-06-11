#ifndef CHANGE_IMPACT_ANALYSIS_TOOL_H
#define CHANGE_IMPACT_ANALYSIS_TOOL_H

#include <string>
#include <vector>
#include <map>
#include <set>
#include <memory>
#include <chrono>
#include <optional>
#include <functional>
#include "ap_types.h"
#include "certification.h"
#include "requirements_traceability_matrix.h"

/**
 * @file change_impact_analysis_tool.h
 * @brief DO-178C Change Impact Analysis Tool for CR-PT-05 Compliance
 *
 * This module provides automated change impact analysis that identifies
 * which requirements, tests, and certification artifacts are affected
 * by code changes, and determines the scope of re-verification needed.
 *
 * The tool supports:
 * - Git diff parsing to identify changed files and functions
 * - Requirements impact analysis using RTM bidirectional tracing
 * - Test case impact analysis with coverage mapping
 * - Certification artifact dependency tracking
 * - Re-verification scope determination based on DAL level
 * - DO-178C compliant impact assessment reports
 *
 * Requirements Traceability:
 * - CR-PT-05: Worst case execution time analysis with change impact
 * - CR-SW-05: Software requirements traceability to system requirements
 * - CR-SW-07: Source code traceability to design and requirements
 * - CR-SW-08: Test cases traceability to software requirements
 * - VR-FCC-05: Requirements traceability through test cases
 * - CR-DEL-01: Requirements Traceability Matrix coverage
 */

namespace ap {
namespace certification {

/**
 * Change type classification
 */
enum class ChangeType {
    ADDED,              // New file or function added
    MODIFIED,           // Existing code modified
    DELETED,            // File or function removed
    RENAMED,            // File or function renamed
    MOVED,              // Code moved between files
    REFACTORED          // Structural refactoring without functional change
};

/**
 * Change scope classification for impact assessment
 */
enum class ChangeScope {
    FUNCTION,           // Change within a single function
    FILE,               // Changes across multiple functions in one file
    MODULE,             // Changes across multiple files in a module
    SUBSYSTEM,          // Changes across multiple modules
    SYSTEM              // Changes affecting multiple subsystems
};

/**
 * Re-verification level required
 */
enum class ReverificationLevel {
    NONE,               // No re-verification required
    UNIT_TEST,          // Unit tests for modified functions only
    INTEGRATION_TEST,   // Integration tests for affected modules
    SYSTEM_TEST,        // System level testing required
    FULL_REGRESSION,    // Full regression test suite
    RECERTIFICATION     // Full recertification may be required
};

/**
 * Artifact type affected by change
 */
enum class ArtifactType {
    SOURCE_CODE,        // Source code files
    HEADER_FILE,        // Header/interface files
    TEST_CASE,          // Test case definitions
    TEST_PROCEDURE,     // Test procedure documents
    REQUIREMENT_SPEC,   // Requirements specification
    DESIGN_DOCUMENT,    // Design documentation
    COVERAGE_REPORT,    // Coverage analysis reports
    TIMING_ANALYSIS,    // WCET and timing analysis
    HAZARD_ANALYSIS,    // Safety hazard analysis
    COMPLIANCE_MATRIX,  // DO-178C compliance matrix
    RTM,                // Requirements Traceability Matrix
    SCI,                // Software Configuration Index
    SAS                 // Software Accomplishment Summary
};

/**
 * Code change record from diff parsing
 */
struct CodeChange {
    std::string change_id;                  // Unique change identifier
    std::string file_path;                  // File path of change
    std::string previous_path;              // Previous path if renamed/moved
    ChangeType change_type;                 // Type of change
    size_t start_line;                      // Starting line number
    size_t end_line;                        // Ending line number
    size_t lines_added;                     // Number of lines added
    size_t lines_removed;                   // Number of lines removed
    std::string function_name;              // Affected function name
    std::string class_name;                 // Affected class name
    std::string namespace_name;             // Namespace scope
    std::string diff_content;               // Actual diff content
    std::string commit_hash;                // Git commit hash
    std::string author;                     // Change author
    std::chrono::system_clock::time_point timestamp; // Change timestamp
    std::string change_description;         // Description from commit message
    bool is_safety_critical;                // Affects safety critical code
    DesignAssuranceLevel dal_level;         // DAL level of affected code
};

/**
 * Function signature for impact mapping
 */
struct FunctionSignature {
    std::string name;                       // Function name
    std::string file_path;                  // Defining file
    std::string class_name;                 // Parent class if any
    std::string namespace_name;             // Namespace scope
    std::string return_type;                // Return type
    std::vector<std::string> parameters;    // Parameter types
    bool is_virtual;                        // Virtual function
    bool is_static;                         // Static function
    bool is_inline;                         // Inline function
    size_t definition_line;                 // Definition line number
    std::string mangled_name;               // Compiler mangled name
};

/**
 * Affected requirement record
 */
struct AffectedRequirement {
    std::string requirement_id;             // Requirement identifier
    std::string requirement_title;          // Requirement title
    RequirementType requirement_type;       // Type classification
    DesignAssuranceLevel dal_level;         // DAL allocation
    std::vector<std::string> related_changes; // Changes affecting this req
    std::string impact_description;         // Description of impact
    bool requires_reverification;           // Re-verification needed
    ReverificationLevel reverification_level; // Level of re-verification
    std::vector<std::string> verification_evidence; // Existing evidence
    std::string status;                     // Current verification status
};

/**
 * Affected test case record
 */
struct AffectedTestCase {
    std::string test_id;                    // Test case identifier
    std::string test_name;                  // Test case name
    std::string test_description;           // Test description
    std::vector<std::string> requirement_ids; // Covered requirements
    std::vector<std::string> affected_by_changes; // Related code changes
    std::string impact_type;                // Type of impact
    bool must_rerun;                        // Test must be re-executed
    bool must_update;                       // Test must be updated
    std::string test_file_path;             // Test file location
    std::string last_execution_status;      // Last execution result
    std::chrono::system_clock::time_point last_execution_time;
};

/**
 * Affected certification artifact record
 */
struct AffectedArtifact {
    std::string artifact_id;                // Artifact identifier
    std::string artifact_name;              // Artifact name
    ArtifactType artifact_type;             // Type classification
    std::string file_path;                  // Artifact file path
    std::string version;                    // Current version
    std::vector<std::string> related_requirements; // Related requirements
    std::vector<std::string> related_changes; // Related code changes
    std::string impact_description;         // Description of impact
    bool requires_update;                   // Update required
    std::string update_action;              // Required update action
    std::string owner;                      // Artifact owner/maintainer
};

/**
 * Re-verification scope determination
 */
struct ReverificationScope {
    ReverificationLevel level;              // Required level
    std::vector<std::string> test_cases_to_run; // Test cases to execute
    std::vector<std::string> test_procedures;   // Test procedures needed
    std::vector<std::string> coverage_targets;  // Coverage targets
    std::vector<std::string> timing_analyses;   // Timing analysis targets
    std::vector<std::string> artifacts_to_update; // Artifacts to update
    bool structural_coverage_required;      // Structural coverage needed
    bool timing_analysis_required;          // Timing analysis needed
    bool safety_assessment_required;        // Safety assessment needed
    double estimated_effort_hours;          // Estimated effort
    std::string rationale;                  // Scope determination rationale
};

/**
 * Change impact analysis configuration
 */
struct ChangeImpactAnalysisConfig {
    std::string project_root;               // Project root directory
    std::string source_directory;           // Source code directory
    std::string test_directory;             // Test files directory
    std::string rtm_database_path;          // RTM database path
    std::string artifact_registry_path;     // Artifact registry path

    bool use_git_integration;               // Use Git for diff parsing
    std::string git_base_ref;               // Git base reference
    std::string git_head_ref;               // Git head reference

    DesignAssuranceLevel target_dal;        // Target DAL level
    bool strict_traceability;               // Strict traceability mode
    bool include_derived_requirements;      // Include derived requirements
    bool analyze_indirect_impacts;          // Analyze indirect impacts
    bool cross_reference_timing;            // Cross reference timing analysis

    std::set<std::string> exclude_patterns; // Patterns to exclude
    std::set<std::string> safety_critical_markers; // Safety critical markers
    std::map<std::string, DesignAssuranceLevel> component_dal_map; // Component DAL
};

/**
 * Impact analysis summary statistics
 */
struct ImpactAnalysisSummary {
    size_t total_files_changed;             // Total files changed
    size_t total_functions_changed;         // Total functions affected
    size_t lines_added;                     // Total lines added
    size_t lines_removed;                   // Total lines removed
    size_t requirements_affected;           // Requirements affected
    size_t test_cases_affected;             // Test cases affected
    size_t artifacts_to_update;             // Artifacts needing update
    size_t safety_critical_changes;         // Safety critical changes
    std::map<DesignAssuranceLevel, size_t> changes_by_dal; // Changes per DAL
    std::map<ChangeType, size_t> changes_by_type; // Changes per type
    ReverificationLevel overall_reverification_level; // Overall level
    double estimated_total_effort_hours;    // Total estimated effort
    bool certification_impact;              // Affects certification
    std::vector<std::string> critical_findings; // Critical findings
};

/**
 * Impact analysis report format
 */
enum class ReportFormat {
    HTML,               // HTML report
    XML,                // XML format
    JSON,               // JSON format
    PDF,                // PDF document
    MARKDOWN,           // Markdown format
    DO178C_PACKAGE      // DO-178C evidence package
};

/**
 * Change Impact Analysis Tool
 *
 * Provides automated analysis of code changes to determine impact on
 * requirements, tests, and certification artifacts. Supports DO-178C
 * compliance verification and re-verification scope determination.
 */
class ChangeImpactAnalysisTool {
public:
    ChangeImpactAnalysisTool();
    ~ChangeImpactAnalysisTool();

    /**
     * Initialize the tool with configuration
     * @param config Analysis configuration
     * @return StatusCode indicating success or failure
     */
    StatusCode initialize(const ChangeImpactAnalysisConfig& config);

    /**
     * Parse code changes from Git diff
     * @param base_ref Base reference (commit, branch, tag)
     * @param head_ref Head reference
     * @return Vector of parsed code changes
     */
    std::vector<CodeChange> parseGitDiff(const std::string& base_ref,
                                         const std::string& head_ref);

    /**
     * Parse code changes from unified diff file
     * @param diff_file_path Path to diff file
     * @return Vector of parsed code changes
     */
    std::vector<CodeChange> parseDiffFile(const std::string& diff_file_path);

    /**
     * Parse code changes from file comparison
     * @param old_directory Old version directory
     * @param new_directory New version directory
     * @return Vector of parsed code changes
     */
    std::vector<CodeChange> compareDirectories(const std::string& old_directory,
                                               const std::string& new_directory);

    /**
     * Add a code change manually
     * @param change Code change to add
     * @return StatusCode indicating success
     */
    StatusCode addCodeChange(const CodeChange& change);

    /**
     * Identify affected functions from code changes
     * @return Vector of affected function signatures
     */
    std::vector<FunctionSignature> identifyAffectedFunctions() const;

    /**
     * Analyze impact on requirements
     * Uses bidirectional tracing from RTM to identify affected requirements
     * @return Vector of affected requirements
     */
    std::vector<AffectedRequirement> analyzeRequirementsImpact();

    /**
     * Analyze impact on test cases
     * Maps code changes to test cases through requirements and coverage
     * @return Vector of affected test cases
     */
    std::vector<AffectedTestCase> analyzeTestImpact();

    /**
     * Analyze impact on certification artifacts
     * Identifies artifacts that require update due to changes
     * @return Vector of affected artifacts
     */
    std::vector<AffectedArtifact> analyzeArtifactImpact();

    /**
     * Determine re-verification scope
     * Calculates required testing and analysis based on change impact
     * @return Re-verification scope determination
     */
    ReverificationScope determineReverificationScope();

    /**
     * Perform full impact analysis
     * Executes all analysis steps and returns summary
     * @return Impact analysis summary
     */
    ImpactAnalysisSummary performFullAnalysis();

    /**
     * Get impacted components from code changes
     * @return Vector of impacted component names
     */
    std::vector<std::string> getImpactedComponents() const;

    /**
     * Analyze impact of specific change
     * @param change_id Change identifier
     * @return Map of impact type to affected entities
     */
    std::map<std::string, std::vector<std::string>> analyzeImpact(
        const std::string& change_id) const;

    /**
     * Check if change affects safety-critical code
     * @param change_id Change identifier
     * @return true if safety-critical
     */
    bool isSafetyCriticalChange(const std::string& change_id) const;

    /**
     * Get DAL level of affected code
     * @param change_id Change identifier
     * @return Design Assurance Level
     */
    DesignAssuranceLevel getChangeDALLevel(const std::string& change_id) const;

    /**
     * Validate change for certification compliance
     * @param change_id Change identifier
     * @return Vector of compliance issues
     */
    std::vector<std::string> validateChangeCompliance(
        const std::string& change_id) const;

    /**
     * Get all registered code changes
     * @return Vector of all code changes
     */
    std::vector<CodeChange> getAllChanges() const;

    /**
     * Get changes by type
     * @param type Change type filter
     * @return Vector of matching changes
     */
    std::vector<CodeChange> getChangesByType(ChangeType type) const;

    /**
     * Get changes by DAL level
     * @param dal DAL level filter
     * @return Vector of matching changes
     */
    std::vector<CodeChange> getChangesByDAL(DesignAssuranceLevel dal) const;

    /**
     * Get changes affecting specific file
     * @param file_path File path
     * @return Vector of changes affecting file
     */
    std::vector<CodeChange> getChangesForFile(const std::string& file_path) const;

    /**
     * Get changes affecting specific function
     * @param function_name Function name
     * @return Vector of changes affecting function
     */
    std::vector<CodeChange> getChangesForFunction(
        const std::string& function_name) const;

    /**
     * Link with Requirements Traceability Matrix
     * @param rtm Shared pointer to RTM
     */
    void linkRTM(std::shared_ptr<RequirementsTraceabilityMatrix> rtm);

    /**
     * Register artifact dependency
     * @param artifact Artifact record
     * @param dependencies Dependent entities
     */
    void registerArtifact(const AffectedArtifact& artifact,
                         const std::vector<std::string>& dependencies);

    /**
     * Register test case mapping
     * @param test_case Test case record
     */
    void registerTestCase(const AffectedTestCase& test_case);

    /**
     * Generate impact analysis report
     * @param output_path Output file path
     * @param format Report format
     * @return StatusCode indicating success
     */
    StatusCode generateReport(const std::string& output_path,
                             ReportFormat format = ReportFormat::HTML) const;

    /**
     * Generate DO-178C change impact assessment
     * @param output_path Output file path
     * @return StatusCode indicating success
     */
    StatusCode generateDO178CAssessment(const std::string& output_path) const;

    /**
     * Generate requirements impact matrix
     * @param output_path Output file path
     * @return StatusCode indicating success
     */
    StatusCode generateRequirementsImpactMatrix(
        const std::string& output_path) const;

    /**
     * Generate test impact matrix
     * @param output_path Output file path
     * @return StatusCode indicating success
     */
    StatusCode generateTestImpactMatrix(const std::string& output_path) const;

    /**
     * Generate re-verification plan
     * @param output_path Output file path
     * @return StatusCode indicating success
     */
    StatusCode generateReverificationPlan(const std::string& output_path) const;

    /**
     * Export analysis results to JSON
     * @param output_path Output file path
     * @return StatusCode indicating success
     */
    StatusCode exportToJSON(const std::string& output_path) const;

    /**
     * Export analysis results to XML
     * @param output_path Output file path
     * @return StatusCode indicating success
     */
    StatusCode exportToXML(const std::string& output_path) const;

    /**
     * Generate certification evidence package
     * @param output_directory Output directory
     * @return StatusCode indicating success
     */
    StatusCode generateCertificationPackage(
        const std::string& output_directory) const;

    /**
     * Set change impact callback
     * @param callback Function called when impact is calculated
     */
    void setImpactCallback(
        std::function<void(const CodeChange&, const std::vector<std::string>&)> callback);

    /**
     * Get current configuration
     * @return Current configuration
     */
    const ChangeImpactAnalysisConfig& getConfig() const;

    /**
     * Get analysis summary
     * @return Current analysis summary
     */
    ImpactAnalysisSummary getSummary() const;

private:
    class Impl;
    std::unique_ptr<Impl> pImpl_;

    // Git integration helpers
    std::string executeGitCommand(const std::string& command) const;
    std::vector<CodeChange> parseUnifiedDiff(const std::string& diff_content) const;
    CodeChange parseDiffHunk(const std::string& hunk,
                            const std::string& file_path) const;
    std::string extractFunctionFromLine(const std::string& file_path,
                                        size_t line_number) const;

    // Code analysis helpers
    FunctionSignature extractFunctionSignature(const std::string& file_path,
                                              size_t line_number) const;
    std::string getClassContext(const std::string& file_path,
                               size_t line_number) const;
    std::string getNamespaceContext(const std::string& file_path,
                                   size_t line_number) const;
    bool isCodeSafetyCritical(const std::string& file_path,
                             size_t line_number) const;
    DesignAssuranceLevel determineCodeDAL(const std::string& file_path,
                                         size_t line_number) const;

    // Impact analysis helpers
    std::vector<std::string> findRequirementsForFunction(
        const std::string& function_name) const;
    std::vector<std::string> findRequirementsForFile(
        const std::string& file_path) const;
    std::vector<std::string> findTestsForRequirement(
        const std::string& requirement_id) const;
    std::vector<std::string> findTestsForFunction(
        const std::string& function_name) const;
    std::vector<std::string> findArtifactsForRequirement(
        const std::string& requirement_id) const;
    std::vector<std::string> findIndirectImpacts(
        const std::string& entity_id) const;

    // Scope determination helpers
    ReverificationLevel calculateReverificationLevel(
        const std::vector<AffectedRequirement>& requirements,
        const std::vector<AffectedTestCase>& tests) const;
    double estimateEffort(const ReverificationScope& scope) const;
    std::vector<std::string> determineTestsToRun(
        const std::vector<AffectedTestCase>& tests) const;

    // Report generation helpers
    std::string generateHTMLReport() const;
    std::string generateXMLReport() const;
    std::string generateJSONReport() const;
    std::string generateMarkdownReport() const;
    void generatePDFReport(const std::string& output_path) const;
    std::string generateImpactSummaryHTML() const;
    std::string generateRequirementsImpactHTML() const;
    std::string generateTestImpactHTML() const;
    std::string generateArtifactImpactHTML() const;
    std::string generateReverificationScopeHTML() const;

    // Validation helpers
    bool validateRTMIntegration() const;
    bool validateTestMappings() const;
    bool validateArtifactRegistry() const;
};

/**
 * Factory for creating standard configurations
 */
class ChangeImpactAnalysisFactory {
public:
    /**
     * Create DAL A analysis configuration
     * @param project_root Project root directory
     * @return Configuration for DAL A analysis
     */
    static ChangeImpactAnalysisConfig createDALAConfig(
        const std::string& project_root);

    /**
     * Create DAL B analysis configuration
     * @param project_root Project root directory
     * @return Configuration for DAL B analysis
     */
    static ChangeImpactAnalysisConfig createDALBConfig(
        const std::string& project_root);

    /**
     * Create quick analysis configuration
     * Minimal analysis for development use
     * @param project_root Project root directory
     * @return Minimal configuration
     */
    static ChangeImpactAnalysisConfig createQuickConfig(
        const std::string& project_root);

    /**
     * Create FCC specific configuration
     * @return Configuration for FCC analysis
     */
    static ChangeImpactAnalysisConfig createFCCConfig();

    /**
     * Create FEP specific configuration
     * @return Configuration for FEP analysis
     */
    static ChangeImpactAnalysisConfig createFEPConfig();

    /**
     * Create Stall Protection specific configuration
     * @return Configuration for Stall Protection analysis
     */
    static ChangeImpactAnalysisConfig createStallProtectionConfig();

    /**
     * Create Sensor Interface specific configuration
     * @return Configuration for Sensor Interface analysis
     */
    static ChangeImpactAnalysisConfig createSensorInterfaceConfig();
};

/**
 * Utility functions for change impact analysis
 */
class ChangeImpactAnalysisUtils {
public:
    /**
     * Format change type as string
     * @param type Change type
     * @return String representation
     */
    static std::string formatChangeType(ChangeType type);

    /**
     * Format change scope as string
     * @param scope Change scope
     * @return String representation
     */
    static std::string formatChangeScope(ChangeScope scope);

    /**
     * Format re-verification level as string
     * @param level Re-verification level
     * @return String representation
     */
    static std::string formatReverificationLevel(ReverificationLevel level);

    /**
     * Format artifact type as string
     * @param type Artifact type
     * @return String representation
     */
    static std::string formatArtifactType(ArtifactType type);

    /**
     * Parse change type from string
     * @param str String representation
     * @return Change type
     */
    static ChangeType parseChangeType(const std::string& str);

    /**
     * Parse artifact type from string
     * @param str String representation
     * @return Artifact type
     */
    static ArtifactType parseArtifactType(const std::string& str);

    /**
     * Calculate change scope from changes
     * @param changes Vector of code changes
     * @return Overall change scope
     */
    static ChangeScope calculateChangeScope(
        const std::vector<CodeChange>& changes);

    /**
     * Merge multiple impact summaries
     * @param summaries Vector of summaries to merge
     * @return Merged summary
     */
    static ImpactAnalysisSummary mergeSummaries(
        const std::vector<ImpactAnalysisSummary>& summaries);

    /**
     * Compare two analysis runs
     * @param baseline Baseline analysis
     * @param current Current analysis
     * @return Comparison report
     */
    static std::string compareAnalyses(
        const ImpactAnalysisSummary& baseline,
        const ImpactAnalysisSummary& current);

    /**
     * Validate impact analysis completeness
     * @param tool Impact analysis tool instance
     * @return Vector of validation findings
     */
    static std::vector<std::string> validateAnalysisCompleteness(
        const ChangeImpactAnalysisTool& tool);

    /**
     * Generate change impact matrix
     * @param changes Code changes
     * @param requirements Affected requirements
     * @param tests Affected tests
     * @return HTML matrix representation
     */
    static std::string generateImpactMatrix(
        const std::vector<CodeChange>& changes,
        const std::vector<AffectedRequirement>& requirements,
        const std::vector<AffectedTestCase>& tests);
};

/**
 * Integration with other certification tools
 */
class ChangeImpactIntegration {
public:
    /**
     * Import changes from external SCM
     * @param scm_type SCM type (git, svn, clearcase)
     * @param connection_string Connection configuration
     * @param from_revision From revision
     * @param to_revision To revision
     * @param tool Impact analysis tool instance
     * @return Number of changes imported
     */
    static size_t importFromSCM(
        const std::string& scm_type,
        const std::string& connection_string,
        const std::string& from_revision,
        const std::string& to_revision,
        ChangeImpactAnalysisTool& tool);

    /**
     * Export impact to issue tracker
     * @param tracker_type Tracker type (jira, github, linear)
     * @param connection_string Connection configuration
     * @param tool Impact analysis tool instance
     * @return StatusCode indicating success
     */
    static StatusCode exportToIssueTracker(
        const std::string& tracker_type,
        const std::string& connection_string,
        const ChangeImpactAnalysisTool& tool);

    /**
     * Synchronize with DOORS for requirements
     * @param doors_connection DOORS connection string
     * @param tool Impact analysis tool instance
     * @return StatusCode indicating success
     */
    static StatusCode synchronizeWithDOORS(
        const std::string& doors_connection,
        ChangeImpactAnalysisTool& tool);

    /**
     * Link with coverage analyzer
     * @param coverage_db_path Coverage database path
     * @param tool Impact analysis tool instance
     * @return StatusCode indicating success
     */
    static StatusCode linkCoverageAnalyzer(
        const std::string& coverage_db_path,
        ChangeImpactAnalysisTool& tool);

    /**
     * Link with WCET analyzer
     * @param wcet_analysis_path WCET analysis path
     * @param tool Impact analysis tool instance
     * @return StatusCode indicating success
     */
    static StatusCode linkWCETAnalyzer(
        const std::string& wcet_analysis_path,
        ChangeImpactAnalysisTool& tool);
};

// String conversion functions
std::string ChangeTypeToString(ChangeType type);
ChangeType StringToChangeType(const std::string& str);
std::string ChangeScopeToString(ChangeScope scope);
std::string ReverificationLevelToString(ReverificationLevel level);
std::string ArtifactTypeToString(ArtifactType type);
ArtifactType StringToArtifactType(const std::string& str);

} // namespace certification
} // namespace ap

#endif // CHANGE_IMPACT_ANALYSIS_TOOL_H
