#ifndef SOURCE_FILE_PACKAGE_GENERATOR_H
#define SOURCE_FILE_PACKAGE_GENERATOR_H

#include <string>
#include <vector>
#include <map>
#include <memory>
#include <chrono>
#include <functional>
#include <optional>
#include "ap_types.h"
#include "certification.h"
#include "software_configuration_index_generator.h"
#include "requirements_traceability_matrix.h"

/**
 * @file source_file_package_generator.h
 * @brief DO-178C Source File Package (SFP) Generator
 *
 * This module generates the formal Source File Package (SFP) deliverable
 * required by DO-178C for certification submission. The SFP provides:
 * - Complete inventory of all source code files
 * - Cryptographic integrity verification (SHA-256/MD5 hashes)
 * - Version and baseline identification for each source file
 * - Coding standards compliance evidence
 * - Requirements traceability at the file and function level
 * - Complexity metrics and static analysis results
 *
 * The SFP is a mandatory certification deliverable that provides the
 * authoritative inventory of source code comprising the certified software.
 *
 * Requirements Traceability:
 * - CR-DEL-05: Software Configuration Index documentation
 * - CR-SW-07: Source code to design/requirements traceability
 * - CR-SW-04: Structural coverage at code level
 * - DR-FCC-02: MC/DC coverage for DAL A
 * - CR-SW-06: Software design traceability
 */

namespace ap {
namespace certification {

/**
 * @brief Export format for Source File Package
 */
enum class SFPExportFormat {
    HTML,           ///< HTML format for human readable documentation
    XML,            ///< XML format for tool integration
    JSON,           ///< JSON format for API consumption
    PDF_READY,      ///< HTML formatted for PDF conversion
    CSV             ///< CSV for spreadsheet analysis
};

/**
 * @brief Source file type classification
 */
enum class SourceFileType {
    SOURCE_CPP,         ///< C++ source file (.cpp, .cc, .cxx)
    SOURCE_C,           ///< C source file (.c)
    HEADER_CPP,         ///< C++ header file (.hpp, .hxx, .h++)
    HEADER_C,           ///< C header file (.h)
    INLINE_FILE,        ///< Inline implementation file (.inl, .ipp)
    ASSEMBLY,           ///< Assembly source file (.s, .asm)
    BUILD_SCRIPT,       ///< Build configuration (CMakeLists.txt, Makefile)
    CONFIGURATION,      ///< Configuration file (.cfg, .conf, .ini)
    LINKER_SCRIPT,      ///< Linker script (.ld, .lds)
    TEST_FILE,          ///< Test source file
    THIRD_PARTY         ///< Third party source code
};

/**
 * @brief Coding standards compliance status
 */
enum class CodingStandardsStatus {
    COMPLIANT,          ///< Fully compliant with coding standards
    MINOR_DEVIATIONS,   ///< Minor deviations documented
    MAJOR_DEVIATIONS,   ///< Major deviations requiring approval
    NOT_ANALYZED,       ///< Not yet analyzed
    EXEMPT              ///< Exempt from analysis (e.g., third party)
};

/**
 * @brief Source file record for SFP
 */
struct SourceFileRecord {
    std::string file_id;                ///< Unique file identifier (e.g., "SRC-FCC-0001")
    std::string name;                   ///< File name
    std::string path;                   ///< Relative path from project root
    SourceFileType type;                ///< Source file type
    ConfigurationItemStatus status;     ///< Configuration control status

    // Version and identification
    std::string version;                ///< Version string or commit hash
    std::string revision;               ///< Revision identifier
    std::string baseline_id;            ///< Associated baseline identifier

    // Integrity verification
    std::string sha256_hash;            ///< SHA-256 hash for integrity
    std::string md5_hash;               ///< MD5 hash (legacy compatibility)
    size_t file_size_bytes;             ///< File size in bytes

    // Metrics
    size_t lines_of_code;               ///< Executable lines of code
    size_t lines_of_comments;           ///< Comment lines
    size_t blank_lines;                 ///< Blank lines
    size_t total_lines;                 ///< Total lines
    double comment_ratio;               ///< Comment to code ratio
    size_t function_count;              ///< Number of functions defined
    size_t class_count;                 ///< Number of classes defined (C++)

    // Complexity metrics
    double max_cyclomatic_complexity;   ///< Maximum cyclomatic complexity
    double avg_cyclomatic_complexity;   ///< Average cyclomatic complexity
    size_t max_nesting_depth;           ///< Maximum nesting depth
    size_t max_function_length;         ///< Maximum function length (lines)

    // Coding standards
    CodingStandardsStatus standards_status;
    std::string standards_reference;    ///< Coding standard used (e.g., MISRA C:2012)
    size_t violations_count;            ///< Number of violations
    std::vector<std::string> violation_refs; ///< Violation record references
    std::vector<std::string> deviation_refs; ///< Approved deviation references

    // Static analysis
    bool static_analysis_complete;
    std::string analysis_tool;          ///< Tool used (e.g., "LDRA", "Polyspace")
    std::string analysis_date;          ///< Analysis date
    size_t warnings_count;              ///< Static analysis warnings
    size_t errors_count;                ///< Static analysis errors

    // Traceability
    DesignAssuranceLevel dal_level;     ///< Design Assurance Level
    std::string component;              ///< Parent component (e.g., "FCC", "AFDS")
    std::vector<std::string> requirement_refs;  ///< Traced requirements
    std::vector<std::string> design_refs;       ///< Traced design elements
    std::vector<std::string> test_refs;         ///< Test case references
    std::vector<std::string> dependencies;      ///< File dependencies (includes)

    // Git/VCS information
    std::string commit_hash;            ///< Git commit hash
    std::string commit_author;          ///< Commit author
    std::string commit_date;            ///< Commit date
    std::string branch;                 ///< Branch name
    std::string tag;                    ///< Tag if applicable

    // Certification metadata
    bool is_certified;                  ///< Whether file is certified
    std::string certification_date;     ///< Date of certification
    std::string approver;               ///< Configuration control approver
    std::string description;            ///< File description
    std::map<std::string, std::string> metadata;  ///< Additional metadata
};

/**
 * @brief Function record for detailed traceability
 */
struct FunctionRecord {
    std::string function_id;            ///< Unique function identifier
    std::string name;                   ///< Function name
    std::string signature;              ///< Function signature
    std::string file_id;                ///< Parent source file ID
    int start_line;                     ///< Start line number
    int end_line;                       ///< End line number
    size_t lines_of_code;               ///< Function LOC
    int cyclomatic_complexity;          ///< Cyclomatic complexity
    int nesting_depth;                  ///< Maximum nesting depth
    bool is_safety_critical;            ///< Safety critical function flag
    DesignAssuranceLevel dal_level;     ///< Function DAL level
    std::vector<std::string> requirement_refs;  ///< Traced requirements
    std::vector<std::string> test_refs;         ///< Test case references
    double statement_coverage;          ///< Statement coverage percentage
    double decision_coverage;           ///< Decision coverage percentage
    double mcdc_coverage;               ///< MC/DC coverage percentage
};

/**
 * @brief Coding standards rule deviation record
 */
struct CodingStandardsDeviation {
    std::string deviation_id;           ///< Deviation identifier
    std::string file_id;                ///< Affected file ID
    std::string rule_id;                ///< Rule identifier (e.g., "MISRA-C:2012 Rule 10.1")
    std::string rule_category;          ///< Rule category (Required, Advisory, etc.)
    int line_number;                    ///< Line number of deviation
    std::string description;            ///< Deviation description
    std::string justification;          ///< Technical justification
    std::string safety_impact;          ///< Safety impact analysis
    bool is_approved;                   ///< Approval status
    std::string approver;               ///< Approver name
    std::string approval_date;          ///< Approval date
    std::string approval_reference;     ///< Approval document reference
};

/**
 * @brief SFP statistics summary
 */
struct SFPStatistics {
    // File counts by type
    size_t total_files;
    std::map<SourceFileType, size_t> files_by_type;
    std::map<ConfigurationItemStatus, size_t> files_by_status;
    std::map<DesignAssuranceLevel, size_t> files_by_dal;
    std::map<std::string, size_t> files_by_component;

    // Code metrics
    size_t total_lines_of_code;
    size_t total_lines_of_comments;
    size_t total_blank_lines;
    size_t total_lines;
    double overall_comment_ratio;
    size_t total_functions;
    size_t total_classes;

    // Complexity metrics
    double max_cyclomatic_complexity;
    double avg_cyclomatic_complexity;
    size_t files_exceeding_complexity_threshold;

    // Coding standards
    std::map<CodingStandardsStatus, size_t> files_by_standards_status;
    size_t total_violations;
    size_t total_deviations;
    size_t approved_deviations;

    // Traceability
    size_t files_with_requirements;
    size_t files_without_requirements;
    size_t total_requirement_links;

    // Coverage
    double avg_statement_coverage;
    double avg_decision_coverage;
    double avg_mcdc_coverage;

    // Integrity
    size_t files_with_valid_hash;
    size_t files_missing_hash;

    std::chrono::system_clock::time_point generated_at;
};

/**
 * @brief SFP compliance assessment result
 */
struct SFPComplianceResult {
    bool is_compliant;
    bool is_complete;
    bool is_certified_ready;

    std::vector<std::string> missing_files;         ///< Required but missing files
    std::vector<std::string> uncontrolled_files;    ///< Files not under control
    std::vector<std::string> missing_hashes;        ///< Files without integrity hash
    std::vector<std::string> standards_violations;  ///< Unapproved coding violations
    std::vector<std::string> missing_traceability;  ///< Files without requirement trace
    std::vector<std::string> dal_violations;        ///< DAL assignment violations
    std::vector<std::string> complexity_violations; ///< Files exceeding complexity limits
    std::vector<std::string> coverage_gaps;         ///< Files with insufficient coverage

    std::vector<std::string> warnings;
    std::string compliance_statement;
    std::string assessment_date;
    std::string assessor_name;
    std::string assessor_organization;
};

/**
 * @brief Configuration for SFP generation
 */
struct SFPGeneratorConfig {
    std::string project_name;
    std::string project_version;
    std::string system_name;
    std::string part_number;                ///< Software part number
    DesignAssuranceLevel dal_level;
    std::string certification_authority;    ///< FAA, EASA, etc.
    std::string applicant_organization;
    std::string document_number;
    std::string revision;

    // Path configuration
    std::string project_root;               ///< Project root directory
    std::string output_directory;           ///< SFP output directory
    std::vector<std::string> source_directories;    ///< Source code directories
    std::vector<std::string> exclude_patterns;      ///< Patterns to exclude

    // Coding standards
    std::string coding_standard;            ///< Standard name (e.g., "MISRA C:2012")
    int max_cyclomatic_complexity;          ///< Maximum allowed complexity
    int max_function_length;                ///< Maximum function length (lines)
    int max_nesting_depth;                  ///< Maximum nesting depth

    // Options
    bool calculate_hashes;
    bool verify_integrity;
    bool calculate_metrics;
    bool check_coding_standards;
    bool track_requirements;
    bool analyze_complexity;
    bool include_git_info;
    bool include_dependencies;
    bool include_function_level;
    bool include_coverage_data;
    bool include_static_analysis;
    bool include_third_party;
};

/**
 * @brief Source File Package Generator
 *
 * Generates the formal DO-178C Source File Package deliverable.
 * This is a mandatory certification artifact that provides the complete
 * inventory of all source code files that comprise the certified software.
 */
class SourceFilePackageGenerator {
public:
    SourceFilePackageGenerator();
    ~SourceFilePackageGenerator();

    /**
     * @brief Initialize the generator with configuration
     * @param config Generator configuration
     * @return StatusCode indicating success or failure
     */
    StatusCode initialize(const SFPGeneratorConfig& config);

    /**
     * @brief Scan project directory for source files
     * @return Number of files discovered
     */
    size_t scanProjectDirectory();

    /**
     * @brief Add a source file record manually
     * @param record Source file record to add
     * @return StatusCode indicating success or failure
     */
    StatusCode addSourceFile(const SourceFileRecord& record);

    /**
     * @brief Remove a source file record
     * @param file_id File identifier
     * @return StatusCode indicating success or failure
     */
    StatusCode removeSourceFile(const std::string& file_id);

    /**
     * @brief Update a source file record
     * @param record Updated source file record
     * @return StatusCode indicating success or failure
     */
    StatusCode updateSourceFile(const SourceFileRecord& record);

    /**
     * @brief Add a function record
     * @param record Function record
     * @return StatusCode indicating success or failure
     */
    StatusCode addFunction(const FunctionRecord& record);

    /**
     * @brief Register a coding standards deviation
     * @param deviation Deviation record
     * @return StatusCode indicating success or failure
     */
    StatusCode registerDeviation(const CodingStandardsDeviation& deviation);

    /**
     * @brief Approve a coding standards deviation
     * @param deviation_id Deviation identifier
     * @param approver Approver name
     * @param reference Approval document reference
     * @return StatusCode indicating success or failure
     */
    StatusCode approveDeviation(const std::string& deviation_id,
                                const std::string& approver,
                                const std::string& reference);

    /**
     * @brief Link to Software Configuration Index
     * @param sci_generator SCI generator instance
     */
    void linkSCIGenerator(std::shared_ptr<SoftwareConfigurationIndexGenerator> sci_generator);

    /**
     * @brief Link to Requirements Traceability Matrix
     * @param rtm RTM instance
     */
    void linkRTM(std::shared_ptr<RequirementsTraceabilityMatrix> rtm);

    /**
     * @brief Calculate statistics for the SFP
     * @return SFPStatistics with all metrics
     */
    SFPStatistics calculateStatistics() const;

    /**
     * @brief Perform compliance assessment
     * @return SFPComplianceResult with compliance status
     */
    SFPComplianceResult assessCompliance() const;

    /**
     * @brief Validate SFP is ready for certification
     * @return true if all requirements met
     */
    bool validateCertificationReadiness() const;

    /**
     * @brief Verify integrity of all source files
     * @return Vector of files with integrity issues
     */
    std::vector<std::string> verifyIntegrity() const;

    /**
     * @brief Verify requirements traceability
     * @return Vector of files with traceability issues
     */
    std::vector<std::string> verifyTraceability() const;

    /**
     * @brief Generate the Source File Package document
     * @param format Export format
     * @param output_path Output file path
     * @return StatusCode indicating success or failure
     */
    StatusCode generateSFP(SFPExportFormat format,
                           const std::string& output_path) const;

    /**
     * @brief Generate executive summary
     * @param output_path Output file path
     * @return StatusCode indicating success or failure
     */
    StatusCode generateExecutiveSummary(const std::string& output_path) const;

    /**
     * @brief Generate coding standards compliance report
     * @param output_path Output file path
     * @return StatusCode indicating success or failure
     */
    StatusCode generateCodingStandardsReport(const std::string& output_path) const;

    /**
     * @brief Generate complexity metrics report
     * @param output_path Output file path
     * @return StatusCode indicating success or failure
     */
    StatusCode generateComplexityReport(const std::string& output_path) const;

    /**
     * @brief Generate traceability matrix report
     * @param output_path Output file path
     * @return StatusCode indicating success or failure
     */
    StatusCode generateTraceabilityReport(const std::string& output_path) const;

    /**
     * @brief Generate certification evidence package
     * @param output_directory Directory for all generated files
     * @return StatusCode indicating success or failure
     */
    StatusCode generateCertificationEvidencePackage(
        const std::string& output_directory) const;

    /**
     * @brief Export SFP to HTML format
     * @param output_path Output file path
     * @return true if successful
     */
    bool exportToHTML(const std::string& output_path) const;

    /**
     * @brief Export SFP to XML format
     * @param output_path Output file path
     * @return true if successful
     */
    bool exportToXML(const std::string& output_path) const;

    /**
     * @brief Export SFP to JSON format
     * @param output_path Output file path
     * @return true if successful
     */
    bool exportToJSON(const std::string& output_path) const;

    /**
     * @brief Export SFP to CSV for analysis
     * @param output_path Output file path
     * @return StatusCode indicating success or failure
     */
    StatusCode exportToCSV(const std::string& output_path) const;

    /**
     * @brief Get all source file records
     * @return Vector of all source file records
     */
    std::vector<SourceFileRecord> getAllFiles() const;

    /**
     * @brief Get files by type
     * @param type Source file type
     * @return Vector of matching files
     */
    std::vector<SourceFileRecord> getFilesByType(SourceFileType type) const;

    /**
     * @brief Get files by component
     * @param component Component name
     * @return Vector of matching files
     */
    std::vector<SourceFileRecord> getFilesByComponent(const std::string& component) const;

    /**
     * @brief Get files by DAL
     * @param dal Design Assurance Level
     * @return Vector of matching files
     */
    std::vector<SourceFileRecord> getFilesByDAL(DesignAssuranceLevel dal) const;

    /**
     * @brief Get a specific file by ID
     * @param file_id File identifier
     * @return Optional source file record
     */
    std::optional<SourceFileRecord> getFile(const std::string& file_id) const;

    /**
     * @brief Get all functions for a file
     * @param file_id File identifier
     * @return Vector of function records
     */
    std::vector<FunctionRecord> getFunctions(const std::string& file_id) const;

    /**
     * @brief Get all coding standards deviations
     * @return Vector of all deviation records
     */
    std::vector<CodingStandardsDeviation> getAllDeviations() const;

    /**
     * @brief Get unapproved deviations
     * @return Vector of unapproved deviation records
     */
    std::vector<CodingStandardsDeviation> getUnapprovedDeviations() const;

    /**
     * @brief Get configuration
     * @return Current configuration
     */
    const SFPGeneratorConfig& getConfig() const;

    /**
     * @brief Set certification signatory information
     * @param name Signatory name
     * @param title Signatory title (e.g., DER, CVE)
     * @param organization Organization name
     */
    void setSignatory(const std::string& name,
                      const std::string& title,
                      const std::string& organization);

    /**
     * @brief Load SFP data from file
     * @param file_path Path to configuration file (JSON/XML)
     * @return StatusCode indicating success or failure
     */
    StatusCode loadFromFile(const std::string& file_path);

    /**
     * @brief Save SFP data to file
     * @param file_path Path to output file
     * @return StatusCode indicating success or failure
     */
    StatusCode saveToFile(const std::string& file_path) const;

private:
    class Impl;
    std::unique_ptr<Impl> pImpl_;

    // Helper methods for report generation
    std::string generateHTMLPackage() const;
    std::string generateXMLPackage() const;
    std::string generateJSONPackage() const;
    std::string generateCSVPackage() const;
    std::string generateHTMLHeader(const std::string& title) const;
    std::string generateHTMLFooter() const;
    std::string generateFileTableHTML(const std::vector<SourceFileRecord>& files) const;
    std::string generateStatisticsHTML(const SFPStatistics& stats) const;
    std::string generateComplianceStatementHTML(const SFPComplianceResult& result) const;
    std::string generateFunctionTableHTML(const std::vector<FunctionRecord>& functions) const;
    std::string generateDeviationTableHTML(const std::vector<CodingStandardsDeviation>& deviations) const;

    // Formatting helpers
    std::string formatTimestamp(const std::chrono::system_clock::time_point& time) const;
    std::string formatFileType(SourceFileType type) const;
    std::string formatFileStatus(ConfigurationItemStatus status) const;
    std::string formatStandardsStatus(CodingStandardsStatus status) const;
    std::string formatDAL(DesignAssuranceLevel dal) const;
    std::string formatFileSize(size_t bytes) const;

    // Scanning helpers
    void scanSourceFiles(const std::string& directory);
    void scanHeaderFiles(const std::string& directory);
    bool shouldExclude(const std::string& path) const;
    SourceFileType determineFileType(const std::string& path) const;
    DesignAssuranceLevel determineDAL(const std::string& path) const;
    std::string calculateSHA256(const std::string& file_path) const;
    std::string calculateMD5(const std::string& file_path) const;
    void calculateMetrics(const std::string& file_path, SourceFileRecord& record) const;
    std::vector<std::string> extractDependencies(const std::string& file_path) const;
    std::vector<std::string> extractRequirementRefs(const std::string& file_path) const;
    std::string getGitCommitHash(const std::string& file_path) const;
    std::string getGitAuthor(const std::string& file_path) const;
    std::string getGitBranch() const;
    std::string inferComponent(const std::string& path) const;
};

/**
 * @brief Factory class for creating standard SFP entries
 */
class SFPEntryFactory {
public:
    /**
     * @brief Create a source file record
     * @param path File path
     * @param type Source file type
     * @param component Component name
     * @param dal DAL level
     * @return SourceFileRecord
     */
    static SourceFileRecord createSourceFileRecord(
        const std::string& path,
        SourceFileType type,
        const std::string& component,
        DesignAssuranceLevel dal);

    /**
     * @brief Create a function record
     * @param name Function name
     * @param signature Function signature
     * @param file_id Parent file ID
     * @return FunctionRecord
     */
    static FunctionRecord createFunctionRecord(
        const std::string& name,
        const std::string& signature,
        const std::string& file_id);

    /**
     * @brief Create a coding standards deviation record
     * @param file_id Affected file ID
     * @param rule_id Rule identifier
     * @param line_number Line number
     * @param description Description
     * @return CodingStandardsDeviation
     */
    static CodingStandardsDeviation createDeviation(
        const std::string& file_id,
        const std::string& rule_id,
        int line_number,
        const std::string& description);
};

/**
 * @brief Utility class for SFP operations
 */
class SFPUtils {
public:
    /**
     * @brief Validate SFP compliance with DO-178C requirements
     * @param sfp_generator SFP generator instance
     * @return Vector of validation findings
     */
    static std::vector<std::string> validateDO178CCompliance(
        const SourceFilePackageGenerator& sfp_generator);

    /**
     * @brief Generate source file ID
     * @param sequence_number Sequence number
     * @param type File type
     * @return Formatted file ID
     */
    static std::string generateFileId(size_t sequence_number,
                                      SourceFileType type);

    /**
     * @brief Generate function ID
     * @param file_id Parent file ID
     * @param function_name Function name
     * @return Formatted function ID
     */
    static std::string generateFunctionId(const std::string& file_id,
                                          const std::string& function_name);

    /**
     * @brief Verify file integrity against stored hash
     * @param record Source file record
     * @param project_root Project root directory
     * @return true if hash matches
     */
    static bool verifyFileIntegrity(const SourceFileRecord& record,
                                    const std::string& project_root);

    /**
     * @brief Infer component from file path
     * @param path File path
     * @return Inferred component name
     */
    static std::string inferComponent(const std::string& path);

    /**
     * @brief Calculate total lines of code
     * @param files Source file records
     * @return Total LOC
     */
    static size_t calculateTotalLOC(const std::vector<SourceFileRecord>& files);

    /**
     * @brief Get files exceeding complexity threshold
     * @param files Source file records
     * @param threshold Complexity threshold
     * @return Vector of file IDs exceeding threshold
     */
    static std::vector<std::string> getFilesExceedingComplexity(
        const std::vector<SourceFileRecord>& files,
        int threshold);
};

// String conversion functions for serialization
std::string SourceFileTypeToString(SourceFileType type);
SourceFileType StringToSourceFileType(const std::string& str);
std::string CodingStandardsStatusToString(CodingStandardsStatus status);
CodingStandardsStatus StringToCodingStandardsStatus(const std::string& str);
std::string SFPExportFormatToString(SFPExportFormat format);

} // namespace certification
} // namespace ap

#endif // SOURCE_FILE_PACKAGE_GENERATOR_H
