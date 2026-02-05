#ifndef SOFTWARE_CONFIGURATION_INDEX_GENERATOR_H
#define SOFTWARE_CONFIGURATION_INDEX_GENERATOR_H

#include <string>
#include <vector>
#include <map>
#include <memory>
#include <chrono>
#include <functional>
#include <optional>
#include "ap_types.h"
#include "certification.h"

/**
 * @file software_configuration_index_generator.h
 * @brief DO-178C Software Configuration Index Generator (CR-DEL-05)
 *
 * This module generates the formal Software Configuration Index (SCI) deliverable
 * required by DO-178C for certification submission. Per CR-DEL-05, the SCI provides:
 * - Definitive inventory of the certified software product
 * - Identification of every software item including source code, object code,
 *   executable code, data files, tools, and documentation
 * - Exact versions and configuration identifiers for all components
 * - Integrity verification through cryptographic hashes
 * - Baseline and release management information
 *
 * Requirements Traceability:
 * - CR-DEL-05: Software Configuration Index shall be produced documenting all
 *   software components and their versions
 * - CR-SW-05: Software requirements shall be traceable to system requirements
 * - CR-SW-07: Source code shall be traceable to software design and requirements
 */

namespace ap {
namespace certification {

/**
 * @brief Export format for Software Configuration Index
 */
enum class SCIExportFormat {
    HTML,           ///< HTML format for human-readable documentation
    XML,            ///< XML format for tool integration
    JSON,           ///< JSON format for API consumption
    PDF_READY,      ///< HTML formatted for PDF conversion
    CSV             ///< CSV for spreadsheet analysis
};

/**
 * @brief Type of configuration item
 */
enum class ConfigurationItemType {
    SOURCE_CODE,        ///< Source code files (.cpp, .c, .h, .hpp)
    HEADER_FILE,        ///< Header files
    OBJECT_CODE,        ///< Compiled object files (.o, .obj)
    EXECUTABLE,         ///< Executable binaries
    LIBRARY,            ///< Static or shared libraries
    DATA_FILE,          ///< Configuration and data files
    PARAMETER_FILE,     ///< Parameter data files
    BUILD_SCRIPT,       ///< Build configuration files (CMake, Make)
    TEST_PROCEDURE,     ///< Test procedures and scripts
    TEST_DATA,          ///< Test data files
    DOCUMENTATION,      ///< Documentation files
    TOOL,               ///< Development tools
    THIRD_PARTY,        ///< Third-party components
    FIRMWARE            ///< Embedded firmware
};

/**
 * @brief Configuration item status
 */
enum class ConfigurationItemStatus {
    CONTROLLED,         ///< Item is under configuration control
    BASELINE,           ///< Item is part of approved baseline
    RELEASED,           ///< Item has been released for certification
    MODIFIED,           ///< Item has been modified since baseline
    DELETED,            ///< Item has been removed from configuration
    PENDING_REVIEW      ///< Item awaiting configuration control board review
};

/**
 * @brief Configuration item record
 */
struct ConfigurationItem {
    std::string item_id;                ///< Unique configuration item ID (e.g., "CI-SRC-0001")
    std::string name;                   ///< Item name/filename
    std::string path;                   ///< Relative path from project root
    ConfigurationItemType type;         ///< Type of configuration item
    ConfigurationItemStatus status;     ///< Current status

    // Version information
    std::string version;                ///< Version string (e.g., "1.0.0", git hash)
    std::string revision;               ///< Revision identifier
    std::string baseline_id;            ///< Associated baseline identifier

    // Integrity verification
    std::string sha256_hash;            ///< SHA-256 hash for integrity verification
    std::string md5_hash;               ///< MD5 hash (for legacy compatibility)
    size_t file_size_bytes;             ///< File size in bytes

    // Timestamps
    std::string creation_date;          ///< Item creation date
    std::string last_modified_date;     ///< Last modification date
    std::string release_date;           ///< Release date (if applicable)

    // Traceability
    DesignAssuranceLevel dal_level;     ///< Design Assurance Level
    std::string component;              ///< Parent component (e.g., "FCC", "AFDS")
    std::vector<std::string> dependencies;      ///< Dependencies on other items
    std::vector<std::string> requirement_refs;  ///< Traced requirements

    // Git/VCS information
    std::string commit_hash;            ///< Git commit hash
    std::string commit_author;          ///< Commit author
    std::string commit_message;         ///< Commit message summary
    std::string branch;                 ///< Branch name
    std::string tag;                    ///< Tag if applicable

    // Certification metadata
    bool is_certified;                  ///< Whether item is certified
    std::string certification_date;     ///< Date of certification
    std::string approver;               ///< Configuration control approver
    std::string description;            ///< Item description
    std::map<std::string, std::string> metadata;  ///< Additional metadata
};

/**
 * @brief Software baseline record
 */
struct SoftwareBaseline {
    std::string baseline_id;            ///< Unique baseline identifier (e.g., "BL-1.0.0")
    std::string name;                   ///< Baseline name
    std::string description;            ///< Baseline description
    std::string version;                ///< Software version
    std::string release_type;           ///< Release type (Development, Test, Certification)

    std::chrono::system_clock::time_point creation_date;
    std::chrono::system_clock::time_point approval_date;

    std::string created_by;             ///< Creator
    std::string approved_by;            ///< Approver
    std::string approval_authority;     ///< Approval authority (CCB, DER, etc.)

    std::string git_tag;                ///< Git tag for baseline
    std::string git_commit;             ///< Git commit for baseline

    std::vector<std::string> configuration_items;  ///< Items in this baseline
    std::map<std::string, std::string> item_versions;  ///< Item ID to version map

    bool is_released;                   ///< Whether baseline is released
    bool is_certified;                  ///< Whether baseline is certified
    std::string certification_authority; ///< Certifying authority
    std::string certification_date;     ///< Certification date
};

/**
 * @brief Tool qualification record per DO-178C Section 12.2
 */
struct ToolQualificationRecord {
    std::string tool_id;                ///< Tool identifier
    std::string tool_name;              ///< Tool name (e.g., "GCC", "LDRA")
    std::string vendor;                 ///< Tool vendor
    std::string version;                ///< Tool version
    std::string tool_type;              ///< Tool type (Compiler, Coverage, Test)

    enum class QualificationLevel {
        TQL_1,      ///< Criteria 1: Output is part of software, errors not detected
        TQL_2,      ///< Criteria 2: Automates verification, errors not detected
        TQL_3,      ///< Criteria 3: May fail to detect error
        TQL_4,      ///< Criteria 4: May fail to detect error but not introduce
        TQL_5,      ///< Criteria 5: Cannot introduce or fail to detect errors
        NOT_APPLICABLE
    };

    QualificationLevel qualification_level;
    std::string qualification_status;   ///< Qualified, Pending, Not Required
    std::string qualification_date;     ///< Date qualified
    std::string qualification_evidence; ///< Reference to qualification evidence
    std::string operational_requirements; ///< Operational requirements/restrictions
    std::vector<std::string> known_issues; ///< Known tool issues/errata
    std::string hash;                   ///< Tool executable hash
};

/**
 * @brief SCI statistics summary
 */
struct SCIStatistics {
    // Item counts by type
    size_t total_items;
    std::map<ConfigurationItemType, size_t> items_by_type;
    std::map<ConfigurationItemStatus, size_t> items_by_status;
    std::map<DesignAssuranceLevel, size_t> items_by_dal;
    std::map<std::string, size_t> items_by_component;

    // Code metrics
    size_t total_source_files;
    size_t total_header_files;
    size_t total_lines_of_code;
    size_t total_file_size_bytes;

    // Baseline statistics
    size_t total_baselines;
    size_t released_baselines;
    size_t certified_baselines;

    // Tool statistics
    size_t total_tools;
    size_t qualified_tools;

    // Integrity
    size_t items_with_valid_hash;
    size_t items_missing_hash;

    // Timestamp
    std::chrono::system_clock::time_point generated_at;
};

/**
 * @brief SCI compliance assessment result
 */
struct SCIComplianceResult {
    bool is_compliant;
    bool is_complete;
    bool is_certified_ready;

    std::vector<std::string> missing_items;         ///< Required but missing items
    std::vector<std::string> uncontrolled_items;    ///< Items not under control
    std::vector<std::string> missing_hashes;        ///< Items without integrity hash
    std::vector<std::string> unqualified_tools;     ///< Tools requiring qualification
    std::vector<std::string> missing_traceability;  ///< Items without requirement trace
    std::vector<std::string> dal_violations;        ///< DAL assignment violations

    std::vector<std::string> warnings;
    std::string compliance_statement;
    std::string assessment_date;
    std::string assessor_name;
    std::string assessor_organization;
};

/**
 * @brief Configuration for SCI generation
 */
struct SCIGeneratorConfig {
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
    std::string output_directory;
    std::vector<std::string> source_directories;    ///< Source code directories
    std::vector<std::string> exclude_patterns;      ///< Patterns to exclude

    // Options
    bool include_object_code;
    bool include_third_party;
    bool include_test_files;
    bool include_documentation;
    bool calculate_hashes;
    bool include_git_info;
    bool include_dependencies;
    bool include_lines_of_code;
};

/**
 * @brief Software Configuration Index Generator
 *
 * Generates the formal DO-178C Software Configuration Index deliverable (CR-DEL-05).
 * This is a mandatory certification artifact that provides the definitive inventory
 * of all software components that comprise the certified product.
 */
class SoftwareConfigurationIndexGenerator {
public:
    SoftwareConfigurationIndexGenerator();
    ~SoftwareConfigurationIndexGenerator();

    /**
     * @brief Initialize the generator with configuration
     * @param config Generator configuration
     * @return StatusCode indicating success or failure
     */
    StatusCode initialize(const SCIGeneratorConfig& config);

    /**
     * @brief Scan project directory for configuration items
     * @return Number of items discovered
     */
    size_t scanProjectDirectory();

    /**
     * @brief Add a configuration item manually
     * @param item Configuration item to add
     * @return StatusCode indicating success or failure
     */
    StatusCode addConfigurationItem(const ConfigurationItem& item);

    /**
     * @brief Remove a configuration item
     * @param item_id Item identifier
     * @return StatusCode indicating success or failure
     */
    StatusCode removeConfigurationItem(const std::string& item_id);

    /**
     * @brief Update a configuration item
     * @param item Updated configuration item
     * @return StatusCode indicating success or failure
     */
    StatusCode updateConfigurationItem(const ConfigurationItem& item);

    /**
     * @brief Create a software baseline
     * @param baseline Baseline record
     * @return StatusCode indicating success or failure
     */
    StatusCode createBaseline(const SoftwareBaseline& baseline);

    /**
     * @brief Register a development tool
     * @param tool Tool qualification record
     * @return StatusCode indicating success or failure
     */
    StatusCode registerTool(const ToolQualificationRecord& tool);

    /**
     * @brief Calculate statistics for the SCI
     * @return SCIStatistics with all metrics
     */
    SCIStatistics calculateStatistics() const;

    /**
     * @brief Perform compliance assessment
     * @return SCIComplianceResult with compliance status
     */
    SCIComplianceResult assessCompliance() const;

    /**
     * @brief Validate SCI is ready for certification
     * @return true if all requirements met
     */
    bool validateCertificationReadiness() const;

    /**
     * @brief Verify integrity of all configuration items
     * @return Vector of items with integrity issues
     */
    std::vector<std::string> verifyIntegrity() const;

    /**
     * @brief Generate the Software Configuration Index document
     * @param format Export format
     * @param output_path Output file path
     * @return StatusCode indicating success or failure
     */
    StatusCode generateSCI(SCIExportFormat format,
                           const std::string& output_path) const;

    /**
     * @brief Generate executive summary
     * @param output_path Output file path
     * @return StatusCode indicating success or failure
     */
    StatusCode generateExecutiveSummary(const std::string& output_path) const;

    /**
     * @brief Generate tool qualification summary
     * @param output_path Output file path
     * @return StatusCode indicating success or failure
     */
    StatusCode generateToolQualificationSummary(const std::string& output_path) const;

    /**
     * @brief Generate baseline comparison report
     * @param baseline1_id First baseline ID
     * @param baseline2_id Second baseline ID
     * @param output_path Output file path
     * @return StatusCode indicating success or failure
     */
    StatusCode generateBaselineComparison(const std::string& baseline1_id,
                                          const std::string& baseline2_id,
                                          const std::string& output_path) const;

    /**
     * @brief Generate certification evidence package
     * @param output_directory Directory for all generated files
     * @return StatusCode indicating success or failure
     */
    StatusCode generateCertificationEvidencePackage(
        const std::string& output_directory) const;

    /**
     * @brief Export SCI to CSV for analysis
     * @param output_path Output file path
     * @return StatusCode indicating success or failure
     */
    StatusCode exportToCSV(const std::string& output_path) const;

    /**
     * @brief Get all configuration items
     * @return Vector of all configuration items
     */
    std::vector<ConfigurationItem> getAllItems() const;

    /**
     * @brief Get items by type
     * @param type Configuration item type
     * @return Vector of matching items
     */
    std::vector<ConfigurationItem> getItemsByType(ConfigurationItemType type) const;

    /**
     * @brief Get items by component
     * @param component Component name
     * @return Vector of matching items
     */
    std::vector<ConfigurationItem> getItemsByComponent(const std::string& component) const;

    /**
     * @brief Get items by DAL
     * @param dal Design Assurance Level
     * @return Vector of matching items
     */
    std::vector<ConfigurationItem> getItemsByDAL(DesignAssuranceLevel dal) const;

    /**
     * @brief Get a specific item by ID
     * @param item_id Item identifier
     * @return Optional configuration item
     */
    std::optional<ConfigurationItem> getItem(const std::string& item_id) const;

    /**
     * @brief Get all baselines
     * @return Vector of all baselines
     */
    std::vector<SoftwareBaseline> getAllBaselines() const;

    /**
     * @brief Get a specific baseline
     * @param baseline_id Baseline identifier
     * @return Optional baseline record
     */
    std::optional<SoftwareBaseline> getBaseline(const std::string& baseline_id) const;

    /**
     * @brief Get all registered tools
     * @return Vector of all tool records
     */
    std::vector<ToolQualificationRecord> getAllTools() const;

    /**
     * @brief Get configuration
     * @return Current configuration
     */
    const SCIGeneratorConfig& getConfig() const;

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
     * @brief Load configuration items from file
     * @param file_path Path to configuration file (JSON/XML)
     * @return StatusCode indicating success or failure
     */
    StatusCode loadFromFile(const std::string& file_path);

    /**
     * @brief Save configuration items to file
     * @param file_path Path to output file
     * @return StatusCode indicating success or failure
     */
    StatusCode saveToFile(const std::string& file_path) const;

private:
    class Impl;
    std::unique_ptr<Impl> pImpl_;

    // Helper methods for report generation
    std::string generateHTMLIndex() const;
    std::string generateXMLIndex() const;
    std::string generateJSONIndex() const;
    std::string generateCSVIndex() const;
    std::string generateHTMLHeader(const std::string& title) const;
    std::string generateHTMLFooter() const;
    std::string generateItemTableHTML(const std::vector<ConfigurationItem>& items) const;
    std::string generateStatisticsHTML(const SCIStatistics& stats) const;
    std::string generateComplianceStatementHTML(const SCIComplianceResult& result) const;
    std::string generateToolTableHTML(const std::vector<ToolQualificationRecord>& tools) const;
    std::string generateBaselineTableHTML(const std::vector<SoftwareBaseline>& baselines) const;

    // Formatting helpers
    std::string formatTimestamp(const std::chrono::system_clock::time_point& time) const;
    std::string formatItemType(ConfigurationItemType type) const;
    std::string formatItemStatus(ConfigurationItemStatus status) const;
    std::string formatDAL(DesignAssuranceLevel dal) const;
    std::string formatFileSize(size_t bytes) const;
    std::string formatToolQualLevel(ToolQualificationRecord::QualificationLevel level) const;

    // Scanning helpers
    void scanSourceFiles(const std::string& directory);
    void scanObjectFiles(const std::string& directory);
    void scanDataFiles(const std::string& directory);
    void scanDocumentation(const std::string& directory);
    bool shouldExclude(const std::string& path) const;
    ConfigurationItemType determineItemType(const std::string& path) const;
    DesignAssuranceLevel determineDAL(const std::string& path) const;
    std::string calculateSHA256(const std::string& file_path) const;
    std::string calculateMD5(const std::string& file_path) const;
    size_t countLinesOfCode(const std::string& file_path) const;
    std::vector<std::string> extractDependencies(const std::string& file_path) const;
    std::string getGitCommitHash(const std::string& file_path) const;
    std::string getGitAuthor(const std::string& file_path) const;
    std::string getGitCommitMessage(const std::string& file_path) const;
    std::string getGitBranch() const;
    std::string getGitTag(const std::string& commit_hash) const;
};

/**
 * @brief Factory class for creating standard SCI entries
 */
class SCIEntryFactory {
public:
    /**
     * @brief Create a source code configuration item
     * @param path File path
     * @param component Component name
     * @param dal DAL level
     * @return ConfigurationItem
     */
    static ConfigurationItem createSourceCodeItem(
        const std::string& path,
        const std::string& component,
        DesignAssuranceLevel dal);

    /**
     * @brief Create an executable configuration item
     * @param path File path
     * @param version Version string
     * @param part_number Part number
     * @return ConfigurationItem
     */
    static ConfigurationItem createExecutableItem(
        const std::string& path,
        const std::string& version,
        const std::string& part_number);

    /**
     * @brief Create a tool qualification record
     * @param name Tool name
     * @param vendor Vendor name
     * @param version Version string
     * @param level Qualification level
     * @return ToolQualificationRecord
     */
    static ToolQualificationRecord createToolRecord(
        const std::string& name,
        const std::string& vendor,
        const std::string& version,
        ToolQualificationRecord::QualificationLevel level);

    /**
     * @brief Create a software baseline
     * @param name Baseline name
     * @param version Version string
     * @param description Description
     * @return SoftwareBaseline
     */
    static SoftwareBaseline createBaseline(
        const std::string& name,
        const std::string& version,
        const std::string& description);
};

/**
 * @brief Utility class for SCI operations
 */
class SCIUtils {
public:
    /**
     * @brief Validate compliance with CR-DEL-05 requirements
     * @param sci_generator SCI generator instance
     * @return Vector of validation findings
     */
    static std::vector<std::string> validateCRDEL05Compliance(
        const SoftwareConfigurationIndexGenerator& sci_generator);

    /**
     * @brief Generate configuration item ID
     * @param sequence_number Sequence number
     * @param type Item type
     * @return Formatted item ID
     */
    static std::string generateItemId(size_t sequence_number,
                                      ConfigurationItemType type);

    /**
     * @brief Generate baseline ID
     * @param version Version string
     * @return Formatted baseline ID
     */
    static std::string generateBaselineId(const std::string& version);

    /**
     * @brief Compare two baselines
     * @param baseline1 First baseline
     * @param baseline2 Second baseline
     * @return Comparison results (added, removed, modified items)
     */
    static std::map<std::string, std::vector<std::string>> compareBaselines(
        const SoftwareBaseline& baseline1,
        const SoftwareBaseline& baseline2);

    /**
     * @brief Verify file integrity against stored hash
     * @param item Configuration item
     * @param project_root Project root directory
     * @return true if hash matches
     */
    static bool verifyFileIntegrity(const ConfigurationItem& item,
                                    const std::string& project_root);

    /**
     * @brief Get component from file path
     * @param path File path
     * @return Inferred component name
     */
    static std::string inferComponent(const std::string& path);

    /**
     * @brief Calculate total lines of code for items
     * @param items Configuration items
     * @return Total LOC
     */
    static size_t calculateTotalLOC(const std::vector<ConfigurationItem>& items);
};

// String conversion functions for serialization
std::string ConfigurationItemTypeToString(ConfigurationItemType type);
ConfigurationItemType StringToConfigurationItemType(const std::string& str);
std::string ConfigurationItemStatusToString(ConfigurationItemStatus status);
ConfigurationItemStatus StringToConfigurationItemStatus(const std::string& str);
std::string SCIExportFormatToString(SCIExportFormat format);
std::string ToolQualificationLevelToString(ToolQualificationRecord::QualificationLevel level);

} // namespace certification
} // namespace ap

#endif // SOFTWARE_CONFIGURATION_INDEX_GENERATOR_H
