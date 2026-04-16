#ifndef OBJECT_FILE_PACKAGE_GENERATOR_H
#define OBJECT_FILE_PACKAGE_GENERATOR_H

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

/**
 * @file object_file_package_generator.h
 * @brief DO-178C Object File Package (OFP) Generator
 *
 * This module generates the formal Object File Package (OFP) deliverable
 * required by DO-178C for certification submission. The OFP provides:
 * - Complete inventory of all compiled object code and executable files
 * - Cryptographic integrity verification (SHA-256/MD5 hashes)
 * - Version and baseline identification for each object file
 * - Build environment and compiler tool chain documentation
 * - Linker map files and memory allocation reports
 * - Load image identification and part numbering
 *
 * The OFP is a mandatory certification deliverable that enables reproducible
 * builds and verification of the certified software load.
 *
 * Requirements Traceability:
 * - CR-DEL-05: Software Configuration Index documentation
 * - CR-SW-07: Source code to design/requirements traceability
 * - DR-FCC-01: DAL A/B development per DO-178C
 * - CR-SW-01: MC/DC structural coverage for DAL A
 */

namespace ap {
namespace certification {

/**
 * @brief Export format for Object File Package
 */
enum class OFPExportFormat {
    HTML,           ///< HTML format for human readable documentation
    XML,            ///< XML format for tool integration
    JSON,           ///< JSON format for API consumption
    PDF_READY,      ///< HTML formatted for PDF conversion
    CSV             ///< CSV for spreadsheet analysis
};

/**
 * @brief Object file type classification
 */
enum class ObjectFileType {
    RELOCATABLE,        ///< Relocatable object file (.o, .obj)
    STATIC_LIBRARY,     ///< Static library archive (.a, .lib)
    SHARED_LIBRARY,     ///< Shared/dynamic library (.so, .dll, .dylib)
    EXECUTABLE,         ///< Executable binary
    FIRMWARE_IMAGE,     ///< Firmware/flash image
    BOOT_LOADER,        ///< Boot loader binary
    PARAMETER_DATA,     ///< Loadable parameter data file
    LINKER_MAP,         ///< Linker map file
    DEBUG_SYMBOLS,      ///< Debug symbol file (.pdb, .dSYM)
    CHECKSUM_FILE       ///< Checksum/CRC file
};

/**
 * @brief Object file record for OFP
 */
struct ObjectFileRecord {
    std::string file_id;                ///< Unique file identifier (e.g., "OBJ-FCC-0001")
    std::string name;                   ///< File name
    std::string path;                   ///< Relative path from build root
    ObjectFileType type;                ///< Object file type
    ConfigurationItemStatus status;     ///< Configuration control status

    // Version and identification
    std::string version;                ///< Version string
    std::string part_number;            ///< Software part number
    std::string baseline_id;            ///< Associated baseline identifier
    std::string build_id;               ///< Build identifier/number

    // Integrity verification
    std::string sha256_hash;            ///< SHA-256 hash for integrity
    std::string md5_hash;               ///< MD5 hash (legacy compatibility)
    uint32_t crc32;                     ///< CRC-32 checksum
    size_t file_size_bytes;             ///< File size in bytes

    // Build information
    std::string source_files;           ///< Comma-separated source file list
    std::string compiler;               ///< Compiler used (name and version)
    std::string compiler_options;       ///< Compilation options/flags
    std::string linker;                 ///< Linker used (name and version)
    std::string linker_options;         ///< Link options/flags
    std::string target_architecture;    ///< Target architecture (e.g., "ARM Cortex-M4")
    std::string build_timestamp;        ///< Build timestamp

    // Memory information
    size_t text_section_size;           ///< Code section size in bytes
    size_t data_section_size;           ///< Initialized data section size
    size_t bss_section_size;            ///< Uninitialized data section size
    size_t rodata_section_size;         ///< Read only data section size
    uint64_t load_address;              ///< Load address for executable
    uint64_t entry_point;               ///< Entry point address

    // Traceability
    DesignAssuranceLevel dal_level;     ///< Design Assurance Level
    std::string component;              ///< Parent component (e.g., "FCC", "AFDS")
    std::vector<std::string> requirement_refs;  ///< Traced requirements
    std::vector<std::string> source_item_refs;  ///< Source file CI references

    // Certification metadata
    bool is_certified;                  ///< Whether file is certified
    std::string certification_date;     ///< Date of certification
    std::string approver;               ///< Configuration control approver
    std::string description;            ///< File description
    std::map<std::string, std::string> metadata;  ///< Additional metadata
};

/**
 * @brief Build environment record
 */
struct BuildEnvironment {
    std::string environment_id;         ///< Environment identifier
    std::string host_os;                ///< Host operating system
    std::string host_os_version;        ///< Host OS version
    std::string compiler_name;          ///< Compiler name (e.g., "GCC", "ARMCC")
    std::string compiler_version;       ///< Compiler version
    std::string compiler_path;          ///< Compiler installation path
    std::string compiler_hash;          ///< Compiler executable hash
    std::string linker_name;            ///< Linker name
    std::string linker_version;         ///< Linker version
    std::string linker_hash;            ///< Linker executable hash
    std::string assembler_name;         ///< Assembler name
    std::string assembler_version;      ///< Assembler version
    std::string target_architecture;    ///< Target architecture
    std::string target_processor;       ///< Target processor model
    std::string endianness;             ///< Target endianness
    std::string abi;                    ///< Application binary interface

    // Tool qualification per DO-178C Section 12.2
    bool compiler_qualified;
    std::string compiler_tql;           ///< Tool Qualification Level
    std::string compiler_qual_evidence; ///< Qualification evidence reference
    bool linker_qualified;
    std::string linker_tql;
    std::string linker_qual_evidence;

    // Build options
    std::vector<std::string> common_compile_options;
    std::vector<std::string> common_link_options;
    std::vector<std::string> include_paths;
    std::vector<std::string> library_paths;
    std::vector<std::string> defines;

    std::string build_timestamp;
    std::string build_machine_id;
};

/**
 * @brief Load image record for software load identification
 */
struct LoadImage {
    std::string load_id;                ///< Load identifier
    std::string part_number;            ///< Software part number
    std::string version;                ///< Software version
    std::string baseline_id;            ///< Associated baseline
    std::string description;            ///< Load description

    // Integrity
    std::string sha256_hash;            ///< SHA-256 hash of complete load
    uint32_t crc32;                     ///< CRC-32 of complete load
    size_t total_size_bytes;            ///< Total load size

    // Component files
    std::vector<std::string> executable_refs;   ///< Executable file IDs
    std::vector<std::string> library_refs;      ///< Library file IDs
    std::vector<std::string> data_refs;         ///< Data file IDs

    // Memory map
    uint64_t flash_base_address;        ///< Flash base address
    uint64_t flash_size;                ///< Flash size allocation
    uint64_t ram_base_address;          ///< RAM base address
    uint64_t ram_size;                  ///< RAM size allocation
    uint64_t stack_size;                ///< Stack allocation
    uint64_t heap_size;                 ///< Heap allocation

    // Certification
    DesignAssuranceLevel dal_level;
    bool is_certified;
    std::string certification_date;
    std::string certification_authority;
};

/**
 * @brief OFP statistics summary
 */
struct OFPStatistics {
    // File counts by type
    size_t total_files;
    std::map<ObjectFileType, size_t> files_by_type;
    std::map<ConfigurationItemStatus, size_t> files_by_status;
    std::map<DesignAssuranceLevel, size_t> files_by_dal;
    std::map<std::string, size_t> files_by_component;

    // Size metrics
    size_t total_object_size_bytes;
    size_t total_executable_size_bytes;
    size_t total_library_size_bytes;
    size_t total_text_section_bytes;
    size_t total_data_section_bytes;
    size_t total_bss_section_bytes;

    // Build environment
    size_t build_environments;
    size_t qualified_tools;

    // Load images
    size_t total_load_images;
    size_t certified_load_images;

    // Integrity
    size_t files_with_valid_hash;
    size_t files_missing_hash;

    std::chrono::system_clock::time_point generated_at;
};

/**
 * @brief OFP compliance assessment result
 */
struct OFPComplianceResult {
    bool is_compliant;
    bool is_complete;
    bool is_certified_ready;

    std::vector<std::string> missing_files;         ///< Required but missing files
    std::vector<std::string> uncontrolled_files;    ///< Files not under control
    std::vector<std::string> missing_hashes;        ///< Files without integrity hash
    std::vector<std::string> unqualified_tools;     ///< Build tools requiring qualification
    std::vector<std::string> missing_traceability;  ///< Files without source trace
    std::vector<std::string> dal_violations;        ///< DAL assignment violations
    std::vector<std::string> build_issues;          ///< Build reproducibility issues

    std::vector<std::string> warnings;
    std::string compliance_statement;
    std::string assessment_date;
    std::string assessor_name;
    std::string assessor_organization;
};

/**
 * @brief Configuration for OFP generation
 */
struct OFPGeneratorConfig {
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
    std::string build_directory;            ///< Build output directory
    std::string output_directory;           ///< OFP output directory
    std::vector<std::string> object_directories;    ///< Object file directories
    std::vector<std::string> exclude_patterns;      ///< Patterns to exclude

    // Options
    bool calculate_hashes;
    bool verify_integrity;
    bool include_linker_maps;
    bool include_debug_symbols;
    bool include_memory_analysis;
    bool include_source_traceability;
    bool verify_build_reproducibility;
    bool include_build_environment;
    bool include_load_images;
    bool track_dependencies;
    bool verify_compiler_options;
};

/**
 * @brief Object File Package Generator
 *
 * Generates the formal DO-178C Object File Package deliverable.
 * This is a mandatory certification artifact that provides the complete
 * inventory of all compiled object code and executable files that comprise
 * the certified software load.
 */
class ObjectFilePackageGenerator {
public:
    ObjectFilePackageGenerator();
    ~ObjectFilePackageGenerator();

    /**
     * @brief Initialize the generator with configuration
     * @param config Generator configuration
     * @return StatusCode indicating success or failure
     */
    StatusCode initialize(const OFPGeneratorConfig& config);

    /**
     * @brief Scan build directory for object files
     * @return Number of files discovered
     */
    size_t scanBuildDirectory();

    /**
     * @brief Add an object file record manually
     * @param record Object file record to add
     * @return StatusCode indicating success or failure
     */
    StatusCode addObjectFile(const ObjectFileRecord& record);

    /**
     * @brief Remove an object file record
     * @param file_id File identifier
     * @return StatusCode indicating success or failure
     */
    StatusCode removeObjectFile(const std::string& file_id);

    /**
     * @brief Update an object file record
     * @param record Updated object file record
     * @return StatusCode indicating success or failure
     */
    StatusCode updateObjectFile(const ObjectFileRecord& record);

    /**
     * @brief Register build environment
     * @param environment Build environment record
     * @return StatusCode indicating success or failure
     */
    StatusCode registerBuildEnvironment(const BuildEnvironment& environment);

    /**
     * @brief Register a load image
     * @param load Load image record
     * @return StatusCode indicating success or failure
     */
    StatusCode registerLoadImage(const LoadImage& load);

    /**
     * @brief Link to Software Configuration Index for source traceability
     * @param sci_generator SCI generator instance
     */
    void linkSCIGenerator(std::shared_ptr<SoftwareConfigurationIndexGenerator> sci_generator);

    /**
     * @brief Calculate statistics for the OFP
     * @return OFPStatistics with all metrics
     */
    OFPStatistics calculateStatistics() const;

    /**
     * @brief Perform compliance assessment
     * @return OFPComplianceResult with compliance status
     */
    OFPComplianceResult assessCompliance() const;

    /**
     * @brief Validate OFP is ready for certification
     * @return true if all requirements met
     */
    bool validateCertificationReadiness() const;

    /**
     * @brief Verify integrity of all object files
     * @return Vector of files with integrity issues
     */
    std::vector<std::string> verifyIntegrity() const;

    /**
     * @brief Verify source to object traceability
     * @return Vector of files with traceability issues
     */
    std::vector<std::string> verifySourceTraceability() const;

    /**
     * @brief Generate the Object File Package document
     * @param format Export format
     * @param output_path Output file path
     * @return StatusCode indicating success or failure
     */
    StatusCode generateOFP(OFPExportFormat format,
                           const std::string& output_path) const;

    /**
     * @brief Generate executive summary
     * @param output_path Output file path
     * @return StatusCode indicating success or failure
     */
    StatusCode generateExecutiveSummary(const std::string& output_path) const;

    /**
     * @brief Generate build environment report
     * @param output_path Output file path
     * @return StatusCode indicating success or failure
     */
    StatusCode generateBuildEnvironmentReport(const std::string& output_path) const;

    /**
     * @brief Generate memory map report
     * @param output_path Output file path
     * @return StatusCode indicating success or failure
     */
    StatusCode generateMemoryMapReport(const std::string& output_path) const;

    /**
     * @brief Generate load image manifest
     * @param load_id Load identifier
     * @param output_path Output file path
     * @return StatusCode indicating success or failure
     */
    StatusCode generateLoadManifest(const std::string& load_id,
                                    const std::string& output_path) const;

    /**
     * @brief Generate certification evidence package
     * @param output_directory Directory for all generated files
     * @return StatusCode indicating success or failure
     */
    StatusCode generateCertificationEvidencePackage(
        const std::string& output_directory) const;

    /**
     * @brief Export OFP to HTML format
     * @param output_path Output file path
     * @return true if successful
     */
    bool exportToHTML(const std::string& output_path) const;

    /**
     * @brief Export OFP to XML format
     * @param output_path Output file path
     * @return true if successful
     */
    bool exportToXML(const std::string& output_path) const;

    /**
     * @brief Export OFP to JSON format
     * @param output_path Output file path
     * @return true if successful
     */
    bool exportToJSON(const std::string& output_path) const;

    /**
     * @brief Export OFP to CSV for analysis
     * @param output_path Output file path
     * @return StatusCode indicating success or failure
     */
    StatusCode exportToCSV(const std::string& output_path) const;

    /**
     * @brief Get all object file records
     * @return Vector of all object file records
     */
    std::vector<ObjectFileRecord> getAllFiles() const;

    /**
     * @brief Get files by type
     * @param type Object file type
     * @return Vector of matching files
     */
    std::vector<ObjectFileRecord> getFilesByType(ObjectFileType type) const;

    /**
     * @brief Get files by component
     * @param component Component name
     * @return Vector of matching files
     */
    std::vector<ObjectFileRecord> getFilesByComponent(const std::string& component) const;

    /**
     * @brief Get files by DAL
     * @param dal Design Assurance Level
     * @return Vector of matching files
     */
    std::vector<ObjectFileRecord> getFilesByDAL(DesignAssuranceLevel dal) const;

    /**
     * @brief Get a specific file by ID
     * @param file_id File identifier
     * @return Optional object file record
     */
    std::optional<ObjectFileRecord> getFile(const std::string& file_id) const;

    /**
     * @brief Get all build environments
     * @return Vector of all build environments
     */
    std::vector<BuildEnvironment> getAllBuildEnvironments() const;

    /**
     * @brief Get all load images
     * @return Vector of all load images
     */
    std::vector<LoadImage> getAllLoadImages() const;

    /**
     * @brief Get a specific load image
     * @param load_id Load identifier
     * @return Optional load image record
     */
    std::optional<LoadImage> getLoadImage(const std::string& load_id) const;

    /**
     * @brief Get configuration
     * @return Current configuration
     */
    const OFPGeneratorConfig& getConfig() const;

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
     * @brief Load OFP data from file
     * @param file_path Path to configuration file (JSON/XML)
     * @return StatusCode indicating success or failure
     */
    StatusCode loadFromFile(const std::string& file_path);

    /**
     * @brief Save OFP data to file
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
    std::string generateFileTableHTML(const std::vector<ObjectFileRecord>& files) const;
    std::string generateStatisticsHTML(const OFPStatistics& stats) const;
    std::string generateComplianceStatementHTML(const OFPComplianceResult& result) const;
    std::string generateBuildEnvTableHTML(const std::vector<BuildEnvironment>& envs) const;
    std::string generateLoadImageTableHTML(const std::vector<LoadImage>& loads) const;

    // Formatting helpers
    std::string formatTimestamp(const std::chrono::system_clock::time_point& time) const;
    std::string formatFileType(ObjectFileType type) const;
    std::string formatFileStatus(ConfigurationItemStatus status) const;
    std::string formatDAL(DesignAssuranceLevel dal) const;
    std::string formatFileSize(size_t bytes) const;
    std::string formatAddress(uint64_t address) const;

    // Scanning helpers
    void scanObjectFiles(const std::string& directory);
    void scanLinkerMaps(const std::string& directory);
    bool shouldExclude(const std::string& path) const;
    ObjectFileType determineFileType(const std::string& path) const;
    DesignAssuranceLevel determineDAL(const std::string& path) const;
    std::string calculateSHA256(const std::string& file_path) const;
    std::string calculateMD5(const std::string& file_path) const;
    uint32_t calculateCRC32(const std::string& file_path) const;
    void parseLinkerMap(const std::string& map_file, ObjectFileRecord& record) const;
    std::string inferComponent(const std::string& path) const;
};

/**
 * @brief Factory class for creating standard OFP entries
 */
class OFPEntryFactory {
public:
    /**
     * @brief Create an object file record
     * @param path File path
     * @param type Object file type
     * @param component Component name
     * @param dal DAL level
     * @return ObjectFileRecord
     */
    static ObjectFileRecord createObjectFileRecord(
        const std::string& path,
        ObjectFileType type,
        const std::string& component,
        DesignAssuranceLevel dal);

    /**
     * @brief Create a load image record
     * @param part_number Part number
     * @param version Version string
     * @param description Description
     * @return LoadImage
     */
    static LoadImage createLoadImage(
        const std::string& part_number,
        const std::string& version,
        const std::string& description);

    /**
     * @brief Create a build environment record
     * @param compiler_name Compiler name
     * @param compiler_version Compiler version
     * @param target_arch Target architecture
     * @return BuildEnvironment
     */
    static BuildEnvironment createBuildEnvironment(
        const std::string& compiler_name,
        const std::string& compiler_version,
        const std::string& target_arch);
};

/**
 * @brief Utility class for OFP operations
 */
class OFPUtils {
public:
    /**
     * @brief Validate OFP compliance with DO-178C requirements
     * @param ofp_generator OFP generator instance
     * @return Vector of validation findings
     */
    static std::vector<std::string> validateDO178CCompliance(
        const ObjectFilePackageGenerator& ofp_generator);

    /**
     * @brief Generate object file ID
     * @param sequence_number Sequence number
     * @param type File type
     * @return Formatted file ID
     */
    static std::string generateFileId(size_t sequence_number,
                                      ObjectFileType type);

    /**
     * @brief Generate load image ID
     * @param part_number Part number
     * @param version Version string
     * @return Formatted load ID
     */
    static std::string generateLoadId(const std::string& part_number,
                                      const std::string& version);

    /**
     * @brief Verify file integrity against stored hash
     * @param record Object file record
     * @param build_root Build root directory
     * @return true if hash matches
     */
    static bool verifyFileIntegrity(const ObjectFileRecord& record,
                                    const std::string& build_root);

    /**
     * @brief Infer component from file path
     * @param path File path
     * @return Inferred component name
     */
    static std::string inferComponent(const std::string& path);

    /**
     * @brief Calculate total memory usage from object files
     * @param files Object file records
     * @return Map of section name to total size
     */
    static std::map<std::string, size_t> calculateMemoryUsage(
        const std::vector<ObjectFileRecord>& files);
};

// String conversion functions for serialization
std::string ObjectFileTypeToString(ObjectFileType type);
ObjectFileType StringToObjectFileType(const std::string& str);
std::string OFPExportFormatToString(OFPExportFormat format);

} // namespace certification
} // namespace ap

#endif // OBJECT_FILE_PACKAGE_GENERATOR_H
