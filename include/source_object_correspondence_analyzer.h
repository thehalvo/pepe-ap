#ifndef SOURCE_OBJECT_CORRESPONDENCE_ANALYZER_H
#define SOURCE_OBJECT_CORRESPONDENCE_ANALYZER_H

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
#include "object_file_package_generator.h"

/**
 * @file source_object_correspondence_analyzer.h
 * @brief DO-178C Source to Object Code Correspondence Analysis
 *
 * This module provides automated verification that object code corresponds
 * to source code per DO-178C CR-SW-07 requirements. For DAL A software,
 * DO-178C requires verification that:
 * 1. Object code corresponds to verified source code
 * 2. Compiler optimizations did not remove safety-critical code paths
 * 3. All safety-critical functions exist in compiled output
 * 4. No unexpected code transformations occurred
 *
 * The analyzer uses symbol table analysis, disassembly comparison, and
 * control flow verification to provide certification evidence.
 *
 * Requirements Traceability:
 * - CR-SW-07: Source code to design/requirements traceability
 * - DR-FCC-01: DAL A/B development per DO-178C
 * - VR-FCC-02: Structural coverage analysis
 * - CR-SW-01: MC/DC structural coverage for DAL A
 */

namespace ap {
namespace certification {

/**
 * Correspondence analysis result status
 */
enum class CorrespondenceStatus {
    VERIFIED,           // Source and object fully correspond
    PARTIAL_MATCH,      // Partial correspondence detected
    MISMATCH,           // Significant mismatch detected
    MISSING_SYMBOL,     // Source function not found in object
    OPTIMIZATION_REMOVED, // Code removed by compiler optimization
    INLINED,            // Function was inlined by compiler
    ANALYSIS_ERROR,     // Error during analysis
    NOT_ANALYZED        // Analysis not yet performed
};

/**
 * Symbol type classification
 */
enum class SymbolType {
    FUNCTION,           // Function symbol
    GLOBAL_VARIABLE,    // Global variable
    STATIC_VARIABLE,    // Static variable
    LOCAL_VARIABLE,     // Local variable (limited visibility)
    CONSTANT,           // Constant value
    TYPE_INFO,          // Type information (RTTI)
    VTABLE,             // Virtual table
    EXCEPTION_HANDLER,  // Exception handling data
    SECTION,            // Section marker
    UNKNOWN             // Unknown symbol type
};

/**
 * Symbol binding type
 */
enum class SymbolBinding {
    GLOBAL,             // Globally visible symbol
    LOCAL,              // File local symbol
    WEAK,               // Weak binding
    UNDEFINED,          // Undefined (external reference)
    ABSOLUTE            // Absolute address
};

/**
 * Source code symbol record from parsing
 */
struct SourceSymbol {
    std::string name;                   // Symbol name
    std::string demangled_name;         // Demangled C++ name
    std::string file_path;              // Source file path
    size_t line_number;                 // Line number in source
    size_t column_number;               // Column number in source
    SymbolType type;                    // Symbol type
    std::string signature;              // Function signature
    std::string return_type;            // Return type for functions
    std::vector<std::string> parameters; // Parameter types
    bool is_inline;                     // Declared inline
    bool is_static;                     // Static symbol
    bool is_extern;                     // Extern symbol
    bool is_safety_critical;            // Marked as safety critical
    DesignAssuranceLevel dal_level;     // DAL level assignment
    std::vector<std::string> requirement_refs; // Referenced requirements
    std::string parent_class;           // Parent class for methods
    std::string namespace_scope;        // Namespace scope
    size_t source_line_count;           // Number of source lines
    std::string source_hash;            // SHA-256 of source code
};

/**
 * Object code symbol record from binary analysis
 */
struct ObjectSymbol {
    std::string name;                   // Symbol name (mangled)
    std::string demangled_name;         // Demangled name
    std::string object_file;            // Object file containing symbol
    uint64_t address;                   // Symbol address
    size_t size_bytes;                  // Symbol size in bytes
    SymbolType type;                    // Symbol type
    SymbolBinding binding;              // Symbol binding
    std::string section;                // Section name (.text, .data, etc.)
    bool is_defined;                    // Symbol is defined (not external)
    size_t instruction_count;           // Number of instructions (functions)
    std::vector<uint64_t> call_targets; // Addresses of called functions
    std::set<std::string> called_functions; // Names of called functions
    std::string disassembly_hash;       // Hash of disassembled code
    std::map<std::string, std::string> debug_info; // DWARF debug info
};

/**
 * Correspondence mapping between source and object symbols
 */
struct SymbolCorrespondence {
    std::string source_symbol_id;       // Source symbol identifier
    std::string object_symbol_id;       // Object symbol identifier
    SourceSymbol source_info;           // Source symbol details
    ObjectSymbol object_info;           // Object symbol details
    CorrespondenceStatus status;        // Correspondence status
    double confidence_score;            // Match confidence (0.0 to 1.0)
    std::vector<std::string> findings;  // Analysis findings
    std::vector<std::string> warnings;  // Warnings detected
    bool requires_manual_review;        // Manual review required
    std::string review_justification;   // Justification if manually reviewed
    std::chrono::system_clock::time_point analysis_time; // Analysis timestamp
};

/**
 * Compiler optimization detection result
 */
struct OptimizationDetection {
    std::string function_name;          // Affected function
    std::string optimization_type;      // Type of optimization detected
    std::string description;            // Description of optimization
    bool affects_safety_critical;       // Affects safety critical code
    bool is_acceptable;                 // Whether optimization is acceptable
    std::string acceptance_rationale;   // Rationale for acceptance
    std::vector<std::string> evidence;  // Evidence of optimization
    std::vector<std::string> source_lines_affected; // Affected source lines
    std::string original_code;          // Original code snippet
    std::string optimized_code;         // Optimized disassembly
};

/**
 * Dead code detection result
 */
struct DeadCodeDetection {
    std::string symbol_name;            // Symbol potentially removed
    std::string file_path;              // Source file
    size_t line_number;                 // Line number
    std::string code_snippet;           // Code that may be dead
    bool in_source_not_object;          // Present in source but not object
    bool is_safety_critical;            // Was marked safety critical
    DesignAssuranceLevel dal_level;     // DAL level
    std::vector<std::string> requirement_refs; // Affected requirements
    std::string detection_reason;       // Reason for detection
    bool verified_as_dead;              // Confirmed as dead code
    std::string verification_method;    // How verification was done
};

/**
 * Control flow correspondence result
 */
struct ControlFlowCorrespondence {
    std::string function_name;          // Function analyzed
    size_t source_basic_blocks;         // Basic blocks in source CFG
    size_t object_basic_blocks;         // Basic blocks in object CFG
    size_t source_edges;                // Edges in source CFG
    size_t object_edges;                // Edges in object CFG
    bool cfg_matches;                   // CFG structures match
    std::vector<std::string> missing_paths; // Source paths not in object
    std::vector<std::string> extra_paths;   // Object paths not in source
    double structural_similarity;       // CFG similarity score
    std::map<std::string, std::string> block_mapping; // Block correspondence
};

/**
 * Correspondence analysis metrics
 */
struct CorrespondenceMetrics {
    size_t total_source_symbols;        // Total symbols in source
    size_t total_object_symbols;        // Total symbols in object files
    size_t verified_correspondences;    // Verified source-object pairs
    size_t partial_correspondences;     // Partial matches
    size_t missing_correspondences;     // Source without object match
    size_t extra_object_symbols;        // Object symbols without source
    size_t inlined_functions;           // Functions inlined
    size_t optimized_out_paths;         // Code paths optimized out
    size_t safety_critical_verified;    // Safety critical fully verified
    size_t safety_critical_issues;      // Safety critical with issues
    double overall_correspondence_rate; // Overall correspondence percentage
    double safety_critical_rate;        // Safety critical verification rate
    bool meets_dal_a_requirements;      // DAL A compliance
    bool meets_dal_b_requirements;      // DAL B compliance
};

/**
 * Analysis configuration
 */
struct CorrespondenceAnalyzerConfig {
    std::string project_root;           // Project root directory
    std::string build_directory;        // Build output directory
    std::string source_directory;       // Source code directory
    std::vector<std::string> object_directories; // Object file directories
    std::vector<std::string> include_paths; // Include directories
    std::vector<std::string> exclude_patterns; // Patterns to exclude

    DesignAssuranceLevel dal_level;     // Target DAL level
    bool analyze_all_symbols;           // Analyze all symbols or safety critical only
    bool detect_dead_code;              // Enable dead code detection
    bool detect_optimizations;          // Enable optimization detection
    bool verify_control_flow;           // Enable CFG verification
    bool use_debug_info;                // Use DWARF debug information
    bool cross_reference_requirements;  // Link to requirements

    std::string nm_path;                // Path to nm tool
    std::string objdump_path;           // Path to objdump tool
    std::string readelf_path;           // Path to readelf tool
    std::string cppfilt_path;           // Path to c++filt for demangling
    std::string dwarfdump_path;         // Path to dwarfdump tool

    double minimum_confidence;          // Minimum confidence for match
    bool require_exact_signature;       // Require exact signature match
    bool allow_inlining;                // Allow function inlining
    std::set<std::string> allowed_optimizations; // Acceptable optimizations
};

/**
 * Compliance assessment result
 */
struct CorrespondenceComplianceResult {
    bool is_compliant;                  // Overall compliance status
    bool all_safety_critical_verified;  // All safety critical verified
    bool no_unexpected_removals;        // No unexpected code removal
    bool optimization_acceptable;       // All optimizations acceptable

    CorrespondenceMetrics metrics;      // Analysis metrics
    std::vector<std::string> violations; // Compliance violations
    std::vector<std::string> warnings;  // Compliance warnings
    std::vector<std::string> recommendations; // Recommended actions

    std::string compliance_statement;   // Compliance statement text
    std::string assessment_date;        // Assessment date
    std::string assessor_name;          // Assessor name
    DesignAssuranceLevel assessed_dal;  // Assessed DAL level

    std::vector<std::string> cr_sw_07_findings; // CR-SW-07 specific findings
    std::vector<std::string> dr_fcc_01_findings; // DR-FCC-01 findings
};

/**
 * Source to Object Code Correspondence Analyzer
 *
 * Provides automated verification that compiled object code corresponds
 * to verified source code per DO-178C DAL A requirements. The analyzer
 * performs symbol table comparison, dead code detection, optimization
 * analysis, and control flow verification.
 */
class SourceObjectCorrespondenceAnalyzer {
public:
    SourceObjectCorrespondenceAnalyzer();
    ~SourceObjectCorrespondenceAnalyzer();

    /**
     * Initialize analyzer with configuration
     * @param config Analyzer configuration
     * @return StatusCode indicating success or failure
     */
    StatusCode initialize(const CorrespondenceAnalyzerConfig& config);

    /**
     * Parse source files to extract symbols
     * @param source_directory Source code directory
     * @return Number of source symbols extracted
     */
    size_t parseSourceFiles(const std::string& source_directory);

    /**
     * Parse object files to extract symbols
     * @param object_directory Object file directory
     * @return Number of object symbols extracted
     */
    size_t parseObjectFiles(const std::string& object_directory);

    /**
     * Add a source symbol manually
     * @param symbol Source symbol to add
     * @return StatusCode indicating success
     */
    StatusCode addSourceSymbol(const SourceSymbol& symbol);

    /**
     * Add an object symbol manually
     * @param symbol Object symbol to add
     * @return StatusCode indicating success
     */
    StatusCode addObjectSymbol(const ObjectSymbol& symbol);

    /**
     * Mark a function as safety critical
     * @param function_name Function name
     * @param dal_level DAL level assignment
     * @param requirement_refs Associated requirements
     */
    void markSafetyCritical(const std::string& function_name,
                           DesignAssuranceLevel dal_level,
                           const std::vector<std::string>& requirement_refs);

    /**
     * Perform full correspondence analysis
     * @return Analysis metrics
     */
    CorrespondenceMetrics analyzeCorrespondence();

    /**
     * Analyze correspondence for a specific function
     * @param function_name Function to analyze
     * @return Correspondence result
     */
    SymbolCorrespondence analyzeFunction(const std::string& function_name);

    /**
     * Detect dead code (source present but not in object)
     * @return Vector of dead code detections
     */
    std::vector<DeadCodeDetection> detectDeadCode();

    /**
     * Detect compiler optimizations that modified code
     * @return Vector of optimization detections
     */
    std::vector<OptimizationDetection> detectOptimizations();

    /**
     * Verify control flow correspondence for a function
     * @param function_name Function to verify
     * @return Control flow correspondence result
     */
    ControlFlowCorrespondence verifyControlFlow(const std::string& function_name);

    /**
     * Verify all safety critical functions are present in object code
     * @return Vector of missing safety critical symbols
     */
    std::vector<std::string> verifySafetyCriticalPresence();

    /**
     * Assess compliance with DO-178C requirements
     * @return Compliance assessment result
     */
    CorrespondenceComplianceResult assessCompliance() const;

    /**
     * Validate analysis is ready for certification
     * @return true if ready for certification
     */
    bool validateCertificationReadiness() const;

    /**
     * Get all correspondence mappings
     * @return Vector of all correspondence records
     */
    std::vector<SymbolCorrespondence> getAllCorrespondences() const;

    /**
     * Get correspondences with issues
     * @return Vector of correspondence records with issues
     */
    std::vector<SymbolCorrespondence> getCorrespondencesWithIssues() const;

    /**
     * Get correspondence for specific symbol
     * @param symbol_name Symbol name
     * @return Optional correspondence record
     */
    std::optional<SymbolCorrespondence> getCorrespondence(
        const std::string& symbol_name) const;

    /**
     * Get analysis metrics
     * @return Current analysis metrics
     */
    CorrespondenceMetrics getMetrics() const;

    /**
     * Link to Object File Package Generator for integrated analysis
     * @param ofp_generator OFP generator instance
     */
    void linkOFPGenerator(
        std::shared_ptr<ObjectFilePackageGenerator> ofp_generator);

    /**
     * Generate correspondence analysis report (HTML)
     * @param output_path Output file path
     * @return StatusCode indicating success
     */
    StatusCode generateReport(const std::string& output_path) const;

    /**
     * Generate DO-178C CR-SW-07 compliance report
     * @param output_path Output file path
     * @return StatusCode indicating success
     */
    StatusCode generateCRSW07Report(const std::string& output_path) const;

    /**
     * Generate dead code analysis report
     * @param output_path Output file path
     * @return StatusCode indicating success
     */
    StatusCode generateDeadCodeReport(const std::string& output_path) const;

    /**
     * Generate optimization analysis report
     * @param output_path Output file path
     * @return StatusCode indicating success
     */
    StatusCode generateOptimizationReport(const std::string& output_path) const;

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
     * Get configuration
     * @return Current configuration
     */
    const CorrespondenceAnalyzerConfig& getConfig() const;

private:
    class Impl;
    std::unique_ptr<Impl> pImpl_;

    // Source parsing helpers
    void parseSourceFile(const std::string& file_path);
    SourceSymbol extractFunctionInfo(const std::string& content,
                                     const std::string& file_path,
                                     size_t position);
    bool isSourceFileExcluded(const std::string& path) const;
    std::string computeSourceHash(const std::string& content) const;
    void detectSafetyCriticalMarkers(SourceSymbol& symbol,
                                     const std::string& content);

    // Object file parsing helpers
    void parseObjectFile(const std::string& file_path);
    std::vector<ObjectSymbol> extractSymbolsWithNm(const std::string& object_path);
    std::string getDisassembly(const std::string& object_path,
                               const std::string& symbol_name);
    std::map<std::string, std::string> extractDebugInfo(
        const std::string& object_path);
    std::string demangleName(const std::string& mangled_name);
    ObjectFileType classifyObjectFile(const std::string& path) const;

    // Correspondence analysis helpers
    CorrespondenceStatus matchSymbols(const SourceSymbol& source,
                                       const ObjectSymbol& object);
    double calculateConfidence(const SourceSymbol& source,
                               const ObjectSymbol& object);
    bool signatureMatches(const SourceSymbol& source,
                          const ObjectSymbol& object) const;
    std::vector<std::string> findPotentialMatches(const SourceSymbol& source);

    // Optimization detection helpers
    bool detectInlining(const SourceSymbol& source);
    bool detectDeadCodeElimination(const SourceSymbol& source);
    bool detectConstantFolding(const SourceSymbol& source,
                               const ObjectSymbol& object);
    bool detectLoopUnrolling(const SourceSymbol& source,
                             const ObjectSymbol& object);
    bool detectTailCallOptimization(const SourceSymbol& source,
                                    const ObjectSymbol& object);

    // Control flow analysis helpers
    void buildSourceCFG(const std::string& function_name);
    void buildObjectCFG(const std::string& function_name);
    double computeCFGSimilarity(const std::string& function_name);
    std::vector<std::string> findMissingPaths(const std::string& function_name);

    // Report generation helpers
    std::string generateHTMLReport() const;
    std::string generateHTMLHeader(const std::string& title) const;
    std::string generateHTMLFooter() const;
    std::string generateCorrespondenceTable() const;
    std::string generateDeadCodeTable() const;
    std::string generateOptimizationTable() const;
    std::string generateComplianceSummary() const;
    std::string formatStatus(CorrespondenceStatus status) const;
    std::string formatDAL(DesignAssuranceLevel dal) const;
};

/**
 * Factory for creating standard analyzer configurations
 */
class CorrespondenceAnalyzerFactory {
public:
    /**
     * Create DAL A analyzer configuration
     * @param project_root Project root directory
     * @return Configuration for DAL A analysis
     */
    static CorrespondenceAnalyzerConfig createDALAConfig(
        const std::string& project_root);

    /**
     * Create DAL B analyzer configuration
     * @param project_root Project root directory
     * @return Configuration for DAL B analysis
     */
    static CorrespondenceAnalyzerConfig createDALBConfig(
        const std::string& project_root);

    /**
     * Create minimal analyzer configuration
     * @param project_root Project root directory
     * @return Minimal configuration
     */
    static CorrespondenceAnalyzerConfig createMinimalConfig(
        const std::string& project_root);

    /**
     * Create FCC specific analyzer configuration
     * @return Configuration for FCC analysis
     */
    static CorrespondenceAnalyzerConfig createFCCConfig();

    /**
     * Create FEP specific analyzer configuration
     * @return Configuration for FEP analysis
     */
    static CorrespondenceAnalyzerConfig createFEPConfig();

    /**
     * Create Stall Protection specific analyzer configuration
     * @return Configuration for Stall Protection analysis
     */
    static CorrespondenceAnalyzerConfig createStallProtectionConfig();
};

/**
 * Utility class for correspondence analysis operations
 */
class CorrespondenceAnalysisUtils {
public:
    /**
     * Validate symbol correspondence
     * @param source Source symbol
     * @param object Object symbol
     * @return Vector of validation findings
     */
    static std::vector<std::string> validateCorrespondence(
        const SourceSymbol& source,
        const ObjectSymbol& object);

    /**
     * Check if optimization is acceptable for DAL level
     * @param optimization Optimization type
     * @param dal DAL level
     * @return true if acceptable
     */
    static bool isOptimizationAcceptable(
        const std::string& optimization,
        DesignAssuranceLevel dal);

    /**
     * Generate correspondence ID
     * @param source_name Source symbol name
     * @param object_file Object file name
     * @return Unique correspondence ID
     */
    static std::string generateCorrespondenceId(
        const std::string& source_name,
        const std::string& object_file);

    /**
     * Merge analysis results from multiple runs
     * @param results Vector of result files
     * @param output_file Merged output file
     * @return StatusCode indicating success
     */
    static StatusCode mergeAnalysisResults(
        const std::vector<std::string>& results,
        const std::string& output_file);

    /**
     * Compare analysis results between versions
     * @param baseline Baseline analysis file
     * @param current Current analysis file
     * @return Comparison report
     */
    static std::string compareAnalysisResults(
        const std::string& baseline,
        const std::string& current);

    /**
     * Extract function signature from source
     * @param function_declaration Function declaration string
     * @return Normalized signature
     */
    static std::string normalizeSignature(
        const std::string& function_declaration);

    /**
     * Check if function was inlined
     * @param source_symbol Source symbol
     * @param object_symbols All object symbols
     * @return Inlining detection result
     */
    static bool detectInlining(
        const SourceSymbol& source_symbol,
        const std::vector<ObjectSymbol>& object_symbols);
};

/**
 * Integration with compiler for build time verification
 */
class CompilerCorrespondenceIntegration {
public:
    /**
     * Generate source to object mapping during compilation
     * @param source_file Source file being compiled
     * @param object_file Output object file
     * @param compiler_options Compiler options used
     * @return Mapping data
     */
    static std::map<std::string, std::string> generateBuildMapping(
        const std::string& source_file,
        const std::string& object_file,
        const std::vector<std::string>& compiler_options);

    /**
     * Verify compiler options are safe for DAL level
     * @param options Compiler options
     * @param dal Target DAL level
     * @return Vector of unsafe options
     */
    static std::vector<std::string> verifyCompilerOptions(
        const std::vector<std::string>& options,
        DesignAssuranceLevel dal);

    /**
     * Get recommended compiler options for DAL level
     * @param dal Target DAL level
     * @param compiler Compiler name (gcc, clang, armcc)
     * @return Recommended options
     */
    static std::vector<std::string> getRecommendedOptions(
        DesignAssuranceLevel dal,
        const std::string& compiler);

    /**
     * Detect aggressive optimization flags
     * @param options Compiler options
     * @return Aggressive flags detected
     */
    static std::vector<std::string> detectAggressiveOptimizations(
        const std::vector<std::string>& options);
};

// String conversion functions
std::string CorrespondenceStatusToString(CorrespondenceStatus status);
CorrespondenceStatus StringToCorrespondenceStatus(const std::string& str);
std::string SymbolTypeToString(SymbolType type);
std::string SymbolBindingToString(SymbolBinding binding);

} // namespace certification
} // namespace ap

#endif // SOURCE_OBJECT_CORRESPONDENCE_ANALYZER_H
