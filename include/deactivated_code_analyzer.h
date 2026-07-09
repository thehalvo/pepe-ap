#ifndef DEACTIVATED_CODE_ANALYZER_H
#define DEACTIVATED_CODE_ANALYZER_H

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

/**
 * @file deactivated_code_analyzer.h
 * @brief DO-178C Section 6.4.4.3 Deactivated Code Analysis
 *
 * This module provides tooling for analyzing deactivated code per DO-178C
 * Section 6.4.4.3 requirements. Unlike dead code (which is unreachable),
 * deactivated code is intentionally disabled through:
 *   - Preprocessor conditionals (#ifdef, #ifndef, #if defined)
 *   - Feature flags and configuration settings
 *   - Build configuration variants
 *
 * DO-178C Section 6.4.4.3 requires:
 * 1. Identification of all deactivated code
 * 2. Justification for why code is deactivated
 * 3. Verification that deactivated code cannot be inadvertently activated
 * 4. Traceability of deactivated code to requirements
 *
 * Requirements Traceability:
 *   CR-SW-01: MC/DC structural coverage for DAL A
 *   CR-SW-07: Source code traceability
 *   VR-FCC-02: Structural coverage analysis
 *   DR-FCC-01: DAL A/B development per DO-178C
 */

namespace ap {
namespace certification {

/**
 * Type of preprocessor conditional
 */
enum class PreprocessorConditionalType {
    IFDEF,              // #ifdef MACRO
    IFNDEF,             // #ifndef MACRO
    IF_DEFINED,         // #if defined(MACRO)
    IF_NOT_DEFINED,     // #if !defined(MACRO)
    IF_EXPRESSION,      // #if expression
    ELIF,               // #elif
    ELSE,               // #else
    ENDIF               // #endif (marks end of conditional block)
};

/**
 * Status of deactivated code
 */
enum class DeactivationStatus {
    DEACTIVATED,            // Code is currently deactivated
    CONDITIONALLY_ACTIVE,   // Code active only under certain conditions
    CONFIGURATION_DEPENDENT, // Depends on build configuration
    PLATFORM_SPECIFIC,      // Platform specific code
    DEBUG_ONLY,             // Only active in debug builds
    TEST_ONLY,              // Only active in test builds
    DEPRECATED,             // Deprecated but not yet removed
    FUTURE_FEATURE          // Planned feature not yet enabled
};

/**
 * Risk level for inadvertent activation
 */
enum class InadvertentActivationRisk {
    NONE,       // No risk of inadvertent activation
    LOW,        // Low risk with proper build controls
    MEDIUM,     // Medium risk requires additional safeguards
    HIGH,       // High risk must be addressed before certification
    CRITICAL    // Critical risk blocks certification
};

/**
 * Feature flag state
 */
enum class FeatureFlagState {
    ENABLED,            // Feature is enabled
    DISABLED,           // Feature is disabled
    BUILD_TIME,         // Determined at build time
    RUNTIME,            // Can change at runtime (NOT acceptable for DAL A)
    COMPILE_TIME_CONST  // Compile time constant
};

/**
 * Preprocessor conditional record
 */
struct PreprocessorConditional {
    std::string file_path;              // Source file containing conditional
    size_t start_line;                  // Starting line number
    size_t end_line;                    // Ending line number
    PreprocessorConditionalType type;   // Type of conditional
    std::string condition;              // The condition expression
    std::string macro_name;             // Primary macro name (if applicable)
    std::vector<std::string> dependent_macros; // All macros this depends on
    bool is_nested;                     // Part of nested conditional
    std::string parent_conditional;     // Parent conditional if nested
    size_t nesting_depth;               // Depth of nesting
    size_t code_lines;                  // Number of code lines in block
    bool contains_safety_critical;      // Contains safety critical code
    DesignAssuranceLevel highest_dal;   // Highest DAL in block
    std::vector<std::string> requirement_refs; // Requirements in block
    std::string block_hash;             // SHA-256 of code block
};

/**
 * Feature flag definition
 */
struct FeatureFlag {
    std::string name;                   // Flag name
    std::string description;            // Description of feature
    FeatureFlagState state;             // Current state
    bool is_safety_relevant;            // Affects safety critical code
    DesignAssuranceLevel affected_dal;  // DAL level affected
    std::string default_value;          // Default value
    std::string current_value;          // Current value in build
    std::string definition_location;    // Where flag is defined
    std::vector<std::string> usage_locations; // Files using this flag
    std::vector<std::string> controls_features; // Features controlled by flag
    std::vector<std::string> requirement_refs; // Related requirements
    std::string owner;                  // Team or person responsible
    std::string justification;          // Why this flag exists
    std::chrono::system_clock::time_point last_modified; // Last change date
    bool verified_for_certification;    // Has been verified
};

/**
 * Deactivated code justification record
 */
struct DeactivatedCodeJustification {
    std::string justification_id;       // Unique identifier
    std::string file_path;              // Source file
    size_t start_line;                  // Start of deactivated block
    size_t end_line;                    // End of deactivated block
    std::string code_summary;           // Summary of what code does
    DeactivationStatus status;          // Current deactivation status
    std::string deactivation_reason;    // Why code is deactivated
    std::string deactivation_mechanism; // How code is deactivated
    std::vector<std::string> controlling_flags; // Flags that control activation
    bool is_safety_critical;            // Would be safety critical if active
    DesignAssuranceLevel dal_level;     // DAL level if active
    std::vector<std::string> requirement_refs; // Associated requirements
    std::string approval_authority;     // Who approved deactivation
    std::string approval_date;          // When approved
    std::string review_date;            // Next review date
    bool permanent_deactivation;        // Will code be removed?
    std::string removal_plan;           // Plan for permanent removal
    std::vector<std::string> verification_evidence; // Evidence of verification
    InadvertentActivationRisk activation_risk; // Risk assessment
    std::string risk_mitigation;        // How risk is mitigated
};

/**
 * Inadvertent activation verification result
 */
struct InadvertentActivationVerification {
    std::string deactivated_code_id;    // ID of deactivated code
    bool verification_passed;           // Did verification pass
    InadvertentActivationRisk risk_level; // Assessed risk level
    std::vector<std::string> activation_paths; // Ways code could activate
    std::vector<std::string> safeguards; // Safeguards in place
    std::vector<std::string> gaps;      // Gaps in protection
    std::vector<std::string> recommendations; // Recommended actions
    bool build_system_enforced;         // Build system prevents activation
    bool runtime_guards_present;        // Runtime guards exist
    bool configuration_locked;          // Configuration cannot change
    std::string verification_method;    // How verification was done
    std::string verifier;               // Who performed verification
    std::chrono::system_clock::time_point verification_date; // When verified
};

/**
 * Deactivated code metrics
 */
struct DeactivatedCodeMetrics {
    size_t total_preprocessor_conditionals; // Total #ifdef blocks etc
    size_t total_feature_flags;         // Total feature flags
    size_t total_deactivated_blocks;    // Total deactivated code blocks
    size_t total_deactivated_lines;     // Total lines of deactivated code
    size_t safety_critical_deactivated; // Safety critical code deactivated
    size_t justified_deactivations;     // Deactivations with justification
    size_t unjustified_deactivations;   // Deactivations without justification
    size_t verified_against_activation; // Verified for inadvertent activation
    size_t high_risk_deactivations;     // High risk of inadvertent activation
    double justification_coverage;      // Percentage with justification
    double verification_coverage;       // Percentage verified
    bool meets_dal_a_requirements;      // DAL A compliance
    bool meets_dal_b_requirements;      // DAL B compliance
};

/**
 * Analyzer configuration
 */
struct DeactivatedCodeAnalyzerConfig {
    std::string project_root;           // Project root directory
    std::string source_directory;       // Source code directory
    std::vector<std::string> include_paths; // Additional include paths
    std::vector<std::string> exclude_patterns; // Patterns to exclude
    std::vector<std::string> defined_macros; // Macros defined for build
    std::vector<std::string> undefined_macros; // Macros undefined for build
    std::map<std::string, std::string> macro_values; // Macro values
    DesignAssuranceLevel dal_level;     // Target DAL level
    bool require_justification;         // Require justification for all
    bool verify_inadvertent_activation; // Verify activation prevention
    bool track_feature_flags;           // Track feature flags
    bool analyze_nested_conditionals;   // Analyze nested blocks
    bool cross_reference_requirements;  // Link to requirements
    std::string feature_flag_config_file; // Feature flag configuration
    std::string justification_database;  // Justification storage
};

/**
 * Compliance assessment result
 */
struct DeactivatedCodeComplianceResult {
    bool is_compliant;                  // Overall compliance
    bool all_justified;                 // All deactivations justified
    bool all_verified;                  // All verified for activation
    bool no_high_risk;                  // No high risk items
    DeactivatedCodeMetrics metrics;     // Analysis metrics
    std::vector<std::string> violations; // Compliance violations
    std::vector<std::string> warnings;  // Compliance warnings
    std::vector<std::string> recommendations; // Recommended actions
    std::string compliance_statement;   // Compliance statement
    std::string assessment_date;        // Assessment date
    DesignAssuranceLevel assessed_dal;  // Assessed DAL level
    std::vector<std::string> do178c_6443_findings; // Section 6.4.4.3 findings
};

/**
 * DO-178C Section 6.4.4.3 Deactivated Code Analyzer
 *
 * Provides analysis of deactivated code per DO-178C requirements.
 * Identifies preprocessor conditionals, tracks feature flags,
 * documents justifications, and verifies inadvertent activation
 * cannot occur.
 */
class DeactivatedCodeAnalyzer {
public:
    DeactivatedCodeAnalyzer();
    ~DeactivatedCodeAnalyzer();

    /**
     * Initialize analyzer with configuration
     * @param config Analyzer configuration
     * @return StatusCode indicating success or failure
     */
    StatusCode initialize(const DeactivatedCodeAnalyzerConfig& config);

    /**
     * Parse source files for preprocessor conditionals
     * @param source_directory Source directory to analyze
     * @return Number of conditionals found
     */
    size_t parsePreprocessorConditionals(const std::string& source_directory);

    /**
     * Load feature flag definitions from configuration
     * @param config_file Feature flag configuration file
     * @return Number of feature flags loaded
     */
    size_t loadFeatureFlags(const std::string& config_file);

    /**
     * Register a feature flag manually
     * @param flag Feature flag to register
     * @return StatusCode indicating success
     */
    StatusCode registerFeatureFlag(const FeatureFlag& flag);

    /**
     * Mark code block as safety critical
     * @param file_path Source file
     * @param start_line Start line
     * @param end_line End line
     * @param dal_level DAL level
     * @param requirements Associated requirements
     */
    void markSafetyCritical(const std::string& file_path,
                           size_t start_line,
                           size_t end_line,
                           DesignAssuranceLevel dal_level,
                           const std::vector<std::string>& requirements);

    /**
     * Analyze all deactivated code
     * @return Analysis metrics
     */
    DeactivatedCodeMetrics analyzeDeactivatedCode();

    /**
     * Get all preprocessor conditionals
     * @return Vector of all preprocessor conditionals
     */
    std::vector<PreprocessorConditional> getPreprocessorConditionals() const;

    /**
     * Get conditionals for specific file
     * @param file_path Source file path
     * @return Vector of conditionals in file
     */
    std::vector<PreprocessorConditional> getConditionalsForFile(
        const std::string& file_path) const;

    /**
     * Get all feature flags
     * @return Vector of all feature flags
     */
    std::vector<FeatureFlag> getFeatureFlags() const;

    /**
     * Get feature flag by name
     * @param name Flag name
     * @return Optional feature flag
     */
    std::optional<FeatureFlag> getFeatureFlag(const std::string& name) const;

    /**
     * Add justification for deactivated code
     * @param justification Justification record
     * @return StatusCode indicating success
     */
    StatusCode addJustification(const DeactivatedCodeJustification& justification);

    /**
     * Get justification for deactivated code
     * @param file_path Source file
     * @param line_number Line number
     * @return Optional justification
     */
    std::optional<DeactivatedCodeJustification> getJustification(
        const std::string& file_path,
        size_t line_number) const;

    /**
     * Get all justifications
     * @return Vector of all justifications
     */
    std::vector<DeactivatedCodeJustification> getAllJustifications() const;

    /**
     * Get unjustified deactivations
     * @return Vector of unjustified deactivated code blocks
     */
    std::vector<PreprocessorConditional> getUnjustifiedDeactivations() const;

    /**
     * Verify deactivated code cannot be inadvertently activated
     * @param conditional Preprocessor conditional to verify
     * @return Verification result
     */
    InadvertentActivationVerification verifyInadvertentActivation(
        const PreprocessorConditional& conditional);

    /**
     * Verify all deactivated code against inadvertent activation
     * @return Vector of verification results
     */
    std::vector<InadvertentActivationVerification> verifyAllDeactivatedCode();

    /**
     * Get high risk deactivated code
     * @return Vector of high risk items
     */
    std::vector<InadvertentActivationVerification> getHighRiskDeactivations() const;

    /**
     * Assess compliance with DO-178C Section 6.4.4.3
     * @return Compliance assessment result
     */
    DeactivatedCodeComplianceResult assessCompliance() const;

    /**
     * Validate analysis is ready for certification
     * @return true if ready for certification
     */
    bool validateCertificationReadiness() const;

    /**
     * Get analysis metrics
     * @return Current analysis metrics
     */
    DeactivatedCodeMetrics getMetrics() const;

    /**
     * Generate deactivated code analysis report (HTML)
     * @param output_path Output file path
     * @return StatusCode indicating success
     */
    StatusCode generateReport(const std::string& output_path) const;

    /**
     * Generate DO-178C Section 6.4.4.3 compliance report
     * @param output_path Output file path
     * @return StatusCode indicating success
     */
    StatusCode generateDO178C6443Report(const std::string& output_path) const;

    /**
     * Generate feature flag inventory report
     * @param output_path Output file path
     * @return StatusCode indicating success
     */
    StatusCode generateFeatureFlagReport(const std::string& output_path) const;

    /**
     * Generate justification summary report
     * @param output_path Output file path
     * @return StatusCode indicating success
     */
    StatusCode generateJustificationReport(const std::string& output_path) const;

    /**
     * Generate inadvertent activation verification report
     * @param output_path Output file path
     * @return StatusCode indicating success
     */
    StatusCode generateActivationVerificationReport(
        const std::string& output_path) const;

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
     * Load justifications from database file
     * @param database_file Path to justification database
     * @return Number of justifications loaded
     */
    size_t loadJustificationDatabase(const std::string& database_file);

    /**
     * Save justifications to database file
     * @param database_file Path to justification database
     * @return StatusCode indicating success
     */
    StatusCode saveJustificationDatabase(const std::string& database_file) const;

    /**
     * Get configuration
     * @return Current configuration
     */
    const DeactivatedCodeAnalyzerConfig& getConfig() const;

private:
    class Impl;
    std::unique_ptr<Impl> pImpl_;

    void parseSourceFile(const std::string& file_path);
    void extractConditionalBlock(const std::string& content,
                                const std::string& file_path,
                                size_t position);
    bool isFileExcluded(const std::string& path) const;
    std::string computeBlockHash(const std::string& content) const;
    void detectSafetyCriticalCode(PreprocessorConditional& conditional,
                                 const std::string& content);
    std::vector<std::string> extractDependentMacros(const std::string& condition);
    DeactivationStatus determineDeactivationStatus(
        const PreprocessorConditional& conditional) const;
    InadvertentActivationRisk assessActivationRisk(
        const PreprocessorConditional& conditional) const;
    std::vector<std::string> findActivationPaths(
        const PreprocessorConditional& conditional) const;
    std::vector<std::string> identifySafeguards(
        const PreprocessorConditional& conditional) const;

    std::string generateHTMLReport() const;
    std::string generateHTMLHeader(const std::string& title) const;
    std::string generateHTMLFooter() const;
    std::string generateConditionalTable() const;
    std::string generateFeatureFlagTable() const;
    std::string generateJustificationTable() const;
    std::string generateVerificationTable() const;
    std::string generateComplianceSummary() const;

    std::string formatConditionalType(PreprocessorConditionalType type) const;
    std::string formatDeactivationStatus(DeactivationStatus status) const;
    std::string formatRiskLevel(InadvertentActivationRisk risk) const;
    std::string formatFeatureFlagState(FeatureFlagState state) const;
    std::string formatDAL(DesignAssuranceLevel dal) const;
};

/**
 * Factory for creating standard analyzer configurations
 */
class DeactivatedCodeAnalyzerFactory {
public:
    /**
     * Create DAL A analyzer configuration
     * @param project_root Project root directory
     * @return Configuration for DAL A analysis
     */
    static DeactivatedCodeAnalyzerConfig createDALAConfig(
        const std::string& project_root);

    /**
     * Create DAL B analyzer configuration
     * @param project_root Project root directory
     * @return Configuration for DAL B analysis
     */
    static DeactivatedCodeAnalyzerConfig createDALBConfig(
        const std::string& project_root);

    /**
     * Create FCC specific configuration
     * @return Configuration for FCC analysis
     */
    static DeactivatedCodeAnalyzerConfig createFCCConfig();

    /**
     * Create FEP specific configuration
     * @return Configuration for FEP analysis
     */
    static DeactivatedCodeAnalyzerConfig createFEPConfig();

    /**
     * Create Stall Protection specific configuration
     * @return Configuration for Stall Protection analysis
     */
    static DeactivatedCodeAnalyzerConfig createStallProtectionConfig();
};

/**
 * Utility class for deactivated code analysis operations
 */
class DeactivatedCodeAnalysisUtils {
public:
    /**
     * Parse preprocessor conditional expression
     * @param expression Conditional expression
     * @return Extracted macro names
     */
    static std::vector<std::string> parseConditionalExpression(
        const std::string& expression);

    /**
     * Determine if macro is defined in build
     * @param macro_name Macro name
     * @param defined_macros List of defined macros
     * @return true if macro is defined
     */
    static bool isMacroDefined(
        const std::string& macro_name,
        const std::vector<std::string>& defined_macros);

    /**
     * Evaluate conditional expression
     * @param expression Conditional expression
     * @param macro_values Macro name to value mapping
     * @return Result of evaluation (true/false/unknown)
     */
    static std::optional<bool> evaluateCondition(
        const std::string& expression,
        const std::map<std::string, std::string>& macro_values);

    /**
     * Check if activation path is blocked
     * @param conditional The conditional to check
     * @param build_config Current build configuration
     * @return true if activation is blocked
     */
    static bool isActivationBlocked(
        const PreprocessorConditional& conditional,
        const std::map<std::string, std::string>& build_config);

    /**
     * Generate justification ID
     * @param file_path Source file
     * @param line_number Line number
     * @return Unique justification ID
     */
    static std::string generateJustificationId(
        const std::string& file_path,
        size_t line_number);

    /**
     * Validate justification completeness
     * @param justification Justification to validate
     * @return Vector of validation issues
     */
    static std::vector<std::string> validateJustification(
        const DeactivatedCodeJustification& justification);

    /**
     * Generate risk assessment summary
     * @param verifications Verification results
     * @return Risk summary string
     */
    static std::string generateRiskSummary(
        const std::vector<InadvertentActivationVerification>& verifications);
};

std::string PreprocessorConditionalTypeToString(PreprocessorConditionalType type);
PreprocessorConditionalType StringToPreprocessorConditionalType(const std::string& str);
std::string DeactivationStatusToString(DeactivationStatus status);
DeactivationStatus StringToDeactivationStatus(const std::string& str);
std::string InadvertentActivationRiskToString(InadvertentActivationRisk risk);
InadvertentActivationRisk StringToInadvertentActivationRisk(const std::string& str);
std::string FeatureFlagStateToString(FeatureFlagState state);
FeatureFlagState StringToFeatureFlagState(const std::string& str);

} // namespace certification
} // namespace ap

#endif // DEACTIVATED_CODE_ANALYZER_H
