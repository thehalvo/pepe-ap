#pragma once

#include <string>
#include <vector>
#include <map>
#include <memory>
#include <chrono>
#include <optional>
#include <functional>
#include <set>
#include "wcet_tool_integration.h"
#include "formal_wcet_proof_generator.h"
#include "certification.h"

namespace ap {

/**
 * DO-330 Qualified WCET Tool Integration for DO-178C DAL A Certification
 *
 * This module provides integration with DO-330 qualified static analysis tools
 * for worst case execution time analysis as required by regulatory authorities
 * for DAL A certification. Per CR-PT-05, WCET analysis shall be performed for
 * all time critical functions using qualified tools.
 *
 * Supported qualified tools:
 *   aiT (AbsInt)     : DO-330 TQL-1 qualified static WCET analyzer
 *   RapiTime (Rapita): DO-330 TQL-5 qualified measurement based analyzer
 *   Bound-T          : DO-330 TQL-5 qualified static analyzer
 *   OTAWA            : Open source static analyzer (requires qualification kit)
 *
 * Requirements addressed:
 *   DR-FCC-04: Deterministic real time scheduling with WCET analysis
 *   CR-PT-05: WCET analysis for time critical functions
 *   PR-FCC-01: 20 ms FCC cycle time constraint
 *   PR-SIF-01: 40 Hz sensor processing rate
 */

/**
 * DO-330 Tool Qualification Level per RTCA DO-330
 */
enum class DO330ToolQualificationLevel {
    TQL_1,      // Criteria 1: Tool whose output is part of airborne software
    TQL_2,      // Criteria 2: Tool that verifies airborne software
    TQL_3,      // Criteria 3: Tool that automates verification processes
    TQL_4,      // Criteria 4: Tool used in development environment
    TQL_5,      // Criteria 5: Tool that automates development processes
    NOT_QUALIFIED,  // Tool has not been qualified
    PENDING     // Qualification in progress
};

/**
 * DO-330 Tool Operational Requirements
 */
struct DO330ToolOperationalRequirements {
    std::string tool_name;
    std::string tool_version;
    DO330ToolQualificationLevel qualification_level;
    std::string qualification_kit_version;
    std::string qualification_report_id;
    std::chrono::system_clock::time_point qualification_date;
    std::chrono::system_clock::time_point expiration_date;
    std::vector<std::string> supported_targets;
    std::vector<std::string> supported_compilers;
    std::string target_processor;
    std::vector<std::string> known_limitations;
    std::vector<std::string> operational_constraints;
    bool requires_manual_review;
    std::string certification_authority_approval;
};

/**
 * aiT (AbsInt) Configuration for static WCET analysis
 * Tool provides sound WCET bounds via abstract interpretation
 */
struct AiTConfiguration {
    std::string ait_executable_path;
    std::string a3_processor_description;
    std::string ais_script_path;
    std::string target_architecture;
    std::string cache_description_file;
    std::string pipeline_description_file;
    bool enable_persistence_analysis;
    bool enable_cache_persistence;
    bool enable_branch_prediction;
    int analysis_context_depth;
    std::map<std::string, int> user_annotations;
    std::vector<std::string> flow_facts_files;
    std::string output_format;
    bool generate_trace_files;
    bool enable_value_analysis;
    bool enable_loop_analysis;
    int max_loop_unrolling;
    double processor_frequency_hz = 0.0;
};

/**
 * aiT AIS (Annotation Information Script) Generator
 * Generates tool specific annotations for aiT analysis
 */
struct AiTAnnotationScript {
    std::string function_name;
    std::vector<std::string> entry_points;
    std::map<std::string, int> loop_bounds;
    std::map<std::string, std::pair<int, int>> recursion_bounds;
    std::vector<std::string> flow_constraints;
    std::map<std::string, std::string> memory_regions;
    std::vector<std::string> analysis_contexts;
    std::string generated_ais_content;
};

/**
 * RapiTime (Rapita Systems) Configuration for measurement based WCET
 * Combines static analysis with on target measurements
 */
struct RapiTimeConfiguration {
    std::string rapitime_executable_path;
    std::string rvs_project_path;
    std::string target_configuration;
    std::string instrumentation_mode;
    bool enable_hybrid_analysis;
    bool enable_path_coverage_check;
    int measurement_runs_required;
    double statistical_confidence_level;
    std::string trace_capture_method;
    std::string hardware_trace_interface;
    std::vector<std::string> measurement_points;
    std::map<std::string, int> path_coverage_targets;
    bool generate_certification_evidence;
    std::string rtb_output_path;
    double processor_frequency_hz = 0.0;
};

/**
 * RapiTime Verification Suite Project Definition
 */
struct RapiTimeProject {
    std::string project_name;
    std::string target_executable;
    std::vector<std::string> source_files;
    std::map<std::string, std::string> build_configuration;
    std::vector<std::string> entry_functions;
    std::map<std::string, int> expected_wcet_us;
    double confidence_level;
    int minimum_test_runs;
    std::string generated_rvs_content;
};

/**
 * Bound-T Configuration for static WCET analysis
 * Target specific static analyzer with formal foundation
 */
struct BoundTConfiguration {
    std::string boundt_executable_path;
    std::string target_description_file;
    std::string processor_model;
    bool enable_cache_analysis;
    bool enable_pipeline_analysis;
    int loop_bound_derivation_depth;
    std::vector<std::string> assertion_files;
    std::map<std::string, int> manual_loop_bounds;
    std::string output_format;
    bool generate_call_graph;
    bool generate_cfg_visualization;
    double processor_frequency_hz = 0.0;
};

/**
 * Bound-T Assertion File Content
 */
struct BoundTAssertions {
    std::string function_name;
    std::map<std::string, int> loop_max_iterations;
    std::map<std::string, int> call_max_depth;
    std::vector<std::string> infeasible_paths;
    std::vector<std::string> context_sensitive_bounds;
    std::string generated_assert_content;
};

/**
 * OTAWA Configuration for static WCET analysis
 * Open source framework with qualification kit option
 */
struct OTAWAConfiguration {
    std::string otawa_executable_path;
    std::string processor_model_path;
    std::string cache_configuration_path;
    std::string memory_hierarchy_file;
    bool use_ipet;
    bool use_wcet_path;
    bool enable_abstract_cache_analysis;
    bool enable_persistence_analysis;
    std::vector<std::string> plugin_paths;
    std::map<std::string, std::string> osx_scripts;
    std::string ffx_output_path;
    bool generate_cfg_output;
    bool generate_ilp_formulation;
    double processor_frequency_hz = 0.0;
};

/**
 * OTAWA FFX (Flow Fact XML) Format Generator
 */
struct OTAWAFlowFacts {
    std::string function_name;
    std::map<std::string, int> loop_bounds;
    std::map<std::string, int> call_counts;
    std::vector<std::pair<std::string, std::string>> control_flow_constraints;
    std::vector<std::string> infeasible_edges;
    std::string generated_ffx_content;
};

/**
 * Qualified Tool Analysis Result with certification evidence
 */
struct QualifiedWCETResult {
    std::string analysis_id;
    std::string function_name;
    std::string qualified_tool_name;
    DO330ToolQualificationLevel qualification_level = DO330ToolQualificationLevel::NOT_QUALIFIED;
    std::string qualification_kit_id;

    double wcet_cycles = 0.0;
    double wcet_time_ns = 0.0;
    double bcet_cycles = 0.0;
    double bcet_time_ns = 0.0;

    std::vector<std::string> critical_path;
    std::map<std::string, double> path_contributions;

    bool analysis_successful = false;
    bool bounds_proven_safe = false;
    std::string analysis_warnings;
    std::string error_message;

    std::string tool_output_log;
    std::string analysis_report_path;
    std::chrono::system_clock::time_point analysis_timestamp;

    std::vector<std::string> assumptions;
    std::vector<std::string> limitations;
    std::string analyst_signature;

    std::vector<std::string> certified_requirements;
};

/**
 * Qualification Evidence Package for regulatory submission
 */
struct ToolQualificationEvidence {
    std::string tool_name;
    std::string tool_version;
    DO330ToolQualificationLevel tql;

    std::string tool_qualification_plan_id;
    std::string tool_verification_results_id;
    std::string tool_accomplishment_summary_id;

    std::string vendor_qualification_report;
    std::string operational_requirements_document;
    std::string tool_configuration_record;

    std::vector<std::string> verification_test_results;
    std::map<std::string, bool> qualification_objectives;

    bool qualification_valid = false;
    std::string certification_authority;
    std::chrono::system_clock::time_point approval_date;

    std::string xml_manifest;
    std::string html_summary;
};

/**
 * Multi Tool Verification Result for cross validation
 */
struct MultiToolVerificationResult {
    std::string function_name;
    std::vector<QualifiedWCETResult> tool_results;

    double consensus_wcet_ns = 0.0;
    double maximum_wcet_ns = 0.0;
    double minimum_wcet_ns = 0.0;
    double variation_percentage = 0.0;

    bool results_consistent = false;
    std::string consistency_analysis;

    std::string recommended_wcet_bound;
    std::string safety_margin_recommendation;

    std::vector<std::string> discrepancy_findings;
    std::vector<std::string> resolution_actions;

    std::vector<std::string> certified_requirements;
};

/**
 * DO-330 Qualified WCET Tool Integration Class
 */
class QualifiedWCETToolIntegration {
public:
    static QualifiedWCETToolIntegration& getInstance();

    /**
     * Configure aiT (AbsInt) qualified tool
     */
    bool configureAiT(const AiTConfiguration& config,
                      const DO330ToolOperationalRequirements& qualification);

    /**
     * Configure RapiTime (Rapita) qualified tool
     */
    bool configureRapiTime(const RapiTimeConfiguration& config,
                           const DO330ToolOperationalRequirements& qualification);

    /**
     * Configure Bound-T qualified tool
     */
    bool configureBoundT(const BoundTConfiguration& config,
                         const DO330ToolOperationalRequirements& qualification);

    /**
     * Configure OTAWA with qualification kit
     */
    bool configureOTAWA(const OTAWAConfiguration& config,
                        const DO330ToolOperationalRequirements& qualification);

    /**
     * Verify tool qualification status before use
     */
    bool verifyToolQualification(const std::string& tool_name) const;

    /**
     * Get qualification evidence for a tool
     */
    std::optional<ToolQualificationEvidence> getToolQualificationEvidence(
        const std::string& tool_name) const;

    /**
     * Generate aiT AIS annotation script for function
     */
    AiTAnnotationScript generateAiTAnnotations(
        const std::string& function_name,
        const FormalWCETProofGenerator::FormalCFGModel& cfg_model,
        const std::map<std::string, int>& loop_bounds);

    /**
     * Generate RapiTime project definition
     */
    RapiTimeProject generateRapiTimeProject(
        const std::string& project_name,
        const std::vector<std::string>& function_names,
        const std::map<std::string, double>& expected_wcet_bounds);

    /**
     * Generate Bound-T assertions file
     */
    BoundTAssertions generateBoundTAssertions(
        const std::string& function_name,
        const FormalWCETProofGenerator::FormalCFGModel& cfg_model);

    /**
     * Generate OTAWA FFX flow facts
     */
    OTAWAFlowFacts generateOTAWAFlowFacts(
        const std::string& function_name,
        const FormalWCETProofGenerator::FormalCFGModel& cfg_model);

    /**
     * Run WCET analysis with aiT
     */
    QualifiedWCETResult runAiTAnalysis(
        const std::string& function_name,
        const std::string& executable_path,
        const AiTAnnotationScript& annotations);

    /**
     * Run WCET analysis with RapiTime
     */
    QualifiedWCETResult runRapiTimeAnalysis(
        const std::string& function_name,
        const std::string& executable_path,
        const RapiTimeProject& project);

    /**
     * Run WCET analysis with Bound-T
     */
    QualifiedWCETResult runBoundTAnalysis(
        const std::string& function_name,
        const std::string& executable_path,
        const BoundTAssertions& assertions);

    /**
     * Run WCET analysis with OTAWA
     */
    QualifiedWCETResult runOTAWAAnalysis(
        const std::string& function_name,
        const std::string& executable_path,
        const OTAWAFlowFacts& flow_facts);

    /**
     * Run multi tool verification for cross validation
     */
    MultiToolVerificationResult runMultiToolVerification(
        const std::string& function_name,
        const std::string& executable_path,
        const std::vector<WCETToolIntegration::WCETTool>& tools);

    /**
     * Integrate qualified tool results with formal proof generator
     */
    FormalWCETProofGenerator::MachineVerifiableProof integrateWithFormalProof(
        const QualifiedWCETResult& qualified_result,
        const FormalWCETProofGenerator::FormalTimingBound& timing_bound);

    /**
     * Generate DO-178C WCET verification evidence package
     */
    void generateCertificationEvidence(
        const std::vector<QualifiedWCETResult>& results,
        const std::string& output_directory);

    /**
     * Generate CR-PT-05 compliance report
     */
    std::string generateCRPT05ComplianceReport(
        const std::vector<QualifiedWCETResult>& results);

    /**
     * Generate DR-FCC-04 compliance report
     */
    std::string generateDRFCC04ComplianceReport(
        const std::vector<QualifiedWCETResult>& results);

    /**
     * Export qualification artifacts to directory
     */
    void exportQualificationArtifacts(
        const std::string& tool_name,
        const std::string& output_directory);

    /**
     * Parse aiT analysis output
     */
    QualifiedWCETResult parseAiTOutput(
        const std::string& function_name,
        const std::string& output_content,
        const std::string& report_file);

    /**
     * Parse RapiTime analysis output
     */
    QualifiedWCETResult parseRapiTimeOutput(
        const std::string& function_name,
        const std::string& output_content,
        const std::string& rtb_file);

    /**
     * Parse Bound-T analysis output
     */
    QualifiedWCETResult parseBoundTOutput(
        const std::string& function_name,
        const std::string& output_content);

    /**
     * Parse OTAWA analysis output
     */
    QualifiedWCETResult parseOTAWAOutput(
        const std::string& function_name,
        const std::string& output_content,
        const std::string& ilp_solution);

    /**
     * Validate WCET result against timing requirements
     */
    bool validateAgainstRequirements(
        const QualifiedWCETResult& result,
        const std::map<std::string, double>& wcet_requirements);

    /**
     * Get all configured tools
     */
    std::vector<std::string> getConfiguredTools() const;

    /**
     * Get all analysis results
     */
    std::vector<QualifiedWCETResult> getAllResults() const;

    /**
     * Clear cached results
     */
    void clearResults();

private:
    QualifiedWCETToolIntegration();
    ~QualifiedWCETToolIntegration() = default;
    QualifiedWCETToolIntegration(const QualifiedWCETToolIntegration&) = delete;
    QualifiedWCETToolIntegration& operator=(const QualifiedWCETToolIntegration&) = delete;

    std::string generateAiTAISContent(
        const std::string& function_name,
        const FormalWCETProofGenerator::FormalCFGModel& cfg_model,
        const std::map<std::string, int>& loop_bounds);

    std::string generateRapiTimeRVSContent(
        const RapiTimeProject& project);

    std::string generateBoundTAssertContent(
        const std::string& function_name,
        const FormalWCETProofGenerator::FormalCFGModel& cfg_model);

    std::string generateOTAWAFFXContent(
        const std::string& function_name,
        const FormalWCETProofGenerator::FormalCFGModel& cfg_model);

    bool executeToolCommand(
        const std::string& command,
        std::string& stdout_output,
        std::string& stderr_output,
        int& exit_code);

    std::string generateToolQualificationXML(
        const ToolQualificationEvidence& evidence) const;

    std::string generateToolQualificationHTML(
        const ToolQualificationEvidence& evidence) const;

    std::string generateCertificationEvidenceXML(
        const std::vector<QualifiedWCETResult>& results);

    std::string generateCertificationEvidenceHTML(
        const std::vector<QualifiedWCETResult>& results);

    mutable std::mutex mutex_;
    std::map<std::string, AiTConfiguration> ait_configs_;
    std::map<std::string, RapiTimeConfiguration> rapitime_configs_;
    std::map<std::string, BoundTConfiguration> boundt_configs_;
    std::map<std::string, OTAWAConfiguration> otawa_configs_;
    std::map<std::string, DO330ToolOperationalRequirements> tool_qualifications_;
    std::vector<QualifiedWCETResult> analysis_results_;
    std::vector<std::string> analysis_log_;
};

/**
 * Factory class for creating qualified tool configurations
 */
class QualifiedWCETToolFactory {
public:
    /**
     * Create default aiT configuration for avionics processor
     */
    static AiTConfiguration createDefaultAiTConfig(
        const std::string& target_processor);

    /**
     * Create aiT DO-330 TQL-1 qualification requirements
     */
    static DO330ToolOperationalRequirements createAiTQualificationRequirements(
        const std::string& ait_version,
        const std::string& qualification_kit_version);

    /**
     * Create default RapiTime configuration
     */
    static RapiTimeConfiguration createDefaultRapiTimeConfig(
        const std::string& target_platform);

    /**
     * Create RapiTime DO-330 TQL-5 qualification requirements
     */
    static DO330ToolOperationalRequirements createRapiTimeQualificationRequirements(
        const std::string& rapitime_version);

    /**
     * Create default Bound-T configuration
     */
    static BoundTConfiguration createDefaultBoundTConfig(
        const std::string& target_processor);

    /**
     * Create Bound-T DO-330 TQL-5 qualification requirements
     */
    static DO330ToolOperationalRequirements createBoundTQualificationRequirements(
        const std::string& boundt_version);

    /**
     * Create default OTAWA configuration
     */
    static OTAWAConfiguration createDefaultOTAWAConfig(
        const std::string& processor_model);

    /**
     * Create OTAWA qualification requirements (requires separate qualification)
     */
    static DO330ToolOperationalRequirements createOTAWAQualificationRequirements(
        const std::string& otawa_version,
        const std::string& qualification_kit_id);

    /**
     * Get autopilot critical function list for WCET analysis
     */
    static std::vector<std::string> getAutopilotCriticalFunctions();

    /**
     * Get required WCET bounds per PR-FCC-01 and related requirements
     */
    static std::map<std::string, double> getRequiredWCETBounds();

    /**
     * Get recommended tool combinations for DAL A verification
     */
    static std::vector<std::vector<WCETToolIntegration::WCETTool>>
        getDALAToolCombinations();
};

/**
 * Integration bridge between qualified tools and formal proof generator
 */
class QualifiedToolFormalProofBridge {
public:
    static QualifiedToolFormalProofBridge& getInstance();

    /**
     * Generate combined certification evidence from qualified tools
     * and formal provers per CR-PT-05 and DR-FCC-04
     */
    FormalWCETProofGenerator::CertificationEvidencePackage generateCombinedEvidence(
        const std::vector<QualifiedWCETResult>& qualified_results,
        const std::vector<FormalWCETProofGenerator::MachineVerifiableProof>& formal_proofs,
        const std::string& system_name);

    /**
     * Cross validate qualified tool results with formal proofs
     */
    bool crossValidateResults(
        const QualifiedWCETResult& qualified_result,
        const FormalWCETProofGenerator::MachineVerifiableProof& formal_proof,
        double tolerance_percent);

    /**
     * Generate certification rationale document
     */
    std::string generateCertificationRationale(
        const std::vector<QualifiedWCETResult>& qualified_results,
        const std::vector<FormalWCETProofGenerator::MachineVerifiableProof>& formal_proofs);

private:
    QualifiedToolFormalProofBridge() = default;
    ~QualifiedToolFormalProofBridge() = default;
    QualifiedToolFormalProofBridge(const QualifiedToolFormalProofBridge&) = delete;
    QualifiedToolFormalProofBridge& operator=(const QualifiedToolFormalProofBridge&) = delete;
};

} // namespace ap
