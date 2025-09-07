#ifndef MODEL_BASED_DEVELOPMENT_ARTIFACTS_H
#define MODEL_BASED_DEVELOPMENT_ARTIFACTS_H

#include <memory>
#include <string>
#include <vector>
#include <map>
#include <optional>
#include <variant>
#include <chrono>
#include <functional>

#include "ap_types.h"
#include "certification.h"
#include "formal_verification_integration.h"

namespace ap {
namespace mbd {

/**
 * @brief Model-based development tool types
 */
enum class MBDToolType {
    SIMULINK,              // MATLAB/Simulink
    SCADE,                 // SCADE Suite
    STATEFLOW,             // Stateflow
    SYSML,                 // SysML modeling
    UML,                   // UML modeling
    AADL,                  // Architecture Analysis & Design Language
    MATLAB_EMBEDDED_CODER, // MATLAB Embedded Coder
    TARGETLINK,            // dSPACE TargetLink
    RATIONAL_RHAPSODY,     // IBM Rational Rhapsody
    ENTERPRISE_ARCHITECT   // Sparx Systems Enterprise Architect
};

/**
 * @brief Model artifact types for certification
 */
enum class ArtifactType {
    SYSTEM_MODEL,          // High-level system model
    SOFTWARE_ARCHITECTURE, // Software architecture model
    DETAILED_DESIGN,       // Detailed design model
    STATE_MACHINE,         // State machine diagram
    SEQUENCE_DIAGRAM,      // Sequence/timing diagram
    DATA_FLOW_DIAGRAM,     // Data flow diagram
    CONTROL_FLOW_DIAGRAM,  // Control flow diagram
    REQUIREMENTS_MODEL,    // Requirements traceability model
    TEST_MODEL,            // Test case model
    SIMULATION_MODEL,      // Executable simulation model
    CODE_GENERATION_MODEL  // Model for automatic code generation
};

/**
 * @brief Model validation results
 */
struct ModelValidationResult {
    bool is_valid;
    std::vector<std::string> errors;
    std::vector<std::string> warnings;
    
    struct CoverageMetrics {
        double requirement_coverage;
        double state_coverage;
        double transition_coverage;
        double decision_coverage;
    } coverage;
    
    struct ComplexityMetrics {
        uint32_t num_states;
        uint32_t num_transitions;
        uint32_t cyclomatic_complexity;
        uint32_t max_nesting_depth;
        double halstead_complexity;
    } complexity;
};

/**
 * @brief Model-to-code traceability information
 */
struct ModelCodeTraceability {
    std::string model_element_id;
    std::string model_element_type;
    std::string generated_code_file;
    std::vector<uint32_t> code_line_numbers;
    std::string code_function_name;
    
    struct VerificationStatus {
        bool model_reviewed;
        bool code_reviewed;
        bool equivalence_verified;
        std::string verification_method;
        std::chrono::system_clock::time_point verification_date;
    } verification;
};

/**
 * @brief Model simulation results
 */
struct ModelSimulationResult {
    std::string scenario_name;
    bool passed;
    double simulation_time_sec;
    
    struct TimingAnalysis {
        std::map<std::string, double> function_execution_times_ms;
        std::map<std::string, double> worst_case_times_ms;
        std::map<std::string, uint32_t> deadline_misses;
    } timing;
    
    struct CoverageAnalysis {
        double model_coverage_percent;
        double code_coverage_percent;
        std::vector<std::string> uncovered_model_elements;
        std::vector<std::string> uncovered_code_blocks;
    } coverage;
    
    std::vector<std::pair<double, std::string>> execution_trace;
    std::map<std::string, std::vector<std::pair<double, double>>> signal_traces;
};

/**
 * @brief Model-Based Development Artifacts Generator
 * 
 * Generates and manages model-based development artifacts
 * for DO-178C certification compliance
 */
class ModelBasedDevelopmentArtifacts {
public:
    /**
     * @brief Model representation
     */
    struct Model {
        std::string model_id;
        std::string model_name;
        MBDToolType tool_type;
        ArtifactType artifact_type;
        std::string version;
        std::chrono::system_clock::time_point creation_date;
        std::chrono::system_clock::time_point last_modified;
        
        // Model content (tool-specific format)
        std::variant<std::string, std::vector<uint8_t>> content;
        
        // Model metadata
        std::map<std::string, std::string> metadata;
        
        // Linked requirements
        std::vector<std::string> requirement_ids;
        
        // Certification status
        struct CertificationStatus {
            bool reviewed;
            bool approved;
            std::string reviewer;
            std::chrono::system_clock::time_point review_date;
            std::vector<std::string> review_comments;
        } certification_status;
    };
    
    /**
     * @brief Code generation configuration
     */
    struct CodeGenerationConfig {
        std::string target_language = "C++";
        std::string coding_standard = "MISRA C++:2008";
        bool generate_assertions = true;
        bool generate_traceability_comments = true;
        bool optimize_for_safety = true;
        bool include_model_coverage = true;
        
        struct TargetPlatform {
            std::string processor = "PowerPC";
            std::string os = "VxWorks";
            uint32_t word_size = 32;
            bool floating_point = true;
        } target;
        
        struct OptimizationSettings {
            bool dead_code_elimination = false;  // Disabled for traceability
            bool loop_unrolling = false;
            bool function_inlining = false;
            uint32_t optimization_level = 0;  // No optimization for safety
        } optimization;
    };
    
public:
    ModelBasedDevelopmentArtifacts();
    ~ModelBasedDevelopmentArtifacts();
    
    // Model management
    bool importModel(const std::string& model_file, MBDToolType tool_type);
    bool createModel(const Model& model);
    std::optional<Model> getModel(const std::string& model_id) const;
    std::vector<Model> getModels(ArtifactType type) const;
    
    // Model validation
    ModelValidationResult validateModel(const std::string& model_id);
    bool checkModelCompleteness(const std::string& model_id);
    bool checkModelConsistency(const std::string& model_id);
    bool checkModelComplexity(const std::string& model_id);
    
    // Code generation
    struct CodeGenerationResult {
        bool success;
        std::vector<std::string> generated_files;
        std::vector<ModelCodeTraceability> traceability;
        std::vector<std::string> warnings;
        std::string generation_report;
    };
    
    CodeGenerationResult generateCode(const std::string& model_id,
                                     const CodeGenerationConfig& config);
    
    // Model simulation
    ModelSimulationResult simulateModel(const std::string& model_id,
                                       const std::string& scenario);
    
    // Model coverage analysis
    struct ModelCoverageReport {
        std::map<std::string, double> element_coverage;
        std::map<std::string, uint32_t> execution_counts;
        std::vector<std::string> uncovered_elements;
        double overall_coverage_percent;
    };
    
    ModelCoverageReport analyzeModelCoverage(const std::string& model_id,
                                            const std::vector<std::string>& test_scenarios);
    
    // Model-to-model transformation
    bool transformModel(const std::string& source_model_id,
                       MBDToolType target_tool,
                       const std::string& output_file);
    
    // Model comparison and diff
    struct ModelDifference {
        std::string element_id;
        std::string change_type; // "added", "removed", "modified"
        std::string old_value;
        std::string new_value;
    };
    
    std::vector<ModelDifference> compareModels(const std::string& model_id_1,
                                              const std::string& model_id_2);
    
    // DO-178C artifact generation
    struct DO178CArtifacts {
        std::string software_requirements_document;
        std::string design_description_document;
        std::string traceability_matrix;
        std::string model_standards_document;
        std::string model_review_evidence;
        std::string simulation_test_results;
        std::string code_generation_report;
        std::vector<std::string> supporting_artifacts;
    };
    
    DO178CArtifacts generateDO178CArtifacts(const std::vector<std::string>& model_ids);
    
    // Model review process
    struct ModelReview {
        std::string review_id;
        std::string model_id;
        std::string reviewer;
        std::chrono::system_clock::time_point review_date;
        
        struct ReviewChecklist {
            bool requirements_traced;
            bool standards_compliant;
            bool complexity_acceptable;
            bool interfaces_defined;
            bool error_handling_complete;
            bool timing_constraints_met;
        } checklist;
        
        std::vector<std::string> findings;
        std::vector<std::string> action_items;
        bool approved;
    };
    
    ModelReview performModelReview(const std::string& model_id,
                                   const std::string& reviewer);
    
    // Traceability management
    void linkModelToRequirement(const std::string& model_id,
                               const std::string& requirement_id);
    
    void linkModelToCode(const std::string& model_id,
                        const std::string& code_file,
                        const std::vector<uint32_t>& line_numbers);
    
    std::vector<ModelCodeTraceability> getTraceability(
        const std::string& model_id) const;
    
    // Report generation
    void generateModelReport(const std::string& model_id,
                            const std::string& output_file);
    
    void generateTraceabilityReport(const std::vector<std::string>& model_ids,
                                   const std::string& output_file);
    
    void generateCoverageReport(const ModelCoverageReport& coverage,
                               const std::string& output_file);
    
    // Model metrics
    struct ModelMetrics {
        uint32_t total_models;
        std::map<ArtifactType, uint32_t> models_by_type;
        std::map<MBDToolType, uint32_t> models_by_tool;
        double average_complexity;
        double requirement_coverage_percent;
        double code_generation_success_rate;
        uint32_t total_review_findings;
    };
    
    ModelMetrics calculateMetrics() const;
    
private:
    class Implementation;
    std::unique_ptr<Implementation> impl_;
};

/**
 * @brief Autopilot-specific model templates
 */
class AutopilotModelTemplates {
public:
    // Create FCC architecture model
    static ModelBasedDevelopmentArtifacts::Model createFCCArchitectureModel();
    
    // Create autopilot mode logic model
    static ModelBasedDevelopmentArtifacts::Model createModeLogicModel();
    
    // Create sensor fusion model
    static ModelBasedDevelopmentArtifacts::Model createSensorFusionModel();
    
    // Create flight envelope protection model
    static ModelBasedDevelopmentArtifacts::Model createEnvelopeProtectionModel();
    
    // Create redundancy management model
    static ModelBasedDevelopmentArtifacts::Model createRedundancyModel();
};

/**
 * @brief Model validation rules for DO-178C
 */
class DO178CModelValidator {
public:
    struct ValidationRule {
        std::string rule_id;
        std::string description;
        DevelopmentAssuranceLevel applicable_dal;
        std::function<bool(const ModelBasedDevelopmentArtifacts::Model&)> validator;
    };
    
    // Get validation rules for DAL level
    static std::vector<ValidationRule> getValidationRules(
        DevelopmentAssuranceLevel dal);
    
    // Validate model against DO-178C rules
    static ModelValidationResult validateModel(
        const ModelBasedDevelopmentArtifacts::Model& model,
        DevelopmentAssuranceLevel dal);
    
    // Check model standards compliance
    static bool checkModelStandards(
        const ModelBasedDevelopmentArtifacts::Model& model);
};

/**
 * @brief Model-based testing support
 */
class ModelBasedTesting {
public:
    /**
     * @brief Test case generation from model
     */
    struct ModelTestCase {
        std::string test_id;
        std::string model_element_id;
        std::string description;
        std::vector<std::pair<std::string, double>> inputs;
        std::vector<std::pair<std::string, double>> expected_outputs;
        double timing_constraint_ms;
    };
    
    // Generate test cases from model
    static std::vector<ModelTestCase> generateTestCases(
        const ModelBasedDevelopmentArtifacts::Model& model,
        const std::string& coverage_criteria);
    
    // Generate test vectors for simulation
    static std::vector<std::vector<double>> generateTestVectors(
        const ModelBasedDevelopmentArtifacts::Model& model,
        uint32_t num_vectors);
    
    // Verify model-code equivalence
    static bool verifyEquivalence(
        const ModelBasedDevelopmentArtifacts::Model& model,
        const std::string& generated_code);
};

/**
 * @brief Integration with certification tools
 */
class CertificationToolIntegration {
public:
    // Export to certification management tool
    static bool exportToDOORS(
        const std::vector<ModelBasedDevelopmentArtifacts::Model>& models,
        const std::string& doors_module);
    
    // Import requirements from DOORS
    static std::vector<std::string> importRequirementsFromDOORS(
        const std::string& doors_module);
    
    // Sync with configuration management
    static bool syncWithClearCase(
        const ModelBasedDevelopmentArtifacts::Model& model);
    
    // Generate evidence for certification audit
    static void generateAuditEvidence(
        const std::vector<std::string>& model_ids,
        const std::string& output_dir);
};

} // namespace mbd
} // namespace ap

#endif // MODEL_BASED_DEVELOPMENT_ARTIFACTS_H