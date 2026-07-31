#ifndef FORMAL_VERIFICATION_INTEGRATION_H
#define FORMAL_VERIFICATION_INTEGRATION_H

#include <memory>
#include <string>
#include <vector>
#include <map>
#include <functional>
#include <variant>
#include <optional>
#include <chrono>

#include "ap_types.h"
#include "certification.h"
#include "formal_wcet_analysis.h"
#include "hil_test_framework.h"
#include "monte_carlo_timing_analysis.h"

namespace ap {
namespace verification {

/**
 * @brief Formal verification tool types supported
 */
enum class FormalToolType {
    SPARK_ADA,           // SPARK Ada formal verification
    CBMC,               // C Bounded Model Checker
    SPIN,               // SPIN model checker
    UPPAAL,             // UPPAAL timed automata
    NUSMV,              // NuSMV symbolic model checker
    TLA_PLUS,           // TLA+ specification language
    PRISM,              // Probabilistic model checker
    ASTRÉE,             // Astrée static analyzer
    POLYSPACE,          // Polyspace code prover
    FRAMAC,             // Frama-C framework
    CUSTOM              // Custom verification tool
};

/**
 * @brief Formal property types for verification
 */
enum class PropertyType {
    SAFETY,             // Safety properties (nothing bad happens)
    LIVENESS,           // Liveness properties (something good eventually happens)
    TIMING,             // Real-time timing properties
    INVARIANT,          // State invariants
    REACHABILITY,       // State reachability
    DEADLOCK_FREEDOM,   // Absence of deadlocks
    DATA_INTEGRITY,     // Data consistency and integrity
    MEMORY_SAFETY,      // Memory access safety
    ARITHMETIC_SAFETY,  // Absence of arithmetic overflows
    CONCURRENCY_SAFETY  // Race conditions and synchronization
};

/**
 * @brief Formal specification for verification
 */
struct FormalSpecification {
    std::string spec_id;
    std::string description;
    PropertyType property_type;
    std::string formal_notation;      // LTL, CTL, TCTL, etc.
    std::string property_formula;     // The actual formula
    
    // Scope of verification
    struct VerificationScope {
        std::vector<std::string> functions;
        std::vector<std::string> modules;
        std::vector<std::string> variables;
        bool system_wide = false;
    } scope;
    
    // Timing constraints (for real-time properties)
    struct TimingConstraints {
        std::optional<double> deadline_ms;
        std::optional<double> period_ms;
        std::optional<double> jitter_ms;
        std::optional<double> response_time_ms;
    } timing;
    
    // DO-178C mapping
    DesignAssuranceLevel dal_level;
    std::string requirement_id;
    std::string certification_objective;
};

/**
 * @brief Formal verification result
 */
struct FormalVerificationResult {
    std::string spec_id;
    FormalToolType tool_used;
    bool property_holds;
    
    // Verification details
    struct VerificationDetails {
        std::chrono::system_clock::time_point start_time;
        std::chrono::system_clock::time_point end_time;
        double verification_time_sec;
        uint64_t states_explored;
        uint64_t transitions_explored;
        size_t memory_used_mb;
        bool timeout_occurred;
        bool memory_limit_reached;
    } details;
    
    // Counter-example (if property doesn't hold)
    struct CounterExample {
        bool found;
        std::vector<std::string> execution_trace;
        std::map<std::string, std::variant<int, double, bool>> variable_values;
        std::string violation_description;
        double time_to_violation_ms;
    } counter_example;
    
    // Coverage information
    struct CoverageInfo {
        double state_coverage_percent = 0.0;
        double transition_coverage_percent = 0.0;
        double code_coverage_percent = 0.0;
        double property_coverage_percent = 0.0;
        std::vector<std::string> uncovered_states;
        std::vector<std::string> uncovered_code_blocks;
    } coverage;
    
    // Certification evidence
    std::string proof_certificate;
    std::string verification_log;
    bool certification_acceptable;
};

/**
 * @brief Model extraction for formal verification
 */
struct FormalModel {
    std::string model_name;
    std::string model_type;  // "state_machine", "timed_automata", "petri_net", etc.
    
    // State machine representation
    struct StateMachine {
        std::vector<std::string> states;
        std::string initial_state;
        std::vector<std::string> final_states;
        
        struct Transition {
            std::string from_state;
            std::string to_state;
            std::string guard_condition;
            std::string action;
            std::optional<double> timing_constraint_ms;
        };
        std::vector<Transition> transitions;
        
        std::map<std::string, std::string> state_invariants;
    } state_machine;
    
    // Variables and their domains
    struct Variable {
        std::string type;
        std::variant<std::pair<int, int>, std::pair<double, double>> range;
        std::optional<std::string> initial_value;
        bool is_input = false;
        bool is_output = false;
    };
    std::map<std::string, Variable> variables;
    
    // Timing model
    struct TimingModel {
        std::map<std::string, std::pair<double, double>> wcet_bounds_ms;
        std::map<std::string, double> periods_ms;
        std::vector<std::pair<std::string, std::string>> precedence_constraints;
    } timing;
};

/**
 * @brief Formal Verification Integration Framework
 * 
 * Integrates various formal verification tools into the autopilot
 * testing framework for DO-178C certification compliance
 */
class FormalVerificationIntegration {
public:
    FormalVerificationIntegration();
    ~FormalVerificationIntegration();
    
    // Tool configuration
    bool registerTool(FormalToolType tool_type, const std::string& tool_path);
    bool configureTool(FormalToolType tool_type, 
                      const std::map<std::string, std::string>& config);
    
    // Model extraction
    FormalModel extractModelFromCode(const std::string& source_file);
    FormalModel extractModelFromDesign(const std::string& design_file);
    FormalModel combineModels(const std::vector<FormalModel>& models);
    
    // Specification management
    void addSpecification(const FormalSpecification& spec);
    void removeSpecification(const std::string& spec_id);
    std::vector<FormalSpecification> getSpecifications() const;
    
    // Verification execution
    FormalVerificationResult verifyProperty(const FormalSpecification& spec,
                                          const FormalModel& model,
                                          FormalToolType tool = FormalToolType::CBMC);
    
    std::vector<FormalVerificationResult> verifyAllProperties(
        const FormalModel& model);
    
    // Batch verification
    struct BatchVerificationConfig {
        std::vector<FormalToolType> tools_to_use;
        bool parallel_execution = true;
        uint32_t timeout_per_property_sec = 3600;
        size_t memory_limit_mb = 8192;
        bool generate_counter_examples = true;
        bool stop_on_first_violation = false;
    };

    std::vector<FormalVerificationResult> batchVerify(
        const std::vector<FormalSpecification>& specs,
        const FormalModel& model,
        const BatchVerificationConfig& config);

    /**
     * @brief Verification module types for module specific state space configuration
     * per DR-FCC-04/SR-FCC-06/VR-FCC-02 for scheduling analysis and coverage verification
     */
    enum class VerificationModule {
        FCC,                    // Flight Control Computer (20ms cycle, DAL A)
        FEP,                    // Flight Envelope Protection (200ms response, DAL A)
        SPS,                    // Stall Protection System (1s pusher response, DAL A)
        AFDM,                   // Autopilot Flight Director Mode Manager (DAL B)
        SIF,                    // Sensor Interface and Fusion (50ms latency, DAL B)
        REDUNDANCY,             // Redundancy management (200ms failover, DAL A)
        CUSTOM                  // User defined module
    };

    /**
     * @brief CBMC state space exploration strategy
     */
    enum class StateSpaceStrategy {
        DEPTH_FIRST,            // Standard depth first search
        BREADTH_FIRST,          // Breadth first for reachability
        BOUNDED_DEPTH,          // Bounded depth with configurable limit
        ITERATIVE_DEEPENING,    // Iterative deepening for optimal counterexamples
        PROPERTY_DIRECTED       // Property directed reachability (IC3/PDR)
    };

    /**
     * @brief Module specific state space configuration
     * per VR-FCC-02/VR-FEP-04/VR-SP-01 for formal verification depth adjustment
     */
    struct ModuleStateSpaceConfig {
        VerificationModule module = VerificationModule::CUSTOM;
        std::string module_name;

        uint32_t unwind_bound = 10;             // Loop unwinding bound (replaces hardcoded --unwind 10)
        uint32_t depth_limit = 1000;            // Maximum exploration depth (--depth)
        uint64_t max_state_space_size = 0;      // Maximum states to explore (0 = unlimited)

        StateSpaceStrategy strategy = StateSpaceStrategy::DEPTH_FIRST;

        bool enable_partial_loops = false;      // Allow partial loop iterations (--partial-loops)
        bool enable_slice = true;               // Enable program slicing for efficiency
        bool enable_symmetry = false;           // Enable symmetry reduction

        std::string rationale;                  // Justification for the chosen bounds
    };

    /**
     * @brief Predefined state space bounds for DAL A critical modules
     * per DR-FCC-01/SR-FEP-01/SR-SP-01 DO-178C compliance requirements
     */
    struct CBMCStateSpaceBoundsConfig {
        uint32_t default_unwind = 10;                   // Default loop unwinding
        uint32_t default_depth = 1000;                  // Default exploration depth
        uint64_t default_max_state_space_size = 0;      // Default max states (0 = no limit)
        uint32_t timeout_seconds = 3600;                // Verification timeout
        size_t memory_limit_mb = 8192;                  // Memory limit

        bool bounds_check = true;                       // Enable array bounds checking
        bool pointer_check = true;                      // Enable pointer validity checking
        bool overflow_check = true;                     // Enable arithmetic overflow checking
        bool memory_leak_check = false;                 // Enable memory leak detection
        bool signed_overflow_check = true;              // Check signed integer overflow
        bool unsigned_overflow_check = false;           // Check unsigned integer overflow

        StateSpaceStrategy default_strategy = StateSpaceStrategy::DEPTH_FIRST;

        std::map<VerificationModule, ModuleStateSpaceConfig> module_configs;

        bool enable_incremental = false;                // Enable incremental verification
        bool enable_caching = true;                     // Cache verification results

        static CBMCStateSpaceBoundsConfig createDefault();
        static CBMCStateSpaceBoundsConfig createForDALA();
        static CBMCStateSpaceBoundsConfig createForDALB();
    };

    /**
     * @brief State space bounds validation result
     */
    struct StateSpaceBoundsValidation {
        bool is_valid = false;
        bool bounds_sufficient = false;
        bool coverage_adequate = false;
        uint64_t estimated_state_space = 0;
        uint64_t explored_states = 0;
        double exploration_percentage = 0.0;
        std::vector<std::string> warnings;
        std::vector<std::string> recommendations;
        std::string certification_assessment;
    };

    // CBMC state space bounds configuration
    void configureCBMCStateSpaceBounds(const CBMCStateSpaceBoundsConfig& config);
    CBMCStateSpaceBoundsConfig getCBMCStateSpaceBoundsConfig() const;

    // Module specific state space configuration
    void configureModuleStateSpace(VerificationModule module,
                                   const ModuleStateSpaceConfig& config);
    void configureModuleStateSpace(const std::string& module_name,
                                   const ModuleStateSpaceConfig& config);
    ModuleStateSpaceConfig getModuleStateSpaceConfig(VerificationModule module) const;
    ModuleStateSpaceConfig getModuleStateSpaceConfig(const std::string& module_name) const;

    // State space bounds validation
    StateSpaceBoundsValidation validateStateSpaceBounds(
        const FormalModel& model,
        const ModuleStateSpaceConfig& config);

    // Generate recommended bounds based on model complexity
    ModuleStateSpaceConfig generateRecommendedBounds(
        const FormalModel& model,
        DesignAssuranceLevel dal_level);

    // Verification with explicit state space bounds
    FormalVerificationResult verifyWithStateSpaceBounds(
        const FormalSpecification& spec,
        const FormalModel& model,
        const ModuleStateSpaceConfig& bounds);
    
    // Integration with other analysis tools
    struct IntegratedAnalysis {
        bool use_monte_carlo_results = true;
        bool use_static_analysis = true;
        bool use_dynamic_testing = true;
        std::shared_ptr<analysis::MonteCarloResults> monte_carlo_data;
        std::shared_ptr<test::HILTestResults> hil_test_data;
    };
    
    FormalVerificationResult verifyWithIntegratedData(
        const FormalSpecification& spec,
        const FormalModel& model,
        const IntegratedAnalysis& integrated_data);
    
    // Compositional verification
    struct CompositionConfig {
        bool assume_guarantee = true;
        std::map<std::string, std::vector<std::string>> component_assumptions;
        std::map<std::string, std::vector<std::string>> component_guarantees;
    };
    
    FormalVerificationResult verifyComposition(
        const std::vector<FormalModel>& component_models,
        const FormalSpecification& system_spec,
        const CompositionConfig& config);
    
    // Refinement verification
    bool verifyRefinement(const FormalModel& abstract_model,
                         const FormalModel& concrete_model);
    
    // DO-178C specific verification
    struct DO178CVerification {
        DesignAssuranceLevel dal_level;
        std::vector<std::string> objectives_to_verify;
        bool generate_evidence_package = true;
        std::string evidence_output_dir;
    };
    
    bool performDO178CVerification(const FormalModel& model,
                                  const DO178CVerification& config);
    
    // Property generation
    std::vector<FormalSpecification> generateSafetyProperties(
        const FormalModel& model);
    
    std::vector<FormalSpecification> generateTimingProperties(
        const FormalModel& model,
        const std::map<std::string, double>& timing_requirements);
    
    std::vector<FormalSpecification> generateDataFlowProperties(
        const FormalModel& model);
    
    // Certification support
    struct CertificationPackage {
        std::vector<FormalVerificationResult> verification_results;
        std::map<std::string, std::string> property_to_requirement_mapping;
        std::vector<std::string> verification_assumptions;
        std::vector<std::string> verification_limitations;
        std::string summary_report;
        bool all_properties_verified;
        double overall_confidence;
    };
    
    CertificationPackage generateCertificationPackage(
        const std::vector<FormalVerificationResult>& results);
    
    // Visualization and reporting
    void generateVerificationReport(
        const std::vector<FormalVerificationResult>& results,
        const std::string& output_path);
    
    void visualizeModel(const FormalModel& model,
                       const std::string& output_path);
    
    void visualizeCounterExample(
        const FormalVerificationResult::CounterExample& counter_example,
        const std::string& output_path);
    
private:
    class Implementation;
    std::unique_ptr<Implementation> impl_;
};

/**
 * @brief Autopilot-specific formal properties
 */
class AutopilotFormalProperties {
public:
    // Flight Control Computer properties
    static std::vector<FormalSpecification> generateFCCProperties();

    // Envelope protection properties
    static std::vector<FormalSpecification> generateEnvelopeProtectionProperties();

    // Mode logic properties
    static std::vector<FormalSpecification> generateModeLogicProperties();

    // Redundancy management properties
    static std::vector<FormalSpecification> generateRedundancyProperties();

    // Sensor fusion properties
    static std::vector<FormalSpecification> generateSensorFusionProperties();

    // Stall protection properties
    static std::vector<FormalSpecification> generateStallProtectionProperties();

    // Create complete property set for DO-178C
    static std::vector<FormalSpecification> createDO178CPropertySet(
        DesignAssuranceLevel dal);
};

/**
 * @brief Model transformation utilities
 */
class ModelTransformation {
public:
    // Transform code to formal model
    static FormalModel codeToModel(const std::string& source_code,
                                  const std::string& language);
    
    // Transform Simulink/Stateflow to formal model
    static FormalModel simulinkToModel(const std::string& simulink_file);
    
    // Transform SCADE to formal model
    static FormalModel scadeToModel(const std::string& scade_file);
    
    // Transform SysML to formal model
    static FormalModel sysmlToModel(const std::string& sysml_file);
    
    // Model abstraction
    static FormalModel abstractModel(const FormalModel& detailed_model,
                                    uint32_t abstraction_level);
    
    // Model composition
    static FormalModel composeModels(const std::vector<FormalModel>& models,
                                    const std::map<std::string, std::string>& connections);
};

/**
 * @brief Integration with specific verification tools
 */
class VerificationToolAdapters {
public:
    // CBMC adapter
    class CBMCAdapter {
    public:
        static FormalVerificationResult verify(
            const FormalSpecification& spec,
            const std::string& source_file,
            const std::map<std::string, std::string>& options);
    };
    
    // SPARK adapter
    class SPARKAdapter {
    public:
        static FormalVerificationResult prove(
            const FormalSpecification& spec,
            const std::string& ada_file,
            const std::map<std::string, std::string>& options);
    };
    
    // Astrée adapter
    class AstreeAdapter {
    public:
        static FormalVerificationResult analyze(
            const std::string& source_file,
            const std::map<std::string, std::string>& options);
    };
    
    // UPPAAL adapter
    class UPPAALAdapter {
    public:
        static FormalVerificationResult verifyTimed(
            const FormalModel& timed_automata,
            const FormalSpecification& tctl_property,
            const std::map<std::string, std::string>& options);
    };
};

} // namespace verification
} // namespace ap

#endif // FORMAL_VERIFICATION_INTEGRATION_H