#pragma once

#include <string>
#include <vector>
#include <map>
#include <memory>
#include <chrono>
#include <optional>
#include <variant>
#include "wcet_analysis_tools.h"
#include "certification.h"
#include "ilp_solver.h"
#include "smt_solver.h"

namespace ap {

/**
 * @brief Formal WCET Analysis for DO-178C certification
 *
 * Provides formal verification of WCET bounds using mathematical methods
 * to guarantee timing properties for safety-critical autopilot systems
 */
class FormalWCETAnalysis {
public:
    /**
     * @brief Formal analysis technique
     */
    enum class FormalTechnique {
        MODEL_CHECKING,          // Model checking for path feasibility
        ABSTRACT_INTERPRETATION, // Abstract interpretation for timing bounds
        INTEGER_LINEAR_PROGRAMMING, // ILP for path enumeration
        SYMBOLIC_EXECUTION,      // Symbolic execution for path analysis
        CONSTRAINT_SOLVING,      // SMT/SAT solving for timing constraints
        THEOREM_PROVING         // Formal theorem proving
    };

    /**
     * @brief Timing constraint types for formal verification
     */
    enum class ConstraintType {
        EXECUTION_TIME_BOUND,    // Function execution time <= bound
        RESPONSE_TIME_BOUND,     // End-to-end response time <= bound
        PERIODIC_DEADLINE,       // Periodic task meets deadline
        SPORADIC_DEADLINE,      // Sporadic task meets deadline
        JITTER_BOUND,           // Timing jitter <= bound
        LATENCY_BOUND          // Input-output latency <= bound
    };

    /**
     * @brief Formal timing constraint
     */
    struct FormalConstraint {
        std::string id;
        ConstraintType type;
        std::string scope;              // Function/component/path
        double bound_ns;                // Time bound in nanoseconds
        std::string formal_expression;  // Formal constraint expression
        DevelopmentAssuranceLevel dal;
        bool verified;
        std::string proof_artifact;     // Path to proof artifact
    };

    /**
     * @brief Control flow abstraction for formal analysis
     */
    struct ControlFlowAbstraction {
        struct AbstractState {
            std::string id;
            std::map<std::string, std::variant<int, double, bool>> variables;
            double min_time_ns;
            double max_time_ns;
            std::vector<std::string> successors;
        };

        std::map<std::string, AbstractState> states;
        std::string entry_state;
        std::set<std::string> exit_states;
        std::map<std::string, std::string> transition_conditions;
    };

    /**
     * @brief Path feasibility result
     */
    struct PathFeasibility {
        std::string path_id;
        std::vector<std::string> path_sequence;
        bool is_feasible;
        std::string infeasibility_reason;
        std::map<std::string, std::variant<int, double, bool>> path_conditions;
        double path_wcet_ns;
        std::string proof_trace;
    };

    /**
     * @brief Formal WCET proof
     */
    struct FormalWCETProof {
        std::string function_name;
        double proven_wcet_bound_ns;
        FormalTechnique technique_used;
        std::vector<PathFeasibility> analyzed_paths;
        std::map<std::string, FormalConstraint> verified_constraints;
        std::string proof_certificate;  // Formal proof certificate
        bool is_sound;                  // Proof is mathematically sound
        bool is_complete;               // All paths analyzed
        double confidence_level;         // Statistical confidence if applicable
        std::chrono::system_clock::time_point verification_time;
        std::string verifier_version;
    };

    /**
     * @brief ILP formulation for WCET
     */
    struct ILPFormulation {
        std::vector<std::string> decision_variables;     // x_i for each basic block
        std::vector<std::string> objective_coefficients; // c_i (execution time)
        std::vector<std::vector<double>> constraint_matrix; // A matrix
        std::vector<double> constraint_bounds;          // b vector
        std::vector<std::string> constraint_types;      // <= = >=
        std::map<std::string, double> variable_bounds;  // Variable bounds
    };

    /**
     * @brief Formal verification options
     */
    struct VerificationOptions {
        FormalTechnique primary_technique;
        std::vector<FormalTechnique> secondary_techniques; // For cross-validation
        bool use_incremental_verification;
        bool generate_counterexamples;
        bool produce_proof_certificates;
        size_t max_path_length;
        double timeout_seconds;
        size_t abstraction_level;
        bool consider_hardware_model;
        std::string hardware_specification;
    };

    /**
     * @brief Formal verification report
     */
    struct FormalVerificationReport {
        std::map<std::string, FormalWCETProof> function_proofs;
        std::vector<FormalConstraint> all_constraints;
        std::map<std::string, bool> constraint_satisfaction;
        bool all_constraints_satisfied;
        std::vector<std::string> unverified_functions;
        std::vector<std::string> verification_assumptions;
        std::string summary;
        DevelopmentAssuranceLevel dal_compliance;
    };

public:
    /**
     * @brief Get singleton instance
     */
    static FormalWCETAnalysis& getInstance();

    /**
     * @brief Configure verification options
     */
    void configure(const VerificationOptions& options);

    /**
     * @brief Add formal timing constraint
     */
    void addConstraint(const FormalConstraint& constraint);

    /**
     * @brief Perform formal WCET analysis for a function
     * @param function_name Function to analyze
     * @param code_model Code structure model
     * @return Formal WCET proof
     */
    FormalWCETProof analyzeFunctionFormally(
        const std::string& function_name,
        const WCETAnalysisTools::CodeStructureModel& code_model);

    /**
     * @brief Verify all timing constraints formally
     * @return Verification report
     */
    FormalVerificationReport verifyAllConstraints();

    /**
     * @brief Check path feasibility using formal methods
     * @param path Path to check
     * @param code_model Code model
     * @return Path feasibility result
     */
    PathFeasibility checkPathFeasibility(
        const std::vector<std::string>& path,
        const WCETAnalysisTools::CodeStructureModel& code_model);

    /**
     * @brief Generate ILP formulation for WCET
     * @param function_name Function name
     * @param code_model Code model
     * @return ILP formulation
     */
    ILPFormulation generateILPFormulation(
        const std::string& function_name,
        const WCETAnalysisTools::CodeStructureModel& code_model);

    /**
     * @brief Solve WCET using ILP
     * @param formulation ILP formulation
     * @return WCET bound in nanoseconds
     */
    double solveWCETWithILP(const ILPFormulation& formulation);

    /**
     * @brief Abstract control flow for formal analysis
     * @param code_model Code model
     * @return Control flow abstraction
     */
    ControlFlowAbstraction abstractControlFlow(
        const WCETAnalysisTools::CodeStructureModel& code_model);

    /**
     * @brief Verify timing property using model checking
     * @param property Timing property to verify
     * @param abstraction Control flow abstraction
     * @return Verification result
     */
    bool verifyWithModelChecking(
        const std::string& property,
        const ControlFlowAbstraction& abstraction);

    /**
     * @brief Generate formal proof certificate
     * @param proof WCET proof
     * @return Path to proof certificate file
     */
    std::string generateProofCertificate(const FormalWCETProof& proof);

    /**
     * @brief Validate proof certificate
     * @param certificate_path Path to certificate
     * @return true if certificate is valid
     */
    bool validateProofCertificate(const std::string& certificate_path);

    /**
     * @brief Generate DO-178C formal verification evidence
     * @param report_path Output path
     */
    void generateDO178CEvidencePackage(const std::string& report_path);

    /**
     * @brief Cross-validate using multiple formal techniques
     * @param function_name Function to analyze
     * @return Vector of proofs from different techniques
     */
    std::vector<FormalWCETProof> crossValidate(const std::string& function_name);

    /**
     * @brief Get verification assumptions
     * @return List of assumptions made during verification
     */
    std::vector<std::string> getVerificationAssumptions() const;

    /**
     * @brief Check if function has valid formal proof
     * @param function_name Function name
     * @return true if valid proof exists
     */
    bool hasValidProof(const std::string& function_name) const;

private:
    FormalWCETAnalysis();
    ~FormalWCETAnalysis() = default;
    FormalWCETAnalysis(const FormalWCETAnalysis&) = delete;
    FormalWCETAnalysis& operator=(const FormalWCETAnalysis&) = delete;

    // Implementation methods
    FormalWCETProof performModelChecking(
        const std::string& function_name,
        const WCETAnalysisTools::CodeStructureModel& code_model);
    
    FormalWCETProof performAbstractInterpretation(
        const std::string& function_name,
        const WCETAnalysisTools::CodeStructureModel& code_model);
    
    FormalWCETProof performILPAnalysis(
        const std::string& function_name,
        const WCETAnalysisTools::CodeStructureModel& code_model);
    
    FormalWCETProof performSymbolicExecution(
        const std::string& function_name,
        const WCETAnalysisTools::CodeStructureModel& code_model);
    
    FormalWCETProof performConstraintSolving(
        const std::string& function_name,
        const WCETAnalysisTools::CodeStructureModel& code_model);
    
    FormalWCETProof performTheoremProving(
        const std::string& function_name,
        const WCETAnalysisTools::CodeStructureModel& code_model);

    // Helper methods
    std::vector<std::vector<std::string>> enumeratePaths(
        const WCETAnalysisTools::CodeStructureModel& code_model,
        size_t max_length);
    
    double computePathTiming(
        const std::vector<std::string>& path,
        const WCETAnalysisTools::CodeStructureModel& code_model);
    
    bool checkLoopTermination(
        const std::string& loop_id,
        const ControlFlowAbstraction& abstraction);
    
    std::string generateSMTFormula(
        const FormalConstraint& constraint,
        const ControlFlowAbstraction& abstraction);

    // Data members
    mutable std::mutex mutex_;
    VerificationOptions options_;
    std::map<std::string, FormalConstraint> constraints_;
    std::map<std::string, FormalWCETProof> proofs_;
    std::vector<std::string> assumptions_;
    
    // External solver interfaces
    std::unique_ptr<ILPSolver> ilp_solver_;
    std::unique_ptr<SMTSolver> smt_solver_;
    
    // Integration with WCET tools
    WCETAnalysisTools& wcet_tools_;
};

/**
 * @brief Formal WCET verification for autopilot components
 */
class AutopilotFormalWCET {
public:
    /**
     * @brief Register formal constraints for FCC timing
     */
    static void registerFCCFormalConstraints(FormalWCETAnalysis& formal_wcet);
    
    /**
     * @brief Register formal constraints for sensor fusion timing
     */
    static void registerSensorFusionConstraints(FormalWCETAnalysis& formal_wcet);
    
    /**
     * @brief Register formal constraints for flight envelope protection
     */
    static void registerFEPConstraints(FormalWCETAnalysis& formal_wcet);
    
    /**
     * @brief Register formal constraints for stall protection
     */
    static void registerStallProtectionConstraints(FormalWCETAnalysis& formal_wcet);
    
    /**
     * @brief Verify all autopilot timing constraints
     * @param report_path Output report path
     * @return true if all constraints verified
     */
    static bool verifyAutopilotTiming(const std::string& report_path);
    
    /**
     * @brief Generate formal timing certification package
     * @param output_dir Output directory
     */
    static void generateCertificationPackage(const std::string& output_dir);
};

} // namespace ap