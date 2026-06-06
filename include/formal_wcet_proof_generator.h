#pragma once

#include <string>
#include <vector>
#include <map>
#include <memory>
#include <chrono>
#include <optional>
#include <variant>
#include <set>
#include <functional>
#include "formal_wcet_analysis.h"
#include "wcet_analysis_tools.h"
#include "certification.h"

namespace ap {

/**
 * Formal WCET Proof Generator for DO-178C DAL A Certification
 *
 * Generates machine verifiable proofs of worst case execution time bounds
 * using formal methods including SMT solving (Z3), theorem proving (Coq/Isabelle),
 * and abstract interpretation. Produces certification artifacts per CR-PT-05.
 */
class FormalWCETProofGenerator {
public:
    /**
     * Supported theorem prover backends
     */
    enum class ProverBackend {
        Z3_SMT,           // Z3 SMT solver for constraint verification
        COQ,              // Coq proof assistant for formal proofs
        ISABELLE,         // Isabelle/HOL theorem prover
        INTERNAL          // Internal verification engine
    };

    /**
     * Proof verification status
     */
    enum class ProofStatus {
        VERIFIED,         // Proof verified by external prover
        PENDING,          // Proof generated, awaiting verification
        FAILED,           // Proof verification failed
        TIMEOUT,          // Prover timed out
        UNSUPPORTED,      // Prover not available
        PARTIAL           // Partial verification completed
    };

    /**
     * Z3 SMT-LIB2 proof script
     */
    struct Z3ProofScript {
        std::string script_id;
        std::string smt_lib2_content;
        std::string z3_check_command;
        std::string expected_result;
        double timeout_seconds;
        std::map<std::string, double> variable_bounds;
        std::vector<std::string> assertions;
        std::string proof_obligation;
        bool uses_quantifiers;
        std::string logic;
    };

    /**
     * Coq proof script for formal verification
     */
    struct CoqProofScript {
        std::string script_id;
        std::string coq_content;
        std::vector<std::string> required_libraries;
        std::string main_theorem;
        std::vector<std::string> lemmas;
        std::vector<std::string> tactics_used;
        std::string proof_term;
        bool is_constructive;
    };

    /**
     * Isabelle/HOL proof script
     */
    struct IsabelleProofScript {
        std::string script_id;
        std::string thy_content;
        std::string theory_name;
        std::vector<std::string> imports;
        std::string main_theorem;
        std::vector<std::string> locales;
        std::string proof_method;
        bool uses_sledgehammer;
    };

    /**
     * Formal timing bound specification
     */
    struct FormalTimingBound {
        std::string function_name;
        double wcet_bound_ns;
        double bcet_bound_ns;
        std::string bound_expression;
        std::vector<std::string> assumptions;
        std::map<std::string, int> loop_bounds;
        std::map<std::string, double> block_wcets;
        bool includes_cache_analysis;
        bool includes_pipeline_effects;
    };

    /**
     * Machine verifiable proof certificate
     */
    struct MachineVerifiableProof {
        std::string proof_id;
        std::string function_name;
        FormalTimingBound timing_bound;
        ProverBackend primary_prover;
        ProofStatus status;

        std::optional<Z3ProofScript> z3_proof;
        std::optional<CoqProofScript> coq_proof;
        std::optional<IsabelleProofScript> isabelle_proof;

        std::string verification_output;
        double verification_time_seconds;
        std::chrono::system_clock::time_point generation_time;

        std::vector<std::string> certified_requirements;
        DevelopmentAssuranceLevel dal_level;
        std::string certifier_signature;
    };

    /**
     * Control flow graph formal model
     */
    struct FormalCFGModel {
        struct BasicBlock {
            std::string id;
            double wcet_ns;
            double bcet_ns;
            std::vector<std::string> successors;
            std::vector<std::string> predecessors;
            bool is_entry;
            bool is_exit;
            std::optional<int> loop_bound;
            std::string loop_header_id;
        };

        std::string function_name;
        std::map<std::string, BasicBlock> blocks;
        std::string entry_block;
        std::set<std::string> exit_blocks;
        std::map<std::string, std::pair<std::string, std::string>> edges;
        std::map<std::string, int> loop_bounds;
        std::vector<std::vector<std::string>> infeasible_paths;
    };

    /**
     * Rate monitoring formal proof
     */
    struct RateMonitoringProof {
        std::string monitor_id;
        double required_rate_hz;
        double proven_min_rate_hz;
        double proven_max_jitter_ms;
        std::string rate_bound_formula;
        std::string jitter_bound_formula;
        ProofStatus status;
        std::string z3_proof_script;
        std::vector<std::string> certified_requirements;
    };

    /**
     * Certification evidence package
     */
    struct CertificationEvidencePackage {
        std::string package_id;
        std::string system_name;
        DevelopmentAssuranceLevel dal_level;
        std::chrono::system_clock::time_point generation_time;

        std::vector<MachineVerifiableProof> wcet_proofs;
        std::vector<RateMonitoringProof> rate_proofs;

        std::map<std::string, bool> requirement_coverage;
        std::vector<std::string> verified_requirements;
        std::vector<std::string> assumptions;

        std::string xml_manifest;
        std::string html_report;
        std::map<std::string, std::string> proof_artifacts;

        bool all_proofs_verified;
        std::string certification_statement;
    };

    /**
     * Configuration for proof generation
     */
    struct ProofGeneratorConfig {
        std::vector<ProverBackend> enabled_provers;
        double prover_timeout_seconds;
        bool generate_coq_proofs;
        bool generate_isabelle_proofs;
        bool generate_z3_proofs;
        bool include_cache_model;
        bool include_pipeline_model;
        bool cross_validate_proofs;
        std::string output_directory;
        std::string z3_executable_path;
        std::string coq_executable_path;
        std::string isabelle_executable_path;
        DevelopmentAssuranceLevel target_dal;
    };

public:
    static FormalWCETProofGenerator& getInstance();

    void configure(const ProofGeneratorConfig& config);

    /**
     * Generate formal WCET proof for a function
     */
    MachineVerifiableProof generateWCETProof(
        const std::string& function_name,
        const WCETAnalysisTools::CodeStructureModel& code_model,
        const FormalTimingBound& timing_bound);

    /**
     * Generate Z3 SMT proof script for WCET bound
     */
    Z3ProofScript generateZ3ProofScript(
        const std::string& function_name,
        const FormalCFGModel& cfg_model,
        double wcet_bound_ns);

    /**
     * Generate Coq proof script for WCET bound
     */
    CoqProofScript generateCoqProofScript(
        const std::string& function_name,
        const FormalCFGModel& cfg_model,
        double wcet_bound_ns);

    /**
     * Generate Isabelle/HOL proof script for WCET bound
     */
    IsabelleProofScript generateIsabelleProofScript(
        const std::string& function_name,
        const FormalCFGModel& cfg_model,
        double wcet_bound_ns);

    /**
     * Verify proof using external prover
     */
    ProofStatus verifyWithProver(
        const MachineVerifiableProof& proof,
        ProverBackend prover);

    /**
     * Generate formal proof for 40 Hz rate monitoring (PR-SIF-01)
     */
    RateMonitoringProof generate40HzRateProof(
        const std::string& monitor_id,
        double measured_wcet_ns,
        double measured_jitter_ns);

    /**
     * Build formal CFG model from code structure
     */
    FormalCFGModel buildFormalCFGModel(
        const std::string& function_name,
        const WCETAnalysisTools::CodeStructureModel& code_model);

    /**
     * Generate IPET (Implicit Path Enumeration Technique) ILP formulation
     */
    std::string generateIPETFormulation(
        const FormalCFGModel& cfg_model,
        double wcet_bound_ns);

    /**
     * Generate complete certification evidence package
     */
    CertificationEvidencePackage generateCertificationPackage(
        const std::string& system_name,
        const std::vector<std::string>& function_names);

    /**
     * Validate certification package completeness
     */
    bool validateCertificationPackage(
        const CertificationEvidencePackage& package);

    /**
     * Export certification package to directory
     */
    void exportCertificationPackage(
        const CertificationEvidencePackage& package,
        const std::string& output_directory);

    /**
     * Generate DO-178C CR-PT-05 compliance report
     */
    std::string generateCRPT05ComplianceReport(
        const CertificationEvidencePackage& package);

    /**
     * Get proof for a function
     */
    std::optional<MachineVerifiableProof> getProof(
        const std::string& function_name) const;

    /**
     * Get all generated proofs
     */
    std::vector<MachineVerifiableProof> getAllProofs() const;

    /**
     * Clear all cached proofs
     */
    void clearProofs();

private:
    FormalWCETProofGenerator();
    ~FormalWCETProofGenerator() = default;
    FormalWCETProofGenerator(const FormalWCETProofGenerator&) = delete;
    FormalWCETProofGenerator& operator=(const FormalWCETProofGenerator&) = delete;

    std::string generateZ3FlowConstraints(const FormalCFGModel& cfg_model);
    std::string generateZ3LoopConstraints(const FormalCFGModel& cfg_model);
    std::string generateZ3ObjectiveConstraint(const FormalCFGModel& cfg_model, double bound_ns);
    std::string generateZ3InfeasiblePathConstraints(const FormalCFGModel& cfg_model);

    std::string generateCoqCFGDefinition(const FormalCFGModel& cfg_model);
    std::string generateCoqWCETLemmas(const FormalCFGModel& cfg_model);
    std::string generateCoqMainTheorem(const FormalCFGModel& cfg_model, double bound_ns);
    std::string generateCoqProofTactics(const FormalCFGModel& cfg_model);

    std::string generateIsabelleTheoryHeader(const std::string& theory_name);
    std::string generateIsabelleDefinitions(const FormalCFGModel& cfg_model);
    std::string generateIsabelleTheorem(const FormalCFGModel& cfg_model, double bound_ns);
    std::string generateIsabelleProofMethod(const FormalCFGModel& cfg_model);

    std::string executeZ3(const std::string& script);
    std::string executeCoqc(const std::string& script);
    std::string executeIsabelle(const std::string& script);

    std::string generateXMLManifest(const CertificationEvidencePackage& package);
    std::string generateHTMLReport(const CertificationEvidencePackage& package);

    mutable std::mutex mutex_;
    ProofGeneratorConfig config_;
    std::map<std::string, MachineVerifiableProof> proofs_;
    std::map<std::string, RateMonitoringProof> rate_proofs_;
    std::vector<std::string> verification_log_;
};

/**
 * Factory for creating autopilot WCET proof configurations
 */
class AutopilotWCETProofFactory {
public:
    static FormalWCETProofGenerator::ProofGeneratorConfig createDALAConfig();
    static FormalWCETProofGenerator::ProofGeneratorConfig createDALBConfig();
    static FormalWCETProofGenerator::ProofGeneratorConfig createFullVerificationConfig();

    static FormalWCETProofGenerator::FormalTimingBound createFCCTimingBound();
    static FormalWCETProofGenerator::FormalTimingBound createSensorFusionTimingBound();
    static FormalWCETProofGenerator::FormalTimingBound createFEPTimingBound();
    static FormalWCETProofGenerator::FormalTimingBound createStallProtectionTimingBound();

    static std::vector<std::string> getCriticalFunctionNames();
    static std::map<std::string, double> getRequiredWCETBounds();
};

} // namespace ap
