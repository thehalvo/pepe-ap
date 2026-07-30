#pragma once

/**
 * @file formal_independence_proofs.h
 * @brief Machine Verifiable Formal Independence Proofs for Redundant FCC Channels
 *
 * This module provides integration between the Coq formal proofs
 * (specifications/coq/RedundantChannelIndependence.v) and the runtime
 * certification evidence generation system.
 *
 * The formal proofs establish four independence properties required by CR-SYS-05:
 *   1. Non-interference: Actions in channel A do not affect state in channel B
 *   2. Data isolation: No shared data paths between channels
 *   3. Fault containment: Faults in one channel cannot corrupt another
 *   4. Common cause freedom: No single root cause can fail multiple channels
 *
 * Requirements Coverage:
 *   CR-SYS-05: Common cause failure analysis for redundant systems
 *   SR-FCC-01: Dual redundant configuration
 *   SR-AFDM-02: Logical partitioning/isolation per DO-178C
 *   DR-FCC-05: Memory protection for critical flight control functions
 *
 * Certification Level: DO-178C DAL A
 */

#include "ap_types.h"
#include <string>
#include <vector>
#include <memory>
#include <chrono>
#include <map>

namespace ap {

/**
 * @brief Independence property identifiers
 */
enum class IndependenceProperty {
    NON_INTERFERENCE,       // Actions in A don't affect B
    DATA_ISOLATION,         // No shared data paths
    FAULT_CONTAINMENT,      // Faults contained within channel
    COMMON_CAUSE_FREEDOM    // No single cause fails multiple channels
};

/**
 * @brief Proof status for a formal property
 */
enum class ProofStatus {
    FULLY_VERIFIED,         // Coq proof complete with no admits
    PARTIALLY_VERIFIED,     // Proof complete but relies on admitted lemmas
    AXIOM_DEPENDENT,        // Proof relies on stated axioms
    UNVERIFIED              // No formal proof available
};

/**
 * @brief Channel pair for independence verification
 */
struct ChannelPair {
    int channel_a;
    int channel_b;

    bool operator==(const ChannelPair& other) const {
        return (channel_a == other.channel_a && channel_b == other.channel_b) ||
               (channel_a == other.channel_b && channel_b == other.channel_a);
    }
};

/**
 * @brief Formal proof artifact metadata
 */
struct FormalProofArtifact {
    std::string theorem_name;
    std::string coq_file_path;
    int line_number;
    ProofStatus status;
    std::vector<std::string> traced_requirements;
    std::vector<std::string> dependencies;      // Other theorems this depends on
    std::vector<std::string> admitted_lemmas;   // Unproven assumptions
    std::chrono::system_clock::time_point verification_timestamp;
};

/**
 * @brief Result of independence verification for a channel pair
 */
struct IndependenceVerificationResult {
    ChannelPair channels;
    IndependenceProperty property;
    bool verified;
    ProofStatus proof_status;
    std::string theorem_reference;
    std::string formal_statement;
    std::string verification_evidence;
    std::vector<std::string> assumptions;
};

/**
 * @brief Design diversity measures for common cause prevention
 */
struct DesignDiversityMeasures {
    bool different_software_implementations;
    bool different_development_teams;
    bool different_compilers;
    bool different_operating_systems;
    bool different_programming_languages;
    std::string diversity_description;
};

/**
 * @brief Physical separation measures for common cause prevention
 */
struct PhysicalSeparationMeasures {
    bool independent_power_supplies;
    bool separate_physical_locations;
    bool independent_cooling;
    bool separate_wiring_harnesses;
    bool different_hardware_components;
    std::string separation_description;
};

/**
 * @brief Memory isolation verification data
 */
struct MemoryIsolationData {
    uint64_t partition_a_base;
    uint64_t partition_a_size;
    uint64_t partition_b_base;
    uint64_t partition_b_size;
    bool regions_disjoint;
    bool mpu_configured;
    std::string mpu_configuration_reference;
};

/**
 * @brief Temporal isolation verification data
 */
struct TemporalIsolationData {
    uint32_t partition_a_time_slot_start_us;
    uint32_t partition_a_duration_us;
    uint32_t partition_b_time_slot_start_us;
    uint32_t partition_b_duration_us;
    bool slots_non_overlapping;
    std::string schedule_reference;
};

/**
 * @brief Formal Independence Proof Verifier
 *
 * Manages verification and reporting of formal independence proofs
 * for redundant FCC channels. References machine-verified Coq proofs
 * and generates certification evidence per DO-178C requirements.
 */
class FormalIndependenceProofVerifier {
public:
    FormalIndependenceProofVerifier();
    ~FormalIndependenceProofVerifier() = default;

    /**
     * @brief Initialize the verifier with channel configuration
     * @param num_channels Number of redundant channels (2 or 3)
     * @return StatusCode indicating success or failure
     */
    StatusCode initialize(int num_channels);

    /**
     * @brief Register design diversity measures for common cause analysis
     * @param channel_a First channel
     * @param channel_b Second channel
     * @param measures Design diversity measures in place
     */
    void registerDesignDiversity(int channel_a, int channel_b,
                                 const DesignDiversityMeasures& measures);

    /**
     * @brief Register physical separation measures for common cause analysis
     * @param channel_a First channel
     * @param channel_b Second channel
     * @param measures Physical separation measures in place
     */
    void registerPhysicalSeparation(int channel_a, int channel_b,
                                    const PhysicalSeparationMeasures& measures);

    /**
     * @brief Register memory isolation configuration
     * @param channel_a First channel
     * @param channel_b Second channel
     * @param isolation Memory isolation data
     */
    void registerMemoryIsolation(int channel_a, int channel_b,
                                 const MemoryIsolationData& isolation);

    /**
     * @brief Register temporal isolation configuration
     * @param channel_a First channel
     * @param channel_b Second channel
     * @param isolation Temporal isolation data
     */
    void registerTemporalIsolation(int channel_a, int channel_b,
                                   const TemporalIsolationData& isolation);

    /**
     * @brief Verify non-interference between two channels
     * @param channel_a First channel
     * @param channel_b Second channel
     * @return Verification result with proof reference
     */
    IndependenceVerificationResult verifyNonInterference(int channel_a, int channel_b) const;

    /**
     * @brief Verify data isolation between two channels
     * @param channel_a First channel
     * @param channel_b Second channel
     * @return Verification result with proof reference
     */
    IndependenceVerificationResult verifyDataIsolation(int channel_a, int channel_b) const;

    /**
     * @brief Verify fault containment for a channel
     * @param channel_id Channel to verify
     * @return Verification result with proof reference
     */
    IndependenceVerificationResult verifyFaultContainment(int channel_id) const;

    /**
     * @brief Verify common cause freedom between two channels
     * @param channel_a First channel
     * @param channel_b Second channel
     * @return Verification result with proof reference
     */
    IndependenceVerificationResult verifyCommonCauseFreedom(int channel_a, int channel_b) const;

    /**
     * @brief Verify all independence properties for all channel pairs
     * @return Vector of all verification results
     */
    std::vector<IndependenceVerificationResult> verifyAllProperties() const;

    /**
     * @brief Get formal proof artifacts for a specific property
     * @param property Independence property to query
     * @return List of formal proof artifacts
     */
    std::vector<FormalProofArtifact> getProofArtifacts(IndependenceProperty property) const;

    /**
     * @brief Generate machine verifiable proof certificate
     *
     * Generates a certificate that can be independently verified by
     * checking the Coq proofs compile and all theorems are proven.
     *
     * @return Proof certificate as structured string
     */
    std::string generateMachineVerifiableProofCertificate() const;

    /**
     * @brief Generate DO-178C certification evidence
     *
     * Generates formal certification evidence document that references
     * the machine-verified proofs and satisfies CR-SYS-05 requirements.
     *
     * @return Certification evidence document
     */
    std::string generateCertificationEvidence() const;

    /**
     * @brief Generate formal mathematical proof document
     *
     * Creates a human-readable mathematical proof document that
     * presents the formal proofs in standard mathematical notation.
     *
     * @return Mathematical proof document
     */
    std::string generateFormalMathematicalProof() const;

    /**
     * @brief Check if all proofs are complete (no admits)
     * @return true if all proofs are fully verified
     */
    bool allProofsComplete() const;

    /**
     * @brief Get list of admitted lemmas that need verification
     * @return List of admitted lemma names and descriptions
     */
    std::vector<std::string> getAdmittedLemmas() const;

    /**
     * @brief Get the Coq proof file path
     * @return Path to the Coq proof file
     */
    std::string getCoqProofFilePath() const;

    /**
     * @brief Verify that Coq proof file compiles successfully
     * @return true if Coq compilation succeeds
     */
    bool verifyCoqProofCompiles() const;

private:
    /**
     * @brief Initialize proof artifact registry
     */
    void initializeProofArtifacts();

    /**
     * @brief Build formal statement for a property
     */
    std::string buildFormalStatement(IndependenceProperty property,
                                     int channel_a, int channel_b) const;

    /**
     * @brief Get theorem name for property and channels
     */
    std::string getTheoremName(IndependenceProperty property) const;

    /**
     * @brief Generate proof obligation evidence
     */
    std::string generateProofObligation(IndependenceProperty property,
                                        int channel_a, int channel_b) const;

    // Configuration
    int num_channels_;
    bool initialized_;

    // Registered measures
    std::map<ChannelPair, DesignDiversityMeasures> diversity_measures_;
    std::map<ChannelPair, PhysicalSeparationMeasures> separation_measures_;
    std::map<ChannelPair, MemoryIsolationData> memory_isolation_;
    std::map<ChannelPair, TemporalIsolationData> temporal_isolation_;

    // Proof artifacts
    std::vector<FormalProofArtifact> proof_artifacts_;

    // Coq proof file reference
    static constexpr const char* COQ_PROOF_FILE =
        "specifications/coq/RedundantChannelIndependence.v";
};

/**
 * @brief Factory for creating formal independence verifiers
 */
class FormalIndependenceProofVerifierFactory {
public:
    /**
     * @brief Create verifier for dual redundant configuration
     */
    static std::unique_ptr<FormalIndependenceProofVerifier> createDualRedundant();

    /**
     * @brief Create verifier for triple redundant configuration
     */
    static std::unique_ptr<FormalIndependenceProofVerifier> createTripleRedundant();
};

/**
 * @brief Coq proof compilation verifier
 *
 * Verifies that Coq proof files compile successfully, providing
 * machine-verified evidence that proofs are valid.
 */
class CoqProofCompilationVerifier {
public:
    /**
     * @brief Verify Coq file compiles
     * @param coq_file_path Path to .v file
     * @return true if compilation succeeds
     */
    static bool verifyCompilation(const std::string& coq_file_path);

    /**
     * @brief Extract theorem list from Coq file
     * @param coq_file_path Path to .v file
     * @return List of theorem names
     */
    static std::vector<std::string> extractTheorems(const std::string& coq_file_path);

    /**
     * @brief Check for Admitted proofs
     * @param coq_file_path Path to .v file
     * @return List of admitted theorem names
     */
    static std::vector<std::string> findAdmittedProofs(const std::string& coq_file_path);

    /**
     * @brief Generate compilation report
     * @param coq_file_path Path to .v file
     * @return Compilation report string
     */
    static std::string generateCompilationReport(const std::string& coq_file_path);
};

} // namespace ap
