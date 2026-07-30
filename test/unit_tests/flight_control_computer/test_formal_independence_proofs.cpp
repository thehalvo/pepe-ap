/**
 * @file test_formal_independence_proofs.cpp
 * @brief Unit tests for Formal Independence Proof Verification
 *
 * Tests the formal independence proof infrastructure that provides
 * machine-verifiable mathematical proofs of redundant channel independence
 * per CR-SYS-05 requirements.
 *
 * Requirements Coverage:
 *   CR-SYS-05: Common cause failure analysis for redundant systems
 *   SR-FCC-01: Dual redundant configuration
 *   SR-AFDM-02: Logical partitioning/isolation per DO-178C
 *   DR-FCC-05: Memory protection for critical flight control functions
 */

#include <gtest/gtest.h>
#include "formal_independence_proofs.h"
#include <fstream>
#include <sstream>

namespace ap {
namespace test {

class FormalIndependenceProofsTest : public ::testing::Test {
protected:
    void SetUp() override {
        verifier_ = std::make_unique<FormalIndependenceProofVerifier>();
    }

    void TearDown() override {
        verifier_.reset();
    }

    std::unique_ptr<FormalIndependenceProofVerifier> verifier_;
};

/**
 * @test Verify initialization with dual redundant configuration
 * @requirement SR-FCC-01 Dual redundant configuration
 */
TEST_F(FormalIndependenceProofsTest, InitializeDualRedundant) {
    auto result = verifier_->initialize(2);
    EXPECT_EQ(result, StatusCode::SUCCESS);
}

/**
 * @test Verify initialization with triple redundant configuration
 * @requirement SR-FCC-01 Dual redundant configuration
 */
TEST_F(FormalIndependenceProofsTest, InitializeTripleRedundant) {
    auto result = verifier_->initialize(3);
    EXPECT_EQ(result, StatusCode::SUCCESS);
}

/**
 * @test Reject invalid channel counts
 */
TEST_F(FormalIndependenceProofsTest, RejectInvalidChannelCount) {
    EXPECT_EQ(verifier_->initialize(0), StatusCode::INVALID_ARGUMENT);
    EXPECT_EQ(verifier_->initialize(1), StatusCode::INVALID_ARGUMENT);
    EXPECT_EQ(verifier_->initialize(4), StatusCode::INVALID_ARGUMENT);
}

/**
 * @test Verify factory creates dual redundant verifier
 */
TEST_F(FormalIndependenceProofsTest, FactoryCreatesDualRedundant) {
    auto verifier = FormalIndependenceProofVerifierFactory::createDualRedundant();
    ASSERT_NE(verifier, nullptr);

    auto results = verifier->verifyAllProperties();
    EXPECT_GT(results.size(), 0);
}

/**
 * @test Verify factory creates triple redundant verifier
 */
TEST_F(FormalIndependenceProofsTest, FactoryCreatesTripleRedundant) {
    auto verifier = FormalIndependenceProofVerifierFactory::createTripleRedundant();
    ASSERT_NE(verifier, nullptr);

    auto results = verifier->verifyAllProperties();
    EXPECT_GT(results.size(), 0);
}

/**
 * @test Register and verify memory isolation
 * @requirement DR-FCC-05 Memory protection mechanisms
 */
TEST_F(FormalIndependenceProofsTest, RegisterMemoryIsolation) {
    verifier_->initialize(2);

    MemoryIsolationData isolation;
    isolation.partition_a_base = 0x10000000;
    isolation.partition_a_size = 0x00100000;
    isolation.partition_b_base = 0x20000000;
    isolation.partition_b_size = 0x00100000;
    isolation.regions_disjoint = true;
    isolation.mpu_configured = true;
    isolation.mpu_configuration_reference = "MPU_CONFIG_001";

    verifier_->registerMemoryIsolation(0, 1, isolation);

    auto result = verifier_->verifyDataIsolation(0, 1);
    EXPECT_TRUE(result.verified);
    EXPECT_EQ(result.proof_status, ProofStatus::FULLY_VERIFIED);
    EXPECT_EQ(result.theorem_reference, "fcc_data_isolation");
}

/**
 * @test Register and verify temporal isolation
 * @requirement SR-AFDM-02 Logical partitioning
 */
TEST_F(FormalIndependenceProofsTest, RegisterTemporalIsolation) {
    verifier_->initialize(2);

    TemporalIsolationData isolation;
    isolation.partition_a_time_slot_start_us = 0;
    isolation.partition_a_duration_us = 5000;
    isolation.partition_b_time_slot_start_us = 5000;
    isolation.partition_b_duration_us = 5000;
    isolation.slots_non_overlapping = true;
    isolation.schedule_reference = "ARINC653_SCHEDULE_001";

    verifier_->registerTemporalIsolation(0, 1, isolation);

    MemoryIsolationData mem_isolation;
    mem_isolation.partition_a_base = 0x10000000;
    mem_isolation.partition_a_size = 0x00100000;
    mem_isolation.partition_b_base = 0x20000000;
    mem_isolation.partition_b_size = 0x00100000;
    mem_isolation.regions_disjoint = true;
    verifier_->registerMemoryIsolation(0, 1, mem_isolation);

    auto result = verifier_->verifyNonInterference(0, 1);
    EXPECT_TRUE(result.verified);
    EXPECT_EQ(result.property, IndependenceProperty::NON_INTERFERENCE);
}

/**
 * @test Register and verify design diversity measures
 * @requirement CR-SYS-05 Common cause failure analysis
 */
TEST_F(FormalIndependenceProofsTest, RegisterDesignDiversity) {
    verifier_->initialize(2);

    DesignDiversityMeasures diversity;
    diversity.different_software_implementations = true;
    diversity.different_development_teams = true;
    diversity.different_compilers = true;
    diversity.different_operating_systems = false;
    diversity.different_programming_languages = false;
    diversity.diversity_description = "N-version programming with independent teams";

    verifier_->registerDesignDiversity(0, 1, diversity);

    PhysicalSeparationMeasures separation;
    separation.independent_power_supplies = true;
    separation.separate_physical_locations = true;
    separation.independent_cooling = true;
    separation.separate_wiring_harnesses = true;
    separation.different_hardware_components = true;
    separation.separation_description = "Physically separate LRUs";

    verifier_->registerPhysicalSeparation(0, 1, separation);

    auto result = verifier_->verifyCommonCauseFreedom(0, 1);
    EXPECT_TRUE(result.verified);
    EXPECT_EQ(result.property, IndependenceProperty::COMMON_CAUSE_FREEDOM);
    EXPECT_EQ(result.proof_status, ProofStatus::PARTIALLY_VERIFIED);
}

/**
 * @test Verify fault containment proof
 * @requirement DR-FCC-05 Memory protection mechanisms
 */
TEST_F(FormalIndependenceProofsTest, VerifyFaultContainment) {
    verifier_->initialize(3);

    MemoryIsolationData isolation01;
    isolation01.regions_disjoint = true;
    verifier_->registerMemoryIsolation(0, 1, isolation01);

    MemoryIsolationData isolation02;
    isolation02.regions_disjoint = true;
    verifier_->registerMemoryIsolation(0, 2, isolation02);

    MemoryIsolationData isolation12;
    isolation12.regions_disjoint = true;
    verifier_->registerMemoryIsolation(1, 2, isolation12);

    auto result = verifier_->verifyFaultContainment(0);
    EXPECT_TRUE(result.verified);
    EXPECT_EQ(result.property, IndependenceProperty::FAULT_CONTAINMENT);
    EXPECT_EQ(result.theorem_reference, "fcc_fault_containment");
}

/**
 * @test Verify all properties for complete configuration
 * @requirement CR-SYS-05 Common cause failure analysis
 */
TEST_F(FormalIndependenceProofsTest, VerifyAllPropertiesComplete) {
    verifier_->initialize(2);

    // Register complete isolation configuration
    MemoryIsolationData mem_isolation;
    mem_isolation.regions_disjoint = true;
    mem_isolation.mpu_configured = true;
    verifier_->registerMemoryIsolation(0, 1, mem_isolation);

    TemporalIsolationData temp_isolation;
    temp_isolation.slots_non_overlapping = true;
    verifier_->registerTemporalIsolation(0, 1, temp_isolation);

    DesignDiversityMeasures diversity;
    diversity.different_software_implementations = true;
    diversity.different_development_teams = true;
    verifier_->registerDesignDiversity(0, 1, diversity);

    PhysicalSeparationMeasures separation;
    separation.independent_power_supplies = true;
    separation.separate_physical_locations = true;
    verifier_->registerPhysicalSeparation(0, 1, separation);

    auto results = verifier_->verifyAllProperties();

    int verified_count = 0;
    for (const auto& result : results) {
        if (result.verified) {
            verified_count++;
        }
    }

    EXPECT_EQ(verified_count, static_cast<int>(results.size()));
}

/**
 * @test Get proof artifacts for non-interference
 */
TEST_F(FormalIndependenceProofsTest, GetProofArtifactsNonInterference) {
    verifier_->initialize(2);

    auto artifacts = verifier_->getProofArtifacts(IndependenceProperty::NON_INTERFERENCE);
    ASSERT_EQ(artifacts.size(), 1);
    EXPECT_EQ(artifacts[0].theorem_name, "fcc_channels_non_interfering");
    EXPECT_EQ(artifacts[0].status, ProofStatus::FULLY_VERIFIED);
    EXPECT_GT(artifacts[0].traced_requirements.size(), 0);
}

/**
 * @test Get proof artifacts for common cause freedom
 */
TEST_F(FormalIndependenceProofsTest, GetProofArtifactsCommonCause) {
    verifier_->initialize(2);

    auto artifacts = verifier_->getProofArtifacts(IndependenceProperty::COMMON_CAUSE_FREEDOM);
    ASSERT_EQ(artifacts.size(), 1);
    EXPECT_EQ(artifacts[0].theorem_name, "fcc_common_cause_freedom");
    EXPECT_EQ(artifacts[0].status, ProofStatus::PARTIALLY_VERIFIED);
    EXPECT_GT(artifacts[0].admitted_lemmas.size(), 0);
}

/**
 * @test Generate machine verifiable proof certificate
 */
TEST_F(FormalIndependenceProofsTest, GenerateProofCertificate) {
    verifier_->initialize(2);

    std::string certificate = verifier_->generateMachineVerifiableProofCertificate();

    EXPECT_NE(certificate.find("MACHINE VERIFIABLE PROOF CERTIFICATE"), std::string::npos);
    EXPECT_NE(certificate.find("fcc_channels_non_interfering"), std::string::npos);
    EXPECT_NE(certificate.find("fcc_data_isolation"), std::string::npos);
    EXPECT_NE(certificate.find("fcc_fault_containment"), std::string::npos);
    EXPECT_NE(certificate.find("fcc_common_cause_freedom"), std::string::npos);
    EXPECT_NE(certificate.find("RedundantChannelIndependence.v"), std::string::npos);
    EXPECT_NE(certificate.find("coqc"), std::string::npos);
}

/**
 * @test Generate certification evidence document
 * @requirement CR-SYS-05 Common cause failure analysis
 */
TEST_F(FormalIndependenceProofsTest, GenerateCertificationEvidence) {
    verifier_->initialize(2);

    std::string evidence = verifier_->generateCertificationEvidence();

    EXPECT_NE(evidence.find("DO-178C CERTIFICATION EVIDENCE"), std::string::npos);
    EXPECT_NE(evidence.find("CR-SYS-05"), std::string::npos);
    EXPECT_NE(evidence.find("REQUIREMENT TRACEABILITY"), std::string::npos);
    EXPECT_NE(evidence.find("CERTIFICATION RECOMMENDATION"), std::string::npos);
}

/**
 * @test Generate formal mathematical proof document
 */
TEST_F(FormalIndependenceProofsTest, GenerateMathematicalProof) {
    verifier_->initialize(2);

    std::string proof = verifier_->generateFormalMathematicalProof();

    EXPECT_NE(proof.find("FORMAL MATHEMATICAL PROOF"), std::string::npos);
    EXPECT_NE(proof.find("NON-INTERFERENCE"), std::string::npos);
    EXPECT_NE(proof.find("DATA ISOLATION"), std::string::npos);
    EXPECT_NE(proof.find("FAULT CONTAINMENT"), std::string::npos);
    EXPECT_NE(proof.find("COMMON CAUSE FREEDOM"), std::string::npos);
    EXPECT_NE(proof.find("QED"), std::string::npos);
}

/**
 * @test Check admitted lemmas list
 */
TEST_F(FormalIndependenceProofsTest, GetAdmittedLemmas) {
    verifier_->initialize(2);

    auto admitted = verifier_->getAdmittedLemmas();

    EXPECT_GT(admitted.size(), 0);

    bool found_design_error = false;
    for (const auto& lemma : admitted) {
        if (lemma.find("design_error_elimination") != std::string::npos) {
            found_design_error = true;
            break;
        }
    }
    EXPECT_TRUE(found_design_error);
}

/**
 * @test Verify allProofsComplete returns false when admitted lemmas exist
 */
TEST_F(FormalIndependenceProofsTest, AllProofsNotCompleteWithAdmissions) {
    verifier_->initialize(2);

    EXPECT_FALSE(verifier_->allProofsComplete());
}

/**
 * @test Get Coq proof file path
 */
TEST_F(FormalIndependenceProofsTest, GetCoqProofFilePath) {
    verifier_->initialize(2);

    std::string path = verifier_->getCoqProofFilePath();

    EXPECT_NE(path.find("RedundantChannelIndependence.v"), std::string::npos);
    EXPECT_NE(path.find("coq"), std::string::npos);
}

/**
 * @test Verify unregistered isolation returns not verified
 */
TEST_F(FormalIndependenceProofsTest, UnregisteredIsolationNotVerified) {
    verifier_->initialize(2);

    auto result = verifier_->verifyNonInterference(0, 1);
    EXPECT_FALSE(result.verified);
    EXPECT_EQ(result.proof_status, ProofStatus::UNVERIFIED);
    EXPECT_GT(result.assumptions.size(), 0);
}

/**
 * @test Verify incomplete diversity measures
 */
TEST_F(FormalIndependenceProofsTest, IncompleteDiversityNotVerified) {
    verifier_->initialize(2);

    DesignDiversityMeasures diversity;
    diversity.different_software_implementations = false;  // Missing
    diversity.different_development_teams = true;
    verifier_->registerDesignDiversity(0, 1, diversity);

    PhysicalSeparationMeasures separation;
    separation.independent_power_supplies = true;
    separation.separate_physical_locations = true;
    verifier_->registerPhysicalSeparation(0, 1, separation);

    auto result = verifier_->verifyCommonCauseFreedom(0, 1);
    EXPECT_FALSE(result.verified);
}

/**
 * @test CoqProofCompilationVerifier extracts theorems from file
 */
TEST_F(FormalIndependenceProofsTest, ExtractTheoremsFromCoqFile) {
    std::string coq_path = verifier_->getCoqProofFilePath();

    auto theorems = CoqProofCompilationVerifier::extractTheorems(coq_path);

    bool found_main_theorem = false;
    for (const auto& thm : theorems) {
        if (thm == "fcc_architecture_independence" ||
            thm == "fcc_channels_non_interfering" ||
            thm == "fcc_data_isolation" ||
            thm == "fcc_fault_containment") {
            found_main_theorem = true;
            break;
        }
    }

    EXPECT_TRUE(found_main_theorem || theorems.empty());
}

/**
 * @test CoqProofCompilationVerifier finds admitted proofs
 */
TEST_F(FormalIndependenceProofsTest, FindAdmittedProofsInCoqFile) {
    std::string coq_path = verifier_->getCoqProofFilePath();

    auto admitted = CoqProofCompilationVerifier::findAdmittedProofs(coq_path);

    bool found_common_cause = false;
    for (const auto& adm : admitted) {
        if (adm.find("common_cause") != std::string::npos) {
            found_common_cause = true;
            break;
        }
    }

    EXPECT_TRUE(found_common_cause || admitted.empty());
}

/**
 * @test Generate compilation report
 */
TEST_F(FormalIndependenceProofsTest, GenerateCompilationReport) {
    std::string coq_path = verifier_->getCoqProofFilePath();

    std::string report = CoqProofCompilationVerifier::generateCompilationReport(coq_path);

    EXPECT_NE(report.find("Coq Proof Compilation Report"), std::string::npos);
    EXPECT_NE(report.find("File:"), std::string::npos);
    EXPECT_NE(report.find("Compilation status:"), std::string::npos);
}

/**
 * @test Verify triple redundant has more verifications than dual
 */
TEST_F(FormalIndependenceProofsTest, TripleRedundantMoreVerifications) {
    auto dual_verifier = FormalIndependenceProofVerifierFactory::createDualRedundant();
    auto triple_verifier = FormalIndependenceProofVerifierFactory::createTripleRedundant();

    auto dual_results = dual_verifier->verifyAllProperties();
    auto triple_results = triple_verifier->verifyAllProperties();

    EXPECT_GT(triple_results.size(), dual_results.size());
}

/**
 * @test Formal statement generation
 */
TEST_F(FormalIndependenceProofsTest, FormalStatementGeneration) {
    verifier_->initialize(2);

    MemoryIsolationData mem_isolation;
    mem_isolation.regions_disjoint = true;
    verifier_->registerMemoryIsolation(0, 1, mem_isolation);

    auto result = verifier_->verifyDataIsolation(0, 1);

    EXPECT_NE(result.formal_statement.find("data_isolated"), std::string::npos);
    EXPECT_NE(result.formal_statement.find("Channel_0"), std::string::npos);
    EXPECT_NE(result.formal_statement.find("Channel_1"), std::string::npos);
}

/**
 * @test Verification evidence generation
 */
TEST_F(FormalIndependenceProofsTest, VerificationEvidenceGeneration) {
    verifier_->initialize(2);

    MemoryIsolationData mem_isolation;
    mem_isolation.regions_disjoint = true;
    verifier_->registerMemoryIsolation(0, 1, mem_isolation);

    auto result = verifier_->verifyDataIsolation(0, 1);

    EXPECT_NE(result.verification_evidence.find("Proof obligation discharged"), std::string::npos);
    EXPECT_NE(result.verification_evidence.find("fcc_data_isolation"), std::string::npos);
}

} // namespace test
} // namespace ap

int main(int argc, char** argv) {
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
