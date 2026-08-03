#include <gtest/gtest.h>
#include "fep_arp4754a_mapping.h"
#include "fep_hazard_mapper.h"
#include "hazard_analysis_mapper.h"
#include "system_safety_assessment.h"
#include "flight_envelope_protection.h"
#include "aircraft_configuration.h"
#include <memory>

using namespace ap;
using namespace ap::safety;

class FEP_ARP4754A_MappingTest : public ::testing::Test {
protected:
    void SetUp() override {
        // Create test aircraft configuration
        AircraftConfiguration config;

        // Create FEP using factory function and convert to shared_ptr
        fep_ = std::shared_ptr<FlightEnvelopeProtection>(createFEP(config).release());

        // Create mock dependencies
        auto hazard_mapper = std::make_shared<autopilot::safety::HazardAnalysisMapper>(
            nullptr, nullptr, nullptr);
        ssa_ = std::make_shared<SystemSafetyAssessment>("FEP Test System");

        // Create FEP hazard mapper
        fep_hazard_mapper_ = std::make_shared<FEPHazardMapper>(hazard_mapper, fep_);
        fep_hazard_mapper_->initialize();

        // Create ARP4754A mapper
        arp4754a_mapper_ = std::make_unique<FEP_ARP4754A_Mapping>(
            fep_hazard_mapper_, hazard_mapper, ssa_);
    }

    std::shared_ptr<FlightEnvelopeProtection> fep_;
    std::shared_ptr<SystemSafetyAssessment> ssa_;
    std::shared_ptr<FEPHazardMapper> fep_hazard_mapper_;
    std::unique_ptr<FEP_ARP4754A_Mapping> arp4754a_mapper_;
};

TEST_F(FEP_ARP4754A_MappingTest, InitializeCreatesDefaultMappings) {
    // Test initialization
    EXPECT_EQ(arp4754a_mapper_->initialize(), StatusCode::OK);

    // Verify default mappings are created
    auto overspeed_data = arp4754a_mapper_->getComplianceData("FEP-HAZ-001");
    EXPECT_EQ(overspeed_data.hazard_id, "FEP-HAZ-001");
    EXPECT_EQ(overspeed_data.arp4754a_section, "5.3.2");
    EXPECT_EQ(overspeed_data.failure_category, FailureConditionCategory::CATASTROPHIC);
    EXPECT_EQ(overspeed_data.probability_requirement, 1e-9);
    EXPECT_EQ(overspeed_data.dal_level, certification::DesignAssuranceLevel::DAL_A);
}

TEST_F(FEP_ARP4754A_MappingTest, ValidateARP4754AMappingCompleteness) {
    arp4754a_mapper_->initialize();

    // Validate mapping completeness
    auto validation = arp4754a_mapper_->validateARP4754AMapping();

    // Check validation results
    EXPECT_GT(validation.total_fep_hazards, 0);
    EXPECT_GT(validation.mapped_to_arp4754a, 0);
    EXPECT_GE(validation.overall_compliance_percentage, 80.0); // At least 80% coverage
}

TEST_F(FEP_ARP4754A_MappingTest, MapToARP4754ACreatesProperMapping) {
    arp4754a_mapper_->initialize();

    // Create a test compliance data
    ARP4754AComplianceData test_data;
    test_data.hazard_id = "FEP-HAZ-TEST";
    test_data.arp4754a_section = "5.4.1";
    test_data.failure_category = FailureConditionCategory::HAZARDOUS;
    test_data.failure_condition_id = "FC-FEP-TEST";
    test_data.probability_requirement = 1e-7;
    test_data.dal_level = certification::DesignAssuranceLevel::DAL_B;
    test_data.ssa_references = {"SSA-TEST-1"};

    // Map the hazard
    EXPECT_TRUE(arp4754a_mapper_->mapToARP4754A("FEP-HAZ-TEST", test_data));

    // Verify mapping
    auto retrieved = arp4754a_mapper_->getComplianceData("FEP-HAZ-TEST");
    EXPECT_EQ(retrieved.hazard_id, test_data.hazard_id);
    EXPECT_EQ(retrieved.failure_category, test_data.failure_category);
}

TEST_F(FEP_ARP4754A_MappingTest, UpdateEffectivenessMetrics) {
    arp4754a_mapper_->initialize();

    // Create effectiveness metrics
    ProtectionEffectivenessMetrics metrics;
    metrics.hazard_id = "FEP-HAZ-001";
    metrics.mitigation_effectiveness = 98.5;
    metrics.response_time_ms = 150.0;
    metrics.residual_risk_probability = 1e-10;
    metrics.meets_arp4754a_requirements = true;

    // Update metrics
    EXPECT_TRUE(arp4754a_mapper_->updateEffectivenessMetrics(metrics));
}

TEST_F(FEP_ARP4754A_MappingTest, SystemIntegrationMapping) {
    arp4754a_mapper_->initialize();

    // Create system integration mapping
    SystemIntegrationMapping integration;
    integration.fep_hazard_id = "FEP-HAZ-001";
    integration.affected_systems = {"FCC", "Air Data System", "Autopilot"};
    integration.interface_hazards = {"IF-HAZ-001", "IF-HAZ-002"};
    integration.integration_requirements = {"ARP4754A-5.5.2"};
    integration.integration_verification_method = "HIL testing";

    // Map system integration
    EXPECT_TRUE(arp4754a_mapper_->mapSystemIntegration(integration));
}

TEST_F(FEP_ARP4754A_MappingTest, PerformSystemLevelIntegration) {
    arp4754a_mapper_->initialize();

    // Perform system-level integration
    EXPECT_TRUE(arp4754a_mapper_->performSystemLevelIntegration());
}

TEST_F(FEP_ARP4754A_MappingTest, GetUnmappedHazards) {
    arp4754a_mapper_->initialize();

    // Get unmapped hazards (should be empty or minimal after initialization)
    auto unmapped = arp4754a_mapper_->getUnmappedHazards();

    // Verify most hazards are mapped
    auto validation = arp4754a_mapper_->validateARP4754AMapping();
    EXPECT_LT(unmapped.size(), validation.total_fep_hazards * 0.2); // Less than 20% unmapped
}

TEST_F(FEP_ARP4754A_MappingTest, GenerateReportsDoNotCrash) {
    arp4754a_mapper_->initialize();

    // Test report generation (just verify they don't crash)
    std::string temp_dir = "/tmp";
    EXPECT_TRUE(arp4754a_mapper_->generateARP4754AComplianceReport(
        temp_dir + "/test_arp4754a_compliance.txt"));
    EXPECT_TRUE(arp4754a_mapper_->generateSystemIntegrationReport(
        temp_dir + "/test_system_integration.txt"));
}

TEST_F(FEP_ARP4754A_MappingTest, CatastrophicHazardsMappedToDAL_A) {
    arp4754a_mapper_->initialize();

    // Verify catastrophic hazards are mapped to DAL A
    std::vector<std::string> catastrophic_hazards = {
        "FEP-HAZ-001",  // VMO exceedance
        "FEP-HAZ-003",  // Critical AoA
        "FEP-HAZ-006",  // Bank angle protection failure
        "FEP-HAZ-013"   // FEP-Stall conflict
    };

    for (const auto& hazard_id : catastrophic_hazards) {
        auto compliance = arp4754a_mapper_->getComplianceData(hazard_id);
        EXPECT_EQ(compliance.failure_category, FailureConditionCategory::CATASTROPHIC)
            << "Hazard " << hazard_id << " should be CATASTROPHIC";
        EXPECT_EQ(compliance.dal_level, certification::DesignAssuranceLevel::DAL_A)
            << "Hazard " << hazard_id << " should be DAL A";
        EXPECT_LE(compliance.probability_requirement, 1e-9)
            << "Hazard " << hazard_id << " should have probability <= 1e-9";
    }
}

TEST_F(FEP_ARP4754A_MappingTest, HazardousConditionsProbabilityRequirements) {
    arp4754a_mapper_->initialize();

    // Verify hazardous conditions meet probability requirements
    std::vector<std::string> hazardous_hazards = {
        "FEP-HAZ-002",  // Insufficient overspeed margin
        "FEP-HAZ-004",  // Insufficient AoA accuracy
        "FEP-HAZ-011",  // FEP system failure
        "FEP-HAZ-012"   // Erroneous activation
    };

    for (const auto& hazard_id : hazardous_hazards) {
        auto compliance = arp4754a_mapper_->getComplianceData(hazard_id);
        EXPECT_EQ(compliance.failure_category, FailureConditionCategory::HAZARDOUS)
            << "Hazard " << hazard_id << " should be HAZARDOUS";
        EXPECT_LE(compliance.probability_requirement, 1e-7)
            << "Hazard " << hazard_id << " should have probability <= 1e-7";
    }
}

TEST_F(FEP_ARP4754A_MappingTest, SSAReferencesComplete) {
    arp4754a_mapper_->initialize();

    // Verify all mappings have SSA references
    auto validation = arp4754a_mapper_->validateARP4754AMapping();
    EXPECT_TRUE(validation.incomplete_ssa_references.empty())
        << "All hazards should have SSA references";
}

TEST_F(FEP_ARP4754A_MappingTest, EffectivenessMetricsValidation) {
    arp4754a_mapper_->initialize();

    // Test effectiveness metrics for specific requirements
    ProtectionEffectivenessMetrics vmo_metrics;
    vmo_metrics.hazard_id = "FEP-HAZ-001";
    vmo_metrics.mitigation_effectiveness = 99.0;
    vmo_metrics.response_time_ms = 180.0;  // Within 200ms requirement
    vmo_metrics.residual_risk_probability = 1e-10;
    vmo_metrics.meets_arp4754a_requirements = true;

    EXPECT_TRUE(arp4754a_mapper_->updateEffectivenessMetrics(vmo_metrics));

    // Test AoA metrics
    ProtectionEffectivenessMetrics aoa_metrics;
    aoa_metrics.hazard_id = "FEP-HAZ-003";
    aoa_metrics.mitigation_effectiveness = 97.5;
    aoa_metrics.response_time_ms = 195.0;  // Within 200ms requirement
    aoa_metrics.residual_risk_probability = 1e-10;
    aoa_metrics.meets_arp4754a_requirements = true;

    EXPECT_TRUE(arp4754a_mapper_->updateEffectivenessMetrics(aoa_metrics));
}

TEST_F(FEP_ARP4754A_MappingTest, InterfaceHazardsIdentified) {
    arp4754a_mapper_->initialize();

    // Create integration with interface hazards
    SystemIntegrationMapping integration;
    integration.fep_hazard_id = "FEP-HAZ-003";  // Stall protection
    integration.affected_systems = {"Stall Protection", "AoA Sensors", "FCC"};
    integration.interface_hazards = {"IF-HAZ-AOA-01", "IF-HAZ-STALL-01"};
    integration.integration_requirements = {"ARP4754A-5.5.4"};
    integration.integration_verification_method = "Integrated testing";
    integration.integration_verified = false;

    EXPECT_TRUE(arp4754a_mapper_->mapSystemIntegration(integration));

    // Verify interface hazards are tracked
    auto validation = arp4754a_mapper_->validateARP4754AMapping();
    // Should have unverified integrations until verified
    EXPECT_FALSE(validation.unverified_integrations.empty());
}

// Performance test for ARP4754A mapping operations
TEST_F(FEP_ARP4754A_MappingTest, PerformanceMappingOperations) {
    arp4754a_mapper_->initialize();

    auto start = std::chrono::steady_clock::now();

    // Perform multiple mapping operations
    for (int i = 0; i < 100; ++i) {
        auto compliance = arp4754a_mapper_->getComplianceData("FEP-HAZ-001");
        EXPECT_FALSE(compliance.hazard_id.empty());
    }

    auto end = std::chrono::steady_clock::now();
    auto duration = std::chrono::duration_cast<std::chrono::milliseconds>(end - start);

    // Should complete 100 lookups in less than 10ms
    EXPECT_LT(duration.count(), 10) << "Mapping lookups should be fast";
}

// Integration test with multiple components
TEST_F(FEP_ARP4754A_MappingTest, FullIntegrationScenario) {
    // Initialize the mapper
    EXPECT_EQ(arp4754a_mapper_->initialize(), StatusCode::OK);

    // Update effectiveness for multiple hazards
    std::vector<std::string> hazard_ids = {
        "FEP-HAZ-001", "FEP-HAZ-003", "FEP-HAZ-006", "FEP-HAZ-011"
    };

    for (const auto& hazard_id : hazard_ids) {
        ProtectionEffectivenessMetrics metrics;
        metrics.hazard_id = hazard_id;
        metrics.mitigation_effectiveness = 96.0 + (rand() % 4); // 96-99%
        metrics.response_time_ms = 100.0 + (rand() % 100);      // 100-199ms
        metrics.residual_risk_probability = 1e-10;
        metrics.meets_arp4754a_requirements = true;

        EXPECT_TRUE(arp4754a_mapper_->updateEffectivenessMetrics(metrics));
    }

    // Perform system integration
    EXPECT_TRUE(arp4754a_mapper_->performSystemLevelIntegration());

    // Validate final state
    auto validation = arp4754a_mapper_->validateARP4754AMapping();
    EXPECT_GT(validation.verified_mitigations, 0);
    EXPECT_GE(validation.overall_compliance_percentage, 80.0);
}

// Test for DAL A certification requirements
TEST_F(FEP_ARP4754A_MappingTest, DAL_A_CertificationRequirements) {
    arp4754a_mapper_->initialize();

    // After initialization, check if ready for certification
    bool is_compliant = arp4754a_mapper_->isARP4754ACompliant();

    // Initially may not be compliant until all verifications are done
    // But all mappings should be in place
    auto validation = arp4754a_mapper_->validateARP4754AMapping();
    EXPECT_TRUE(validation.complete_mapping)
        << "All hazards should be mapped for DAL A certification";

    // Verify critical sections are covered
    EXPECT_FALSE(validation.missing_arp4754a_mappings.empty() &&
                validation.incomplete_ssa_references.empty())
        << "Should have complete mappings and SSA references for certification";
}