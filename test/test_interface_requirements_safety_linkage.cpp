#include <gtest/gtest.h>
#include "interface_requirements_safety_linkage.h"
#include "system_safety_assessment.h"
#include "interface_requirement_documentation.h"
#include "arp4754a_ssa_integration.h"
#include <memory>

namespace ap {
namespace safety {
namespace test {

class InterfaceRequirementsSafetyLinkageTest : public ::testing::Test {
protected:
    void SetUp() override {
        ssa_ = std::make_shared<SystemSafetyAssessment>("Autopilot System");

        FunctionalHazard fha_loss_control;
        fha_loss_control.function_id = "FHA-001";
        fha_loss_control.function_description = "Flight Control";
        fha_loss_control.hazard_description = "Loss of aircraft control";
        fha_loss_control.severity = FailureConditionCategory::CATASTROPHIC;
        ssa_->addFunctionalHazard(fha_loss_control);

        FunctionalHazard fha_stall;
        fha_stall.function_id = "FHA-002";
        fha_stall.function_description = "Stall Protection";
        fha_stall.hazard_description = "Unrecoverable stall";
        fha_stall.severity = FailureConditionCategory::CATASTROPHIC;
        ssa_->addFunctionalHazard(fha_stall);

        FailureCondition fc_sensor;
        fc_sensor.id = "FC-001";
        fc_sensor.description = "Loss of sensor data";
        fc_sensor.category = FailureConditionCategory::HAZARDOUS;
        fc_sensor.probability_target = 1e-7;
        fc_sensor.dal = certification::DesignAssuranceLevel::B;
        ssa_->addFailureCondition(fc_sensor);

        ssa_integration_ = std::make_shared<ARP4754ASSAIntegration>(ssa_);

        interface_docs_ = std::make_shared<certification::InterfaceRequirementDocumentation>(
            ssa_, ssa_integration_);

        addTestInterfaces();

        linkage_ = std::make_unique<InterfaceRequirementsSafetyLinkage>(ssa_, interface_docs_);
        linkage_->setProjectName("Test Autopilot");
        linkage_->setDocumentVersion("1.0.0-TEST");
    }

    void addTestInterfaces() {
        certification::EnhancedInterfaceRequirement fcc_sensor;
        fcc_sensor.base_requirement = {
            "IR-FCC-01",
            "FCC-A",
            "SENSOR-IF",
            "Data Interface",
            "FCC shall receive validated sensor data at 50Hz minimum",
            "Interface testing",
            false,
            "",
            FailureConditionCategory::HAZARDOUS
        };
        fcc_sensor.specification = {
            "SPEC-001",
            "IR-FCC-01",
            certification::InterfaceType::DATA,
            certification::DataProtocol::ARINC429,
            100000,
            20,
            1e-9,
            {}, {}, {}, {}, {}, {}, {},
            {"ARINC 429", "DO-178C"}
        };
        fcc_sensor.criticality = certification::InterfaceCriticality::SAFETY_CRITICAL;
        fcc_sensor.interface_dal = certification::DesignAssuranceLevel::A;
        interface_docs_->defineInterfaceRequirement(fcc_sensor);

        certification::EnhancedInterfaceRequirement fcc_actuator;
        fcc_actuator.base_requirement = {
            "IR-FCC-02",
            "FCC-A",
            "ACTUATOR",
            "Control Interface",
            "FCC shall transmit actuator commands via dual redundant paths",
            "Interface testing",
            false,
            "",
            FailureConditionCategory::CATASTROPHIC
        };
        fcc_actuator.specification = {
            "SPEC-002",
            "IR-FCC-02",
            certification::InterfaceType::CONTROL,
            certification::DataProtocol::ARINC429,
            100000,
            10,
            1e-10,
            {}, {}, {}, {}, {}, {}, {},
            {"ARINC 429"}
        };
        fcc_actuator.criticality = certification::InterfaceCriticality::SAFETY_CRITICAL;
        fcc_actuator.interface_dal = certification::DesignAssuranceLevel::A;
        interface_docs_->defineInterfaceRequirement(fcc_actuator);

        certification::EnhancedInterfaceRequirement display_if;
        display_if.base_requirement = {
            "IR-DISPLAY-01",
            "FCC-A",
            "PFD",
            "Data Interface",
            "FCC shall provide status to display at 10Hz",
            "Interface testing",
            false,
            "",
            FailureConditionCategory::MAJOR
        };
        display_if.specification = {
            "SPEC-003",
            "IR-DISPLAY-01",
            certification::InterfaceType::DATA,
            certification::DataProtocol::ARINC429,
            50000,
            100,
            1e-8,
            {}, {}, {}, {}, {}, {}, {},
            {}
        };
        display_if.criticality = certification::InterfaceCriticality::OPERATIONAL;
        display_if.interface_dal = certification::DesignAssuranceLevel::C;
        interface_docs_->defineInterfaceRequirement(display_if);
    }

    std::shared_ptr<SystemSafetyAssessment> ssa_;
    std::shared_ptr<ARP4754ASSAIntegration> ssa_integration_;
    std::shared_ptr<certification::InterfaceRequirementDocumentation> interface_docs_;
    std::unique_ptr<InterfaceRequirementsSafetyLinkage> linkage_;
};

TEST_F(InterfaceRequirementsSafetyLinkageTest, SafetyObjectiveDefinition) {
    SystemSafetyObjective objective;
    objective.objective_id = "SO-TEST-001";
    objective.objective_title = "Test Safety Objective";
    objective.objective_description = "Test objective for unit testing";
    objective.type = SafetyObjectiveType::CATASTROPHIC_PREVENTION;
    objective.source = SafetyObjectiveSource::FHA;
    objective.associated_hazard_severity = FailureConditionCategory::CATASTROPHIC;
    objective.probability_target = 1e-9;
    objective.required_dal = certification::DesignAssuranceLevel::A;
    objective.verified = false;

    linkage_->defineSafetyObjective(objective);

    auto retrieved = linkage_->getSafetyObjective("SO-TEST-001");
    ASSERT_TRUE(retrieved.has_value());
    EXPECT_EQ(retrieved->objective_title, "Test Safety Objective");
    EXPECT_EQ(retrieved->type, SafetyObjectiveType::CATASTROPHIC_PREVENTION);
    EXPECT_EQ(retrieved->required_dal, certification::DesignAssuranceLevel::A);
}

TEST_F(InterfaceRequirementsSafetyLinkageTest, SafetyObjectiveNotFound) {
    auto retrieved = linkage_->getSafetyObjective("NONEXISTENT");
    EXPECT_FALSE(retrieved.has_value());
}

TEST_F(InterfaceRequirementsSafetyLinkageTest, SafetyObjectivesByType) {
    SystemSafetyObjective cat_obj;
    cat_obj.objective_id = "SO-CAT-001";
    cat_obj.objective_title = "Catastrophic Prevention";
    cat_obj.type = SafetyObjectiveType::CATASTROPHIC_PREVENTION;
    cat_obj.required_dal = certification::DesignAssuranceLevel::A;
    linkage_->defineSafetyObjective(cat_obj);

    SystemSafetyObjective haz_obj;
    haz_obj.objective_id = "SO-HAZ-001";
    haz_obj.objective_title = "Hazardous Mitigation";
    haz_obj.type = SafetyObjectiveType::HAZARDOUS_MITIGATION;
    haz_obj.required_dal = certification::DesignAssuranceLevel::B;
    linkage_->defineSafetyObjective(haz_obj);

    auto catastrophic = linkage_->getSafetyObjectivesByType(SafetyObjectiveType::CATASTROPHIC_PREVENTION);
    EXPECT_EQ(catastrophic.size(), 1u);
    EXPECT_EQ(catastrophic[0].objective_id, "SO-CAT-001");

    auto hazardous = linkage_->getSafetyObjectivesByType(SafetyObjectiveType::HAZARDOUS_MITIGATION);
    EXPECT_EQ(hazardous.size(), 1u);
    EXPECT_EQ(hazardous[0].objective_id, "SO-HAZ-001");
}

TEST_F(InterfaceRequirementsSafetyLinkageTest, InterfaceSafetyLinkageCreation) {
    SystemSafetyObjective objective;
    objective.objective_id = "SO-TEST-001";
    objective.objective_title = "Test Objective";
    objective.type = SafetyObjectiveType::CATASTROPHIC_PREVENTION;
    objective.required_dal = certification::DesignAssuranceLevel::A;
    linkage_->defineSafetyObjective(objective);

    InterfaceSafetyLinkage link;
    link.linkage_id = "ISL-TEST-001";
    link.interface_requirement_id = "IR-FCC-01";
    link.safety_objective_id = "SO-TEST-001";
    link.interface_role = InterfaceSafetyRole::PRIMARY_PROTECTION;
    link.role_justification = "Primary sensor data path for flight control";
    link.contribution_description = "Provides validated sensor data";
    link.contribution_factor = 0.7;
    link.allocated_dal = certification::DesignAssuranceLevel::A;
    link.dal_rationale = "DAL A required for primary flight control";
    link.is_critical_path = true;
    link.requires_monitoring = true;
    link.created = std::chrono::system_clock::now();
    link.created_by = "Test";

    linkage_->createInterfaceSafetyLinkage(link);

    auto retrieved = linkage_->getLinkagesForInterface("IR-FCC-01");
    ASSERT_EQ(retrieved.size(), 1u);
    EXPECT_EQ(retrieved[0].safety_objective_id, "SO-TEST-001");
    EXPECT_EQ(retrieved[0].interface_role, InterfaceSafetyRole::PRIMARY_PROTECTION);
    EXPECT_DOUBLE_EQ(retrieved[0].contribution_factor, 0.7);
}

TEST_F(InterfaceRequirementsSafetyLinkageTest, LinkagesForObjective) {
    SystemSafetyObjective objective;
    objective.objective_id = "SO-TEST-001";
    objective.type = SafetyObjectiveType::CATASTROPHIC_PREVENTION;
    objective.required_dal = certification::DesignAssuranceLevel::A;
    linkage_->defineSafetyObjective(objective);

    InterfaceSafetyLinkage link1;
    link1.linkage_id = "ISL-TEST-001";
    link1.interface_requirement_id = "IR-FCC-01";
    link1.safety_objective_id = "SO-TEST-001";
    link1.interface_role = InterfaceSafetyRole::PRIMARY_PROTECTION;
    link1.contribution_factor = 0.6;
    link1.allocated_dal = certification::DesignAssuranceLevel::A;
    linkage_->createInterfaceSafetyLinkage(link1);

    InterfaceSafetyLinkage link2;
    link2.linkage_id = "ISL-TEST-002";
    link2.interface_requirement_id = "IR-FCC-02";
    link2.safety_objective_id = "SO-TEST-001";
    link2.interface_role = InterfaceSafetyRole::BACKUP_PROTECTION;
    link2.contribution_factor = 0.4;
    link2.allocated_dal = certification::DesignAssuranceLevel::A;
    linkage_->createInterfaceSafetyLinkage(link2);

    auto linkages = linkage_->getLinkagesForObjective("SO-TEST-001");
    EXPECT_EQ(linkages.size(), 2u);
}

TEST_F(InterfaceRequirementsSafetyLinkageTest, SafetyAllocationMapping) {
    SystemSafetyObjective objective;
    objective.objective_id = "SO-TEST-001";
    objective.type = SafetyObjectiveType::CATASTROPHIC_PREVENTION;
    objective.required_dal = certification::DesignAssuranceLevel::A;
    linkage_->defineSafetyObjective(objective);

    SafetyAllocationMapping mapping;
    mapping.allocation_id = "SAM-001";
    mapping.safety_objective_id = "SO-TEST-001";

    SafetyAllocationMapping::InterfaceAllocation alloc1;
    alloc1.interface_id = "IR-FCC-01";
    alloc1.allocation_percentage = 0.6;
    alloc1.allocation_rationale = "Primary protection path";
    alloc1.is_redundant_path = false;
    mapping.interface_allocations.push_back(alloc1);

    SafetyAllocationMapping::InterfaceAllocation alloc2;
    alloc2.interface_id = "IR-FCC-02";
    alloc2.allocation_percentage = 0.4;
    alloc2.allocation_rationale = "Backup protection path";
    alloc2.is_redundant_path = true;
    mapping.interface_allocations.push_back(alloc2);

    mapping.total_allocation = 1.0;
    mapping.allocation_complete = true;

    linkage_->defineSafetyAllocationMapping(mapping);

    EXPECT_TRUE(linkage_->validateAllocationCompleteness("SO-TEST-001"));

    auto retrieved = linkage_->getAllocationMapping("SO-TEST-001");
    ASSERT_TRUE(retrieved.has_value());
    EXPECT_EQ(retrieved->interface_allocations.size(), 2u);
    EXPECT_DOUBLE_EQ(retrieved->total_allocation, 1.0);
}

TEST_F(InterfaceRequirementsSafetyLinkageTest, IncompleteAllocation) {
    SystemSafetyObjective objective;
    objective.objective_id = "SO-TEST-001";
    objective.type = SafetyObjectiveType::CATASTROPHIC_PREVENTION;
    objective.required_dal = certification::DesignAssuranceLevel::A;
    linkage_->defineSafetyObjective(objective);

    SafetyAllocationMapping mapping;
    mapping.allocation_id = "SAM-001";
    mapping.safety_objective_id = "SO-TEST-001";
    mapping.total_allocation = 0.6;
    mapping.allocation_complete = false;

    linkage_->defineSafetyAllocationMapping(mapping);

    EXPECT_FALSE(linkage_->validateAllocationCompleteness("SO-TEST-001"));
}

TEST_F(InterfaceRequirementsSafetyLinkageTest, FailureSafetyImpact) {
    InterfaceFailureSafetyImpact impact;
    impact.impact_id = "IMP-001";
    impact.interface_id = "IR-FCC-01";
    impact.failure_mode_id = "FM-001";
    impact.affected_safety_objectives = {"SO-CAT-001", "SO-HAZ-001"};
    impact.worst_case_severity = FailureConditionCategory::HAZARDOUS;
    impact.failure_probability_contribution = 1e-8;
    impact.is_single_point_failure = false;
    impact.is_latent_failure = false;
    impact.analysis_complete = true;

    linkage_->recordFailureSafetyImpact(impact);

    auto impacts = linkage_->getFailureImpacts("IR-FCC-01");
    ASSERT_EQ(impacts.size(), 1u);
    EXPECT_EQ(impacts[0].failure_mode_id, "FM-001");
    EXPECT_EQ(impacts[0].affected_safety_objectives.size(), 2u);
}

TEST_F(InterfaceRequirementsSafetyLinkageTest, ImpactsOnObjective) {
    SystemSafetyObjective objective;
    objective.objective_id = "SO-TEST-001";
    linkage_->defineSafetyObjective(objective);

    InterfaceFailureSafetyImpact impact1;
    impact1.impact_id = "IMP-001";
    impact1.interface_id = "IR-FCC-01";
    impact1.affected_safety_objectives = {"SO-TEST-001"};
    linkage_->recordFailureSafetyImpact(impact1);

    InterfaceFailureSafetyImpact impact2;
    impact2.impact_id = "IMP-002";
    impact2.interface_id = "IR-FCC-02";
    impact2.affected_safety_objectives = {"SO-TEST-001", "SO-OTHER"};
    linkage_->recordFailureSafetyImpact(impact2);

    auto impacts = linkage_->getImpactsOnObjective("SO-TEST-001");
    EXPECT_EQ(impacts.size(), 2u);
}

TEST_F(InterfaceRequirementsSafetyLinkageTest, DALConsistencyCheck) {
    SystemSafetyObjective objective;
    objective.objective_id = "SO-TEST-001";
    objective.type = SafetyObjectiveType::CATASTROPHIC_PREVENTION;
    objective.required_dal = certification::DesignAssuranceLevel::A;
    linkage_->defineSafetyObjective(objective);

    InterfaceSafetyLinkage link;
    link.linkage_id = "ISL-TEST-001";
    link.interface_requirement_id = "IR-FCC-01";
    link.safety_objective_id = "SO-TEST-001";
    link.allocated_dal = certification::DesignAssuranceLevel::A;
    linkage_->createInterfaceSafetyLinkage(link);

    EXPECT_TRUE(linkage_->checkDALConsistency("IR-FCC-01"));
}

TEST_F(InterfaceRequirementsSafetyLinkageTest, DALInconsistency) {
    SystemSafetyObjective objective;
    objective.objective_id = "SO-TEST-001";
    objective.type = SafetyObjectiveType::CATASTROPHIC_PREVENTION;
    objective.required_dal = certification::DesignAssuranceLevel::A;
    linkage_->defineSafetyObjective(objective);

    InterfaceSafetyLinkage link;
    link.linkage_id = "ISL-TEST-001";
    link.interface_requirement_id = "IR-DISPLAY-01";
    link.safety_objective_id = "SO-TEST-001";
    link.allocated_dal = certification::DesignAssuranceLevel::C;
    linkage_->createInterfaceSafetyLinkage(link);

    EXPECT_FALSE(linkage_->checkDALConsistency("IR-DISPLAY-01"));
}

TEST_F(InterfaceRequirementsSafetyLinkageTest, InterfacesWithoutLinkage) {
    SystemSafetyObjective objective;
    objective.objective_id = "SO-TEST-001";
    objective.required_dal = certification::DesignAssuranceLevel::A;
    linkage_->defineSafetyObjective(objective);

    InterfaceSafetyLinkage link;
    link.linkage_id = "ISL-TEST-001";
    link.interface_requirement_id = "IR-FCC-01";
    link.safety_objective_id = "SO-TEST-001";
    linkage_->createInterfaceSafetyLinkage(link);

    auto unlinked = linkage_->findInterfacesWithoutLinkage();

    bool has_fcc_02 = std::find(unlinked.begin(), unlinked.end(), "IR-FCC-02") != unlinked.end();
    EXPECT_TRUE(has_fcc_02);

    bool has_display = std::find(unlinked.begin(), unlinked.end(), "IR-DISPLAY-01") != unlinked.end();
    EXPECT_FALSE(has_display);
}

TEST_F(InterfaceRequirementsSafetyLinkageTest, UnallocatedObjectives) {
    SystemSafetyObjective allocated;
    allocated.objective_id = "SO-ALLOCATED";
    allocated.type = SafetyObjectiveType::CATASTROPHIC_PREVENTION;
    linkage_->defineSafetyObjective(allocated);

    SystemSafetyObjective unallocated;
    unallocated.objective_id = "SO-UNALLOCATED";
    unallocated.type = SafetyObjectiveType::HAZARDOUS_MITIGATION;
    linkage_->defineSafetyObjective(unallocated);

    InterfaceSafetyLinkage link;
    link.linkage_id = "ISL-TEST-001";
    link.interface_requirement_id = "IR-FCC-01";
    link.safety_objective_id = "SO-ALLOCATED";
    linkage_->createInterfaceSafetyLinkage(link);

    auto unalloc = linkage_->findUnallocatedObjectives();
    EXPECT_EQ(unalloc.size(), 1u);
    EXPECT_EQ(unalloc[0], "SO-UNALLOCATED");
}

TEST_F(InterfaceRequirementsSafetyLinkageTest, SinglePointFailureDetection) {
    SystemSafetyObjective objective;
    objective.objective_id = "SO-CAT-001";
    objective.type = SafetyObjectiveType::CATASTROPHIC_PREVENTION;
    objective.required_dal = certification::DesignAssuranceLevel::A;
    linkage_->defineSafetyObjective(objective);

    InterfaceSafetyLinkage link;
    link.linkage_id = "ISL-SPOF-001";
    link.interface_requirement_id = "IR-FCC-01";
    link.safety_objective_id = "SO-CAT-001";
    link.interface_role = InterfaceSafetyRole::PRIMARY_PROTECTION;
    linkage_->createInterfaceSafetyLinkage(link);

    auto spof = linkage_->findSinglePointFailures();
    bool has_spof = std::find(spof.begin(), spof.end(), "IR-FCC-01") != spof.end();
    EXPECT_TRUE(has_spof);
}

TEST_F(InterfaceRequirementsSafetyLinkageTest, NoSinglePointFailureWithRedundancy) {
    SystemSafetyObjective objective;
    objective.objective_id = "SO-CAT-001";
    objective.type = SafetyObjectiveType::CATASTROPHIC_PREVENTION;
    objective.required_dal = certification::DesignAssuranceLevel::A;
    linkage_->defineSafetyObjective(objective);

    InterfaceSafetyLinkage link1;
    link1.linkage_id = "ISL-001";
    link1.interface_requirement_id = "IR-FCC-01";
    link1.safety_objective_id = "SO-CAT-001";
    link1.interface_role = InterfaceSafetyRole::PRIMARY_PROTECTION;
    linkage_->createInterfaceSafetyLinkage(link1);

    InterfaceSafetyLinkage link2;
    link2.linkage_id = "ISL-002";
    link2.interface_requirement_id = "IR-FCC-02";
    link2.safety_objective_id = "SO-CAT-001";
    link2.interface_role = InterfaceSafetyRole::BACKUP_PROTECTION;
    linkage_->createInterfaceSafetyLinkage(link2);

    auto spof = linkage_->findSinglePointFailures();
    EXPECT_TRUE(spof.empty());
}

TEST_F(InterfaceRequirementsSafetyLinkageTest, ValidateInterfaceLinkage) {
    SystemSafetyObjective objective;
    objective.objective_id = "SO-TEST-001";
    objective.type = SafetyObjectiveType::CATASTROPHIC_PREVENTION;
    objective.required_dal = certification::DesignAssuranceLevel::A;
    linkage_->defineSafetyObjective(objective);

    InterfaceSafetyLinkage link;
    link.linkage_id = "ISL-TEST-001";
    link.interface_requirement_id = "IR-FCC-01";
    link.safety_objective_id = "SO-TEST-001";
    link.interface_role = InterfaceSafetyRole::PRIMARY_PROTECTION;
    link.allocated_dal = certification::DesignAssuranceLevel::A;
    link.verified_by = "Test Engineer";
    linkage_->createInterfaceSafetyLinkage(link);

    auto status = linkage_->validateInterfaceLinkage("IR-FCC-01");
    EXPECT_TRUE(status.has_safety_linkage);
    EXPECT_TRUE(status.dal_consistent);
    EXPECT_TRUE(status.verification_complete);
}

TEST_F(InterfaceRequirementsSafetyLinkageTest, ValidateInterfaceWithoutLinkage) {
    auto status = linkage_->validateInterfaceLinkage("IR-FCC-01");
    EXPECT_FALSE(status.has_safety_linkage);
    EXPECT_FALSE(status.compliance_gaps.empty());
}

TEST_F(InterfaceRequirementsSafetyLinkageTest, ComplianceReportGeneration) {
    SystemSafetyObjective objective;
    objective.objective_id = "SO-TEST-001";
    objective.type = SafetyObjectiveType::CATASTROPHIC_PREVENTION;
    objective.required_dal = certification::DesignAssuranceLevel::A;
    linkage_->defineSafetyObjective(objective);

    InterfaceSafetyLinkage link1;
    link1.linkage_id = "ISL-001";
    link1.interface_requirement_id = "IR-FCC-01";
    link1.safety_objective_id = "SO-TEST-001";
    link1.allocated_dal = certification::DesignAssuranceLevel::A;
    link1.verified_by = "Tester";
    linkage_->createInterfaceSafetyLinkage(link1);

    InterfaceSafetyLinkage link2;
    link2.linkage_id = "ISL-002";
    link2.interface_requirement_id = "IR-FCC-02";
    link2.safety_objective_id = "SO-TEST-001";
    link2.allocated_dal = certification::DesignAssuranceLevel::A;
    link2.verified_by = "Tester";
    linkage_->createInterfaceSafetyLinkage(link2);

    auto report = linkage_->generateComplianceReport();

    EXPECT_EQ(report.project_name, "Test Autopilot");
    EXPECT_EQ(report.total_interface_requirements, 3);
    EXPECT_EQ(report.interfaces_with_safety_linkage, 2);
    EXPECT_EQ(report.safety_objectives_count, 1);
    EXPECT_GT(report.linkage_coverage_percent, 0.0);
}

TEST_F(InterfaceRequirementsSafetyLinkageTest, ImportFromFHA) {
    linkage_->importSafetyObjectivesFromFHA();

    auto objectives = linkage_->getAllSafetyObjectives();
    EXPECT_GE(objectives.size(), 2u);

    auto fha_objectives = linkage_->getSafetyObjectivesBySource(SafetyObjectiveSource::FHA);
    EXPECT_GE(fha_objectives.size(), 2u);
}

TEST_F(InterfaceRequirementsSafetyLinkageTest, ImportFromFailureConditions) {
    linkage_->importSafetyObjectivesFromFailureConditions();

    auto objectives = linkage_->getAllSafetyObjectives();
    EXPECT_GE(objectives.size(), 1u);
}

TEST_F(InterfaceRequirementsSafetyLinkageTest, AutoGenerateLinkages) {
    linkage_->importSafetyObjectivesFromFHA();
    linkage_->importSafetyObjectivesFromFailureConditions();

    int generated = linkage_->autoGenerateLinkages();

    EXPECT_GE(generated, 0);
}

TEST_F(InterfaceRequirementsSafetyLinkageTest, LinkageChangeCallback) {
    int callback_count = 0;
    InterfaceSafetyLinkage received_linkage;

    linkage_->registerLinkageChangeCallback([&](const InterfaceSafetyLinkage& link) {
        callback_count++;
        received_linkage = link;
    });

    InterfaceSafetyLinkage link;
    link.linkage_id = "ISL-CALLBACK-001";
    link.interface_requirement_id = "IR-FCC-01";
    link.safety_objective_id = "SO-TEST-001";
    linkage_->createInterfaceSafetyLinkage(link);

    EXPECT_EQ(callback_count, 1);
    EXPECT_EQ(received_linkage.linkage_id, "ISL-CALLBACK-001");
}

TEST_F(InterfaceRequirementsSafetyLinkageTest, UpdateLinkage) {
    InterfaceSafetyLinkage link;
    link.linkage_id = "ISL-UPDATE-001";
    link.interface_requirement_id = "IR-FCC-01";
    link.safety_objective_id = "SO-TEST-001";
    link.interface_role = InterfaceSafetyRole::PRIMARY_PROTECTION;
    linkage_->createInterfaceSafetyLinkage(link);

    link.interface_role = InterfaceSafetyRole::BACKUP_PROTECTION;
    link.verified_by = "Updated Verifier";
    linkage_->updateInterfaceSafetyLinkage("ISL-UPDATE-001", link);

    auto retrieved = linkage_->getLinkagesForInterface("IR-FCC-01");
    ASSERT_EQ(retrieved.size(), 1u);
    EXPECT_EQ(retrieved[0].interface_role, InterfaceSafetyRole::BACKUP_PROTECTION);
    EXPECT_EQ(retrieved[0].verified_by, "Updated Verifier");
}

TEST_F(InterfaceRequirementsSafetyLinkageTest, RemoveLinkage) {
    InterfaceSafetyLinkage link;
    link.linkage_id = "ISL-REMOVE-001";
    link.interface_requirement_id = "IR-FCC-01";
    link.safety_objective_id = "SO-TEST-001";
    linkage_->createInterfaceSafetyLinkage(link);

    auto before = linkage_->getAllLinkages();
    EXPECT_EQ(before.size(), 1u);

    linkage_->removeInterfaceSafetyLinkage("ISL-REMOVE-001");

    auto after = linkage_->getAllLinkages();
    EXPECT_EQ(after.size(), 0u);
}

class AutopilotSafetyLinkageFactoryTest : public ::testing::Test {
protected:
    void SetUp() override {
        ssa_ = std::make_shared<SystemSafetyAssessment>("Autopilot System");
        ssa_integration_ = std::make_shared<ARP4754ASSAIntegration>(ssa_);
        interface_docs_ = std::make_shared<certification::InterfaceRequirementDocumentation>(
            ssa_, ssa_integration_);
    }

    std::shared_ptr<SystemSafetyAssessment> ssa_;
    std::shared_ptr<ARP4754ASSAIntegration> ssa_integration_;
    std::shared_ptr<certification::InterfaceRequirementDocumentation> interface_docs_;
};

TEST_F(AutopilotSafetyLinkageFactoryTest, CreateAutopilotLinkage) {
    auto linkage = AutopilotSafetyLinkageFactory::createAutopilotLinkage(ssa_, interface_docs_);

    ASSERT_NE(linkage, nullptr);

    auto objectives = linkage->getAllSafetyObjectives();
    EXPECT_GE(objectives.size(), 6u);

    auto cat_objectives = linkage->getSafetyObjectivesByType(SafetyObjectiveType::CATASTROPHIC_PREVENTION);
    EXPECT_GE(cat_objectives.size(), 3u);

    auto haz_objectives = linkage->getSafetyObjectivesByType(SafetyObjectiveType::HAZARDOUS_MITIGATION);
    EXPECT_GE(haz_objectives.size(), 3u);

    auto linkages = linkage->getAllLinkages();
    EXPECT_GE(linkages.size(), 10u);
}

TEST_F(AutopilotSafetyLinkageFactoryTest, FactoryObjectivesHaveCorrectDAL) {
    auto linkage = AutopilotSafetyLinkageFactory::createAutopilotLinkage(ssa_, interface_docs_);

    auto objectives = linkage->getAllSafetyObjectives();
    for (const auto& obj : objectives) {
        if (obj.type == SafetyObjectiveType::CATASTROPHIC_PREVENTION) {
            EXPECT_EQ(obj.required_dal, certification::DesignAssuranceLevel::A);
        } else if (obj.type == SafetyObjectiveType::HAZARDOUS_MITIGATION) {
            EXPECT_EQ(obj.required_dal, certification::DesignAssuranceLevel::B);
        }
    }
}

class CRSYS02ComplianceValidatorTest : public ::testing::Test {
protected:
    void SetUp() override {
        ssa_ = std::make_shared<SystemSafetyAssessment>("Autopilot System");
        ssa_integration_ = std::make_shared<ARP4754ASSAIntegration>(ssa_);
        interface_docs_ = std::make_shared<certification::InterfaceRequirementDocumentation>(
            ssa_, ssa_integration_);

        linkage_ = std::make_unique<InterfaceRequirementsSafetyLinkage>(ssa_, interface_docs_);
    }

    std::shared_ptr<SystemSafetyAssessment> ssa_;
    std::shared_ptr<ARP4754ASSAIntegration> ssa_integration_;
    std::shared_ptr<certification::InterfaceRequirementDocumentation> interface_docs_;
    std::unique_ptr<InterfaceRequirementsSafetyLinkage> linkage_;
};

TEST_F(CRSYS02ComplianceValidatorTest, ValidateComplianceEmpty) {
    bool compliant = CRSYS02ComplianceValidator::validateCompliance(*linkage_);

    EXPECT_TRUE(compliant);
}

TEST_F(CRSYS02ComplianceValidatorTest, GetComplianceGaps) {
    certification::EnhancedInterfaceRequirement interface;
    interface.base_requirement = {
        "IR-TEST-01",
        "SRC",
        "TGT",
        "Data",
        "Test interface",
        "Testing",
        false,
        "",
        FailureConditionCategory::CATASTROPHIC
    };
    interface.criticality = certification::InterfaceCriticality::SAFETY_CRITICAL;
    interface.interface_dal = certification::DesignAssuranceLevel::A;
    interface_docs_->defineInterfaceRequirement(interface);

    SystemSafetyObjective objective;
    objective.objective_id = "SO-TEST-001";
    objective.type = SafetyObjectiveType::CATASTROPHIC_PREVENTION;
    objective.required_dal = certification::DesignAssuranceLevel::A;
    linkage_->defineSafetyObjective(objective);

    auto gaps = CRSYS02ComplianceValidator::getComplianceGaps(*linkage_);

    EXPECT_FALSE(gaps.empty());
}

TEST_F(CRSYS02ComplianceValidatorTest, GetRemediationRecommendations) {
    certification::EnhancedInterfaceRequirement interface;
    interface.base_requirement = {
        "IR-TEST-01",
        "SRC",
        "TGT",
        "Data",
        "Test interface",
        "Testing",
        false,
        "",
        FailureConditionCategory::CATASTROPHIC
    };
    interface.criticality = certification::InterfaceCriticality::SAFETY_CRITICAL;
    interface.interface_dal = certification::DesignAssuranceLevel::A;
    interface_docs_->defineInterfaceRequirement(interface);

    auto recommendations = CRSYS02ComplianceValidator::getRemediationRecommendations(*linkage_);

    EXPECT_FALSE(recommendations.empty());
}

TEST_F(CRSYS02ComplianceValidatorTest, CheckARP4754ASection54Compliance) {
    auto compliance = CRSYS02ComplianceValidator::checkARP4754ASection54Compliance(*linkage_);

    EXPECT_FALSE(compliance.empty());
    EXPECT_TRUE(compliance.find("5.4.1 Interface identification") != compliance.end());
    EXPECT_TRUE(compliance.find("5.4.2 Safety requirement allocation") != compliance.end());
    EXPECT_TRUE(compliance.find("5.4.3 DAL allocation consistency") != compliance.end());
}

} // namespace test
} // namespace safety
} // namespace ap
