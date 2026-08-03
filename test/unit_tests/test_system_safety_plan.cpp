#include <gtest/gtest.h>
#include "system_safety_plan.h"
#include <chrono>

using namespace ap::safety;
using namespace ap::certification;

class SystemSafetyPlanTest : public ::testing::Test {
protected:
    void SetUp() override {
        ssp_ = std::make_unique<SystemSafetyPlan>("Test Project", "Test Autopilot System");
        ssp_->setOrganization("Test Aviation Inc.");
        ssp_->setCertificationBasis("14 CFR Part 25");
        ssp_->setCertificationAuthority("FAA");
    }

    std::unique_ptr<SystemSafetyPlan> ssp_;
};

TEST_F(SystemSafetyPlanTest, ConstructorInitializesBasicProperties) {
    EXPECT_EQ(ssp_->getProjectName(), "Test Project");
    EXPECT_EQ(ssp_->getSystemName(), "Test Autopilot System");
    EXPECT_EQ(ssp_->getPlanVersion(), "1.0");
    EXPECT_EQ(ssp_->getCurrentPhase(), SafetyPlanPhase::PLANNING);
}

TEST_F(SystemSafetyPlanTest, DefineOrganizationRoleAddsRole) {
    SafetyOrganizationRole role;
    role.role_id = "SAFETY_ENG_001";
    role.role_title = "Lead Safety Engineer";
    role.responsibilities = "Conduct safety analyses";
    role.qualifications = "10 years experience";
    role.requires_independence = false;

    ssp_->defineOrganizationRole(role);

    auto roles = ssp_->getOrganizationRoles();
    ASSERT_EQ(roles.size(), 1);
    EXPECT_EQ(roles[0].role_id, "SAFETY_ENG_001");
    EXPECT_EQ(roles[0].role_title, "Lead Safety Engineer");
}

TEST_F(SystemSafetyPlanTest, UpdateRoleAssignmentUpdatesAssignedPerson) {
    SafetyOrganizationRole role;
    role.role_id = "SAFETY_MGR";
    role.role_title = "Safety Manager";
    ssp_->defineOrganizationRole(role);

    ssp_->updateRoleAssignment("SAFETY_MGR", "John Smith");

    auto updated_role = ssp_->getRole("SAFETY_MGR");
    EXPECT_EQ(updated_role.assigned_person, "John Smith");
}

TEST_F(SystemSafetyPlanTest, GetRoleReturnsEmptyForNonexistentRole) {
    auto role = ssp_->getRole("NONEXISTENT");
    EXPECT_TRUE(role.role_id.empty());
}

TEST_F(SystemSafetyPlanTest, ValidateOrganizationCompletenessReturnsFalseWhenIncomplete) {
    EXPECT_FALSE(ssp_->validateOrganizationCompleteness());
}

TEST_F(SystemSafetyPlanTest, ValidateOrganizationCompletenessReturnsTrueWhenComplete) {
    SafetyOrganizationRole safety_manager;
    safety_manager.role_id = "SAFETY_MANAGER";
    safety_manager.assigned_person = "Jane Doe";
    ssp_->defineOrganizationRole(safety_manager);

    SafetyOrganizationRole safety_engineer;
    safety_engineer.role_id = "SAFETY_ENGINEER";
    safety_engineer.assigned_person = "Bob Jones";
    ssp_->defineOrganizationRole(safety_engineer);

    SafetyOrganizationRole independent_reviewer;
    independent_reviewer.role_id = "INDEPENDENT_REVIEWER";
    independent_reviewer.assigned_person = "Alice Smith";
    ssp_->defineOrganizationRole(independent_reviewer);

    EXPECT_TRUE(ssp_->validateOrganizationCompleteness());
}

TEST_F(SystemSafetyPlanTest, DefineActivityAddsActivity) {
    SafetyActivity activity;
    activity.activity_id = "ACT-001";
    activity.activity_name = "Conduct FHA";
    activity.phase = SafetyPlanPhase::PLANNING;
    activity.status = SafetyActivityStatus::NOT_STARTED;
    activity.responsible_role = "SAFETY_ENGINEER";

    ssp_->defineActivity(activity);

    auto activities = ssp_->getActivities();
    ASSERT_EQ(activities.size(), 1);
    EXPECT_EQ(activities[0].activity_id, "ACT-001");
    EXPECT_EQ(activities[0].activity_name, "Conduct FHA");
}

TEST_F(SystemSafetyPlanTest, UpdateActivityStatusChangesStatus) {
    SafetyActivity activity;
    activity.activity_id = "ACT-002";
    activity.activity_name = "Develop SSP";
    activity.status = SafetyActivityStatus::NOT_STARTED;
    ssp_->defineActivity(activity);

    ssp_->updateActivityStatus("ACT-002", SafetyActivityStatus::IN_PROGRESS);

    auto activities = ssp_->getActivities();
    EXPECT_EQ(activities[0].status, SafetyActivityStatus::IN_PROGRESS);
}

TEST_F(SystemSafetyPlanTest, GetActivitiesByPhaseFiltersCorrectly) {
    SafetyActivity planning_activity;
    planning_activity.activity_id = "ACT-P01";
    planning_activity.phase = SafetyPlanPhase::PLANNING;
    ssp_->defineActivity(planning_activity);

    SafetyActivity assessment_activity;
    assessment_activity.activity_id = "ACT-A01";
    assessment_activity.phase = SafetyPlanPhase::PRELIMINARY_ASSESSMENT;
    ssp_->defineActivity(assessment_activity);

    auto planning_activities = ssp_->getActivitiesByPhase(SafetyPlanPhase::PLANNING);
    EXPECT_EQ(planning_activities.size(), 1);
    EXPECT_EQ(planning_activities[0].activity_id, "ACT-P01");
}

TEST_F(SystemSafetyPlanTest, GetOverdueActivitiesReturnsOverdueItems) {
    SafetyActivity overdue_activity;
    overdue_activity.activity_id = "ACT-OVR";
    overdue_activity.status = SafetyActivityStatus::IN_PROGRESS;
    overdue_activity.planned_completion = std::chrono::system_clock::now() - std::chrono::hours(24);
    ssp_->defineActivity(overdue_activity);

    SafetyActivity future_activity;
    future_activity.activity_id = "ACT-FUT";
    future_activity.status = SafetyActivityStatus::NOT_STARTED;
    future_activity.planned_completion = std::chrono::system_clock::now() + std::chrono::hours(24);
    ssp_->defineActivity(future_activity);

    auto overdue = ssp_->getOverdueActivities();
    EXPECT_EQ(overdue.size(), 1);
    EXPECT_EQ(overdue[0].activity_id, "ACT-OVR");
}

TEST_F(SystemSafetyPlanTest, DefineAssessmentMethodAddsMethod) {
    SafetyAssessmentMethod method;
    method.method_id = "FHA";
    method.method_name = "Functional Hazard Assessment";
    method.standard_reference = "ARP4761 Section 4";
    method.is_quantitative = false;
    method.applicable_severities = {FailureConditionCategory::CATASTROPHIC};

    ssp_->defineAssessmentMethod(method);

    auto methods = ssp_->getAssessmentMethods();
    ASSERT_EQ(methods.size(), 1);
    EXPECT_EQ(methods[0].method_id, "FHA");
    EXPECT_EQ(methods[0].method_name, "Functional Hazard Assessment");
}

TEST_F(SystemSafetyPlanTest, GetMethodForSeverityReturnsApplicableMethod) {
    SafetyAssessmentMethod fta;
    fta.method_id = "FTA";
    fta.method_name = "Fault Tree Analysis";
    fta.applicable_severities = {FailureConditionCategory::CATASTROPHIC,
                                  FailureConditionCategory::HAZARDOUS};
    ssp_->defineAssessmentMethod(fta);

    auto method = ssp_->getMethodForSeverity(FailureConditionCategory::CATASTROPHIC);
    EXPECT_EQ(method.method_id, "FTA");
}

TEST_F(SystemSafetyPlanTest, DefineMilestoneAddsMilestone) {
    SafetyMilestone milestone;
    milestone.milestone_id = "MS-001";
    milestone.milestone_name = "FHA Complete";
    milestone.phase = SafetyPlanPhase::PLANNING;
    milestone.is_certification_milestone = true;
    milestone.status = SafetyActivityStatus::NOT_STARTED;

    ssp_->defineMilestone(milestone);

    auto milestones = ssp_->getMilestones();
    ASSERT_EQ(milestones.size(), 1);
    EXPECT_EQ(milestones[0].milestone_id, "MS-001");
    EXPECT_TRUE(milestones[0].is_certification_milestone);
}

TEST_F(SystemSafetyPlanTest, GetCertificationMilestonesFiltersCertificationMilestones) {
    SafetyMilestone cert_milestone;
    cert_milestone.milestone_id = "MS-CERT";
    cert_milestone.is_certification_milestone = true;
    ssp_->defineMilestone(cert_milestone);

    SafetyMilestone internal_milestone;
    internal_milestone.milestone_id = "MS-INT";
    internal_milestone.is_certification_milestone = false;
    ssp_->defineMilestone(internal_milestone);

    auto cert_milestones = ssp_->getCertificationMilestones();
    EXPECT_EQ(cert_milestones.size(), 1);
    EXPECT_EQ(cert_milestones[0].milestone_id, "MS-CERT");
}

TEST_F(SystemSafetyPlanTest, ReportProblemCreatesNewProblem) {
    SafetyProblemReport problem;
    problem.title = "Missing safety requirement";
    problem.description = "SR-001 not properly allocated";
    problem.potential_severity = FailureConditionCategory::HAZARDOUS;
    problem.reported_by = "Safety Engineer";
    problem.affects_certification = true;

    std::string problem_id = ssp_->reportProblem(problem);

    EXPECT_FALSE(problem_id.empty());
    EXPECT_TRUE(problem_id.find("SPR-") == 0);

    auto problems = ssp_->getProblemReports();
    ASSERT_EQ(problems.size(), 1);
    EXPECT_EQ(problems[0].title, "Missing safety requirement");
    EXPECT_EQ(problems[0].status, SafetyActivityStatus::NOT_STARTED);
}

TEST_F(SystemSafetyPlanTest, GetOpenProblemsReturnsUnresolvedProblems) {
    SafetyProblemReport open_problem;
    open_problem.title = "Open issue";
    open_problem.potential_severity = FailureConditionCategory::MAJOR;
    ssp_->reportProblem(open_problem);

    SafetyProblemReport resolved_problem;
    resolved_problem.title = "Resolved issue";
    std::string resolved_id = ssp_->reportProblem(resolved_problem);
    ssp_->resolveProblem(resolved_id, "Fixed", "Verified by test");

    auto open = ssp_->getOpenProblems();
    EXPECT_EQ(open.size(), 1);
    EXPECT_EQ(open[0].title, "Open issue");
}

TEST_F(SystemSafetyPlanTest, GetCatastrophicProblemsReturnsHighSeverityProblems) {
    SafetyProblemReport catastrophic_problem;
    catastrophic_problem.title = "Catastrophic issue";
    catastrophic_problem.potential_severity = FailureConditionCategory::CATASTROPHIC;
    ssp_->reportProblem(catastrophic_problem);

    SafetyProblemReport major_problem;
    major_problem.title = "Major issue";
    major_problem.potential_severity = FailureConditionCategory::MAJOR;
    ssp_->reportProblem(major_problem);

    auto catastrophic = ssp_->getCatastrophicProblems();
    EXPECT_EQ(catastrophic.size(), 1);
    EXPECT_EQ(catastrophic[0].title, "Catastrophic issue");
}

TEST_F(SystemSafetyPlanTest, HasCertificationBlockingIssuesReturnsTrueForCatastrophicProblems) {
    SafetyProblemReport blocking_problem;
    blocking_problem.title = "Blocking issue";
    blocking_problem.potential_severity = FailureConditionCategory::CATASTROPHIC;
    blocking_problem.affects_certification = true;
    ssp_->reportProblem(blocking_problem);

    EXPECT_TRUE(ssp_->hasCertificationBlockingIssues());
}

TEST_F(SystemSafetyPlanTest, DefineIndependenceRequirementAddsRequirement) {
    IndependenceRequirement req;
    req.requirement_id = "IND-001";
    req.activity_type = "DAL A Software Review";
    req.applicable_dal = DesignAssuranceLevel::DAL_A;
    req.independence_level = "separation";
    req.is_satisfied = false;

    ssp_->defineIndependenceRequirement(req);

    auto requirements = ssp_->getIndependenceRequirements();
    ASSERT_EQ(requirements.size(), 1);
    EXPECT_EQ(requirements[0].requirement_id, "IND-001");
    EXPECT_EQ(requirements[0].independence_level, "separation");
}

TEST_F(SystemSafetyPlanTest, ValidateIndependenceReturnsFalseWhenNotSatisfied) {
    IndependenceRequirement unsatisfied;
    unsatisfied.requirement_id = "IND-002";
    unsatisfied.is_satisfied = false;
    ssp_->defineIndependenceRequirement(unsatisfied);

    EXPECT_FALSE(ssp_->validateIndependence());
}

TEST_F(SystemSafetyPlanTest, ValidateIndependenceReturnsTrueWhenAllSatisfied) {
    IndependenceRequirement satisfied;
    satisfied.requirement_id = "IND-003";
    satisfied.is_satisfied = true;
    ssp_->defineIndependenceRequirement(satisfied);

    EXPECT_TRUE(ssp_->validateIndependence());
}

TEST_F(SystemSafetyPlanTest, ScheduleCertificationActivityAddsActivity) {
    CertificationLiaisonActivity activity;
    activity.activity_id = "CERT-001";
    activity.activity_type = "SOI-1";
    activity.description = "Stage of Involvement 1";
    activity.certification_authority = "FAA";
    activity.status = SafetyActivityStatus::NOT_STARTED;

    ssp_->scheduleCertificationActivity(activity);

    auto activities = ssp_->getCertificationActivities();
    ASSERT_EQ(activities.size(), 1);
    EXPECT_EQ(activities[0].activity_id, "CERT-001");
    EXPECT_EQ(activities[0].activity_type, "SOI-1");
}

TEST_F(SystemSafetyPlanTest, DefineDeliverableAddsDeliverable) {
    SafetyDeliverable deliverable;
    deliverable.deliverable_id = "DEL-001";
    deliverable.deliverable_name = "System Safety Plan";
    deliverable.deliverable_type = "SSP";
    deliverable.phase = SafetyPlanPhase::PLANNING;
    deliverable.requires_certification_approval = true;
    deliverable.status = SafetyActivityStatus::NOT_STARTED;

    ssp_->defineDeliverable(deliverable);

    auto deliverables = ssp_->getDeliverables();
    ASSERT_EQ(deliverables.size(), 1);
    EXPECT_EQ(deliverables[0].deliverable_id, "DEL-001");
    EXPECT_TRUE(deliverables[0].requires_certification_approval);
}

TEST_F(SystemSafetyPlanTest, AreAllDeliverablesCompleteReturnsFalseWhenIncomplete) {
    SafetyDeliverable incomplete;
    incomplete.deliverable_id = "DEL-INC";
    incomplete.phase = SafetyPlanPhase::PLANNING;
    incomplete.status = SafetyActivityStatus::IN_PROGRESS;
    ssp_->defineDeliverable(incomplete);

    EXPECT_FALSE(ssp_->areAllDeliverablesComplete(SafetyPlanPhase::PLANNING));
}

TEST_F(SystemSafetyPlanTest, AreAllDeliverablesCompleteReturnsTrueWhenComplete) {
    SafetyDeliverable complete;
    complete.deliverable_id = "DEL-COMP";
    complete.phase = SafetyPlanPhase::PLANNING;
    complete.status = SafetyActivityStatus::APPROVED;
    ssp_->defineDeliverable(complete);

    EXPECT_TRUE(ssp_->areAllDeliverablesComplete(SafetyPlanPhase::PLANNING));
}

TEST_F(SystemSafetyPlanTest, RegisterConfigurationItemAddsItem) {
    SafetyConfigurationItem item;
    item.item_id = "CI-001";
    item.item_name = "FHA Document";
    item.item_type = "Document";
    item.current_version = "1.0";
    item.under_configuration_control = true;

    ssp_->registerConfigurationItem(item);

    auto items = ssp_->getConfigurationItems();
    ASSERT_EQ(items.size(), 1);
    EXPECT_EQ(items[0].item_id, "CI-001");
    EXPECT_EQ(items[0].current_version, "1.0");
}

TEST_F(SystemSafetyPlanTest, UpdateConfigurationItemUpdatesVersion) {
    SafetyConfigurationItem item;
    item.item_id = "CI-002";
    item.current_version = "1.0";
    ssp_->registerConfigurationItem(item);

    ssp_->updateConfigurationItem("CI-002", "1.1");

    auto items = ssp_->getConfigurationItems();
    EXPECT_EQ(items[0].current_version, "1.1");
    EXPECT_EQ(items[0].change_history.size(), 1);
}

TEST_F(SystemSafetyPlanTest, CalculateStatisticsReturnsCorrectCounts) {
    SafetyActivity completed;
    completed.activity_id = "ACT-C";
    completed.status = SafetyActivityStatus::APPROVED;
    completed.phase = SafetyPlanPhase::PLANNING;
    ssp_->defineActivity(completed);

    SafetyActivity in_progress;
    in_progress.activity_id = "ACT-IP";
    in_progress.status = SafetyActivityStatus::IN_PROGRESS;
    in_progress.phase = SafetyPlanPhase::PLANNING;
    ssp_->defineActivity(in_progress);

    SafetyMilestone achieved;
    achieved.milestone_id = "MS-A";
    achieved.status = SafetyActivityStatus::APPROVED;
    ssp_->defineMilestone(achieved);

    auto stats = ssp_->calculateStatistics();

    EXPECT_EQ(stats.total_activities, 2);
    EXPECT_EQ(stats.completed_activities, 1);
    EXPECT_EQ(stats.in_progress_activities, 1);
    EXPECT_EQ(stats.total_milestones, 1);
    EXPECT_EQ(stats.achieved_milestones, 1);
    EXPECT_DOUBLE_EQ(stats.plan_completion_percent, 50.0);
}

TEST_F(SystemSafetyPlanTest, ValidatePlanCompletenessReturnsFalseForEmptyPlan) {
    EXPECT_FALSE(ssp_->validatePlanCompleteness());
}

TEST_F(SystemSafetyPlanTest, IdentifyPlanGapsReturnsGapsForEmptyPlan) {
    auto gaps = ssp_->identifyPlanGaps();
    EXPECT_FALSE(gaps.empty());
    EXPECT_TRUE(std::any_of(gaps.begin(), gaps.end(),
        [](const std::string& g) { return g.find("organization") != std::string::npos; }));
}

TEST_F(SystemSafetyPlanTest, GenerateSystemSafetyPlanProducesContent) {
    auto plan = ssp_->generateSystemSafetyPlan();
    EXPECT_FALSE(plan.empty());
    EXPECT_TRUE(plan.find("SYSTEM SAFETY PLAN") != std::string::npos);
    EXPECT_TRUE(plan.find("Test Project") != std::string::npos);
}

TEST_F(SystemSafetyPlanTest, GenerateARP4754AComplianceMatrixProducesContent) {
    auto matrix = ssp_->generateARP4754AComplianceMatrix();
    EXPECT_FALSE(matrix.empty());
    EXPECT_TRUE(matrix.find("ARP4754A") != std::string::npos);
    EXPECT_TRUE(matrix.find("5.2.1") != std::string::npos);
}

TEST_F(SystemSafetyPlanTest, LinkToSSAConnectsSSA) {
    auto ssa = std::make_shared<SystemSafetyAssessment>("Test System");
    ssp_->linkToSSA(ssa);
    EXPECT_TRUE(ssp_->validateSSAAlignment());
}

class SystemSafetyPlanFactoryTest : public ::testing::Test {
};

TEST_F(SystemSafetyPlanFactoryTest, CreateAutopilotSSPReturnsPopulatedPlan) {
    auto ssp = SystemSafetyPlanFactory::createAutopilotSSP("Autopilot Project");

    EXPECT_EQ(ssp->getProjectName(), "Autopilot Project");
    EXPECT_EQ(ssp->getSystemName(), "Autopilot System");

    auto roles = ssp->getOrganizationRoles();
    EXPECT_GE(roles.size(), 3);

    auto methods = ssp->getAssessmentMethods();
    EXPECT_GE(methods.size(), 5);

    auto activities = ssp->getActivities();
    EXPECT_GE(activities.size(), 4);

    auto milestones = ssp->getMilestones();
    EXPECT_GE(milestones.size(), 3);

    auto deliverables = ssp->getDeliverables();
    EXPECT_GE(deliverables.size(), 4);

    auto independence_reqs = ssp->getIndependenceRequirements();
    EXPECT_GE(independence_reqs.size(), 2);

    auto cert_activities = ssp->getCertificationActivities();
    EXPECT_GE(cert_activities.size(), 3);
}

TEST_F(SystemSafetyPlanFactoryTest, CreateFCCSSPReturnsValidPlan) {
    auto ssp = SystemSafetyPlanFactory::createFCCSSP("FCC Project");

    EXPECT_EQ(ssp->getProjectName(), "FCC Project");
    EXPECT_EQ(ssp->getSystemName(), "Flight Control Computer");
    EXPECT_FALSE(ssp->getOrganizationRoles().empty());
    EXPECT_FALSE(ssp->getAssessmentMethods().empty());
}

TEST_F(SystemSafetyPlanFactoryTest, CreateFEPSSPReturnsValidPlan) {
    auto ssp = SystemSafetyPlanFactory::createFEPSSP("FEP Project");

    EXPECT_EQ(ssp->getProjectName(), "FEP Project");
    EXPECT_EQ(ssp->getSystemName(), "Flight Envelope Protection");
    EXPECT_FALSE(ssp->getOrganizationRoles().empty());
}

TEST_F(SystemSafetyPlanFactoryTest, CreateSPSSSPReturnsValidPlan) {
    auto ssp = SystemSafetyPlanFactory::createSPSSSP("SPS Project");

    EXPECT_EQ(ssp->getProjectName(), "SPS Project");
    EXPECT_EQ(ssp->getSystemName(), "Stall Protection System");
}

class SSPComplianceCheckerTest : public ::testing::Test {
};

TEST_F(SSPComplianceCheckerTest, CheckARP4754AComplianceReturnsComplianceMap) {
    auto ssp = SystemSafetyPlanFactory::createAutopilotSSP("Test Project");

    auto compliance = SSPComplianceChecker::checkARP4754ACompliance(*ssp);

    EXPECT_FALSE(compliance.empty());
    EXPECT_TRUE(compliance.find("5.2.1.b_methods") != compliance.end());
    EXPECT_TRUE(compliance.at("5.2.1.b_methods"));
}

TEST_F(SSPComplianceCheckerTest, GenerateComplianceReportProducesContent) {
    auto ssp = SystemSafetyPlanFactory::createAutopilotSSP("Compliance Test");

    auto report = SSPComplianceChecker::generateComplianceReport(*ssp);

    EXPECT_FALSE(report.empty());
    EXPECT_TRUE(report.find("COMPLIANCE") != std::string::npos);
    EXPECT_TRUE(report.find("ARP4754A") != std::string::npos);
}

TEST_F(SSPComplianceCheckerTest, IdentifyMissingElementsReturnsGaps) {
    SystemSafetyPlan empty_ssp("Empty", "Empty System");

    auto missing = SSPComplianceChecker::identifyMissingElements(empty_ssp);

    EXPECT_FALSE(missing.empty());
}

TEST(SystemSafetyPlanExportTest, ExportToJSONCreatesFile) {
    auto ssp = SystemSafetyPlanFactory::createAutopilotSSP("Export Test");
    std::string test_path = "/tmp/test_ssp_export.json";

    bool result = ssp->exportToJSON(test_path);

    EXPECT_TRUE(result);
}

TEST(SystemSafetyPlanExportTest, ExportToHTMLCreatesFile) {
    auto ssp = SystemSafetyPlanFactory::createAutopilotSSP("HTML Export Test");
    std::string test_path = "/tmp/test_ssp_export.html";

    bool result = ssp->exportToHTML(test_path);

    EXPECT_TRUE(result);
}

TEST(SystemSafetyPlanIntegrationTest, FullWorkflowTest) {
    auto ssp = SystemSafetyPlanFactory::createAutopilotSSP("Integration Test");

    ssp->updateRoleAssignment("SAFETY_MANAGER", "John Smith");
    ssp->updateRoleAssignment("SAFETY_ENGINEER", "Jane Doe");
    ssp->updateRoleAssignment("INDEPENDENT_REVIEWER", "Bob Johnson");

    EXPECT_TRUE(ssp->validateOrganizationCompleteness());

    ssp->updateActivityStatus("ACT-001", SafetyActivityStatus::IN_PROGRESS);
    ssp->recordActivityCompletion("ACT-001", std::chrono::system_clock::now());

    SafetyProblemReport problem;
    problem.title = "Test Problem";
    problem.potential_severity = FailureConditionCategory::MAJOR;
    problem.affects_certification = false;
    std::string problem_id = ssp->reportProblem(problem);

    ssp->resolveProblem(problem_id, "Fixed the issue", "Verified by test");

    auto open_problems = ssp->getOpenProblems();
    EXPECT_TRUE(open_problems.empty());

    auto stats = ssp->calculateStatistics();
    EXPECT_GT(stats.completed_activities, 0);

    auto report = ssp->generateSystemSafetyPlan();
    EXPECT_FALSE(report.empty());

    auto compliance = SSPComplianceChecker::checkARP4754ACompliance(*ssp);
    int compliant_count = std::count_if(compliance.begin(), compliance.end(),
        [](const auto& pair) { return pair.second; });
    EXPECT_GT(compliant_count, 0);
}

TEST(SystemSafetyPlanRequirementsTest, MeetsCRSYS01_DALAllocationConsistency) {
    auto ssp = SystemSafetyPlanFactory::createAutopilotSSP("DAL Test");

    auto independence_reqs = ssp->getIndependenceRequirements();

    bool has_dal_a_requirement = std::any_of(independence_reqs.begin(), independence_reqs.end(),
        [](const IndependenceRequirement& r) {
            return r.applicable_dal == DesignAssuranceLevel::DAL_A;
        });

    EXPECT_TRUE(has_dal_a_requirement);
}

TEST(SystemSafetyPlanRequirementsTest, MeetsCRSYS03_SystemLevelHazardAnalyses) {
    auto ssp = SystemSafetyPlanFactory::createAutopilotSSP("Hazard Analysis Test");

    auto methods = ssp->getAssessmentMethods();

    bool has_fha = std::any_of(methods.begin(), methods.end(),
        [](const SafetyAssessmentMethod& m) { return m.method_id == "FHA"; });
    bool has_pssa = std::any_of(methods.begin(), methods.end(),
        [](const SafetyAssessmentMethod& m) { return m.method_id == "PSSA"; });
    bool has_ssa = std::any_of(methods.begin(), methods.end(),
        [](const SafetyAssessmentMethod& m) { return m.method_id == "SSA"; });

    EXPECT_TRUE(has_fha);
    EXPECT_TRUE(has_pssa);
    EXPECT_TRUE(has_ssa);
}

TEST(SystemSafetyPlanRequirementsTest, MeetsCRDEL03_SSAArtifactsPerARP4754A) {
    auto ssp = SystemSafetyPlanFactory::createAutopilotSSP("Artifact Test");

    auto deliverables = ssp->getDeliverables();

    bool has_ssp_deliverable = std::any_of(deliverables.begin(), deliverables.end(),
        [](const SafetyDeliverable& d) { return d.deliverable_type == "SSP"; });
    bool has_fha_deliverable = std::any_of(deliverables.begin(), deliverables.end(),
        [](const SafetyDeliverable& d) { return d.deliverable_type == "FHA"; });
    bool has_ssa_deliverable = std::any_of(deliverables.begin(), deliverables.end(),
        [](const SafetyDeliverable& d) { return d.deliverable_type == "SSA"; });

    EXPECT_TRUE(has_ssp_deliverable);
    EXPECT_TRUE(has_fha_deliverable);
    EXPECT_TRUE(has_ssa_deliverable);
}

TEST(SystemSafetyPlanRequirementsTest, MeetsDRFCC03_SystemLevelSafetyAnalyses) {
    auto ssp = SystemSafetyPlanFactory::createFCCSSP("FCC Safety Test");

    auto methods = ssp->getAssessmentMethods();

    bool has_fta = std::any_of(methods.begin(), methods.end(),
        [](const SafetyAssessmentMethod& m) { return m.method_id == "FTA"; });
    bool has_cca = std::any_of(methods.begin(), methods.end(),
        [](const SafetyAssessmentMethod& m) { return m.method_id == "CCA"; });

    EXPECT_TRUE(has_fta);
    EXPECT_TRUE(has_cca);
}

TEST(SystemSafetyPlanRequirementsTest, MeetsSRFEP03_SystemLevelHazardAnalyses) {
    auto ssp = SystemSafetyPlanFactory::createFEPSSP("FEP Safety Test");

    auto methods = ssp->getAssessmentMethods();
    EXPECT_FALSE(methods.empty());

    bool has_catastrophic_method = std::any_of(methods.begin(), methods.end(),
        [](const SafetyAssessmentMethod& m) {
            return std::find(m.applicable_severities.begin(), m.applicable_severities.end(),
                           FailureConditionCategory::CATASTROPHIC) != m.applicable_severities.end();
        });

    EXPECT_TRUE(has_catastrophic_method);
}
