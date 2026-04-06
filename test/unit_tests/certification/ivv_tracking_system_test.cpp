#include <gtest/gtest.h>
#include "ivv_tracking_system.h"
#include <chrono>

namespace ap {
namespace certification {
namespace test {

class IVVTrackingSystemTest : public ::testing::Test {
protected:
    void SetUp() override {
        ivv_system_ = std::make_unique<IVVTrackingSystem>();
        ASSERT_EQ(StatusCode::SUCCESS, ivv_system_->initialize("TestProject", DAL::A));
    }

    void TearDown() override {
        ivv_system_.reset();
    }

    PersonnelQualification createDeveloper(const std::string& id, const std::string& name) {
        PersonnelQualification dev;
        dev.personnel_id = id;
        dev.name = name;
        dev.organization = "Development Team";
        dev.years_experience = 5;
        dev.qualified_roles = {PersonnelRole::SOFTWARE_DEVELOPER};
        dev.qualification_date = std::chrono::system_clock::now();
        dev.expiration_date = std::chrono::system_clock::now() + std::chrono::hours(8760);
        return dev;
    }

    PersonnelQualification createVerifier(const std::string& id, const std::string& name) {
        PersonnelQualification ver;
        ver.personnel_id = id;
        ver.name = name;
        ver.organization = "Verification Team";
        ver.years_experience = 7;
        ver.qualified_roles = {
            PersonnelRole::VERIFICATION_ENGINEER,
            PersonnelRole::TEST_DEVELOPER,
            PersonnelRole::CODE_REVIEWER
        };
        ver.qualification_date = std::chrono::system_clock::now();
        ver.expiration_date = std::chrono::system_clock::now() + std::chrono::hours(8760);
        return ver;
    }

    std::unique_ptr<IVVTrackingSystem> ivv_system_;
};

// Initialization Tests

TEST_F(IVVTrackingSystemTest, InitializationSucceeds) {
    IVVTrackingSystem system;
    EXPECT_EQ(StatusCode::SUCCESS, system.initialize("TestProject", DAL::B));
}

TEST_F(IVVTrackingSystemTest, DoubleInitializationFails) {
    EXPECT_EQ(StatusCode::ALREADY_INITIALIZED,
              ivv_system_->initialize("TestProject2", DAL::A));
}

// Personnel Management Tests

TEST_F(IVVTrackingSystemTest, RegisterPersonnelSucceeds) {
    auto dev = createDeveloper("DEV001", "John Developer");
    EXPECT_EQ(StatusCode::SUCCESS, ivv_system_->registerPersonnel(dev));
}

TEST_F(IVVTrackingSystemTest, RegisterDuplicatePersonnelFails) {
    auto dev = createDeveloper("DEV001", "John Developer");
    EXPECT_EQ(StatusCode::SUCCESS, ivv_system_->registerPersonnel(dev));
    EXPECT_EQ(StatusCode::ALREADY_EXISTS, ivv_system_->registerPersonnel(dev));
}

TEST_F(IVVTrackingSystemTest, RegisterPersonnelWithEmptyIdFails) {
    PersonnelQualification invalid;
    invalid.personnel_id = "";
    invalid.name = "No ID";
    EXPECT_EQ(StatusCode::ERROR_INVALID_PARAMETER, ivv_system_->registerPersonnel(invalid));
}

TEST_F(IVVTrackingSystemTest, GetPersonnelReturnsCorrectData) {
    auto dev = createDeveloper("DEV001", "John Developer");
    ivv_system_->registerPersonnel(dev);

    auto retrieved = ivv_system_->getPersonnel("DEV001");
    EXPECT_EQ("DEV001", retrieved.personnel_id);
    EXPECT_EQ("John Developer", retrieved.name);
    EXPECT_EQ("Development Team", retrieved.organization);
}

TEST_F(IVVTrackingSystemTest, GetNonexistentPersonnelReturnsEmpty) {
    auto retrieved = ivv_system_->getPersonnel("NONEXISTENT");
    EXPECT_TRUE(retrieved.personnel_id.empty());
}

TEST_F(IVVTrackingSystemTest, IsQualifiedForRoleReturnsTrueWhenQualified) {
    auto dev = createDeveloper("DEV001", "John Developer");
    ivv_system_->registerPersonnel(dev);

    EXPECT_TRUE(ivv_system_->isQualifiedForRole("DEV001", PersonnelRole::SOFTWARE_DEVELOPER));
}

TEST_F(IVVTrackingSystemTest, IsQualifiedForRoleReturnsFalseWhenNotQualified) {
    auto dev = createDeveloper("DEV001", "John Developer");
    ivv_system_->registerPersonnel(dev);

    EXPECT_FALSE(ivv_system_->isQualifiedForRole("DEV001", PersonnelRole::VERIFICATION_ENGINEER));
}

TEST_F(IVVTrackingSystemTest, AddIndependenceRestrictionSucceeds) {
    auto dev = createDeveloper("DEV001", "John Developer");
    auto ver = createVerifier("VER001", "Jane Verifier");
    ivv_system_->registerPersonnel(dev);
    ivv_system_->registerPersonnel(ver);

    EXPECT_EQ(StatusCode::SUCCESS,
              ivv_system_->addIndependenceRestriction("VER001", "DEV001", "Same project team"));
}

// V&V Activity Management Tests

TEST_F(IVVTrackingSystemTest, RegisterActivityReturnsActivityId) {
    auto dev = createDeveloper("DEV001", "John Developer");
    ivv_system_->registerPersonnel(dev);

    VVActivityBuilder builder;
    auto activity = builder
        .setType(VVActivityType::CODE_REVIEW)
        .setPhase(VVPhase::CODING)
        .setTitle("FCC Control Law Review")
        .setAuthor("DEV001")
        .setDAL(DAL::A)
        .addRequirement("FR-FCC-01")
        .build();

    std::string activity_id = ivv_system_->registerActivity(activity);
    EXPECT_FALSE(activity_id.empty());
    EXPECT_EQ(0u, activity_id.find("VV-"));
}

TEST_F(IVVTrackingSystemTest, GetActivityReturnsCorrectData) {
    auto dev = createDeveloper("DEV001", "John Developer");
    ivv_system_->registerPersonnel(dev);

    VVActivityBuilder builder;
    auto activity = builder
        .setType(VVActivityType::REQUIREMENTS_BASED_TEST)
        .setPhase(VVPhase::VERIFICATION)
        .setTitle("FCC Timing Test")
        .setAuthor("DEV001")
        .setDAL(DAL::A)
        .addRequirement("PR-FCC-01")
        .build();

    std::string activity_id = ivv_system_->registerActivity(activity);
    auto retrieved = ivv_system_->getActivity(activity_id);

    EXPECT_EQ(activity_id, retrieved.activity_id);
    EXPECT_EQ("FCC Timing Test", retrieved.title);
    EXPECT_EQ(VVActivityType::REQUIREMENTS_BASED_TEST, retrieved.activity_type);
    EXPECT_EQ(VVPhase::VERIFICATION, retrieved.phase);
    EXPECT_EQ(VVActivityStatus::PLANNED, retrieved.status);
}

TEST_F(IVVTrackingSystemTest, UpdateActivityStatusSucceeds) {
    auto dev = createDeveloper("DEV001", "John Developer");
    ivv_system_->registerPersonnel(dev);

    VVActivityBuilder builder;
    auto activity = builder
        .setType(VVActivityType::CODE_REVIEW)
        .setPhase(VVPhase::CODING)
        .setTitle("Test Activity")
        .setAuthor("DEV001")
        .build();

    std::string activity_id = ivv_system_->registerActivity(activity);

    EXPECT_EQ(StatusCode::SUCCESS,
              ivv_system_->updateActivityStatus(activity_id, VVActivityStatus::IN_PROGRESS, "Started"));

    auto updated = ivv_system_->getActivity(activity_id);
    EXPECT_EQ(VVActivityStatus::IN_PROGRESS, updated.status);
}

TEST_F(IVVTrackingSystemTest, GetActivitiesByPhaseReturnsCorrectActivities) {
    auto dev = createDeveloper("DEV001", "John Developer");
    ivv_system_->registerPersonnel(dev);

    // Create activities in different phases
    VVActivityBuilder builder1;
    ivv_system_->registerActivity(builder1
        .setType(VVActivityType::REQUIREMENTS_REVIEW)
        .setPhase(VVPhase::REQUIREMENTS)
        .setTitle("HLR Review")
        .setAuthor("DEV001")
        .build());

    VVActivityBuilder builder2;
    ivv_system_->registerActivity(builder2
        .setType(VVActivityType::CODE_REVIEW)
        .setPhase(VVPhase::CODING)
        .setTitle("Code Review 1")
        .setAuthor("DEV001")
        .build());

    VVActivityBuilder builder3;
    ivv_system_->registerActivity(builder3
        .setType(VVActivityType::CODE_REVIEW)
        .setPhase(VVPhase::CODING)
        .setTitle("Code Review 2")
        .setAuthor("DEV001")
        .build());

    auto coding_activities = ivv_system_->getActivitiesByPhase(VVPhase::CODING);
    EXPECT_EQ(2u, coding_activities.size());

    auto req_activities = ivv_system_->getActivitiesByPhase(VVPhase::REQUIREMENTS);
    EXPECT_EQ(1u, req_activities.size());
}

TEST_F(IVVTrackingSystemTest, GetActivitiesForRequirementReturnsCorrectActivities) {
    auto dev = createDeveloper("DEV001", "John Developer");
    ivv_system_->registerPersonnel(dev);

    VVActivityBuilder builder1;
    ivv_system_->registerActivity(builder1
        .setType(VVActivityType::REQUIREMENTS_BASED_TEST)
        .setPhase(VVPhase::VERIFICATION)
        .setTitle("FR-FCC-01 Test")
        .setAuthor("DEV001")
        .addRequirement("FR-FCC-01")
        .build());

    VVActivityBuilder builder2;
    ivv_system_->registerActivity(builder2
        .setType(VVActivityType::CODE_REVIEW)
        .setPhase(VVPhase::CODING)
        .setTitle("FR-FCC-01 Code Review")
        .setAuthor("DEV001")
        .addRequirement("FR-FCC-01")
        .addRequirement("FR-FCC-02")
        .build());

    auto fcc01_activities = ivv_system_->getActivitiesForRequirement("FR-FCC-01");
    EXPECT_EQ(2u, fcc01_activities.size());

    auto fcc02_activities = ivv_system_->getActivitiesForRequirement("FR-FCC-02");
    EXPECT_EQ(1u, fcc02_activities.size());
}

// Independence Verification Tests

TEST_F(IVVTrackingSystemTest, AssignVerifierWithIndependenceSucceeds) {
    auto dev = createDeveloper("DEV001", "John Developer");
    auto ver = createVerifier("VER001", "Jane Verifier");
    ivv_system_->registerPersonnel(dev);
    ivv_system_->registerPersonnel(ver);

    VVActivityBuilder builder;
    auto activity = builder
        .setType(VVActivityType::CODE_REVIEW)
        .setPhase(VVPhase::CODING)
        .setTitle("Test Activity")
        .setAuthor("DEV001")
        .setDAL(DAL::B)  // Use DAL B for less strict independence
        .build();

    std::string activity_id = ivv_system_->registerActivity(activity);

    EXPECT_EQ(StatusCode::SUCCESS, ivv_system_->assignVerifier(activity_id, "VER001"));

    auto updated = ivv_system_->getActivity(activity_id);
    EXPECT_EQ("VER001", updated.verifier_id);
}

TEST_F(IVVTrackingSystemTest, AssignSamePersonAsVerifierFails) {
    auto dev = createDeveloper("DEV001", "John Developer");
    // Add verification roles to developer
    dev.qualified_roles.push_back(PersonnelRole::CODE_REVIEWER);
    ivv_system_->registerPersonnel(dev);

    VVActivityBuilder builder;
    auto activity = builder
        .setType(VVActivityType::CODE_REVIEW)
        .setPhase(VVPhase::CODING)
        .setTitle("Test Activity")
        .setAuthor("DEV001")
        .setDAL(DAL::A)
        .build();

    std::string activity_id = ivv_system_->registerActivity(activity);

    // Same person as author should fail
    EXPECT_EQ(StatusCode::ERROR_INTEGRITY_VIOLATION,
              ivv_system_->assignVerifier(activity_id, "DEV001"));
}

TEST_F(IVVTrackingSystemTest, AssignVerifierWithRestrictionFails) {
    auto dev = createDeveloper("DEV001", "John Developer");
    auto ver = createVerifier("VER001", "Jane Verifier");
    ivv_system_->registerPersonnel(dev);
    ivv_system_->registerPersonnel(ver);

    // Add restriction
    ivv_system_->addIndependenceRestriction("VER001", "DEV001", "Personal relationship");

    VVActivityBuilder builder;
    auto activity = builder
        .setType(VVActivityType::CODE_REVIEW)
        .setPhase(VVPhase::CODING)
        .setTitle("Test Activity")
        .setAuthor("DEV001")
        .setDAL(DAL::A)
        .build();

    std::string activity_id = ivv_system_->registerActivity(activity);

    EXPECT_EQ(StatusCode::ERROR_INTEGRITY_VIOLATION,
              ivv_system_->assignVerifier(activity_id, "VER001"));
}

TEST_F(IVVTrackingSystemTest, CheckIndependenceConflictsDetectsSameAuthorVerifier) {
    auto dev = createDeveloper("DEV001", "John Developer");
    dev.qualified_roles.push_back(PersonnelRole::CODE_REVIEWER);
    ivv_system_->registerPersonnel(dev);

    VVActivityBuilder builder;
    auto activity = builder
        .setType(VVActivityType::CODE_REVIEW)
        .setPhase(VVPhase::CODING)
        .setTitle("Test Activity")
        .setAuthor("DEV001")
        .setDAL(DAL::A)
        .build();

    std::string activity_id = ivv_system_->registerActivity(activity);

    auto conflicts = ivv_system_->checkIndependenceConflicts(activity_id, "DEV001");
    EXPECT_FALSE(conflicts.empty());

    bool found_same_person_conflict = false;
    for (const auto& conflict : conflicts) {
        if (conflict.conflict_type == "author_verifier_same") {
            found_same_person_conflict = true;
            break;
        }
    }
    EXPECT_TRUE(found_same_person_conflict);
}

TEST_F(IVVTrackingSystemTest, VerifyIndependenceReturnsTrueWhenMet) {
    auto dev = createDeveloper("DEV001", "John Developer");
    auto ver = createVerifier("VER001", "Jane Verifier");
    ivv_system_->registerPersonnel(dev);
    ivv_system_->registerPersonnel(ver);

    VVActivityBuilder builder;
    auto activity = builder
        .setType(VVActivityType::CODE_REVIEW)
        .setPhase(VVPhase::CODING)
        .setTitle("Test Activity")
        .setAuthor("DEV001")
        .setDAL(DAL::B)
        .build();

    std::string activity_id = ivv_system_->registerActivity(activity);
    ivv_system_->assignVerifier(activity_id, "VER001");

    EXPECT_TRUE(ivv_system_->verifyIndependence(activity_id));
}

TEST_F(IVVTrackingSystemTest, ResolveConflictSucceeds) {
    auto dev = createDeveloper("DEV001", "John Developer");
    dev.qualified_roles.push_back(PersonnelRole::CODE_REVIEWER);
    ivv_system_->registerPersonnel(dev);

    VVActivityBuilder builder;
    auto activity = builder
        .setType(VVActivityType::CODE_REVIEW)
        .setPhase(VVPhase::CODING)
        .setTitle("Test Activity")
        .setAuthor("DEV001")
        .setDAL(DAL::A)
        .build();

    std::string activity_id = ivv_system_->registerActivity(activity);

    // This will create conflicts
    ivv_system_->assignVerifier(activity_id, "DEV001");

    auto conflicts = ivv_system_->getAllConflicts();
    EXPECT_FALSE(conflicts.empty());

    EXPECT_EQ(StatusCode::SUCCESS,
              ivv_system_->resolveConflict(conflicts[0].conflict_id,
                                           "Assigned different verifier VER002"));

    auto unresolved = ivv_system_->getUnresolvedConflicts();
    // Should be one less unresolved
    EXPECT_LT(unresolved.size(), conflicts.size());
}

// Independence Configuration Tests

TEST_F(IVVTrackingSystemTest, GetRequiredIndependenceReturnsCorrectLevel) {
    EXPECT_EQ(IndependenceLevel::FULL_INDEPENDENCE,
              ivv_system_->getRequiredIndependence(VVActivityType::CODE_REVIEW, DAL::A));

    EXPECT_EQ(IndependenceLevel::INDEPENDENCE,
              ivv_system_->getRequiredIndependence(VVActivityType::CODE_REVIEW, DAL::B));

    EXPECT_EQ(IndependenceLevel::SEPARATION,
              ivv_system_->getRequiredIndependence(VVActivityType::CODE_REVIEW, DAL::C));

    EXPECT_EQ(IndependenceLevel::NONE,
              ivv_system_->getRequiredIndependence(VVActivityType::CODE_REVIEW, DAL::D));
}

TEST_F(IVVTrackingSystemTest, IndependenceConfigurationFactoryCreatesDALA) {
    auto config = IndependenceConfigurationFactory::createDALA();

    EXPECT_EQ(DAL::A, config.dal_level);
    EXPECT_TRUE(config.require_different_team);
    EXPECT_TRUE(config.require_oversight);
    EXPECT_EQ(IndependenceLevel::FULL_INDEPENDENCE,
              config.activity_independence[VVActivityType::CODE_REVIEW]);
}

TEST_F(IVVTrackingSystemTest, IndependenceConfigurationFactoryCreatesDALB) {
    auto config = IndependenceConfigurationFactory::createDALB();

    EXPECT_EQ(DAL::B, config.dal_level);
    EXPECT_FALSE(config.require_different_team);
    EXPECT_TRUE(config.require_oversight);
    EXPECT_EQ(IndependenceLevel::INDEPENDENCE,
              config.activity_independence[VVActivityType::CODE_REVIEW]);
}

// Metrics Tests

TEST_F(IVVTrackingSystemTest, CalculateMetricsReturnsCorrectCounts) {
    auto dev = createDeveloper("DEV001", "John Developer");
    auto ver = createVerifier("VER001", "Jane Verifier");
    ivv_system_->registerPersonnel(dev);
    ivv_system_->registerPersonnel(ver);

    // Create multiple activities
    for (int i = 0; i < 5; ++i) {
        VVActivityBuilder builder;
        auto activity = builder
            .setType(VVActivityType::CODE_REVIEW)
            .setPhase(VVPhase::CODING)
            .setTitle("Activity " + std::to_string(i))
            .setAuthor("DEV001")
            .setDAL(DAL::B)
            .build();

        std::string id = ivv_system_->registerActivity(activity);

        if (i < 3) {
            ivv_system_->assignVerifier(id, "VER001");
            ivv_system_->updateActivityStatus(id, VVActivityStatus::IN_PROGRESS, "Started");
        }
        if (i < 2) {
            ivv_system_->recordActivityCompletion(id, true, "No findings", "evidence_ref");
        }
    }

    auto metrics = ivv_system_->calculateMetrics();

    EXPECT_EQ(5, metrics.total_activities);
    EXPECT_EQ(2, metrics.completed_activities);
    EXPECT_EQ(1, metrics.in_progress_activities);
}

// Activity Completion Tests

TEST_F(IVVTrackingSystemTest, RecordActivityCompletionSucceeds) {
    auto dev = createDeveloper("DEV001", "John Developer");
    auto ver = createVerifier("VER001", "Jane Verifier");
    ivv_system_->registerPersonnel(dev);
    ivv_system_->registerPersonnel(ver);

    VVActivityBuilder builder;
    auto activity = builder
        .setType(VVActivityType::REQUIREMENTS_BASED_TEST)
        .setPhase(VVPhase::VERIFICATION)
        .setTitle("FCC Timing Test")
        .setAuthor("DEV001")
        .setDAL(DAL::B)
        .addRequirement("PR-FCC-01")
        .build();

    std::string activity_id = ivv_system_->registerActivity(activity);
    ivv_system_->assignVerifier(activity_id, "VER001");
    ivv_system_->updateActivityStatus(activity_id, VVActivityStatus::IN_PROGRESS, "Started");

    EXPECT_EQ(StatusCode::SUCCESS,
              ivv_system_->recordActivityCompletion(activity_id, true,
                  "Test passed, 20ms cycle time verified",
                  "test_results/fcc_timing_test_001.xml"));

    auto completed = ivv_system_->getActivity(activity_id);
    EXPECT_EQ(VVActivityStatus::COMPLETED, completed.status);
    EXPECT_TRUE(completed.passed);
    EXPECT_EQ("Test passed, 20ms cycle time verified", completed.findings_summary);
    EXPECT_EQ("test_results/fcc_timing_test_001.xml", completed.evidence_reference);
}

// VVActivityBuilder Tests

TEST_F(IVVTrackingSystemTest, VVActivityBuilderCreatesCorrectActivity) {
    VVActivityBuilder builder;
    auto activity = builder
        .setType(VVActivityType::STRUCTURAL_COVERAGE_TEST)
        .setPhase(VVPhase::VERIFICATION)
        .setTitle("MC/DC Coverage Analysis")
        .setDescription("Verify MC/DC coverage for FEP module")
        .setArtifact("src/flight_envelope_protection/standard_fep.cpp")
        .setAuthor("DEV001")
        .setDAL(DAL::A)
        .addRequirement("CR-SW-01")
        .addRequirement("CR-SW-04")
        .build();

    EXPECT_EQ(VVActivityType::STRUCTURAL_COVERAGE_TEST, activity.activity_type);
    EXPECT_EQ(VVPhase::VERIFICATION, activity.phase);
    EXPECT_EQ("MC/DC Coverage Analysis", activity.title);
    EXPECT_EQ("DEV001", activity.author_id);
    EXPECT_EQ(DAL::A, activity.dal_level);
    EXPECT_EQ(2u, activity.requirement_ids.size());
}

// IndependenceVerifier Tests

TEST_F(IVVTrackingSystemTest, IndependenceVerifierSuggestsQualifiedVerifiers) {
    auto dev = createDeveloper("DEV001", "John Developer");
    auto ver1 = createVerifier("VER001", "Jane Verifier");
    auto ver2 = createVerifier("VER002", "Bob Verifier");
    ivv_system_->registerPersonnel(dev);
    ivv_system_->registerPersonnel(ver1);
    ivv_system_->registerPersonnel(ver2);

    // Add restriction to VER001
    ivv_system_->addIndependenceRestriction("VER001", "DEV001", "Team member");

    VVActivityBuilder builder;
    auto activity = builder
        .setType(VVActivityType::CODE_REVIEW)
        .setPhase(VVPhase::CODING)
        .setTitle("Test Activity")
        .setAuthor("DEV001")
        .setDAL(DAL::B)
        .build();

    std::string activity_id = ivv_system_->registerActivity(activity);
    auto stored_activity = ivv_system_->getActivity(activity_id);

    IndependenceVerifier verifier(*ivv_system_);
    auto suggestions = verifier.suggestVerifiers(stored_activity);

    // Should suggest VER002 but not VER001 (restricted) or DEV001 (author)
    EXPECT_EQ(1u, suggestions.size());
    EXPECT_EQ("VER002", suggestions[0]);
}

TEST_F(IVVTrackingSystemTest, IndependenceVerifierVerifiesPhaseIndependence) {
    auto dev = createDeveloper("DEV001", "John Developer");
    auto ver = createVerifier("VER001", "Jane Verifier");
    ivv_system_->registerPersonnel(dev);
    ivv_system_->registerPersonnel(ver);

    // Create activities, some with verifiers
    VVActivityBuilder builder1;
    auto activity1 = builder1
        .setType(VVActivityType::CODE_REVIEW)
        .setPhase(VVPhase::CODING)
        .setTitle("Activity 1")
        .setAuthor("DEV001")
        .setDAL(DAL::B)
        .build();

    VVActivityBuilder builder2;
    auto activity2 = builder2
        .setType(VVActivityType::CODE_WALKTHROUGH)
        .setPhase(VVPhase::CODING)
        .setTitle("Activity 2")
        .setAuthor("DEV001")
        .setDAL(DAL::B)
        .build();

    std::string id1 = ivv_system_->registerActivity(activity1);
    std::string id2 = ivv_system_->registerActivity(activity2);

    // Only assign verifier to first activity
    ivv_system_->assignVerifier(id1, "VER001");

    IndependenceVerifier verifier(*ivv_system_);
    auto violations = verifier.verifyPhaseIndependence(VVPhase::CODING);

    // Activity 2 should have violation (no verifier)
    EXPECT_TRUE(violations.find(id2) != violations.end());
    EXPECT_EQ("No verifier assigned", violations[id2][0]);
}

// Report Generation Tests

TEST_F(IVVTrackingSystemTest, GenerateStatusReportCreatesFile) {
    auto dev = createDeveloper("DEV001", "John Developer");
    auto ver = createVerifier("VER001", "Jane Verifier");
    ivv_system_->registerPersonnel(dev);
    ivv_system_->registerPersonnel(ver);

    VVActivityBuilder builder;
    auto activity = builder
        .setType(VVActivityType::CODE_REVIEW)
        .setPhase(VVPhase::CODING)
        .setTitle("Test Activity")
        .setAuthor("DEV001")
        .setDAL(DAL::A)
        .build();

    ivv_system_->registerActivity(activity);

    std::string output_file = "/tmp/ivv_status_report_test.txt";
    EXPECT_TRUE(ivv_system_->generateStatusReport(output_file));

    // Verify file exists (basic check)
    std::ifstream file(output_file);
    EXPECT_TRUE(file.good());
    file.close();

    // Clean up
    std::remove(output_file.c_str());
}

TEST_F(IVVTrackingSystemTest, GenerateCertificationEvidenceCreatesMultipleFiles) {
    auto dev = createDeveloper("DEV001", "John Developer");
    auto ver = createVerifier("VER001", "Jane Verifier");
    ivv_system_->registerPersonnel(dev);
    ivv_system_->registerPersonnel(ver);

    VVActivityBuilder builder;
    auto activity = builder
        .setType(VVActivityType::CODE_REVIEW)
        .setPhase(VVPhase::CODING)
        .setTitle("Test Activity")
        .setAuthor("DEV001")
        .setDAL(DAL::A)
        .addRequirement("FR-FCC-01")
        .build();

    ivv_system_->registerActivity(activity);

    std::string output_dir = "/tmp";
    auto files = ivv_system_->generateCertificationEvidence(output_dir);

    // Should generate multiple report files
    EXPECT_GE(files.size(), 4u);  // status, independence, personnel, activity matrix, audit

    // Clean up
    for (const auto& file : files) {
        std::remove(file.c_str());
    }
}

// Audit Trail Tests

TEST_F(IVVTrackingSystemTest, AuditTrailRecordsActivityRegistration) {
    auto dev = createDeveloper("DEV001", "John Developer");
    ivv_system_->registerPersonnel(dev);

    VVActivityBuilder builder;
    auto activity = builder
        .setType(VVActivityType::CODE_REVIEW)
        .setPhase(VVPhase::CODING)
        .setTitle("Test Activity")
        .setAuthor("DEV001")
        .build();

    std::string activity_id = ivv_system_->registerActivity(activity);

    auto audit = ivv_system_->getActivityAuditTrail(activity_id);
    EXPECT_FALSE(audit.empty());

    bool found_register_entry = false;
    for (const auto& entry : audit) {
        if (std::get<2>(entry) == "REGISTER_ACTIVITY") {
            found_register_entry = true;
            break;
        }
    }
    EXPECT_TRUE(found_register_entry);
}

// Integration Test: Complete V&V Workflow

TEST_F(IVVTrackingSystemTest, CompleteVVWorkflowIntegration) {
    // Register personnel
    auto dev = createDeveloper("DEV001", "John Developer");
    auto ver = createVerifier("VER001", "Jane Verifier");
    auto qa = createVerifier("QA001", "QA Engineer");
    qa.qualified_roles.push_back(PersonnelRole::QUALITY_ASSURANCE);
    ivv_system_->registerPersonnel(dev);
    ivv_system_->registerPersonnel(ver);
    ivv_system_->registerPersonnel(qa);

    // Create requirement based test activity
    VVActivityBuilder builder;
    auto activity = builder
        .setType(VVActivityType::REQUIREMENTS_BASED_TEST)
        .setPhase(VVPhase::VERIFICATION)
        .setTitle("FCC 20ms Cycle Time Verification per PR-FCC-01")
        .setDescription("Verify FCC completes iteration cycle within 20ms")
        .setArtifact("test/unit_tests/flight_control_computers/fcc_wcet_analysis_test.cpp")
        .setAuthor("DEV001")
        .setDAL(DAL::A)
        .addRequirement("PR-FCC-01")
        .addRequirement("CR-PT-01")
        .build();

    std::string activity_id = ivv_system_->registerActivity(activity);
    EXPECT_FALSE(activity_id.empty());

    // Verify independence check works
    auto conflicts = ivv_system_->checkIndependenceConflicts(activity_id, "DEV001");
    EXPECT_FALSE(conflicts.empty());  // Author cannot verify own work

    // Assign independent verifier
    EXPECT_EQ(StatusCode::SUCCESS, ivv_system_->assignVerifier(activity_id, "VER001"));

    // Verify independence is met
    EXPECT_TRUE(ivv_system_->verifyIndependence(activity_id));

    // Update status through workflow
    EXPECT_EQ(StatusCode::SUCCESS,
              ivv_system_->updateActivityStatus(activity_id, VVActivityStatus::IN_PROGRESS, "Test execution started"));

    // Record completion
    EXPECT_EQ(StatusCode::SUCCESS,
              ivv_system_->recordActivityCompletion(activity_id, true,
                  "Verified: All FCC cycles completed within 18.5ms (requirement: 20ms)",
                  "certification/evidence/fcc_timing_test_results.xml"));

    // Approve activity
    EXPECT_EQ(StatusCode::SUCCESS,
              ivv_system_->updateActivityStatus(activity_id, VVActivityStatus::APPROVED, "QA approved"));

    // Verify final state
    auto completed = ivv_system_->getActivity(activity_id);
    EXPECT_EQ(VVActivityStatus::APPROVED, completed.status);
    EXPECT_TRUE(completed.passed);
    EXPECT_EQ("VER001", completed.verifier_id);

    // Calculate final metrics
    auto metrics = ivv_system_->calculateMetrics();
    EXPECT_EQ(1, metrics.total_activities);
    EXPECT_EQ(1, metrics.approved_activities);
    EXPECT_GT(metrics.independence_compliance_rate, 0.0);
}

} // namespace test
} // namespace certification
} // namespace ap
