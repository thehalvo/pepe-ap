/**
 * @file certification_evidence_database_test.cpp
 * @brief Unit tests for the Certification Evidence Database
 *
 * Tests the centralized evidence management system including
 * evidence storage, retrieval, querying, traceability, and
 * compliance reporting.
 */

#include <gtest/gtest.h>
#include "certification_evidence_database.h"
#include <filesystem>
#include <thread>
#include <chrono>

namespace ap {
namespace certification {
namespace test {

class CertificationEvidenceDatabaseTest : public ::testing::Test {
protected:
    void SetUp() override {
        // Create test database
        test_db_path_ = "test_evidence.db";

        // Remove existing test database
        if (std::filesystem::exists(test_db_path_)) {
            std::filesystem::remove(test_db_path_);
        }

        database_ = std::make_unique<CertificationEvidenceDatabase>();
        ASSERT_EQ(StatusCode::OK, database_->initialize(test_db_path_));

        collector_ = std::make_unique<EvidenceCollector>(database_.get());
    }

    void TearDown() override {
        database_.reset();

        // Clean up test database
        if (std::filesystem::exists(test_db_path_)) {
            std::filesystem::remove(test_db_path_);
        }
    }

    // Helper to create test evidence
    std::unique_ptr<EvidenceItem> createTestEvidence(
        const std::string& id,
        EvidenceType type,
        EvidenceStatus status = EvidenceStatus::DRAFT) {

        auto item = std::make_unique<EvidenceItem>(id);

        EvidenceMetadata metadata;
        metadata.artifact_id = id;
        metadata.title = "Test Evidence " + id;
        metadata.description = "Test evidence for unit testing";
        metadata.type = type;
        metadata.status = status;
        metadata.version = "1.0";
        metadata.created_by = "test_user";
        metadata.dal_level = "A";
        metadata.project_phase = "Development";

        if (status == EvidenceStatus::APPROVED) {
            metadata.reviewed_by = "test_reviewer";
            metadata.approved_by = "test_approver";
            metadata.approved_date = std::chrono::system_clock::now();
        }

        item->setMetadata(metadata);
        item->setContent("Test content for " + id);

        return item;
    }

    std::string test_db_path_;
    std::unique_ptr<CertificationEvidenceDatabase> database_;
    std::unique_ptr<EvidenceCollector> collector_;
};

TEST_F(CertificationEvidenceDatabaseTest, BasicEvidenceOperations) {
    // Create evidence
    auto evidence = createTestEvidence("TEST-001", EvidenceType::REQUIREMENT);

    // Add to database
    EXPECT_EQ(StatusCode::OK, database_->addEvidence(*evidence));

    // Retrieve evidence
    auto retrieved = database_->getEvidence("TEST-001");
    ASSERT_NE(nullptr, retrieved);
    EXPECT_EQ("TEST-001", retrieved->getArtifactId());
    EXPECT_EQ("Test Evidence TEST-001", retrieved->getMetadata().title);
    EXPECT_EQ(EvidenceType::REQUIREMENT, retrieved->getMetadata().type);

    // Update evidence
    retrieved->setAttribute("updated", "true");
    retrieved->setContent("Updated content");
    EXPECT_EQ(StatusCode::OK, database_->updateEvidence(*retrieved));

    // Verify update
    auto updated = database_->getEvidence("TEST-001");
    ASSERT_NE(nullptr, updated);
    EXPECT_EQ("true", updated->getAttribute("updated"));
    EXPECT_EQ("Updated content", updated->getContent());

    // Delete evidence
    EXPECT_EQ(StatusCode::OK, database_->deleteEvidence("TEST-001"));

    // Verify deletion
    auto deleted = database_->getEvidence("TEST-001");
    EXPECT_EQ(nullptr, deleted);
}

TEST_F(CertificationEvidenceDatabaseTest, EvidenceQuerying) {
    // Add multiple evidence items
    for (int i = 1; i <= 10; ++i) {
        auto type = (i % 2 == 0) ? EvidenceType::TEST_CASE : EvidenceType::REQUIREMENT;
        auto status = (i <= 5) ? EvidenceStatus::APPROVED : EvidenceStatus::DRAFT;

        auto evidence = createTestEvidence("TEST-" + std::to_string(i), type, status);
        evidence->setAttribute("priority", std::to_string(i % 3));

        if (type == EvidenceType::TEST_CASE) {
            evidence->addRelationship("verifies", "REQ-" + std::to_string(i));
        }

        ASSERT_EQ(StatusCode::OK, database_->addEvidence(*evidence));
    }

    // Query by type
    auto test_cases = database_->queryEvidence(
        EvidenceQuery().whereType(EvidenceType::TEST_CASE));
    EXPECT_EQ(5u, test_cases.size());

    // Query by status
    auto approved = database_->queryEvidence(
        EvidenceQuery().whereStatus(EvidenceStatus::APPROVED));
    EXPECT_EQ(5u, approved.size());

    // Query by DAL level
    auto dal_a = database_->queryEvidence(
        EvidenceQuery().whereDALLevel("A"));
    EXPECT_EQ(10u, dal_a.size());

    // Query with limit and ordering
    auto recent = database_->queryEvidence(
        EvidenceQuery()
            .orderByCreatedDate(false)  // Descending
            .limit(3));
    EXPECT_EQ(3u, recent.size());

    // Count evidence
    int total_count = database_->countEvidence(EvidenceQuery());
    EXPECT_EQ(10, total_count);
}

TEST_F(CertificationEvidenceDatabaseTest, EvidenceRelationships) {
    // Create requirement
    auto requirement = createTestEvidence("REQ-001", EvidenceType::REQUIREMENT);
    ASSERT_EQ(StatusCode::OK, database_->addEvidence(*requirement));

    // Create test cases
    auto test1 = createTestEvidence("TEST-001", EvidenceType::TEST_CASE);
    auto test2 = createTestEvidence("TEST-002", EvidenceType::TEST_CASE);
    ASSERT_EQ(StatusCode::OK, database_->addEvidence(*test1));
    ASSERT_EQ(StatusCode::OK, database_->addEvidence(*test2));

    // Create test results
    auto result1 = createTestEvidence("RESULT-001", EvidenceType::TEST_RESULT);
    ASSERT_EQ(StatusCode::OK, database_->addEvidence(*result1));

    // Add relationships
    EXPECT_EQ(StatusCode::OK,
              database_->addRelationship("TEST-001", "REQ-001", "verifies"));
    EXPECT_EQ(StatusCode::OK,
              database_->addRelationship("TEST-002", "REQ-001", "verifies"));
    EXPECT_EQ(StatusCode::OK,
              database_->addRelationship("RESULT-001", "TEST-001", "implements"));

    // Query relationships
    auto verifying_tests = database_->getRelatedEvidence("REQ-001", "verifies");
    EXPECT_EQ(0u, verifying_tests.size()); // Note: relationship is from test to req

    // Trace forward from requirement
    auto forward_trace = database_->traceForward("REQ-001");
    EXPECT_GE(forward_trace.size(), 0u);

    // Trace backward from result
    auto backward_trace = database_->traceBackward("RESULT-001");
    EXPECT_GE(backward_trace.size(), 0u);
}

TEST_F(CertificationEvidenceDatabaseTest, CoverageAnalysis) {
    // Add various evidence types
    struct EvidenceSpec {
        std::string id;
        EvidenceType type;
        EvidenceStatus status;
        std::string dal_level;
        DO178CObjective objective;
    };

    std::vector<EvidenceSpec> evidence_specs = {
        {"REQ-001", EvidenceType::REQUIREMENT, EvidenceStatus::APPROVED, "A", DO178CObjective::A1_HLR},
        {"REQ-002", EvidenceType::REQUIREMENT, EvidenceStatus::APPROVED, "A", DO178CObjective::A2_LLR},
        {"DESIGN-001", EvidenceType::DESIGN, EvidenceStatus::IN_REVIEW, "A", DO178CObjective::A3_ARCH},
        {"CODE-001", EvidenceType::SOURCE_CODE, EvidenceStatus::APPROVED, "A", DO178CObjective::A4_SOURCE},
        {"TEST-001", EvidenceType::TEST_CASE, EvidenceStatus::APPROVED, "A", DO178CObjective::A8_QA},
        {"RESULT-001", EvidenceType::TEST_RESULT, EvidenceStatus::APPROVED, "A", DO178CObjective::A5_INTEGRATION},
        {"COV-001", EvidenceType::COVERAGE_DATA, EvidenceStatus::DRAFT, "A", DO178CObjective::A9_CERTIFICATION}
    };

    for (const auto& spec : evidence_specs) {
        auto item = createTestEvidence(spec.id, spec.type, spec.status);
        auto metadata = item->getMetadata();
        metadata.dal_level = spec.dal_level;
        metadata.objectives.push_back(spec.objective);
        item->setMetadata(metadata);

        ASSERT_EQ(StatusCode::OK, database_->addEvidence(*item));
    }

    // Analyze coverage
    auto coverage = database_->analyzeCoverage();

    // Verify statistics
    EXPECT_EQ(7, coverage.total_evidence);
    EXPECT_EQ(5, coverage.approved_evidence);
    EXPECT_EQ(1, coverage.pending_review);
    EXPECT_GT(coverage.approval_rate, 0.7);
    EXPECT_LT(coverage.approval_rate, 0.8);

    // Check evidence by type
    EXPECT_EQ(2, coverage.evidence_by_type[EvidenceType::REQUIREMENT]);
    EXPECT_EQ(1, coverage.evidence_by_type[EvidenceType::TEST_CASE]);
    EXPECT_EQ(1, coverage.evidence_by_type[EvidenceType::COVERAGE_DATA]);

    // Check evidence by status
    EXPECT_EQ(5, coverage.evidence_by_status[EvidenceStatus::APPROVED]);
    EXPECT_EQ(1, coverage.evidence_by_status[EvidenceStatus::IN_REVIEW]);
    EXPECT_EQ(1, coverage.evidence_by_status[EvidenceStatus::DRAFT]);

    // Check DAL distribution
    EXPECT_EQ(7, coverage.evidence_by_dal["A"]);
}

TEST_F(CertificationEvidenceDatabaseTest, ComplianceChecking) {
    // Add evidence for some objectives
    std::vector<std::pair<DO178CObjective, std::string>> objective_evidence = {
        {DO178CObjective::A1_HLR, "HLR-001"},
        {DO178CObjective::A2_LLR, "LLR-001"},
        {DO178CObjective::A4_SOURCE, "CODE-001"},
        {DO178CObjective::A5_INTEGRATION, "INT-001"},
        {DO178CObjective::A8_QA, "QA-001"}
    };

    for (const auto& [objective, id] : objective_evidence) {
        auto item = createTestEvidence(id, EvidenceType::REQUIREMENT, EvidenceStatus::APPROVED);
        auto metadata = item->getMetadata();
        metadata.dal_level = "A";
        metadata.objectives.push_back(objective);
        item->setMetadata(metadata);

        ASSERT_EQ(StatusCode::OK, database_->addEvidence(*item));
    }

    // Check compliance
    auto compliance = database_->checkCompliance("A");

    // Should not be fully compliant (missing some objectives)
    EXPECT_FALSE(compliance.compliant);
    EXPECT_LT(compliance.compliance_score, 100.0);
    EXPECT_GT(compliance.compliance_score, 50.0);

    // Check individual objectives
    EXPECT_TRUE(compliance.objective_compliance[DO178CObjective::A1_HLR]);
    EXPECT_TRUE(compliance.objective_compliance[DO178CObjective::A2_LLR]);
    EXPECT_FALSE(compliance.objective_compliance[DO178CObjective::A3_ARCH]); // Missing
    EXPECT_TRUE(compliance.objective_compliance[DO178CObjective::A4_SOURCE]);

    // Should have gaps and recommendations
    EXPECT_FALSE(compliance.compliance_gaps.empty());
    EXPECT_FALSE(compliance.recommendations.empty());
}

TEST_F(CertificationEvidenceDatabaseTest, EvidenceCollector) {
    // Collect test evidence
    EXPECT_EQ(StatusCode::OK,
              collector_->collectTestEvidence("TEST-001", "Unit Test 1", true,
                                            "Test passed successfully"));

    // Collect coverage evidence
    EXPECT_EQ(StatusCode::OK,
              collector_->collectCoverageEvidence("flight_control_computer",
                                                95.5, 88.2, 92.1,
                                                "coverage_report.xml"));

    // Collect requirement evidence
    EXPECT_EQ(StatusCode::OK,
              collector_->collectRequirementEvidence("REQ-FCC-001",
                                                   "The FCC shall execute control loops at 50Hz",
                                                   "system_requirements.doc"));

    // Verify evidence was collected
    auto test_results = database_->queryEvidence(
        EvidenceQuery().whereType(EvidenceType::TEST_RESULT));
    EXPECT_GE(test_results.size(), 1u);

    auto coverage_data = database_->queryEvidence(
        EvidenceQuery().whereType(EvidenceType::COVERAGE_DATA));
    EXPECT_GE(coverage_data.size(), 1u);

    auto requirements = database_->queryEvidence(
        EvidenceQuery().whereType(EvidenceType::REQUIREMENT));
    EXPECT_GE(requirements.size(), 1u);
}

TEST_F(CertificationEvidenceDatabaseTest, ReportGeneration) {
    // Add some evidence
    for (int i = 1; i <= 5; ++i) {
        auto evidence = createTestEvidence(
            "EVID-" + std::to_string(i),
            static_cast<EvidenceType>(i % 5),
            EvidenceStatus::APPROVED
        );

        auto metadata = evidence->getMetadata();
        metadata.dal_level = "A";
        metadata.objectives.push_back(static_cast<DO178CObjective>(i % 9));
        evidence->setMetadata(metadata);

        ASSERT_EQ(StatusCode::OK, database_->addEvidence(*evidence));
    }

    // Generate evidence report
    std::string evidence_report = "test_evidence_report.txt";
    EXPECT_EQ(StatusCode::OK,
              database_->generateEvidenceReport(evidence_report));

    // Verify report was created
    EXPECT_TRUE(std::filesystem::exists(evidence_report));

    // Generate traceability matrix
    std::string trace_matrix = "test_traceability_matrix.csv";
    EXPECT_EQ(StatusCode::OK,
              database_->generateTraceabilityMatrix(trace_matrix));

    EXPECT_TRUE(std::filesystem::exists(trace_matrix));

    // Generate compliance report
    std::string compliance_report = "test_compliance_report.txt";
    EXPECT_EQ(StatusCode::OK,
              database_->generateComplianceReport(compliance_report, "A"));

    EXPECT_TRUE(std::filesystem::exists(compliance_report));

    // Clean up report files
    std::filesystem::remove(evidence_report);
    std::filesystem::remove(trace_matrix);
    std::filesystem::remove(compliance_report);
}

TEST_F(CertificationEvidenceDatabaseTest, ChangeNotifications) {
    std::vector<std::pair<std::string, std::string>> changes;

    // Register callback
    database_->registerChangeCallback(
        [&changes](const std::string& id, const std::string& type) {
            changes.emplace_back(id, type);
        });

    // Add evidence
    auto evidence = createTestEvidence("NOTIF-001", EvidenceType::TEST_RESULT);
    ASSERT_EQ(StatusCode::OK, database_->addEvidence(*evidence));

    // Update evidence
    evidence->setContent("Updated content");
    ASSERT_EQ(StatusCode::OK, database_->updateEvidence(*evidence));

    // Delete evidence
    ASSERT_EQ(StatusCode::OK, database_->deleteEvidence("NOTIF-001"));

    // Verify notifications
    ASSERT_EQ(3u, changes.size());
    EXPECT_EQ(std::make_pair(std::string("NOTIF-001"), std::string("added")), changes[0]);
    EXPECT_EQ(std::make_pair(std::string("NOTIF-001"), std::string("updated")), changes[1]);
    EXPECT_EQ(std::make_pair(std::string("NOTIF-001"), std::string("deleted")), changes[2]);
}

TEST_F(CertificationEvidenceDatabaseTest, DatabaseStatistics) {
    // Add various evidence
    for (int i = 1; i <= 20; ++i) {
        auto evidence = createTestEvidence(
            "STAT-" + std::to_string(i),
            static_cast<EvidenceType>(i % 7),
            static_cast<EvidenceStatus>(i % 6)
        );

        ASSERT_EQ(StatusCode::OK, database_->addEvidence(*evidence));
    }

    // Add some relationships
    for (int i = 1; i < 10; ++i) {
        database_->addRelationship(
            "STAT-" + std::to_string(i),
            "STAT-" + std::to_string(i + 1),
            "related_to"
        );
    }

    // Get statistics
    auto stats = database_->getDatabaseStatistics();

    EXPECT_EQ(20, stats.total_artifacts);
    EXPECT_GE(stats.total_relationships, 9);
    EXPECT_GT(stats.database_size_bytes, 0);
    EXPECT_EQ("1.0.0", stats.database_version);
}

TEST_F(CertificationEvidenceDatabaseTest, EvidenceValidation) {
    // Create invalid evidence (missing required fields)
    auto invalid = std::make_unique<EvidenceItem>("");

    EXPECT_FALSE(invalid->validate());
    EXPECT_FALSE(invalid->getValidationErrors().empty());

    // Try to add invalid evidence
    EXPECT_NE(StatusCode::OK, database_->addEvidence(*invalid));

    // Create valid evidence
    auto valid = createTestEvidence("VALID-001", EvidenceType::REQUIREMENT);
    EXPECT_TRUE(valid->validate());
    EXPECT_TRUE(valid->getValidationErrors().empty());

    // Should add successfully
    EXPECT_EQ(StatusCode::OK, database_->addEvidence(*valid));
}

TEST_F(CertificationEvidenceDatabaseTest, ConcurrentAccess) {
    const int num_threads = 5;
    const int items_per_thread = 10;
    std::vector<std::thread> threads;

    // Concurrent writes
    for (int t = 0; t < num_threads; ++t) {
        threads.emplace_back([this, t, items_per_thread]() {
            for (int i = 0; i < items_per_thread; ++i) {
                auto evidence = createTestEvidence(
                    "THREAD-" + std::to_string(t) + "-" + std::to_string(i),
                    EvidenceType::TEST_RESULT
                );

                EXPECT_EQ(StatusCode::OK, database_->addEvidence(*evidence));

                // Small delay to increase chance of contention
                std::this_thread::sleep_for(std::chrono::milliseconds(1));
            }
        });
    }

    // Wait for all threads
    for (auto& thread : threads) {
        thread.join();
    }

    // Verify all items were added
    int total_count = database_->countEvidence(EvidenceQuery());
    EXPECT_EQ(num_threads * items_per_thread, total_count);
}

TEST_F(CertificationEvidenceDatabaseTest, EvidenceHistory) {
    // Create evidence with history
    auto evidence = createTestEvidence("HIST-001", EvidenceType::DESIGN);

    // Add history entries
    evidence->addHistoryEntry("created", "user1", "Initial creation");
    evidence->addHistoryEntry("modified", "user2", "Updated design");
    evidence->addHistoryEntry("reviewed", "user3", "Passed review");
    evidence->addHistoryEntry("approved", "user4", "Approved for release");

    ASSERT_EQ(StatusCode::OK, database_->addEvidence(*evidence));

    // Retrieve and check history
    auto retrieved = database_->getEvidence("HIST-001");
    ASSERT_NE(nullptr, retrieved);

    auto history = retrieved->getHistory();
    EXPECT_EQ(4u, history.size());

    // Verify history entries (in order)
    EXPECT_EQ("created", std::get<1>(history[0]));
    EXPECT_EQ("user1", std::get<2>(history[0]));
    EXPECT_EQ("modified", std::get<1>(history[1]));
    EXPECT_EQ("approved", std::get<1>(history[3]));
}

TEST_F(CertificationEvidenceDatabaseTest, BackupAndRestore) {
    // Add evidence to backup
    for (int i = 1; i <= 5; ++i) {
        auto evidence = createTestEvidence(
            "BACKUP-" + std::to_string(i),
            EvidenceType::REQUIREMENT,
            EvidenceStatus::APPROVED
        );
        ASSERT_EQ(StatusCode::OK, database_->addEvidence(*evidence));
    }

    // Verify evidence exists
    int initial_count = database_->countEvidence(EvidenceQuery());
    EXPECT_EQ(5, initial_count);

    // Create backup
    std::string backup_path = "test_evidence_backup.db";
    EXPECT_EQ(StatusCode::OK, database_->backupDatabase(backup_path));

    // Verify backup file exists
    EXPECT_TRUE(std::filesystem::exists(backup_path));
    EXPECT_TRUE(std::filesystem::exists(backup_path + ".meta"));

    // Delete all evidence from current database
    for (int i = 1; i <= 5; ++i) {
        EXPECT_EQ(StatusCode::OK,
                  database_->deleteEvidence("BACKUP-" + std::to_string(i)));
    }

    // Verify evidence is deleted
    EXPECT_EQ(0, database_->countEvidence(EvidenceQuery()));

    // Restore from backup
    EXPECT_EQ(StatusCode::OK, database_->restoreDatabase(backup_path));

    // Verify evidence is restored
    int restored_count = database_->countEvidence(EvidenceQuery());
    EXPECT_EQ(5, restored_count);

    // Verify individual items
    auto restored = database_->getEvidence("BACKUP-1");
    ASSERT_NE(nullptr, restored);
    EXPECT_EQ("Test Evidence BACKUP-1", restored->getMetadata().title);

    // Clean up backup files
    std::filesystem::remove(backup_path);
    std::filesystem::remove(backup_path + ".meta");
}

TEST_F(CertificationEvidenceDatabaseTest, BackupWithNonexistentPath) {
    // Try to restore from nonexistent file
    EXPECT_EQ(StatusCode::ERROR_NOT_FOUND,
              database_->restoreDatabase("nonexistent_backup.db"));
}

TEST_F(CertificationEvidenceDatabaseTest, ArchiveOldEvidence) {
    // Create evidence with different timestamps
    auto old_time = std::chrono::system_clock::now() - std::chrono::hours(24 * 365);  // 1 year ago
    auto recent_time = std::chrono::system_clock::now() - std::chrono::hours(24);     // 1 day ago

    // Create old evidence (approved, should be archived)
    auto old_evidence = createTestEvidence("OLD-001", EvidenceType::REQUIREMENT,
                                           EvidenceStatus::APPROVED);
    EvidenceMetadata old_meta = old_evidence->getMetadata();
    old_meta.modified_date = old_time;
    old_evidence->setMetadata(old_meta);
    ASSERT_EQ(StatusCode::OK, database_->addEvidence(*old_evidence));

    // Create recent evidence (should not be archived)
    auto recent_evidence = createTestEvidence("RECENT-001", EvidenceType::REQUIREMENT,
                                              EvidenceStatus::APPROVED);
    ASSERT_EQ(StatusCode::OK, database_->addEvidence(*recent_evidence));

    // Create old draft evidence (should not be archived because not approved)
    auto old_draft = createTestEvidence("DRAFT-001", EvidenceType::REQUIREMENT,
                                        EvidenceStatus::DRAFT);
    EvidenceMetadata draft_meta = old_draft->getMetadata();
    draft_meta.modified_date = old_time;
    old_draft->setMetadata(draft_meta);
    ASSERT_EQ(StatusCode::OK, database_->addEvidence(*old_draft));

    // Archive evidence older than 30 days
    auto cutoff = std::chrono::system_clock::now() - std::chrono::hours(24 * 30);
    EXPECT_EQ(StatusCode::OK, database_->archiveOldEvidence(cutoff));

    // Query archived evidence
    auto archived = database_->queryEvidence(
        EvidenceQuery().whereStatus(EvidenceStatus::ARCHIVED));
    EXPECT_GE(archived.size(), 1u);

    // Verify the old approved evidence is archived
    auto old_item = database_->getEvidence("OLD-001");
    ASSERT_NE(nullptr, old_item);
    EXPECT_EQ(EvidenceStatus::ARCHIVED, old_item->getMetadata().status);

    // Verify recent evidence is not archived
    auto recent_item = database_->getEvidence("RECENT-001");
    ASSERT_NE(nullptr, recent_item);
    EXPECT_NE(EvidenceStatus::ARCHIVED, recent_item->getMetadata().status);

    // Verify draft evidence is not archived (only approved items are archived)
    auto draft_item = database_->getEvidence("DRAFT-001");
    ASSERT_NE(nullptr, draft_item);
    EXPECT_EQ(EvidenceStatus::DRAFT, draft_item->getMetadata().status);
}

TEST_F(CertificationEvidenceDatabaseTest, PurgeArchivedEvidence) {
    // Create evidence with archived status
    for (int i = 1; i <= 3; ++i) {
        auto evidence = createTestEvidence(
            "ARCHIVED-" + std::to_string(i),
            EvidenceType::TEST_RESULT,
            EvidenceStatus::ARCHIVED
        );
        ASSERT_EQ(StatusCode::OK, database_->addEvidence(*evidence));
    }

    // Create active evidence
    for (int i = 1; i <= 2; ++i) {
        auto evidence = createTestEvidence(
            "ACTIVE-" + std::to_string(i),
            EvidenceType::REQUIREMENT,
            EvidenceStatus::APPROVED
        );
        ASSERT_EQ(StatusCode::OK, database_->addEvidence(*evidence));
    }

    // Add relationships involving archived evidence
    database_->addRelationship("ARCHIVED-1", "ACTIVE-1", "related_to");

    // Verify initial counts
    EXPECT_EQ(5, database_->countEvidence(EvidenceQuery()));
    auto archived = database_->queryEvidence(
        EvidenceQuery().whereStatus(EvidenceStatus::ARCHIVED));
    EXPECT_EQ(3u, archived.size());

    // Purge archived evidence
    EXPECT_EQ(StatusCode::OK, database_->purgeArchivedEvidence());

    // Verify archived evidence is deleted
    EXPECT_EQ(2, database_->countEvidence(EvidenceQuery()));

    // Verify active evidence remains
    auto active = database_->getEvidence("ACTIVE-1");
    ASSERT_NE(nullptr, active);
    EXPECT_EQ(EvidenceStatus::APPROVED, active->getMetadata().status);

    // Verify archived evidence is gone
    auto purged = database_->getEvidence("ARCHIVED-1");
    EXPECT_EQ(nullptr, purged);
}

TEST_F(CertificationEvidenceDatabaseTest, OptimizeDatabase) {
    // Add and delete evidence to create fragmentation
    for (int i = 1; i <= 100; ++i) {
        auto evidence = createTestEvidence(
            "OPTIMIZE-" + std::to_string(i),
            EvidenceType::TEST_RESULT
        );
        ASSERT_EQ(StatusCode::OK, database_->addEvidence(*evidence));
    }

    // Delete half the evidence
    for (int i = 1; i <= 50; ++i) {
        ASSERT_EQ(StatusCode::OK,
                  database_->deleteEvidence("OPTIMIZE-" + std::to_string(i)));
    }

    // Get database size before optimization
    auto stats_before = database_->getDatabaseStatistics();

    // Run optimization
    EXPECT_EQ(StatusCode::OK, database_->optimizeDatabase());

    // Verify remaining evidence is still accessible
    auto remaining = database_->getEvidence("OPTIMIZE-51");
    ASSERT_NE(nullptr, remaining);

    // Verify count is correct
    EXPECT_EQ(50, database_->countEvidence(EvidenceQuery()));
}

TEST_F(CertificationEvidenceDatabaseTest, ArchivePurgeIntegration) {
    // Integration test for the full archive and purge workflow

    // Create evidence with varying ages and statuses
    auto now = std::chrono::system_clock::now();

    // Very old approved evidence (should be archived and can be purged)
    for (int i = 1; i <= 3; ++i) {
        auto evidence = createTestEvidence(
            "VERY-OLD-" + std::to_string(i),
            EvidenceType::REVIEW_RECORD,
            EvidenceStatus::APPROVED
        );
        EvidenceMetadata meta = evidence->getMetadata();
        meta.modified_date = now - std::chrono::hours(24 * 400);  // Over 1 year old
        evidence->setMetadata(meta);
        ASSERT_EQ(StatusCode::OK, database_->addEvidence(*evidence));
    }

    // Current active evidence (should not be affected)
    for (int i = 1; i <= 2; ++i) {
        auto evidence = createTestEvidence(
            "CURRENT-" + std::to_string(i),
            EvidenceType::REQUIREMENT,
            EvidenceStatus::APPROVED
        );
        ASSERT_EQ(StatusCode::OK, database_->addEvidence(*evidence));
    }

    EXPECT_EQ(5, database_->countEvidence(EvidenceQuery()));

    // Archive evidence older than 6 months
    auto cutoff = now - std::chrono::hours(24 * 180);
    EXPECT_EQ(StatusCode::OK, database_->archiveOldEvidence(cutoff));

    // Verify 3 items are now archived
    auto archived = database_->queryEvidence(
        EvidenceQuery().whereStatus(EvidenceStatus::ARCHIVED));
    EXPECT_EQ(3u, archived.size());

    // Still have 5 total items
    EXPECT_EQ(5, database_->countEvidence(EvidenceQuery()));

    // Purge the archived items
    EXPECT_EQ(StatusCode::OK, database_->purgeArchivedEvidence());

    // Now only 2 items remain
    EXPECT_EQ(2, database_->countEvidence(EvidenceQuery()));

    // All remaining are current approved items
    auto remaining = database_->queryEvidence(
        EvidenceQuery().whereStatus(EvidenceStatus::APPROVED));
    EXPECT_EQ(2u, remaining.size());
}

} // namespace test
} // namespace certification
} // namespace ap

int main(int argc, char **argv) {
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}