/**
 * @file test_partition_isolation_runtime_enforcer.cpp
 * @brief Unit tests for DR-FCC-05 Partition Isolation Runtime Enforcement
 *
 * Tests the PartitionIsolationRuntimeEnforcer implementation to ensure compliance
 * with DR-FCC-05 requirements for partition isolation in the FCC.
 *
 * DO-178C DAL-A Test Coverage:
 *   Configuration dependent enforcement via enable_mpu_protection
 *   Temporal isolation enforcement (~40% coverage)
 *   Resource isolation enforcement (~30% coverage)
 *   No kernel/RTOS integration (user space enforcement)
 *   Certification evidence generation
 *
 * @requirement DR-FCC-05 Partition isolation runtime enforcement
 */

#include <gtest/gtest.h>
#include <gmock/gmock.h>
#include "../../src/advanced_fault_handling/partition_isolation_runtime_enforcer.h"
#include "../../src/advanced_fault_handling/mpu_configuration.h"
#include "../../src/advanced_fault_handling/time_partition_scheduler.h"
#include "../../src/advanced_fault_handling/arinc653_partition_manager.h"
#include <chrono>
#include <thread>

using namespace autopilot;
using namespace autopilot::isolation;
using namespace testing;

/**
 * @brief Mock MPU Configuration for testing
 */
class MockMPUConfiguration : public mpu::MPUConfiguration {
public:
    MOCK_METHOD(bool, perform_self_test, (), ());
    MOCK_METHOD(mpu::MPUConfiguration::MPUStatistics, get_statistics, (), (const));
};

/**
 * @brief Mock Integrated Partition Manager for testing
 */
class MockIntegratedPartitionManager : public arinc653::IntegratedPartitionManager {
public:
    MOCK_METHOD(arinc653::ErrorCode, warm_restart_partition,
                (arinc653::PartitionId partition_id), (override));
};

/**
 * @brief Test fixture for PartitionIsolationRuntimeEnforcer tests
 */
class PartitionIsolationRuntimeEnforcerTest : public ::testing::Test {
protected:
    void SetUp() override {
        enforcer_ = std::make_unique<PartitionIsolationRuntimeEnforcer>();

        mock_mpu_ = std::make_unique<MockMPUConfiguration>();
        mock_partition_manager_ = std::make_unique<MockIntegratedPartitionManager>();

        ON_CALL(*mock_mpu_, perform_self_test())
            .WillByDefault(Return(true));

        mpu::MPUConfiguration::MPUStatistics stats{};
        stats.active_regions_count = 8;
        ON_CALL(*mock_mpu_, get_statistics())
            .WillByDefault(Return(stats));
    }

    void TearDown() override {
        if (enforcer_) {
            enforcer_->shutdown();
        }
    }

    std::unique_ptr<PartitionIsolationRuntimeEnforcer> enforcer_;
    std::unique_ptr<MockMPUConfiguration> mock_mpu_;
    std::unique_ptr<MockIntegratedPartitionManager> mock_partition_manager_;
};

/**
 * @test Verify enforcer initialization with default config
 * @requirement DR-FCC-05
 */
TEST_F(PartitionIsolationRuntimeEnforcerTest, InitializeWithDefaultConfig) {
    PartitionIsolationConfigBuilder builder;
    auto config = builder
        .enableMPUProtection(false)
        .enableTemporalIsolation(true)
        .enableResourceIsolation(true)
        .build();

    EXPECT_TRUE(enforcer_->initialize(config));
}

/**
 * @test Verify enforcer initialization with MPU protection enabled
 * @requirement DR-FCC-05
 */
TEST_F(PartitionIsolationRuntimeEnforcerTest, InitializeWithMPUProtection) {
    PartitionIsolationConfigBuilder builder;
    auto config = builder
        .enableMPUProtection(true)
        .build();

    enforcer_->setMPUConfiguration(mock_mpu_.get());

    EXPECT_TRUE(enforcer_->initialize(config));
    EXPECT_TRUE(enforcer_->isMPUProtectionEnabled());
}

/**
 * @test Verify MPU protection is configuration dependent
 * @requirement DR-FCC-05
 */
TEST_F(PartitionIsolationRuntimeEnforcerTest, MPUProtectionConfigurationDependent) {
    PartitionIsolationConfigBuilder builder;
    auto config_disabled = builder
        .enableMPUProtection(false)
        .build();

    EXPECT_TRUE(enforcer_->initialize(config_disabled));
    EXPECT_FALSE(enforcer_->isMPUProtectionEnabled());

    enforcer_->shutdown();
    enforcer_ = std::make_unique<PartitionIsolationRuntimeEnforcer>();

    auto config_enabled = builder
        .enableMPUProtection(true)
        .build();

    enforcer_->setMPUConfiguration(mock_mpu_.get());
    EXPECT_TRUE(enforcer_->initialize(config_enabled));
    EXPECT_TRUE(enforcer_->isMPUProtectionEnabled());
}

/**
 * @test Verify partition registration
 * @requirement DR-FCC-05
 */
TEST_F(PartitionIsolationRuntimeEnforcerTest, RegisterPartition) {
    PartitionIsolationConfigBuilder builder;
    auto config = builder
        .enableMPUProtection(false)
        .build();

    ASSERT_TRUE(enforcer_->initialize(config));

    PartitionId partition_id = 1;
    size_t memory_budget = 1024 * 1024;
    SystemTime cpu_budget = std::chrono::milliseconds(10);

    EXPECT_TRUE(enforcer_->registerPartition(partition_id, memory_budget, cpu_budget));

    EXPECT_FALSE(enforcer_->registerPartition(partition_id, memory_budget, cpu_budget));
}

/**
 * @test Verify partition unregistration
 * @requirement DR-FCC-05
 */
TEST_F(PartitionIsolationRuntimeEnforcerTest, UnregisterPartition) {
    PartitionIsolationConfigBuilder builder;
    auto config = builder.enableMPUProtection(false).build();

    ASSERT_TRUE(enforcer_->initialize(config));

    PartitionId partition_id = 1;
    ASSERT_TRUE(enforcer_->registerPartition(partition_id, 1024, std::chrono::milliseconds(10)));

    EXPECT_TRUE(enforcer_->unregisterPartition(partition_id));

    EXPECT_FALSE(enforcer_->unregisterPartition(partition_id));
}

/**
 * @test Verify enforcement start and stop
 * @requirement DR-FCC-05
 */
TEST_F(PartitionIsolationRuntimeEnforcerTest, EnforcementStartStop) {
    PartitionIsolationConfigBuilder builder;
    auto config = builder.enableMPUProtection(false).build();

    ASSERT_TRUE(enforcer_->initialize(config));

    EXPECT_FALSE(enforcer_->isEnforcementActive());

    EXPECT_TRUE(enforcer_->startEnforcement());
    EXPECT_TRUE(enforcer_->isEnforcementActive());

    EXPECT_FALSE(enforcer_->startEnforcement());

    enforcer_->stopEnforcement();
    EXPECT_FALSE(enforcer_->isEnforcementActive());
}

/**
 * @test Verify temporal isolation checking
 * @requirement DR-FCC-05
 */
TEST_F(PartitionIsolationRuntimeEnforcerTest, TemporalIsolationCheck) {
    PartitionIsolationConfigBuilder builder;
    auto config = builder
        .enableMPUProtection(false)
        .enableTemporalIsolation(true)
        .setMaxDeadlineMisses(3)
        .build();

    ASSERT_TRUE(enforcer_->initialize(config));

    PartitionId partition_id = 1;
    SystemTime cpu_budget = std::chrono::milliseconds(10);
    ASSERT_TRUE(enforcer_->registerPartition(partition_id, 1024, cpu_budget));

    EXPECT_TRUE(enforcer_->checkTemporalIsolation(
        partition_id,
        std::chrono::milliseconds(5),
        true
    ));

    EXPECT_TRUE(enforcer_->checkTemporalIsolation(
        partition_id,
        std::chrono::milliseconds(5),
        false
    ));

    EXPECT_TRUE(enforcer_->checkTemporalIsolation(
        partition_id,
        std::chrono::milliseconds(5),
        false
    ));

    EXPECT_FALSE(enforcer_->checkTemporalIsolation(
        partition_id,
        std::chrono::milliseconds(5),
        false
    ));
}

/**
 * @test Verify resource isolation checking
 * @requirement DR-FCC-05
 */
TEST_F(PartitionIsolationRuntimeEnforcerTest, ResourceIsolationCheck) {
    PartitionIsolationConfigBuilder builder;
    auto config = builder
        .enableMPUProtection(false)
        .enableResourceIsolation(true)
        .build();

    ASSERT_TRUE(enforcer_->initialize(config));

    PartitionId partition_id = 1;
    size_t memory_budget = 1024;
    ASSERT_TRUE(enforcer_->registerPartition(partition_id, memory_budget, std::chrono::milliseconds(10)));

    EXPECT_TRUE(enforcer_->checkResourceIsolation(partition_id, 512, 1000));

    EXPECT_FALSE(enforcer_->checkResourceIsolation(partition_id, 2048, 1000));
}

/**
 * @test Verify execution tracking
 * @requirement DR-FCC-05
 */
TEST_F(PartitionIsolationRuntimeEnforcerTest, ExecutionTracking) {
    PartitionIsolationConfigBuilder builder;
    auto config = builder.enableMPUProtection(false).build();

    ASSERT_TRUE(enforcer_->initialize(config));

    PartitionId partition_id = 1;
    ASSERT_TRUE(enforcer_->registerPartition(partition_id, 1024, std::chrono::milliseconds(100)));

    enforcer_->recordExecutionStart(partition_id);

    std::this_thread::sleep_for(std::chrono::milliseconds(5));

    enforcer_->recordExecutionEnd(partition_id, true);

    auto metrics = enforcer_->getTemporalMetrics(partition_id);
    EXPECT_EQ(metrics.total_activations, 1u);
    EXPECT_EQ(metrics.deadline_misses, 0u);
    EXPECT_GT(metrics.average_execution_time.count(), 0);
}

/**
 * @test Verify deadline miss tracking
 * @requirement DR-FCC-05
 */
TEST_F(PartitionIsolationRuntimeEnforcerTest, DeadlineMissTracking) {
    PartitionIsolationConfigBuilder builder;
    auto config = builder.enableMPUProtection(false).build();

    ASSERT_TRUE(enforcer_->initialize(config));

    PartitionId partition_id = 1;
    ASSERT_TRUE(enforcer_->registerPartition(partition_id, 1024, std::chrono::milliseconds(100)));

    enforcer_->recordExecutionStart(partition_id);
    enforcer_->recordExecutionEnd(partition_id, false);

    auto metrics = enforcer_->getTemporalMetrics(partition_id);
    EXPECT_EQ(metrics.deadline_misses, 1u);
    EXPECT_GT(metrics.deadline_miss_rate, 0.0);
}

/**
 * @test Verify temporal isolation coverage is ~40%
 * @requirement DR-FCC-05
 */
TEST_F(PartitionIsolationRuntimeEnforcerTest, TemporalIsolationCoverage) {
    PartitionIsolationConfigBuilder builder;
    auto config = builder
        .enableMPUProtection(false)
        .enableTemporalIsolation(true)
        .build();

    EXPECT_DOUBLE_EQ(config.temporal_isolation_coverage, 0.40);
}

/**
 * @test Verify resource isolation coverage is ~30%
 * @requirement DR-FCC-05
 */
TEST_F(PartitionIsolationRuntimeEnforcerTest, ResourceIsolationCoverage) {
    PartitionIsolationConfigBuilder builder;
    auto config = builder
        .enableMPUProtection(false)
        .enableResourceIsolation(true)
        .build();

    EXPECT_DOUBLE_EQ(config.resource_isolation_coverage, 0.30);
}

/**
 * @test Verify violation callback invocation
 * @requirement DR-FCC-05
 */
TEST_F(PartitionIsolationRuntimeEnforcerTest, ViolationCallbackInvoked) {
    PartitionIsolationConfigBuilder builder;
    auto config = builder
        .enableMPUProtection(false)
        .enableTemporalIsolation(true)
        .setMaxDeadlineMisses(1)
        .build();

    ASSERT_TRUE(enforcer_->initialize(config));

    PartitionId partition_id = 1;
    ASSERT_TRUE(enforcer_->registerPartition(partition_id, 1024, std::chrono::milliseconds(10)));

    bool callback_invoked = false;
    PartitionId received_partition_id = 0;
    TemporalViolationType received_type;

    enforcer_->registerTemporalViolationCallback(
        [&](PartitionId id, TemporalViolationType type, const std::string&) {
            callback_invoked = true;
            received_partition_id = id;
            received_type = type;
        });

    enforcer_->checkTemporalIsolation(partition_id, std::chrono::milliseconds(5), false);

    EXPECT_TRUE(callback_invoked);
    EXPECT_EQ(received_partition_id, partition_id);
    EXPECT_EQ(received_type, TemporalViolationType::DEADLINE_MISS);
}

/**
 * @test Verify violation history recording
 * @requirement DR-FCC-05
 */
TEST_F(PartitionIsolationRuntimeEnforcerTest, ViolationHistoryRecording) {
    PartitionIsolationConfigBuilder builder;
    auto config = builder
        .enableMPUProtection(false)
        .setMaxDeadlineMisses(1)
        .build();

    ASSERT_TRUE(enforcer_->initialize(config));

    PartitionId partition_id = 1;
    ASSERT_TRUE(enforcer_->registerPartition(partition_id, 1024, std::chrono::milliseconds(10)));

    auto history_before = enforcer_->getViolationHistory(100);
    EXPECT_TRUE(history_before.empty());

    enforcer_->checkTemporalIsolation(partition_id, std::chrono::milliseconds(5), false);

    auto history_after = enforcer_->getViolationHistory(100);
    EXPECT_EQ(history_after.size(), 1u);
    EXPECT_EQ(history_after[0].partition_id, partition_id);
    EXPECT_EQ(history_after[0].category, IsolationViolationEvent::Category::TEMPORAL);

    enforcer_->clearViolationHistory();
    auto history_cleared = enforcer_->getViolationHistory(100);
    EXPECT_TRUE(history_cleared.empty());
}

/**
 * @test Verify automatic recovery callback
 * @requirement DR-FCC-05
 */
TEST_F(PartitionIsolationRuntimeEnforcerTest, AutomaticRecovery) {
    PartitionIsolationConfigBuilder builder;
    auto config = builder
        .enableMPUProtection(false)
        .enableAutomaticRecovery(true)
        .setMaxDeadlineMisses(1)
        .build();

    ASSERT_TRUE(enforcer_->initialize(config));

    PartitionId partition_id = 1;
    ASSERT_TRUE(enforcer_->registerPartition(partition_id, 1024, std::chrono::milliseconds(10)));

    bool recovery_invoked = false;
    enforcer_->registerRecoveryCallback(
        [&recovery_invoked](PartitionId, uint32_t) {
            recovery_invoked = true;
            return true;
        });

    enforcer_->checkTemporalIsolation(partition_id, std::chrono::milliseconds(5), false);

    EXPECT_TRUE(recovery_invoked);
}

/**
 * @test Verify enforcement statistics tracking
 * @requirement DR-FCC-05
 */
TEST_F(PartitionIsolationRuntimeEnforcerTest, StatisticsTracking) {
    PartitionIsolationConfigBuilder builder;
    auto config = builder
        .enableMPUProtection(false)
        .enableTemporalIsolation(true)
        .build();

    ASSERT_TRUE(enforcer_->initialize(config));
    ASSERT_TRUE(enforcer_->startEnforcement());

    std::this_thread::sleep_for(std::chrono::milliseconds(20));

    auto stats = enforcer_->getStatistics();
    EXPECT_GT(stats.total_checks, 0u);

    enforcer_->resetStatistics();
    stats = enforcer_->getStatistics();
    EXPECT_EQ(stats.total_checks, 0u);

    enforcer_->stopEnforcement();
}

/**
 * @test Verify certification evidence generation
 * @requirement DR-FCC-05
 */
TEST_F(PartitionIsolationRuntimeEnforcerTest, GenerateCertificationEvidence) {
    PartitionIsolationConfigBuilder builder;
    auto config = builder
        .enableMPUProtection(false)
        .enableTemporalIsolation(true)
        .enableResourceIsolation(true)
        .enableCertificationEvidence(true)
        .build();

    ASSERT_TRUE(enforcer_->initialize(config));

    PartitionId partition_id = 1;
    ASSERT_TRUE(enforcer_->registerPartition(partition_id, 1024, std::chrono::milliseconds(10)));

    enforcer_->recordExecutionStart(partition_id);
    enforcer_->recordExecutionEnd(partition_id, true);

    auto evidence = enforcer_->generateCertificationEvidence();

    EXPECT_EQ(evidence.requirement_id, "DR-FCC-05");
    EXPECT_EQ(evidence.dal_level, "DAL-A");
    EXPECT_DOUBLE_EQ(evidence.temporal_isolation_coverage, 0.40);
    EXPECT_DOUBLE_EQ(evidence.resource_isolation_coverage, 0.30);
    EXPECT_FALSE(evidence.temporal_metrics.empty());
    EXPECT_FALSE(evidence.verification_notes.empty());
}

/**
 * @test Verify certification report generation
 * @requirement DR-FCC-05
 */
TEST_F(PartitionIsolationRuntimeEnforcerTest, GenerateCertificationReport) {
    PartitionIsolationConfigBuilder builder;
    auto config = builder
        .enableMPUProtection(false)
        .build();

    ASSERT_TRUE(enforcer_->initialize(config));

    std::string report = enforcer_->generateCertificationReport();

    EXPECT_NE(report.find("DR-FCC-05"), std::string::npos);
    EXPECT_NE(report.find("Partition Isolation Runtime Enforcement"), std::string::npos);
    EXPECT_NE(report.find("enable_mpu_protection"), std::string::npos);
    EXPECT_NE(report.find("Temporal isolation"), std::string::npos);
    EXPECT_NE(report.find("Resource isolation"), std::string::npos);
    EXPECT_NE(report.find("No kernel/RTOS integration"), std::string::npos);
    EXPECT_NE(report.find("DO-178C REQUIREMENT TRACEABILITY"), std::string::npos);
}

/**
 * @test Verify self test functionality
 * @requirement DR-FCC-05
 */
TEST_F(PartitionIsolationRuntimeEnforcerTest, SelfTest) {
    PartitionIsolationConfigBuilder builder;
    auto config = builder.enableMPUProtection(false).build();

    ASSERT_TRUE(enforcer_->initialize(config));

    EXPECT_TRUE(enforcer_->performSelfTest());
}

/**
 * @test Verify configuration builder
 * @requirement DR-FCC-05
 */
TEST_F(PartitionIsolationRuntimeEnforcerTest, ConfigurationBuilder) {
    PartitionIsolationConfigBuilder builder;

    auto config = builder
        .enableMPUProtection(true)
        .enableTemporalIsolation(true)
        .enableResourceIsolation(true)
        .setSpatialIsolationLevel(IsolationLevel::STRICT)
        .setTemporalIsolationLevel(IsolationLevel::STANDARD)
        .setResourceIsolationLevel(IsolationLevel::BASIC)
        .setTemporalCheckPeriod(std::chrono::milliseconds(2))
        .setResourceCheckPeriod(std::chrono::milliseconds(20))
        .setMaxDeadlineMisses(5)
        .setMaxBudgetOverruns(10)
        .enableViolationLogging(true)
        .enableAutomaticRecovery(true)
        .enableCertificationEvidence(true)
        .build();

    EXPECT_TRUE(config.enable_mpu_protection);
    EXPECT_TRUE(config.enable_temporal_isolation);
    EXPECT_TRUE(config.enable_resource_isolation);
    EXPECT_EQ(config.spatial_isolation_level, IsolationLevel::STRICT);
    EXPECT_EQ(config.temporal_isolation_level, IsolationLevel::STANDARD);
    EXPECT_EQ(config.resource_isolation_level, IsolationLevel::BASIC);
    EXPECT_EQ(config.temporal_check_period, std::chrono::milliseconds(2));
    EXPECT_EQ(config.resource_check_period, std::chrono::milliseconds(20));
    EXPECT_EQ(config.max_deadline_misses_before_action, 5u);
    EXPECT_EQ(config.max_budget_overruns_before_action, 10u);
    EXPECT_TRUE(config.enable_violation_logging);
    EXPECT_TRUE(config.enable_automatic_recovery);
    EXPECT_TRUE(config.enable_certification_evidence);
}

/**
 * @test Verify resource metrics tracking
 * @requirement DR-FCC-05
 */
TEST_F(PartitionIsolationRuntimeEnforcerTest, ResourceMetricsTracking) {
    PartitionIsolationConfigBuilder builder;
    auto config = builder.enableMPUProtection(false).build();

    ASSERT_TRUE(enforcer_->initialize(config));

    PartitionId partition_id = 1;
    size_t memory_budget = 1024;
    ASSERT_TRUE(enforcer_->registerPartition(partition_id, memory_budget, std::chrono::milliseconds(10)));

    enforcer_->checkResourceIsolation(partition_id, 512, 5000);
    enforcer_->checkResourceIsolation(partition_id, 768, 7500);
    enforcer_->checkResourceIsolation(partition_id, 256, 2500);

    auto metrics = enforcer_->getResourceMetrics(partition_id);

    EXPECT_EQ(metrics.memory_used, 256u);
    EXPECT_EQ(metrics.memory_peak, 768u);
    EXPECT_EQ(metrics.memory_allocated, memory_budget);
}

/**
 * @test Verify budget overrun detection
 * @requirement DR-FCC-05
 */
TEST_F(PartitionIsolationRuntimeEnforcerTest, BudgetOverrunDetection) {
    PartitionIsolationConfigBuilder builder;
    auto config = builder
        .enableMPUProtection(false)
        .setMaxBudgetOverruns(2)
        .build();

    ASSERT_TRUE(enforcer_->initialize(config));

    PartitionId partition_id = 1;
    SystemTime cpu_budget = std::chrono::milliseconds(10);
    ASSERT_TRUE(enforcer_->registerPartition(partition_id, 1024, cpu_budget));

    EXPECT_TRUE(enforcer_->checkTemporalIsolation(
        partition_id,
        std::chrono::milliseconds(15),
        true
    ));

    EXPECT_FALSE(enforcer_->checkTemporalIsolation(
        partition_id,
        std::chrono::milliseconds(15),
        true
    ));

    auto metrics = enforcer_->getTemporalMetrics(partition_id);
    EXPECT_EQ(metrics.budget_overruns, 2u);
}

/**
 * @test Verify user space enforcement (no kernel/RTOS)
 * @requirement DR-FCC-05
 */
TEST_F(PartitionIsolationRuntimeEnforcerTest, UserSpaceEnforcement) {
    PartitionIsolationConfigBuilder builder;
    auto config = builder
        .enableMPUProtection(false)
        .enableTemporalIsolation(true)
        .enableResourceIsolation(true)
        .build();

    ASSERT_TRUE(enforcer_->initialize(config));
    ASSERT_TRUE(enforcer_->startEnforcement());

    EXPECT_TRUE(enforcer_->performEnforcementCheck());

    auto evidence = enforcer_->generateCertificationEvidence();
    EXPECT_NE(evidence.verification_notes.find("User space enforcement"),
              std::string::npos);

    enforcer_->stopEnforcement();
}

/**
 * @test Verify multiple partition management
 * @requirement DR-FCC-05
 */
TEST_F(PartitionIsolationRuntimeEnforcerTest, MultiplePartitions) {
    PartitionIsolationConfigBuilder builder;
    auto config = builder.enableMPUProtection(false).build();

    ASSERT_TRUE(enforcer_->initialize(config));

    for (PartitionId id = 1; id <= 4; id++) {
        EXPECT_TRUE(enforcer_->registerPartition(id, 1024 * id, std::chrono::milliseconds(10 * id)));
    }

    for (PartitionId id = 1; id <= 4; id++) {
        enforcer_->recordExecutionStart(id);
        enforcer_->recordExecutionEnd(id, true);
    }

    auto evidence = enforcer_->generateCertificationEvidence();
    EXPECT_EQ(evidence.temporal_metrics.size(), 4u);
    EXPECT_EQ(evidence.resource_metrics.size(), 4u);
}

int main(int argc, char** argv) {
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
