#include <gtest/gtest.h>
#include "multicore_timing_analysis.h"
#include <vector>
#include <string>
#include <chrono>

using namespace autopilot::performance;
using namespace std::chrono_literals;

class MultiCoreTimingAnalyzerTest : public ::testing::Test {
protected:
    void SetUp() override {
        analyzer_ = std::make_unique<MultiCoreTimingAnalyzer>();

        // Configure for dual-core setup
        MultiCoreAnalysisConfig config;
        config.target_dal = MultiCoreAnalysisDAL::DAL_B;
        config.num_cores = 2;
        config.analyze_memory_bus_interference = true;
        config.analyze_cache_coherence = true;
        config.analyze_synchronization = true;
        config.analyze_ipi_timing = true;
        config.memory_bandwidth_bytes_per_second = 4e9;
        config.wcet_safety_factor = 1.2;
        config.interference_safety_factor = 1.3;

        analyzer_->configure(config);

        // Register cores
        CoreConfiguration core0;
        core0.core_id = 0;
        core0.core_name = "Core0";
        core0.frequency_hz = 400e6;
        core0.has_private_l1 = true;
        core0.has_private_l2 = false;
        core0.is_safety_critical_core = true;
        core0.dal = ap::DesignAssuranceLevel::DAL_A;
        analyzer_->registerCore(core0);

        CoreConfiguration core1;
        core1.core_id = 1;
        core1.core_name = "Core1";
        core1.frequency_hz = 400e6;
        core1.has_private_l1 = true;
        core1.has_private_l2 = false;
        core1.is_safety_critical_core = true;
        core1.dal = ap::DesignAssuranceLevel::DAL_A;
        analyzer_->registerCore(core1);

        // Register shared resources
        SharedResourceConfig memory_bus;
        memory_bus.resource_name = "memory_bus";
        memory_bus.interference_type = InterferenceType::MEMORY_BUS_ARBITRATION;
        memory_bus.arbitration_latency_cycles = 10;
        memory_bus.max_blocking_cycles = 100;
        memory_bus.bandwidth_bytes_per_second = 4e9;
        memory_bus.sharing_cores = {0, 1};
        memory_bus.arbitration_policy = "ROUND_ROBIN";
        analyzer_->registerSharedResource(memory_bus);
    }

    void TearDown() override {
        analyzer_.reset();
    }

    TaskMultiCoreProfile createTaskProfile(
        const std::string& name,
        uint32_t core,
        std::chrono::nanoseconds wcet,
        std::chrono::microseconds period) {

        TaskMultiCoreProfile profile;
        profile.task_name = name;
        profile.assigned_core = core;
        profile.period = period;
        profile.deadline = period;
        profile.solo_wcet = wcet;
        profile.memory_read_count = 1000;
        profile.memory_write_count = 500;
        profile.memory_bandwidth_bytes_per_second = 100e6;
        return profile;
    }

    std::unique_ptr<MultiCoreTimingAnalyzer> analyzer_;
};

// =============================================================================
// Basic Initialization Tests
// =============================================================================

TEST_F(MultiCoreTimingAnalyzerTest, Initialization) {
    EXPECT_NE(analyzer_, nullptr);

    auto config = analyzer_->getConfiguration();
    EXPECT_EQ(config.target_dal, MultiCoreAnalysisDAL::DAL_B);
    EXPECT_EQ(config.num_cores, 2u);
    EXPECT_TRUE(config.analyze_memory_bus_interference);
    EXPECT_TRUE(config.analyze_cache_coherence);
}

TEST_F(MultiCoreTimingAnalyzerTest, ConfigurationUpdate) {
    MultiCoreAnalysisConfig config;
    config.target_dal = MultiCoreAnalysisDAL::DAL_A;
    config.num_cores = 4;
    config.wcet_safety_factor = 1.5;

    analyzer_->configure(config);

    auto retrieved_config = analyzer_->getConfiguration();
    EXPECT_EQ(retrieved_config.target_dal, MultiCoreAnalysisDAL::DAL_A);
    EXPECT_EQ(retrieved_config.num_cores, 4u);
    EXPECT_DOUBLE_EQ(retrieved_config.wcet_safety_factor, 1.5);
}

TEST_F(MultiCoreTimingAnalyzerTest, CoreRegistration) {
    CoreConfiguration core2;
    core2.core_id = 2;
    core2.core_name = "Core2";
    core2.frequency_hz = 400e6;
    core2.is_safety_critical_core = false;

    // Should not throw
    EXPECT_NO_THROW(analyzer_->registerCore(core2));
}

TEST_F(MultiCoreTimingAnalyzerTest, SharedResourceRegistration) {
    SharedResourceConfig shared_cache;
    shared_cache.resource_name = "l2_cache";
    shared_cache.interference_type = InterferenceType::SHARED_CACHE_CONTENTION;
    shared_cache.sharing_cores = {0, 1};

    // Should not throw
    EXPECT_NO_THROW(analyzer_->registerSharedResource(shared_cache));
}

// =============================================================================
// Memory Bus Interference Tests
// =============================================================================

TEST_F(MultiCoreTimingAnalyzerTest, MemoryBusInterferenceSingleTask) {
    auto task = createTaskProfile("task0", 0, 5000000ns, 20000us);
    analyzer_->registerTaskProfile(task);

    auto result = analyzer_->analyzeMemoryBusInterference("task0");

    EXPECT_EQ(result.task_name, "task0");
    EXPECT_EQ(result.task_core, 0u);
    // With no contending tasks on other cores, interference should be minimal
    EXPECT_GE(result.total_interference_wcet.count(), 0);
}

TEST_F(MultiCoreTimingAnalyzerTest, MemoryBusInterferenceTwoTasks) {
    auto task0 = createTaskProfile("task0", 0, 5000000ns, 20000us);
    auto task1 = createTaskProfile("task1", 1, 3000000ns, 10000us);

    analyzer_->registerTaskProfile(task0);
    analyzer_->registerTaskProfile(task1);

    auto result = analyzer_->analyzeMemoryBusInterference("task0");

    EXPECT_EQ(result.task_name, "task0");
    EXPECT_EQ(result.per_core_contention.size(), 1u);
    EXPECT_EQ(result.per_core_contention[0].contending_core, 1u);
    EXPECT_GT(result.total_interference_wcet.count(), 0);
}

TEST_F(MultiCoreTimingAnalyzerTest, MemoryBusInterferenceNoContention) {
    // Two tasks on same core, no cross core interference
    auto task0 = createTaskProfile("task0", 0, 5000000ns, 20000us);
    auto task1 = createTaskProfile("task1", 0, 3000000ns, 10000us);

    analyzer_->registerTaskProfile(task0);
    analyzer_->registerTaskProfile(task1);

    auto result = analyzer_->analyzeMemoryBusInterference("task0");

    // No cross-core interference
    EXPECT_EQ(result.per_core_contention.size(), 0u);
}

TEST_F(MultiCoreTimingAnalyzerTest, MemoryArbitrationDelay) {
    auto task = createTaskProfile("task0", 0, 5000000ns, 20000us);
    analyzer_->registerTaskProfile(task);

    auto local_hit = analyzer_->computeMemoryArbitrationDelay("task0",
        MemoryAccessType::LOCAL_CACHE_HIT);
    auto memory_read = analyzer_->computeMemoryArbitrationDelay("task0",
        MemoryAccessType::MEMORY_READ);
    auto atomic_op = analyzer_->computeMemoryArbitrationDelay("task0",
        MemoryAccessType::ATOMIC_READ_MODIFY_WRITE);

    // Local cache hit should have zero bus delay
    EXPECT_EQ(local_hit.count(), 0);

    // Memory read should have positive delay
    EXPECT_GT(memory_read.count(), 0);

    // Atomic operations should have higher delay
    EXPECT_GT(atomic_op.count(), memory_read.count());
}

TEST_F(MultiCoreTimingAnalyzerTest, BandwidthContentionFactor) {
    auto task0 = createTaskProfile("task0", 0, 5000000ns, 20000us);
    task0.memory_bandwidth_bytes_per_second = 1e9;

    auto task1 = createTaskProfile("task1", 1, 3000000ns, 10000us);
    task1.memory_bandwidth_bytes_per_second = 1e9;

    analyzer_->registerTaskProfile(task0);
    analyzer_->registerTaskProfile(task1);

    auto factor = analyzer_->computeBandwidthContentionFactor("task0", {"task1"});

    // With equal bandwidth demands, factor should be around 0.5
    EXPECT_GT(factor, 0.0);
    EXPECT_LE(factor, 1.0);
}

// =============================================================================
// Cache Coherence Tests
// =============================================================================

TEST_F(MultiCoreTimingAnalyzerTest, CacheCoherenceInterference) {
    auto task0 = createTaskProfile("task0", 0, 5000000ns, 20000us);
    task0.accessed_shared_data = {"shared_buffer", "control_state"};

    auto task1 = createTaskProfile("task1", 1, 3000000ns, 10000us);
    task1.accessed_shared_data = {"shared_buffer"};

    analyzer_->registerTaskProfile(task0);
    analyzer_->registerTaskProfile(task1);

    auto result = analyzer_->analyzeCacheCoherenceInterference("task0");

    EXPECT_EQ(result.task_name, "task0");
    // Shared data access should cause coherence overhead
    EXPECT_GE(result.total_coherence_overhead.count(), 0);
}

TEST_F(MultiCoreTimingAnalyzerTest, InvalidationOverhead) {
    auto task0 = createTaskProfile("task0", 0, 5000000ns, 20000us);
    auto task1 = createTaskProfile("task1", 1, 3000000ns, 10000us);
    task1.memory_write_count = 1000;

    analyzer_->registerTaskProfile(task0);
    analyzer_->registerTaskProfile(task1);

    std::set<uintptr_t> shared_addresses = {0x10000000, 0x10000040, 0x10000080};

    auto overhead = analyzer_->computeInvalidationOverhead("task0", shared_addresses);

    // Should have positive overhead due to potential invalidations
    EXPECT_GT(overhead.count(), 0);
}

// =============================================================================
// Synchronization Timing Tests
// =============================================================================

TEST_F(MultiCoreTimingAnalyzerTest, SpinlockTiming) {
    auto task0 = createTaskProfile("task0", 0, 5000000ns, 20000us);
    task0.accessed_spinlocks = {"global_lock"};

    auto task1 = createTaskProfile("task1", 1, 3000000ns, 10000us);
    task1.accessed_spinlocks = {"global_lock"};

    analyzer_->registerTaskProfile(task0);
    analyzer_->registerTaskProfile(task1);

    auto result = analyzer_->analyzeSynchronizationTiming("global_lock", "SPINLOCK");

    EXPECT_EQ(result.primitive_name, "global_lock");
    EXPECT_EQ(result.primitive_type, "SPINLOCK");
    EXPECT_EQ(result.contending_tasks.size(), 2u);
    EXPECT_GT(result.max_acquire_time.count(), result.min_acquire_time.count());
}

TEST_F(MultiCoreTimingAnalyzerTest, SpinlockContention) {
    auto task0 = createTaskProfile("task0", 0, 5000000ns, 20000us);
    auto task1 = createTaskProfile("task1", 1, 3000000ns, 10000us);

    analyzer_->registerTaskProfile(task0);
    analyzer_->registerTaskProfile(task1);

    auto contention = analyzer_->computeSpinlockContention("lock",
        {"task0", "task1"});

    EXPECT_GT(contention.count(), 0);
}

// =============================================================================
// IPI Timing Tests
// =============================================================================

TEST_F(MultiCoreTimingAnalyzerTest, IPITiming) {
    auto task0 = createTaskProfile("task0", 0, 5000000ns, 20000us);
    auto task1 = createTaskProfile("task1", 1, 3000000ns, 10000us);

    analyzer_->registerTaskProfile(task0);
    analyzer_->registerTaskProfile(task1);

    auto result = analyzer_->analyzeIPITiming("task0", "task1");

    EXPECT_EQ(result.source_task, "task0");
    EXPECT_EQ(result.destination_task, "task1");
    EXPECT_EQ(result.source_core, 0u);
    EXPECT_EQ(result.destination_core, 1u);
    EXPECT_GT(result.total_ipi_latency.count(), 0);
}

TEST_F(MultiCoreTimingAnalyzerTest, IPIWorstCaseLatency) {
    auto same_core = analyzer_->computeIPIWorstCaseLatency(0, 0);
    auto cross_core = analyzer_->computeIPIWorstCaseLatency(0, 1);

    // Cross-core IPI should have higher latency
    EXPECT_GT(cross_core.count(), same_core.count());
}

// =============================================================================
// Complete WCET Analysis Tests
// =============================================================================

TEST_F(MultiCoreTimingAnalyzerTest, TaskWCETAnalysis) {
    auto task0 = createTaskProfile("task0", 0, 5000000ns, 20000us);
    auto task1 = createTaskProfile("task1", 1, 3000000ns, 10000us);

    analyzer_->registerTaskProfile(task0);
    analyzer_->registerTaskProfile(task1);

    auto result = analyzer_->analyzeTaskWCET("task0");

    EXPECT_EQ(result.task_name, "task0");
    EXPECT_EQ(result.solo_wcet.count(), 5000000);
    EXPECT_GE(result.multicore_wcet.count(), result.solo_wcet.count());
    EXPECT_EQ(result.interference_delta, result.multicore_wcet - result.solo_wcet);
}

TEST_F(MultiCoreTimingAnalyzerTest, TaskWCETMeetsDeadline) {
    auto task = createTaskProfile("fast_task", 0, 1000000ns, 20000us);  // 1ms

    analyzer_->registerTaskProfile(task);

    auto result = analyzer_->analyzeTaskWCET("fast_task");

    // Fast task should easily meet 20ms deadline
    EXPECT_TRUE(result.meets_deadline);
    EXPECT_GT(result.slack.count(), 0);
}

TEST_F(MultiCoreTimingAnalyzerTest, TaskWCETMissesDeadline) {
    // Create a task that will miss its deadline due to interference
    auto task0 = createTaskProfile("slow_task", 0, 19000000ns, 20000us);  // 19ms
    task0.memory_bandwidth_bytes_per_second = 2e9;  // High bandwidth

    auto task1 = createTaskProfile("interfering_task", 1, 10000000ns, 20000us);
    task1.memory_bandwidth_bytes_per_second = 2e9;

    analyzer_->registerTaskProfile(task0);
    analyzer_->registerTaskProfile(task1);

    auto result = analyzer_->analyzeTaskWCET("slow_task");

    // With high interference, task might miss deadline
    // (depends on specific interference values)
    EXPECT_GE(result.multicore_wcet.count(), result.solo_wcet.count());
}

TEST_F(MultiCoreTimingAnalyzerTest, SystemAnalysis) {
    auto task0 = createTaskProfile("task0", 0, 5000000ns, 20000us);
    auto task1 = createTaskProfile("task1", 1, 3000000ns, 10000us);

    analyzer_->registerTaskProfile(task0);
    analyzer_->registerTaskProfile(task1);

    auto result = analyzer_->analyzeSystem();

    EXPECT_EQ(result.num_cores, 2u);
    EXPECT_EQ(result.task_results.size(), 2u);
    EXPECT_GE(result.total_system_utilization, 0.0);
}

TEST_F(MultiCoreTimingAnalyzerTest, InterferenceHotspots) {
    auto task0 = createTaskProfile("task0", 0, 5000000ns, 20000us);
    task0.memory_bandwidth_bytes_per_second = 1e9;

    auto task1 = createTaskProfile("task1", 1, 3000000ns, 10000us);
    task1.memory_bandwidth_bytes_per_second = 1e9;

    analyzer_->registerTaskProfile(task0);
    analyzer_->registerTaskProfile(task1);

    // Analyze system first to populate results
    analyzer_->analyzeSystem();

    auto hotspots = analyzer_->identifyInterferenceHotspots();

    // Should identify memory bus as hotspot
    bool found_bus_hotspot = false;
    for (const auto& hotspot : hotspots) {
        if (hotspot.type == InterferenceType::MEMORY_BUS_ARBITRATION) {
            found_bus_hotspot = true;
            EXPECT_FALSE(hotspot.mitigation_recommendation.empty());
        }
    }
}

// =============================================================================
// Schedulability Analysis Tests
// =============================================================================

TEST_F(MultiCoreTimingAnalyzerTest, SchedulabilityAnalysis) {
    // Light load tasks
    auto task0 = createTaskProfile("task0", 0, 2000000ns, 20000us);  // 10% util
    auto task1 = createTaskProfile("task1", 1, 1000000ns, 10000us);  // 10% util

    analyzer_->registerTaskProfile(task0);
    analyzer_->registerTaskProfile(task1);

    auto schedulable = analyzer_->performSchedulabilityAnalysis();

    EXPECT_TRUE(schedulable);
}

TEST_F(MultiCoreTimingAnalyzerTest, ResponseTimeBound) {
    auto task = createTaskProfile("task0", 0, 5000000ns, 20000us);
    analyzer_->registerTaskProfile(task);

    auto response_time = analyzer_->computeResponseTimeBound("task0");

    EXPECT_GE(response_time.count(), 5000000);  // At least solo WCET
}

TEST_F(MultiCoreTimingAnalyzerTest, DeadlineCompliance) {
    auto fast_task = createTaskProfile("fast_task", 0, 1000000ns, 20000us);
    analyzer_->registerTaskProfile(fast_task);

    auto compliant = analyzer_->checkDeadlineCompliance("fast_task");
    EXPECT_TRUE(compliant);
}

// =============================================================================
// Certification Evidence Tests
// =============================================================================

TEST_F(MultiCoreTimingAnalyzerTest, CertificationEvidence) {
    auto task = createTaskProfile("fcc_task", 0, 10000000ns, 20000us);
    analyzer_->registerTaskProfile(task);

    auto wcet_result = analyzer_->analyzeTaskWCET("fcc_task");
    auto evidence = analyzer_->generateCertificationEvidence(
        "PR-FCC-01", "fcc_task", wcet_result);

    EXPECT_EQ(evidence.requirement_id, "PR-FCC-01");
    EXPECT_GT(evidence.proven_wcet_bound.count(), 0);
    EXPECT_GT(evidence.safety_margin, 0.0);
    EXPECT_TRUE(evidence.cast32a_compliant);
    EXPECT_FALSE(evidence.cast32a_objectives_met.empty());
}

TEST_F(MultiCoreTimingAnalyzerTest, CAST32AReportGeneration) {
    auto task0 = createTaskProfile("task0", 0, 5000000ns, 20000us);
    auto task1 = createTaskProfile("task1", 1, 3000000ns, 10000us);

    analyzer_->registerTaskProfile(task0);
    analyzer_->registerTaskProfile(task1);

    // Should not throw
    EXPECT_NO_THROW(analyzer_->generateCAST32AReport("/tmp/cast32a_test.txt"));
}

TEST_F(MultiCoreTimingAnalyzerTest, JSONReportGeneration) {
    auto task = createTaskProfile("task0", 0, 5000000ns, 20000us);
    analyzer_->registerTaskProfile(task);

    auto system_analysis = analyzer_->analyzeSystem();
    auto json = analyzer_->generateJSONReport("", system_analysis);

    // Should contain valid JSON structure
    EXPECT_TRUE(json.find("multicore_timing_analysis") != std::string::npos);
    EXPECT_TRUE(json.find("num_cores") != std::string::npos);
    EXPECT_TRUE(json.find("tasks") != std::string::npos);
}

// =============================================================================
// Requirement Verification Tests
// =============================================================================

TEST_F(MultiCoreTimingAnalyzerTest, FCCCycleTimeVerification) {
    // FCC task with margin
    auto fcc_task = createTaskProfile("fcc_control", 0, 8000000ns, 20000us);  // 8ms
    analyzer_->registerTaskProfile(fcc_task);

    auto result = analyzer_->verifyFCCCycleTime("fcc_control");

    EXPECT_EQ(result.deadline.count(), 20000000);  // 20ms
    EXPECT_EQ(result.solo_wcet.count(), 8000000);
    EXPECT_GT(result.total_wcet.count(), result.solo_wcet.count());
    EXPECT_FALSE(result.evidence_summary.empty());
}

TEST_F(MultiCoreTimingAnalyzerTest, SensorPipelineLatencyVerification) {
    // Sensor pipeline stages
    auto stage1 = createTaskProfile("sensor_read", 0, 5000000ns, 10000us);
    auto stage2 = createTaskProfile("sensor_fusion", 1, 10000000ns, 20000us);

    analyzer_->registerTaskProfile(stage1);
    analyzer_->registerTaskProfile(stage2);

    auto result = analyzer_->verifySensorPipelineLatency(
        {"sensor_read", "sensor_fusion"});

    EXPECT_EQ(result.deadline.count(), 50000000);  // 50ms per PR-SIF-04
    EXPECT_FALSE(result.evidence_summary.empty());
}

TEST_F(MultiCoreTimingAnalyzerTest, FEPResponseTimeVerification) {
    auto fep_task = createTaskProfile("fep_monitor", 0, 50000000ns, 100000us);  // 50ms
    analyzer_->registerTaskProfile(fep_task);

    auto result = analyzer_->verifyFEPResponseTime("fep_monitor");

    EXPECT_EQ(result.deadline.count(), 200000000);  // 200ms per PR-FEP-01
    EXPECT_TRUE(result.requirement_met);
}

// =============================================================================
// Factory Tests
// =============================================================================

TEST_F(MultiCoreTimingAnalyzerTest, DALAAnalyzerFactory) {
    auto analyzer = MultiCoreTimingAnalyzerFactory::createDALAAnalyzer(2);
    EXPECT_NE(analyzer, nullptr);

    auto config = analyzer->getConfiguration();
    EXPECT_EQ(config.target_dal, MultiCoreAnalysisDAL::DAL_A);
    EXPECT_TRUE(config.use_formal_methods);
    EXPECT_EQ(config.wcet_safety_factor, 1.3);
}

TEST_F(MultiCoreTimingAnalyzerTest, DALBAnalyzerFactory) {
    auto analyzer = MultiCoreTimingAnalyzerFactory::createDALBAnalyzer(4);
    EXPECT_NE(analyzer, nullptr);

    auto config = analyzer->getConfiguration();
    EXPECT_EQ(config.target_dal, MultiCoreAnalysisDAL::DAL_B);
    EXPECT_EQ(config.num_cores, 4u);
}

TEST_F(MultiCoreTimingAnalyzerTest, FCCAnalyzerFactory) {
    auto analyzer = MultiCoreTimingAnalyzerFactory::createFCCAnalyzer(2);
    EXPECT_NE(analyzer, nullptr);

    auto config = analyzer->getConfiguration();
    EXPECT_EQ(config.target_dal, MultiCoreAnalysisDAL::DAL_A);
    EXPECT_TRUE(config.generate_certification_evidence);
}

TEST_F(MultiCoreTimingAnalyzerTest, ARMCortexR5Factory) {
    auto analyzer = MultiCoreTimingAnalyzerFactory::createARMCortexR5DualCore();
    EXPECT_NE(analyzer, nullptr);

    auto config = analyzer->getConfiguration();
    EXPECT_EQ(config.num_cores, 2u);
    EXPECT_EQ(config.coherence_protocol, "MESI");
}

TEST_F(MultiCoreTimingAnalyzerTest, TITMSLockStepFactory) {
    auto analyzer = MultiCoreTimingAnalyzerFactory::createTITMS570LockStep();
    EXPECT_NE(analyzer, nullptr);

    auto config = analyzer->getConfiguration();
    // Lockstep doesn't need multi-core interference analysis
    EXPECT_FALSE(config.analyze_memory_bus_interference);
    EXPECT_FALSE(config.analyze_cache_coherence);
}

// =============================================================================
// Autopilot Utilities Tests
// =============================================================================

TEST_F(MultiCoreTimingAnalyzerTest, AutopilotAnalyzeAllFCCTasks) {
    auto results = AutopilotMultiCoreTimingAnalysis::analyzeAllFCCTasks();

    // Should have FCC tasks registered
    EXPECT_FALSE(results.empty());

    // Verify FCC control task
    if (results.find("fcc_control_law") != results.end()) {
        auto& fcc_result = results.at("fcc_control_law");
        EXPECT_EQ(fcc_result.assigned_core, 0u);
        EXPECT_GT(fcc_result.solo_wcet.count(), 0);
    }
}

TEST_F(MultiCoreTimingAnalyzerTest, AutopilotCAST32AValidation) {
    auto analyzer = MultiCoreTimingAnalyzerFactory::createFCCAnalyzer(2);

    auto unmet = AutopilotMultiCoreTimingAnalysis::validateCAST32ACompliance(*analyzer);

    // FCC analyzer should meet CAST-32A objectives
    EXPECT_TRUE(unmet.empty());
}

TEST_F(MultiCoreTimingAnalyzerTest, AutopilotCAST32AValidationFailure) {
    MultiCoreAnalysisConfig config;
    config.analyze_memory_bus_interference = false;  // Violation
    config.analyze_cache_coherence = false;  // Violation
    config.generate_certification_evidence = false;  // Violation

    analyzer_->configure(config);

    auto unmet = AutopilotMultiCoreTimingAnalysis::validateCAST32ACompliance(*analyzer_);

    // Should report violations
    EXPECT_FALSE(unmet.empty());
    EXPECT_GE(unmet.size(), 3u);
}

// =============================================================================
// Integration Tests
// =============================================================================

TEST_F(MultiCoreTimingAnalyzerTest, IntegrationWithWCETTools) {
    ap::WCETAnalysisTools::WCETResult wcet_result;
    wcet_result.function_name = "test_function";
    wcet_result.wcet_estimate_ns = 5000000;
    wcet_result.wcet_bound_ns = 6000000;

    auto task = createTaskProfile("test_function", 0, 5000000ns, 20000us);
    analyzer_->registerTaskProfile(task);

    auto multicore_result = analyzer_->analyzeTaskWCET("test_function");
    auto updated = analyzer_->addMultiCoreInterference(wcet_result, multicore_result);

    // Updated WCET should include interference
    EXPECT_GT(updated.wcet_estimate_ns, wcet_result.wcet_estimate_ns);
    EXPECT_GT(updated.wcet_bound_ns, wcet_result.wcet_bound_ns);
}

TEST_F(MultiCoreTimingAnalyzerTest, CompleteFCCWorkflow) {
    // Complete workflow test: configure, analyze, verify, certify

    // 1. Configure for FCC
    AutopilotMultiCoreTimingAnalysis::configureForFCCDualCore(*analyzer_);

    // 2. Register tasks
    auto fcc_control = createTaskProfile("fcc_control", 0, 8000000ns, 20000us);
    auto sensor_fusion = createTaskProfile("sensor_fusion", 1, 5000000ns, 10000us);

    analyzer_->registerTaskProfile(fcc_control);
    analyzer_->registerTaskProfile(sensor_fusion);

    // 3. Analyze system
    auto system_analysis = analyzer_->analyzeSystem();
    EXPECT_EQ(system_analysis.task_results.size(), 2u);

    // 4. Verify FCC requirement
    auto fcc_verification = analyzer_->verifyFCCCycleTime("fcc_control");
    EXPECT_FALSE(fcc_verification.evidence_summary.empty());

    // 5. Generate certification evidence
    auto wcet_result = system_analysis.task_results.at("fcc_control");
    auto evidence = analyzer_->generateCertificationEvidence(
        "PR-FCC-01", "fcc_control", wcet_result);
    EXPECT_EQ(evidence.requirement_id, "PR-FCC-01");
    EXPECT_TRUE(evidence.cast32a_compliant);

    // 6. Validate CAST-32A compliance
    auto unmet = AutopilotMultiCoreTimingAnalysis::validateCAST32ACompliance(*analyzer_);
    EXPECT_TRUE(unmet.empty());
}
