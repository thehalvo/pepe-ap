#include <gtest/gtest.h>
#include "cache_timing_wcet_analyzer.h"
#include <vector>
#include <string>
#include <chrono>

using namespace autopilot::performance;
using namespace std::chrono_literals;

class CacheTimingWCETAnalyzerTest : public ::testing::Test {
protected:
    void SetUp() override {
        // Create a typical cache hierarchy for testing
        CacheConfiguration l1d;
        l1d.type = CacheType::L1_DATA;
        l1d.size_bytes = 32 * 1024;  // 32 KB
        l1d.line_size_bytes = 64;
        l1d.associativity = 4;
        l1d.replacement_policy = CacheReplacementPolicy::LRU;
        l1d.write_policy = CacheWritePolicy::WRITE_THROUGH;
        l1d.hit_latency = std::chrono::microseconds{1};
        l1d.miss_latency = std::chrono::microseconds{1};
        l1d.is_inclusive = false;
        l1d.is_write_allocate = true;
        cache_hierarchy_.push_back(l1d);

        CacheConfiguration l1i;
        l1i.type = CacheType::L1_INSTRUCTION;
        l1i.size_bytes = 32 * 1024;
        l1i.line_size_bytes = 64;
        l1i.associativity = 4;
        l1i.replacement_policy = CacheReplacementPolicy::LRU;
        l1i.write_policy = CacheWritePolicy::WRITE_THROUGH;
        l1i.hit_latency = std::chrono::microseconds{1};
        l1i.miss_latency = std::chrono::microseconds{1};
        l1i.is_inclusive = false;
        l1i.is_write_allocate = false;
        cache_hierarchy_.push_back(l1i);

        CacheConfiguration l2;
        l2.type = CacheType::L2_UNIFIED;
        l2.size_bytes = 256 * 1024;  // 256 KB
        l2.line_size_bytes = 64;
        l2.associativity = 8;
        l2.replacement_policy = CacheReplacementPolicy::LRU;
        l2.write_policy = CacheWritePolicy::WRITE_BACK;
        l2.hit_latency = std::chrono::microseconds{1};
        l2.miss_latency = std::chrono::microseconds{10};
        l2.is_inclusive = true;
        l2.is_write_allocate = true;
        cache_hierarchy_.push_back(l2);

        analyzer_ = std::make_unique<CacheTimingWCETAnalyzer>();
        analyzer_->setCacheHierarchy(cache_hierarchy_);
    }

    void TearDown() override {
        analyzer_.reset();
    }

    std::vector<MemoryAccessPattern> createSimpleAccessTrace() {
        std::vector<MemoryAccessPattern> trace;

        // Create sequential read accesses
        for (size_t i = 0; i < 100; ++i) {
            MemoryAccessPattern access;
            access.address = 0x10000000 + i * 64;  // Sequential cache line accesses
            access.size = 4;
            access.is_read = true;
            access.instruction_id = "inst_" + std::to_string(i);
            access.loop_iteration = 0;
            access.call_context = 0;
            trace.push_back(access);
        }

        return trace;
    }

    std::vector<MemoryAccessPattern> createLoopAccessTrace(uint32_t iterations) {
        std::vector<MemoryAccessPattern> trace;

        // Simulate a loop that accesses an array
        for (uint32_t iter = 0; iter < iterations; ++iter) {
            for (size_t elem = 0; elem < 16; ++elem) {
                MemoryAccessPattern access;
                access.address = 0x20000000 + elem * 64;
                access.size = 4;
                access.is_read = true;
                access.instruction_id = "loop_access_" + std::to_string(elem);
                access.loop_iteration = iter;
                access.call_context = 0;
                trace.push_back(access);
            }
        }

        return trace;
    }

    std::vector<MemoryAccessPattern> createConflictingAccessTrace() {
        std::vector<MemoryAccessPattern> trace;

        // Create accesses that map to the same cache set
        size_t num_sets = cache_hierarchy_[0].size_bytes /
                         (cache_hierarchy_[0].line_size_bytes * cache_hierarchy_[0].associativity);

        // Access addresses that all map to set 0
        for (size_t i = 0; i < 10; ++i) {
            MemoryAccessPattern access;
            access.address = i * num_sets * cache_hierarchy_[0].line_size_bytes;
            access.size = 4;
            access.is_read = true;
            access.instruction_id = "conflict_" + std::to_string(i);
            access.loop_iteration = 0;
            access.call_context = 0;
            trace.push_back(access);
        }

        return trace;
    }

    std::vector<CacheConfiguration> cache_hierarchy_;
    std::unique_ptr<CacheTimingWCETAnalyzer> analyzer_;
};

// =============================================================================
// Basic Initialization Tests
// =============================================================================

TEST_F(CacheTimingWCETAnalyzerTest, Initialization) {
    EXPECT_NE(analyzer_, nullptr);

    auto config = analyzer_->getConfiguration();
    EXPECT_EQ(config.target_dal, CacheAnalysisDAL::DAL_B);  // Default DAL
    EXPECT_TRUE(config.use_abstract_interpretation);
    EXPECT_TRUE(config.use_persistence_analysis);
}

TEST_F(CacheTimingWCETAnalyzerTest, ConfigurationUpdate) {
    CacheTimingAnalysisConfig config;
    config.target_dal = CacheAnalysisDAL::DAL_A;
    config.use_abstract_interpretation = false;
    config.wcet_safety_factor = 2.0;

    analyzer_->configure(config);

    auto retrieved_config = analyzer_->getConfiguration();
    EXPECT_EQ(retrieved_config.target_dal, CacheAnalysisDAL::DAL_A);
    EXPECT_FALSE(retrieved_config.use_abstract_interpretation);
    EXPECT_DOUBLE_EQ(retrieved_config.wcet_safety_factor, 2.0);
}

TEST_F(CacheTimingWCETAnalyzerTest, CacheHierarchyConfiguration) {
    // Verify cache hierarchy was set
    auto config = analyzer_->getConfiguration();

    // Configure analyzer with explicit hierarchy
    CacheTimingAnalysisConfig new_config;
    new_config.cache_hierarchy = cache_hierarchy_;
    analyzer_->configure(new_config);

    // Should not throw
    auto trace = createSimpleAccessTrace();
    ap::WCETAnalysisTools::CodeStructureModel code_model;
    auto profile = analyzer_->analyzeFunction("test_function", code_model, trace);

    EXPECT_EQ(profile.task_name, "test_function");
}

// =============================================================================
// Access Classification Tests
// =============================================================================

TEST_F(CacheTimingWCETAnalyzerTest, ClassifyFirstAccess) {
    MemoryAccessPattern access;
    access.address = 0x10000000;
    access.size = 4;
    access.is_read = true;

    std::vector<MemoryAccessPattern> preceding;

    auto bound = analyzer_->classifyAccess(access, preceding);

    EXPECT_EQ(bound.classification, MemoryAccessClassification::FIRST_MISS);
    EXPECT_EQ(bound.best_case_time, bound.worst_case_time);  // First access is deterministic
    EXPECT_GT(bound.worst_case_time.count(), 0);
}

TEST_F(CacheTimingWCETAnalyzerTest, ClassifyRepeatedAccessNoConflict) {
    MemoryAccessPattern access;
    access.address = 0x10000000;
    access.size = 4;
    access.is_read = true;

    // First access
    std::vector<MemoryAccessPattern> preceding;
    preceding.push_back(access);

    // Second access to same address
    auto bound = analyzer_->classifyAccess(access, preceding);

    // Should be classified as always hit (no intervening conflicts)
    EXPECT_EQ(bound.classification, MemoryAccessClassification::ALWAYS_HIT);
    EXPECT_LE(bound.worst_case_time, bound.best_case_time * 2);  // Hit time should be small
}

TEST_F(CacheTimingWCETAnalyzerTest, ClassifyAccessWithConflicts) {
    auto trace = createConflictingAccessTrace();

    // Classify the last access after all conflicts
    std::vector<MemoryAccessPattern> preceding(trace.begin(), trace.end() - 1);
    auto bound = analyzer_->classifyAccess(trace.back(), preceding);

    // With more conflicts than associativity, should be miss
    // 10 conflicting addresses > 4-way associativity
    EXPECT_EQ(bound.classification, MemoryAccessClassification::ALWAYS_MISS);
}

// =============================================================================
// Path Analysis Tests
// =============================================================================

TEST_F(CacheTimingWCETAnalyzerTest, AnalyzeSimplePath) {
    auto trace = createSimpleAccessTrace();
    std::vector<std::string> basic_blocks = {"block_1", "block_2"};

    auto result = analyzer_->analyzePath("test_path", basic_blocks, trace);

    EXPECT_EQ(result.path_id, "test_path");
    EXPECT_EQ(result.basic_blocks.size(), 2);
    EXPECT_EQ(result.total_accesses, trace.size());
    EXPECT_GT(result.cache_wcet_contribution.count(), 0);
    EXPECT_LE(result.cache_bcet_contribution, result.cache_wcet_contribution);
}

TEST_F(CacheTimingWCETAnalyzerTest, PathCacheTimingBounds) {
    auto trace = createSimpleAccessTrace();
    std::vector<std::string> basic_blocks = {"main_block"};

    auto result = analyzer_->analyzePath("wcet_path", basic_blocks, trace);

    // WCET should be >= BCET
    EXPECT_LE(result.cache_bcet_contribution, result.cache_wcet_contribution);

    // All accesses should be classified
    size_t total_classified = result.guaranteed_hits + result.guaranteed_misses +
                             result.unclassified_accesses;
    EXPECT_EQ(total_classified, result.total_accesses);
}

TEST_F(CacheTimingWCETAnalyzerTest, PathAnalysisConfidence) {
    auto trace = createSimpleAccessTrace();
    std::vector<std::string> basic_blocks = {"test_block"};

    auto result = analyzer_->analyzePath("confidence_test", basic_blocks, trace);

    // Confidence should be between 0 and 1
    EXPECT_GE(result.analysis_confidence, 0.0);
    EXPECT_LE(result.analysis_confidence, 1.0);
}

// =============================================================================
// Function Analysis Tests
// =============================================================================

TEST_F(CacheTimingWCETAnalyzerTest, AnalyzeFunctionBasic) {
    ap::WCETAnalysisTools::CodeStructureModel code_model;
    auto trace = createSimpleAccessTrace();

    auto profile = analyzer_->analyzeFunction("basic_function", code_model, trace);

    EXPECT_EQ(profile.task_name, "basic_function");
    EXPECT_GT(profile.cache_wcet_contribution.count(), 0);
    EXPECT_GT(profile.total_working_set_bytes, 0);
}

TEST_F(CacheTimingWCETAnalyzerTest, AnalyzeFunctionWorkingSet) {
    ap::WCETAnalysisTools::CodeStructureModel code_model;
    auto trace = createSimpleAccessTrace();

    auto profile = analyzer_->analyzeFunction("working_set_test", code_model, trace);

    // Working set should be at least the number of unique addresses times line size
    EXPECT_GT(profile.data_working_set_bytes, 0);
}

TEST_F(CacheTimingWCETAnalyzerTest, AnalyzeFunctionPerLevelFootprint) {
    ap::WCETAnalysisTools::CodeStructureModel code_model;
    auto trace = createSimpleAccessTrace();

    auto profile = analyzer_->analyzeFunction("footprint_test", code_model, trace);

    // Should have footprint for configured cache levels
    EXPECT_FALSE(profile.per_level_footprint.empty());
}

// =============================================================================
// Loop Analysis Tests
// =============================================================================

TEST_F(CacheTimingWCETAnalyzerTest, AnalyzeLoopFirstIteration) {
    auto trace = createLoopAccessTrace(1);

    auto result = analyzer_->analyzeLoop("test_loop", trace, 1);

    EXPECT_EQ(result.loop_id, "test_loop");
    EXPECT_EQ(result.iteration_count, 1);
    EXPECT_GT(result.first_iteration_misses, 0);  // First iteration has compulsory misses
    EXPECT_GT(result.first_iteration_cache_time.count(), 0);
}

TEST_F(CacheTimingWCETAnalyzerTest, AnalyzeLoopSteadyState) {
    auto trace = createLoopAccessTrace(10);

    auto result = analyzer_->analyzeLoop("steady_state_loop", trace, 10);

    EXPECT_EQ(result.iteration_count, 10);

    // If loop fits in cache, steady state should be faster than first iteration
    if (result.fits_in_l1) {
        EXPECT_LE(result.steady_state_cache_time, result.first_iteration_cache_time);
    }
}

TEST_F(CacheTimingWCETAnalyzerTest, AnalyzeLoopWorkingSet) {
    auto trace = createLoopAccessTrace(5);

    auto result = analyzer_->analyzeLoop("working_set_loop", trace, 5);

    // 16 elements * 64 byte cache line = 1024 bytes working set
    EXPECT_GE(result.loop_working_set_bytes, 16 * 64);
}

TEST_F(CacheTimingWCETAnalyzerTest, AnalyzeLoopPersistence) {
    auto trace = createLoopAccessTrace(10);

    auto result = analyzer_->analyzeLoop("persistence_loop", trace, 10);

    // Persistence ratio should be between 0 and 1
    EXPECT_GE(result.persistence_ratio, 0.0);
    EXPECT_LE(result.persistence_ratio, 1.0);

    // For small working set that fits in cache, persistence should be high
    if (result.fits_in_l1) {
        EXPECT_GT(result.persistence_ratio, 0.5);
    }
}

// =============================================================================
// CRPD Analysis Tests
// =============================================================================

TEST_F(CacheTimingWCETAnalyzerTest, ComputeCRPDBasic) {
    auto preempted_trace = createSimpleAccessTrace();
    auto preempting_trace = createLoopAccessTrace(3);

    auto result = analyzer_->computeCRPD(
        "preempted_task", "preempting_task",
        preempted_trace, preempting_trace);

    EXPECT_EQ(result.preempted_task, "preempted_task");
    EXPECT_EQ(result.preempting_task, "preempting_task");

    // CRPD should be non-negative
    EXPECT_GE(result.crpd_upper_bound.count(), 0);
    EXPECT_GE(result.crpd_lower_bound.count(), 0);

    // Upper bound >= lower bound
    EXPECT_GE(result.crpd_upper_bound, result.crpd_lower_bound);
}

TEST_F(CacheTimingWCETAnalyzerTest, ComputeUsefulCacheBlocks) {
    auto trace = createLoopAccessTrace(5);  // Reused addresses

    auto ucb = analyzer_->computeUsefulCacheBlocks("ucb_task", trace);

    // Addresses accessed in multiple iterations are useful
    EXPECT_GT(ucb.size(), 0);
}

TEST_F(CacheTimingWCETAnalyzerTest, ComputeEvictingCacheBlocks) {
    auto trace = createSimpleAccessTrace();

    auto ecb = analyzer_->computeEvictingCacheBlocks("ecb_task", trace);

    // ECB should contain all unique addresses accessed
    EXPECT_EQ(ecb.size(), trace.size());  // All sequential addresses are unique
}

TEST_F(CacheTimingWCETAnalyzerTest, CRPDUpperBoundVsLowerBound) {
    auto preempted_trace = createLoopAccessTrace(10);
    auto preempting_trace = createConflictingAccessTrace();

    auto result = analyzer_->computeCRPD(
        "victim", "preemptor",
        preempted_trace, preempting_trace);

    // Upper bound should always be >= lower bound
    EXPECT_GE(result.crpd_upper_bound, result.crpd_lower_bound);

    // Typical should be between bounds
    EXPECT_GE(result.crpd_typical, result.crpd_lower_bound);
    EXPECT_LE(result.crpd_typical, result.crpd_upper_bound);
}

// =============================================================================
// Must/May Analysis Tests
// =============================================================================

TEST_F(CacheTimingWCETAnalyzerTest, PerformMustAnalysis) {
    auto trace = createSimpleAccessTrace();

    auto must_states = analyzer_->performMustAnalysis(trace);

    // Should have state for each access point
    EXPECT_EQ(must_states.size(), trace.size());

    // First access has empty must set
    EXPECT_TRUE(must_states[0].empty());

    // After first access, that address should be in must set
    if (must_states.size() > 1) {
        EXPECT_FALSE(must_states[1].empty());
    }
}

TEST_F(CacheTimingWCETAnalyzerTest, PerformMayAnalysis) {
    auto trace = createSimpleAccessTrace();

    auto may_states = analyzer_->performMayAnalysis(trace);

    // Should have state for each access point
    EXPECT_EQ(may_states.size(), trace.size());

    // May set grows monotonically (over-approximation)
    for (size_t i = 1; i < may_states.size(); ++i) {
        EXPECT_GE(may_states[i].size(), may_states[i - 1].size());
    }
}

TEST_F(CacheTimingWCETAnalyzerTest, MustSubsetOfMay) {
    auto trace = createLoopAccessTrace(5);

    auto must_states = analyzer_->performMustAnalysis(trace);
    auto may_states = analyzer_->performMayAnalysis(trace);

    // Must set should always be subset of may set
    for (size_t i = 0; i < trace.size(); ++i) {
        for (uintptr_t addr : must_states[i]) {
            EXPECT_TRUE(may_states[i].find(addr) != may_states[i].end())
                << "Must address " << addr << " not found in may set at position " << i;
        }
    }
}

TEST_F(CacheTimingWCETAnalyzerTest, PersistenceAnalysis) {
    auto trace = createLoopAccessTrace(10);

    auto persistent = analyzer_->performPersistenceAnalysis("loop_scope", trace);

    // Some addresses should be persistent in a loop with good locality
    EXPECT_GT(persistent.size(), 0);
}

// =============================================================================
// Multi-Core Interference Tests
// =============================================================================

TEST_F(CacheTimingWCETAnalyzerTest, AnalyzeMultiCoreInterference) {
    CacheTimingAnalysisConfig config;
    config.analyze_multicore_interference = true;
    config.num_cores = 4;
    config.cache_hierarchy = cache_hierarchy_;
    analyzer_->configure(config);

    // Create task profiles
    std::vector<TaskCacheTimingProfile> profiles;
    ap::WCETAnalysisTools::CodeStructureModel code_model;

    for (int i = 0; i < 4; ++i) {
        auto trace = createSimpleAccessTrace();
        auto profile = analyzer_->analyzeFunction("task_" + std::to_string(i), code_model, trace);
        profiles.push_back(profile);
    }

    auto interference = analyzer_->analyzeMultiCoreInterference(profiles);

    EXPECT_EQ(interference.num_cores, 4);
    EXPECT_GE(interference.total_multicore_wcet_overhead.count(), 0);
}

TEST_F(CacheTimingWCETAnalyzerTest, SharedCacheContention) {
    CacheTimingAnalysisConfig config;
    config.analyze_multicore_interference = true;
    config.num_cores = 2;
    config.cache_hierarchy = cache_hierarchy_;
    analyzer_->configure(config);

    ap::WCETAnalysisTools::CodeStructureModel code_model;
    auto trace = createSimpleAccessTrace();
    auto profile = analyzer_->analyzeFunction("contention_task", code_model, trace);

    std::vector<std::string> contenders = {"other_task_1", "other_task_2"};
    auto contention = analyzer_->computeSharedCacheContention("contention_task", contenders);

    // Contention delay should be non-negative
    EXPECT_GE(contention.count(), 0);
}

// =============================================================================
// Certification Evidence Tests
// =============================================================================

TEST_F(CacheTimingWCETAnalyzerTest, GenerateCertificationEvidence) {
    ap::WCETAnalysisTools::CodeStructureModel code_model;
    auto trace = createSimpleAccessTrace();
    auto profile = analyzer_->analyzeFunction("certified_function", code_model, trace);

    auto evidence = analyzer_->generateCertificationEvidence(
        "PR-FCC-01", "certified_function", profile);

    EXPECT_EQ(evidence.requirement_id, "PR-FCC-01");
    EXPECT_FALSE(evidence.requirement_text.empty());
    EXPECT_GT(evidence.proven_cache_wcet_bound.count(), 0);
    EXPECT_GE(evidence.safety_margin, 1.0);
    EXPECT_FALSE(evidence.verification_date.empty());
}

TEST_F(CacheTimingWCETAnalyzerTest, CertificationEvidenceDAL) {
    CacheTimingAnalysisConfig config;
    config.target_dal = CacheAnalysisDAL::DAL_A;
    config.cache_hierarchy = cache_hierarchy_;
    analyzer_->configure(config);

    ap::WCETAnalysisTools::CodeStructureModel code_model;
    auto trace = createSimpleAccessTrace();
    auto profile = analyzer_->analyzeFunction("dal_a_function", code_model, trace);

    auto evidence = analyzer_->generateCertificationEvidence(
        "DR-FCC-04", "dal_a_function", profile);

    EXPECT_EQ(evidence.dal, CacheAnalysisDAL::DAL_A);
    EXPECT_FALSE(evidence.verification_method.empty());
}

TEST_F(CacheTimingWCETAnalyzerTest, GenerateJSONReport) {
    ap::WCETAnalysisTools::CodeStructureModel code_model;
    auto trace = createSimpleAccessTrace();
    auto profile = analyzer_->analyzeFunction("json_test", code_model, trace);
    auto evidence = analyzer_->generateCertificationEvidence("CR-PT-05", "json_test", profile);

    std::string json = analyzer_->generateJSONReport("", profile, evidence);

    // Verify JSON contains expected fields
    EXPECT_TRUE(json.find("report_type") != std::string::npos);
    EXPECT_TRUE(json.find("task_profile") != std::string::npos);
    EXPECT_TRUE(json.find("certification_evidence") != std::string::npos);
    EXPECT_TRUE(json.find("cache_wcet_contribution_ns") != std::string::npos);
}

// =============================================================================
// Timing Requirement Verification Tests
// =============================================================================

TEST_F(CacheTimingWCETAnalyzerTest, VerifyFCCCycleTime) {
    ap::WCETAnalysisTools::CodeStructureModel code_model;
    auto trace = createSimpleAccessTrace();
    auto profile = analyzer_->analyzeFunction("fcc_control", code_model, trace);

    auto result = analyzer_->verifyFCCCycleTime(profile);

    // Should have meaningful output
    EXPECT_GT(result.available_cache_budget.count(), 0);
    EXPECT_GE(result.cache_contribution.count(), 0);
    EXPECT_FALSE(result.evidence_summary.empty());
}

TEST_F(CacheTimingWCETAnalyzerTest, VerifySensorPipelineLatency) {
    ap::WCETAnalysisTools::CodeStructureModel code_model;
    std::vector<TaskCacheTimingProfile> stages;

    for (int i = 0; i < 3; ++i) {
        auto trace = createSimpleAccessTrace();
        auto profile = analyzer_->analyzeFunction("sensor_stage_" + std::to_string(i), code_model, trace);
        stages.push_back(profile);
    }

    auto result = analyzer_->verifySensorPipelineLatency(stages);

    EXPECT_GT(result.available_cache_budget.count(), 0);
    EXPECT_GT(result.cache_contribution.count(), 0);  // 3 stages should have contribution
}

TEST_F(CacheTimingWCETAnalyzerTest, VerifyFEPResponseTime) {
    ap::WCETAnalysisTools::CodeStructureModel code_model;
    auto trace = createSimpleAccessTrace();
    auto profile = analyzer_->analyzeFunction("fep_task", code_model, trace);

    auto result = analyzer_->verifyFEPResponseTime(profile);

    // 200ms budget should have plenty of margin for cache timing
    EXPECT_GT(result.available_cache_budget.count(), 0);
    EXPECT_FALSE(result.evidence_summary.empty());
}

// =============================================================================
// Factory Tests
// =============================================================================

TEST_F(CacheTimingWCETAnalyzerTest, FactoryCreateDALAAnalyzer) {
    auto analyzer = CacheTimingAnalyzerFactory::createDALAAnalyzer(cache_hierarchy_);

    EXPECT_NE(analyzer, nullptr);

    auto config = analyzer->getConfiguration();
    EXPECT_EQ(config.target_dal, CacheAnalysisDAL::DAL_A);
    EXPECT_TRUE(config.context_sensitive_analysis);  // DAL A should have this
    EXPECT_GT(config.wcet_safety_factor, 1.0);  // Higher safety for DAL A
}

TEST_F(CacheTimingWCETAnalyzerTest, FactoryCreateDALBAnalyzer) {
    auto analyzer = CacheTimingAnalyzerFactory::createDALBAnalyzer(cache_hierarchy_);

    EXPECT_NE(analyzer, nullptr);

    auto config = analyzer->getConfiguration();
    EXPECT_EQ(config.target_dal, CacheAnalysisDAL::DAL_B);
}

TEST_F(CacheTimingWCETAnalyzerTest, FactoryCreateFCCAnalyzer) {
    auto analyzer = CacheTimingAnalyzerFactory::createFCCAnalyzer(cache_hierarchy_);

    EXPECT_NE(analyzer, nullptr);

    auto config = analyzer->getConfiguration();
    EXPECT_EQ(config.target_dal, CacheAnalysisDAL::DAL_A);  // FCC is DAL A
    EXPECT_FALSE(config.potential_preempting_tasks.empty());
}

TEST_F(CacheTimingWCETAnalyzerTest, FactoryCreateARMCortexRAnalyzer) {
    auto analyzer = CacheTimingAnalyzerFactory::createARMCortexRAnalyzer();

    EXPECT_NE(analyzer, nullptr);

    // Should work with default ARM cache config
    auto trace = createSimpleAccessTrace();
    ap::WCETAnalysisTools::CodeStructureModel code_model;
    auto profile = analyzer->analyzeFunction("arm_test", code_model, trace);

    EXPECT_EQ(profile.task_name, "arm_test");
}

TEST_F(CacheTimingWCETAnalyzerTest, FactoryCreatePowerPCe500Analyzer) {
    auto analyzer = CacheTimingAnalyzerFactory::createPowerPCe500Analyzer();

    EXPECT_NE(analyzer, nullptr);

    auto trace = createSimpleAccessTrace();
    ap::WCETAnalysisTools::CodeStructureModel code_model;
    auto profile = analyzer->analyzeFunction("ppc_test", code_model, trace);

    EXPECT_EQ(profile.task_name, "ppc_test");
}

// =============================================================================
// Integration Tests
// =============================================================================

TEST_F(CacheTimingWCETAnalyzerTest, IntegrationCompleteAnalysisWorkflow) {
    // Configure analyzer
    CacheTimingAnalysisConfig config;
    config.target_dal = CacheAnalysisDAL::DAL_B;
    config.compute_crpd = true;
    config.potential_preempting_tasks = {"high_prio_task"};
    config.cache_hierarchy = cache_hierarchy_;
    analyzer_->configure(config);

    // Create code model
    ap::WCETAnalysisTools::CodeStructureModel code_model;
    ap::WCETAnalysisTools::CodeStructureModel::CodeBlock block;
    block.id = "main_block";
    block.start_address = 0x1000;
    block.end_address = 0x2000;
    block.function_name = "integration_test";
    block.base_wcet = 1000.0;
    block.has_conditional = false;
    block.has_loop = true;
    block.max_loop_iterations = 10;
    code_model.blocks["main_block"] = block;
    code_model.entry_points.insert("main_block");

    // Create memory trace
    auto trace = createLoopAccessTrace(10);

    // Analyze function
    auto profile = analyzer_->analyzeFunction("integration_test", code_model, trace);

    // Verify results
    EXPECT_EQ(profile.task_name, "integration_test");
    EXPECT_GT(profile.cache_wcet_contribution.count(), 0);
    EXPECT_GT(profile.total_working_set_bytes, 0);
    EXPECT_FALSE(profile.path_results.empty());

    // CRPD should be computed
    EXPECT_FALSE(profile.crpd_by_preempting_task.empty());

    // Generate certification evidence
    auto evidence = analyzer_->generateCertificationEvidence(
        "DR-FCC-04", "integration_test", profile);

    EXPECT_FALSE(evidence.verification_date.empty());
    EXPECT_GT(evidence.path_coverage_percentage, 0.0);

    // Verify timing requirement
    auto timing_result = analyzer_->verifyFCCCycleTime(profile);
    EXPECT_FALSE(timing_result.evidence_summary.empty());
}

TEST_F(CacheTimingWCETAnalyzerTest, IntegrationCacheTimingBoundsRetrieval) {
    ap::WCETAnalysisTools::CodeStructureModel code_model;
    auto trace = createSimpleAccessTrace();
    auto profile = analyzer_->analyzeFunction("bounds_test", code_model, trace);

    auto [bcet, wcet] = analyzer_->getCacheTimingBounds("bounds_test");

    EXPECT_EQ(bcet, profile.cache_bcet_contribution);
    EXPECT_EQ(wcet, profile.cache_wcet_contribution);
}

TEST_F(CacheTimingWCETAnalyzerTest, IntegrationMissingFunction) {
    auto [bcet, wcet] = analyzer_->getCacheTimingBounds("nonexistent_function");

    EXPECT_EQ(bcet.count(), 0);
    EXPECT_EQ(wcet.count(), 0);
}

// =============================================================================
// Edge Case Tests
// =============================================================================

TEST_F(CacheTimingWCETAnalyzerTest, EmptyTrace) {
    ap::WCETAnalysisTools::CodeStructureModel code_model;
    std::vector<MemoryAccessPattern> empty_trace;

    auto profile = analyzer_->analyzeFunction("empty_trace", code_model, empty_trace);

    EXPECT_EQ(profile.task_name, "empty_trace");
    EXPECT_EQ(profile.cache_wcet_contribution.count(), 0);
    EXPECT_EQ(profile.total_working_set_bytes, 0);
}

TEST_F(CacheTimingWCETAnalyzerTest, SingleAccess) {
    ap::WCETAnalysisTools::CodeStructureModel code_model;
    std::vector<MemoryAccessPattern> single_trace;

    MemoryAccessPattern access;
    access.address = 0x10000000;
    access.size = 4;
    access.is_read = true;
    single_trace.push_back(access);

    auto profile = analyzer_->analyzeFunction("single_access", code_model, single_trace);

    EXPECT_EQ(profile.task_name, "single_access");
    EXPECT_GT(profile.cache_wcet_contribution.count(), 0);
}

TEST_F(CacheTimingWCETAnalyzerTest, AllMisses) {
    // Create trace where every access conflicts
    auto trace = createConflictingAccessTrace();

    ap::WCETAnalysisTools::CodeStructureModel code_model;
    auto profile = analyzer_->analyzeFunction("all_misses", code_model, trace);

    // With many conflicts, most should be misses
    bool found_misses = false;
    for (const auto& path : profile.path_results) {
        if (path.guaranteed_misses > 0) {
            found_misses = true;
            break;
        }
    }
    EXPECT_TRUE(found_misses);
}

TEST_F(CacheTimingWCETAnalyzerTest, AllHits) {
    // Create trace with perfect locality (same address repeated)
    std::vector<MemoryAccessPattern> trace;
    for (int i = 0; i < 100; ++i) {
        MemoryAccessPattern access;
        access.address = 0x10000000;  // Same address every time
        access.size = 4;
        access.is_read = true;
        trace.push_back(access);
    }

    ap::WCETAnalysisTools::CodeStructureModel code_model;
    auto profile = analyzer_->analyzeFunction("all_hits", code_model, trace);

    // Should have many hits after first access
    for (const auto& path : profile.path_results) {
        // First access is miss, rest should be hits
        EXPECT_GE(path.guaranteed_hits, trace.size() - 10);  // Allow some margin
    }
}

// =============================================================================
// DO-178C Compliance Tests
// =============================================================================

TEST_F(CacheTimingWCETAnalyzerTest, DO178CSafetyMargins) {
    CacheTimingAnalysisConfig config;
    config.target_dal = CacheAnalysisDAL::DAL_A;
    config.wcet_safety_factor = 1.5;  // 50% safety margin for DAL A
    config.cache_hierarchy = cache_hierarchy_;
    analyzer_->configure(config);

    ap::WCETAnalysisTools::CodeStructureModel code_model;
    auto trace = createSimpleAccessTrace();
    auto profile = analyzer_->analyzeFunction("safety_test", code_model, trace);

    auto evidence = analyzer_->generateCertificationEvidence(
        "CR-PT-05", "safety_test", profile);

    // Safety margin should reflect configured factor
    EXPECT_GE(evidence.safety_margin, 1.0);
}

TEST_F(CacheTimingWCETAnalyzerTest, DO178CTraceability) {
    ap::WCETAnalysisTools::CodeStructureModel code_model;
    auto trace = createSimpleAccessTrace();
    auto profile = analyzer_->analyzeFunction("trace_test", code_model, trace);

    auto evidence = analyzer_->generateCertificationEvidence(
        "DR-FCC-04", "trace_test", profile);

    // Should have requirement traceability
    EXPECT_FALSE(evidence.traced_requirements.empty());
    EXPECT_FALSE(evidence.traced_test_cases.empty());
}

TEST_F(CacheTimingWCETAnalyzerTest, DO178CAssumptions) {
    ap::WCETAnalysisTools::CodeStructureModel code_model;
    auto trace = createSimpleAccessTrace();
    auto profile = analyzer_->analyzeFunction("assumptions_test", code_model, trace);

    auto evidence = analyzer_->generateCertificationEvidence(
        "PR-FCC-01", "assumptions_test", profile);

    // Should document analysis assumptions
    EXPECT_FALSE(evidence.analysis_assumptions.empty());
}

// =============================================================================
// Performance Tests (Basic Sanity)
// =============================================================================

TEST_F(CacheTimingWCETAnalyzerTest, PerformanceLargeTrace) {
    // Create larger trace
    std::vector<MemoryAccessPattern> large_trace;
    for (size_t i = 0; i < 10000; ++i) {
        MemoryAccessPattern access;
        access.address = 0x10000000 + (i % 1000) * 64;
        access.size = 4;
        access.is_read = (i % 3 != 0);  // Mix of reads and writes
        access.loop_iteration = i / 1000;
        large_trace.push_back(access);
    }

    ap::WCETAnalysisTools::CodeStructureModel code_model;

    auto start = std::chrono::high_resolution_clock::now();
    auto profile = analyzer_->analyzeFunction("large_trace", code_model, large_trace);
    auto end = std::chrono::high_resolution_clock::now();

    auto duration = std::chrono::duration_cast<std::chrono::milliseconds>(end - start);

    // Should complete in reasonable time (< 5 seconds)
    EXPECT_LT(duration.count(), 5000);
    EXPECT_EQ(profile.task_name, "large_trace");
}

int main(int argc, char **argv) {
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
