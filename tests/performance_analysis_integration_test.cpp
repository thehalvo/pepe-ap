#include <gtest/gtest.h>
#include <chrono>
#include <thread>
#include <vector>
#include <numeric>
#include "formal_wcet_analysis.h"
#include "static_memory_allocation_proof.h"
#include "stack_depth_analysis.h"
#include "interrupt_latency_analysis.h"
#include "wcet_analysis_tools.h"
#include "flight_control_computers.h"
#include "sensor_interfaces.h"
#include "flight_envelope_protection.h"
#include "stall_protection.h"

using namespace ap;
using namespace std::chrono_literals;

/**
 * @brief Performance Analysis Integration Test Suite
 * 
 * Tests the integration of WCET analysis, memory allocation proof,
 * stack depth analysis, and interrupt latency analysis for DO-178C compliance
 */
class PerformanceAnalysisIntegrationTest : public ::testing::Test {
protected:
    void SetUp() override {
        // Initialize all analysis tools
        formal_wcet_ = &FormalWCETAnalysis::getInstance();
        memory_proof_ = &StaticMemoryAllocationProof::getInstance();
        stack_analysis_ = &StackDepthAnalysis::getInstance();
        interrupt_analysis_ = &InterruptLatencyAnalysis::getInstance();
        wcet_tools_ = &WCETAnalysisTools::getInstance();
        
        // Configure for DO-178C DAL A testing
        configureDalAAnalysis();
    }
    
    void TearDown() override {
        // Clean up any test artifacts
    }
    
    void configureDalAAnalysis() {
        // Configure WCET analysis
        auto wcet_options = WCETAnalysisTools::getDAL_A_Options();
        wcet_tools_->configureAnalysis(wcet_options);
        
        // Configure formal WCET
        FormalWCETAnalysis::VerificationOptions formal_options;
        formal_options.primary_technique = FormalWCETAnalysis::FormalTechnique::INTEGER_LINEAR_PROGRAMMING;
        formal_options.use_incremental_verification = true;
        formal_options.produce_proof_certificates = true;
        formal_options.consider_hardware_model = true;
        formal_wcet_->configure(formal_options);
        
        // Configure memory proof
        StaticMemoryAllocationProof::AnalysisOptions memory_options;
        memory_options.analyze_stack_usage = true;
        memory_options.analyze_recursion = true;
        memory_options.verify_linker_script = true;
        memory_options.dal_level = DevelopmentAssuranceLevel::A;
        memory_proof_->configure(memory_options);
        
        // Configure stack analysis
        StackDepthAnalysis::AnalysisOptions stack_options;
        stack_options.method = StackDepthAnalysis::AnalysisMethod::HYBRID_ANALYSIS;
        stack_options.analyze_indirect_calls = true;
        stack_options.analyze_interrupts = true;
        stack_options.detect_recursion = true;
        stack_analysis_->configure(stack_options);
        
        // Configure interrupt analysis
        InterruptLatencyAnalysis::AnalysisConfiguration interrupt_config;
        interrupt_config.analyze_nested_interrupts = true;
        interrupt_config.analyze_critical_sections = true;
        interrupt_config.consider_cache_effects = true;
        interrupt_config.cpu_frequency_hz = 200e6; // 200 MHz
        interrupt_analysis_->configure(interrupt_config);
    }
    
    // Helper function to simulate a control function
    double simulateControlFunction(int iterations) {
        auto start = std::chrono::high_resolution_clock::now();
        
        double result = 0.0;
        for (int i = 0; i < iterations; ++i) {
            // Simulate some computation
            result += std::sin(i * 0.1) * std::cos(i * 0.2);
            
            // Simulate conditional branches
            if (i % 10 == 0) {
                result *= 0.99;
            }
            
            // Simulate loop with bounded iterations
            for (int j = 0; j < 5; ++j) {
                result += j * 0.001;
            }
        }
        
        auto end = std::chrono::high_resolution_clock::now();
        auto duration = std::chrono::duration_cast<std::chrono::nanoseconds>(end - start);
        
        return duration.count();
    }
    
protected:
    FormalWCETAnalysis* formal_wcet_;
    StaticMemoryAllocationProof* memory_proof_;
    StackDepthAnalysis* stack_analysis_;
    InterruptLatencyAnalysis* interrupt_analysis_;
    WCETAnalysisTools* wcet_tools_;
};

/**
 * @brief Test formal WCET analysis integration
 */
TEST_F(PerformanceAnalysisIntegrationTest, TestFormalWCETAnalysis) {
    // Register timing constraint for FCC control loop
    FormalWCETAnalysis::FormalConstraint fcc_constraint;
    fcc_constraint.id = "FCC-WCET-001";
    fcc_constraint.type = FormalWCETAnalysis::ConstraintType::EXECUTION_TIME_BOUND;
    fcc_constraint.scope = "FCC::executeControlLaw";
    fcc_constraint.bound_ns = 20e6; // 20ms requirement
    fcc_constraint.dal = DevelopmentAssuranceLevel::A;
    formal_wcet_->addConstraint(fcc_constraint);
    
    // Create a mock code model
    WCETAnalysisTools::CodeStructureModel code_model;
    WCETAnalysisTools::CodeStructureModel::CodeBlock main_block;
    main_block.id = "main_control";
    main_block.function_name = "FCC::executeControlLaw";
    main_block.base_wcet = 15e6; // 15ms base WCET
    main_block.has_conditional = true;
    main_block.has_loop = true;
    main_block.max_loop_iterations = 10;
    code_model.blocks["main_control"] = main_block;
    code_model.entry_points.insert("main_control");
    
    // Perform formal analysis
    auto proof = formal_wcet_->analyzeFunctionFormally("FCC::executeControlLaw", code_model);
    
    EXPECT_TRUE(proof.is_sound);
    EXPECT_LE(proof.proven_wcet_bound_ns, 20e6);
    EXPECT_FALSE(proof.proof_certificate.empty());
    
    // Verify the constraint
    auto verification_report = formal_wcet_->verifyAllConstraints();
    EXPECT_TRUE(verification_report.all_constraints_satisfied);
}

/**
 * @brief Test static memory allocation proof
 */
TEST_F(PerformanceAnalysisIntegrationTest, TestStaticMemoryAllocation) {
    // Add memory constraints
    StaticMemoryAllocationProof::AllocationConstraint fcc_constraint;
    fcc_constraint.id = "FCC-MEM-001";
    fcc_constraint.description = "FCC total static memory";
    fcc_constraint.region = StaticMemoryAllocationProof::MemoryRegion::DATA;
    fcc_constraint.max_size_bytes = 1024 * 1024; // 1MB
    fcc_constraint.dal = DevelopmentAssuranceLevel::A;
    memory_proof_->addConstraint(fcc_constraint);
    
    // Analyze system memory usage
    auto memory_proof = memory_proof_->analyzeSystem();
    
    EXPECT_TRUE(memory_proof.no_dynamic_allocation);
    EXPECT_TRUE(memory_proof.all_bounds_verified);
    EXPECT_EQ(memory_proof.heap_usage, 0); // No heap usage allowed
    
    // Verify no dynamic allocation
    EXPECT_TRUE(memory_proof_->verifyNoDynamicAllocation());
    
    // Generate certification evidence
    auto cert_evidence = memory_proof_->generateCertificationEvidence();
    EXPECT_TRUE(cert_evidence.ready_for_certification);
}

/**
 * @brief Test stack depth analysis
 */
TEST_F(PerformanceAnalysisIntegrationTest, TestStackDepthAnalysis) {
    // Register stack requirements
    StackDepthAnalysis::StackRequirement fcc_stack_req;
    fcc_stack_req.id = "FCC-STACK-001";
    fcc_stack_req.description = "FCC main task stack";
    fcc_stack_req.scope = "FCC::mainTask";
    fcc_stack_req.max_stack_bytes = 64 * 1024; // 64KB
    fcc_stack_req.warning_threshold_bytes = 48 * 1024; // 48KB warning
    fcc_stack_req.dal = DevelopmentAssuranceLevel::A;
    fcc_stack_req.include_interrupt_overhead = true;
    stack_analysis_->registerRequirement(fcc_stack_req);
    
    // Analyze stack depth
    auto stack_result = stack_analysis_->analyzeStackDepth("FCC::mainTask");
    
    EXPECT_LT(stack_result.worst_case_stack_depth, 64 * 1024);
    EXPECT_FALSE(stack_result.worst_case_path.contains_recursion);
    EXPECT_TRUE(stack_result.meets_requirements);
    
    // Check for recursion
    auto recursive_paths = stack_analysis_->detectRecursion();
    EXPECT_TRUE(recursive_paths.empty());
    
    // Generate certification report
    auto cert_report = stack_analysis_->generateCertificationEvidence();
    EXPECT_TRUE(cert_report.all_requirements_met);
}

/**
 * @brief Test interrupt latency analysis
 */
TEST_F(PerformanceAnalysisIntegrationTest, TestInterruptLatencyAnalysis) {
    // Register control loop timer interrupt
    InterruptLatencyAnalysis::InterruptSpecification timer_isr;
    timer_isr.interrupt_name = "ControlLoopTimer";
    timer_isr.type = InterruptLatencyAnalysis::InterruptType::HARDWARE_TIMER;
    timer_isr.priority = InterruptLatencyAnalysis::PriorityLevel::CRITICAL;
    timer_isr.vector_number = 32;
    timer_isr.max_frequency_hz = 50; // 50Hz control loop
    timer_isr.min_interarrival_ns = 20e6; // 20ms
    timer_isr.handler_wcet_ns = 100e3; // 100us handler
    timer_isr.dal = DevelopmentAssuranceLevel::A;
    interrupt_analysis_->registerInterrupt(timer_isr);
    
    // Add timing requirement
    InterruptLatencyAnalysis::InterruptRequirement timer_req;
    timer_req.requirement_id = "ISR-TIM-001";
    timer_req.interrupt_name = "ControlLoopTimer";
    timer_req.max_latency_ns = 1e6; // 1ms max latency
    timer_req.max_jitter_ns = 100e3; // 100us max jitter
    timer_req.dal = DevelopmentAssuranceLevel::A;
    interrupt_analysis_->addRequirement(timer_req);
    
    // Analyze interrupt response time
    auto response_bound = interrupt_analysis_->analyzeResponseTime("ControlLoopTimer");
    
    EXPECT_LE(response_bound.worst_case_latency_ns, 1e6);
    EXPECT_LE(response_bound.jitter_ns, 100e3);
    EXPECT_TRUE(response_bound.meets_requirement);
    
    // Perform schedulability analysis
    EXPECT_TRUE(interrupt_analysis_->performSchedulabilityAnalysis());
    
    // Check for priority inversions
    auto inversions = interrupt_analysis_->detectPriorityInversions();
    EXPECT_TRUE(inversions.empty());
}

/**
 * @brief Test integrated autopilot performance analysis
 */
TEST_F(PerformanceAnalysisIntegrationTest, TestAutopilotIntegration) {
    // Register all autopilot component requirements
    AutopilotFormalWCET::registerFCCFormalConstraints(*formal_wcet_);
    AutopilotFormalWCET::registerSensorFusionConstraints(*formal_wcet_);
    AutopilotFormalWCET::registerFEPConstraints(*formal_wcet_);
    AutopilotFormalWCET::registerStallProtectionConstraints(*formal_wcet_);
    
    AutopilotStaticMemory::defineFCCMemoryConstraints(*memory_proof_);
    AutopilotStaticMemory::defineSensorFusionConstraints(*memory_proof_);
    AutopilotStaticMemory::defineFEPConstraints(*memory_proof_);
    
    AutopilotStackVerification::defineFCCStackRequirements(*stack_analysis_);
    AutopilotStackVerification::defineSensorFusionRequirements(*stack_analysis_);
    AutopilotStackVerification::defineFEPRequirements(*stack_analysis_);
    
    AutopilotInterruptConfig::configureFCCInterrupts(*interrupt_analysis_);
    AutopilotInterruptConfig::configureSensorInterrupts(*interrupt_analysis_);
    AutopilotInterruptConfig::configureControlLoopTimers(*interrupt_analysis_);
    
    // Verify all components
    EXPECT_TRUE(formal_wcet_->verifyAutopilotTiming("test_report.pdf"));
    EXPECT_TRUE(memory_proof_->verifyAutopilotMemoryAllocation());
    EXPECT_TRUE(stack_analysis_->verifyAutopilotStackUsage());
    EXPECT_TRUE(interrupt_analysis_->verifyAutopilotInterrupts());
    
    // Generate certification packages
    std::string cert_dir = "certification_evidence";
    AutopilotFormalWCET::generateCertificationPackage(cert_dir);
    AutopilotStaticMemory::generateCertificationPackage(cert_dir);
    AutopilotStackVerification::generateCertificationPackage(cert_dir);
}

/**
 * @brief Test real-time monitoring integration
 */
TEST_F(PerformanceAnalysisIntegrationTest, TestRealTimeMonitoring) {
    // Enable monitoring for all tools
    wcet_tools_->startMonitoring();
    stack_analysis_->enableRuntimeMonitoring(true);
    interrupt_analysis_->enableRuntimeMonitoring(true);
    
    // Simulate some control loop executions
    for (int i = 0; i < 100; ++i) {
        // Record execution time
        double exec_time_ns = simulateControlFunction(1000);
        wcet_tools_->recordExecutionTime("TestControlFunction", exec_time_ns);
        
        // Small delay to simulate periodic execution
        std::this_thread::sleep_for(10ms);
    }
    
    // Check for violations
    auto wcet_violations = wcet_tools_->getWCETViolations();
    EXPECT_TRUE(wcet_violations.empty());
    
    // Get runtime statistics
    auto runtime_stack = stack_analysis_->getRuntimeStackData();
    EXPECT_FALSE(runtime_stack.empty());
    
    // Stop monitoring
    wcet_tools_->stopMonitoring();
    stack_analysis_->enableRuntimeMonitoring(false);
    interrupt_analysis_->enableRuntimeMonitoring(false);
}

/**
 * @brief Test cross-validation of analysis methods
 */
TEST_F(PerformanceAnalysisIntegrationTest, TestCrossValidation) {
    // Perform WCET analysis with multiple methods
    auto static_result = wcet_tools_->analyzeFunction("TestFunction", 
        WCETAnalysisTools::AnalysisMethod::STATIC_ANALYSIS);
    auto measurement_result = wcet_tools_->analyzeFunction("TestFunction",
        WCETAnalysisTools::AnalysisMethod::MEASUREMENT_BASED);
    auto hybrid_result = wcet_tools_->analyzeFunction("TestFunction",
        WCETAnalysisTools::AnalysisMethod::HYBRID);
    
    // Results should be consistent within safety margin
    double max_wcet = std::max({static_result.wcet_bound_ns,
                               measurement_result.wcet_bound_ns,
                               hybrid_result.wcet_bound_ns});
    double min_wcet = std::min({static_result.wcet_bound_ns,
                               measurement_result.wcet_bound_ns,
                               hybrid_result.wcet_bound_ns});
    
    double variation = (max_wcet - min_wcet) / min_wcet;
    EXPECT_LT(variation, 0.2); // Less than 20% variation
    
    // Cross-validate with formal methods
    auto formal_proofs = formal_wcet_->crossValidate("TestFunction");
    EXPECT_GE(formal_proofs.size(), 2);
    
    for (const auto& proof : formal_proofs) {
        EXPECT_TRUE(proof.is_sound);
        EXPECT_LE(std::abs(proof.proven_wcet_bound_ns - max_wcet) / max_wcet, 0.1);
    }
}

/**
 * @brief Test performance optimization recommendations
 */
TEST_F(PerformanceAnalysisIntegrationTest, TestOptimizationRecommendations) {
    // Get optimization recommendations from each tool
    auto wcet_recommendations = wcet_tools_->generateOptimizationRecommendations("TestFunction");
    auto stack_recommendations = stack_analysis_->suggestStackOptimizations("TestFunction");
    auto interrupt_recommendations = interrupt_analysis_->generateOptimizationRecommendations();
    
    // Should provide meaningful recommendations
    EXPECT_FALSE(wcet_recommendations.empty());
    EXPECT_FALSE(stack_recommendations.empty());
    EXPECT_FALSE(interrupt_recommendations.empty());
    
    // Verify recommendations are actionable
    for (const auto& rec : wcet_recommendations) {
        EXPECT_FALSE(rec.empty());
        EXPECT_NE(rec.find("reduce"), std::string::npos); // Contains actionable verb
    }
}

/**
 * @brief Test DO-178C compliance reporting
 */
TEST_F(PerformanceAnalysisIntegrationTest, TestDO178CCompliance) {
    // Generate DO-178C reports from all tools
    wcet_tools_->generateDO178CComplianceReport("wcet_do178c.pdf");
    formal_wcet_->generateDO178CEvidencePackage("formal_wcet_evidence");
    memory_proof_->generateDO178CReport("memory_do178c.pdf");
    interrupt_analysis_->generateCertificationEvidence("interrupt_evidence");
    
    // Check overall DO-178C compliance
    EXPECT_TRUE(wcet_tools_->checkDO178CCompliance());
    
    // Verify all tools agree on DAL A compliance
    auto wcet_report = wcet_tools_->analyzeAutopilotSystem();
    EXPECT_TRUE(wcet_report.overall_compliance);
    
    auto memory_evidence = memory_proof_->generateCertificationEvidence();
    EXPECT_TRUE(memory_evidence.ready_for_certification);
    
    auto stack_report = stack_analysis_->generateCertificationEvidence();
    EXPECT_TRUE(stack_report.all_requirements_met);
}

/**
 * @brief Performance benchmark test
 */
TEST_F(PerformanceAnalysisIntegrationTest, BenchmarkAnalysisPerformance) {
    auto start = std::chrono::high_resolution_clock::now();
    
    // Benchmark WCET analysis
    for (int i = 0; i < 10; ++i) {
        wcet_tools_->analyzeFunction("BenchmarkFunction");
    }
    
    auto wcet_time = std::chrono::high_resolution_clock::now();
    
    // Benchmark memory analysis
    memory_proof_->analyzeComponent("BenchmarkComponent");
    
    auto memory_time = std::chrono::high_resolution_clock::now();
    
    // Benchmark stack analysis
    stack_analysis_->analyzeStackDepth("BenchmarkFunction");
    
    auto stack_time = std::chrono::high_resolution_clock::now();
    
    // Benchmark interrupt analysis
    interrupt_analysis_->analyzeSystem();
    
    auto end = std::chrono::high_resolution_clock::now();
    
    // Calculate durations
    auto wcet_duration = std::chrono::duration_cast<std::chrono::milliseconds>(wcet_time - start);
    auto memory_duration = std::chrono::duration_cast<std::chrono::milliseconds>(memory_time - wcet_time);
    auto stack_duration = std::chrono::duration_cast<std::chrono::milliseconds>(stack_time - memory_time);
    auto interrupt_duration = std::chrono::duration_cast<std::chrono::milliseconds>(end - stack_time);
    
    // Analysis should complete in reasonable time
    EXPECT_LT(wcet_duration.count(), 1000); // Less than 1 second
    EXPECT_LT(memory_duration.count(), 500);
    EXPECT_LT(stack_duration.count(), 500);
    EXPECT_LT(interrupt_duration.count(), 500);
    
    std::cout << "Analysis Performance Benchmark:\n"
              << "  WCET Analysis: " << wcet_duration.count() << "ms\n"
              << "  Memory Analysis: " << memory_duration.count() << "ms\n"
              << "  Stack Analysis: " << stack_duration.count() << "ms\n"
              << "  Interrupt Analysis: " << interrupt_duration.count() << "ms\n";
}

int main(int argc, char** argv) {
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}