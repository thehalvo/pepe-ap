#include "flight_control_computer.h"
#include "wcet_analysis_tools.h"
#include "wcet_annotations.h"
#include <iostream>
#include <chrono>
#include <thread>
#include <vector>
#include <algorithm>
#include <cmath>
#include <fstream>

using namespace ap;

/**
 * This example demonstrates how to use the WCET Analysis Tools with
 * the Flight Control Computer implementation per DO-178C DAL A requirements.
 */

// Example FCC function with WCET annotations
void exampleFCCFunction() {
    // Start WCET measurement for the function
    WCET_MEASURE_FUNCTION(exampleFCCFunction);
    
    // Annotate the main loop's bound
    WCET_LOOP_BOUND("main_loop", 100);
    
    // Start block measurement
    WCET_BLOCK_START(initialization);
    
    // Perform initialization
    std::vector<double> data(1000);
    for (size_t i = 0; i < data.size(); ++i) {
        data[i] = std::sin(static_cast<double>(i) * 0.01);
    }
    
    WCET_BLOCK_END(initialization);
    
    // Start loop measurement
    WCET_LOOP_START(main_loop);
    
    // Main processing loop
    for (size_t i = 0; i < 100; ++i) {
        // Record loop iteration
        WCET_LOOP_ITERATION(main_loop, i);
        
        // Conditional branch
        bool condition = (i % 2 == 0);
        WCET_RECORD_BRANCH(even_odd_branch, condition);
        
        if (condition) {
            WCET_BLOCK_START(even_block);
            // Process even iterations
            for (size_t j = 0; j < data.size(); j += 2) {
                data[j] *= 1.01;
            }
            WCET_BLOCK_END(even_block);
        } else {
            WCET_BLOCK_START(odd_block);
            // Process odd iterations
            for (size_t j = 1; j < data.size(); j += 2) {
                data[j] *= 0.99;
            }
            WCET_BLOCK_END(odd_block);
        }
    }
    
    WCET_LOOP_END(main_loop);
    
    // Finalization block
    WCET_BLOCK_START(finalization);
    
    // Compute result
    double result = 0.0;
    for (size_t i = 0; i < data.size(); ++i) {
        result += data[i];
    }
    
    WCET_BLOCK_END(finalization);
    
    // End function measurement happens automatically via destructor
}

// Example function to analyze the FCC timing
void analyzeFCCTiming() {
    // Initialize WCET analysis for autopilot components
    AutopilotWCETAnalysis::initialize();
    
    // Get WCET analysis tools instance
    WCETAnalysisTools& wcet_tools = WCETAnalysisTools::getInstance();
    
    // Configure analysis with DAL A options (highest safety requirements)
    wcet_tools.configureAnalysis(WCETAnalysisTools::getDAL_A_Options());
    
    // Run the example function multiple times to gather measurements
    std::cout << "Running example function to gather timing measurements..." << std::endl;
    for (size_t i = 0; i < 100; ++i) {
        exampleFCCFunction();
    }
    
    // Analyze the function
    std::cout << "Analyzing function timing..." << std::endl;
    WCETAnalysisTools::WCETResult result = wcet_tools.analyzeFunction("exampleFCCFunction");
    
    // Print results
    std::cout << "WCET Analysis Results:" << std::endl;
    std::cout << "======================" << std::endl;
    std::cout << "Function: " << result.function_name << std::endl;
    std::cout << "WCET estimate: " << result.wcet_estimate_ns / 1e6 << " ms" << std::endl;
    std::cout << "WCET bound: " << result.wcet_bound_ns / 1e6 << " ms" << std::endl;
    std::cout << "Maximum measured execution time: " << result.wcet_measured_ns / 1e6 << " ms" << std::endl;
    std::cout << "Average execution time: " << result.average_execution_ns / 1e6 << " ms" << std::endl;
    std::cout << "Standard deviation: " << result.standard_deviation_ns / 1e6 << " ms" << std::endl;
    std::cout << "Safety margin: " << (result.safety_margin * 100.0) << "%" << std::endl;
    std::cout << "Sample count: " << result.sample_count << std::endl;
    std::cout << "Path count: " << result.path_count << std::endl;
    std::cout << std::endl;
    
    // Check if there are bottlenecks
    if (!result.bottlenecks.empty()) {
        std::cout << "Bottlenecks:" << std::endl;
        for (const auto& bottleneck : result.bottlenecks) {
            std::cout << "- " << bottleneck << std::endl;
        }
        std::cout << std::endl;
    }
    
    // Register a test requirement
    wcet_tools.registerRequirement({
        "TEST-REQ-01",
        "exampleFCCFunction",
        "TestComponent",
        20.0 * 1e6, // 20ms in nanoseconds
        DevelopmentAssuranceLevel::DAL_A,
        "Example function timing requirement (DAL A)",
        true
    });
    
    // Verify the requirement
    bool meets_requirement = wcet_tools.verifyWCETRequirement("exampleFCCFunction");
    std::cout << "Meets requirement: " << (meets_requirement ? "YES" : "NO") << std::endl;
    std::cout << std::endl;
    
    // Generate reports
    std::cout << "Generating reports..." << std::endl;
    wcet_tools.generateWCETReport("example_wcet_report.html");
    wcet_tools.generateDO178CComplianceReport("example_do178c_report.html");
    wcet_tools.exportWCETDataToCSV("example_wcet_data.csv");
    std::cout << "Reports generated." << std::endl;
    std::cout << std::endl;
    
    // Analyze the entire autopilot system
    std::cout << "Analyzing autopilot system..." << std::endl;
    WCETAnalysisTools::WCETAnalysisReport report = wcet_tools.analyzeAutopilotSystem();
    
    std::cout << "Autopilot System Analysis Summary:" << std::endl;
    std::cout << "==================================" << std::endl;
    std::cout << "Total functions analyzed: " << report.results.size() << std::endl;
    
    size_t passed = 0;
    for (const auto& res : report.results) {
        if (res.passes_requirement) {
            passed++;
        }
    }
    
    std::cout << "Functions passing requirements: " << passed << " / " 
              << report.results.size() << " (" 
              << (report.results.empty() ? 100 : (passed * 100 / report.results.size())) 
              << "%)" << std::endl;
    std::cout << "Overall compliance: " << (report.overall_compliance ? "PASS" : "FAIL") << std::endl;
    std::cout << std::endl;
}

// Example of WCET profiling in a Flight Control Computer method
void exampleFCCMethod() {
    // Start WCET profiling for this method
    WCETProfiler profiler("FlightControlComputer::exampleMethod");
    
    // Simulate sensor data processing
    profiler.enterBlock("sensor_processing");
    std::this_thread::sleep_for(std::chrono::milliseconds(2));
    profiler.exitBlock("sensor_processing");
    
    // Simulate control law computation
    profiler.enterBlock("control_law_computation");
    
    // Record a branch decision
    bool complex_calculation = true;
    profiler.recordBranchDecision("complex_calc_branch", complex_calculation);
    
    if (complex_calculation) {
        // Simulate complex calculation
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
        
        // Simulate a loop with multiple iterations
        for (int i = 0; i < 10; ++i) {
            profiler.recordLoopIteration("control_loop", i);
            std::this_thread::sleep_for(std::chrono::microseconds(500));
        }
    } else {
        // Simulate simple calculation
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
    
    profiler.exitBlock("control_law_computation");
    
    // Simulate actuator command generation
    profiler.enterBlock("actuator_commands");
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
    profiler.exitBlock("actuator_commands");
    
    // WCET profiling ends automatically when the profiler goes out of scope
}

// Example of safety-critical FCC timing validation
void validateFCCSafetyCriticalTimings() {
    WCETAnalysisTools& wcet_tools = WCETAnalysisTools::getInstance();
    
    // Configure for DO-178C DAL A analysis
    wcet_tools.configureAnalysis(WCETAnalysisTools::getDAL_A_Options());
    
    // Run some simulated FCC functions
    for (size_t i = 0; i < 20; ++i) {
        exampleFCCMethod();
    }
    
    // Analyze the FCC method
    WCETAnalysisTools::WCETResult result = wcet_tools.analyzeFunction("FlightControlComputer::exampleMethod");
    
    // Register a requirement based on the FCC cycle time requirement (20ms)
    // For this example, we'll use 10ms since our example method is only part of the cycle
    wcet_tools.registerRequirement({
        "FCC-SAFETY-01",
        "FlightControlComputer::exampleMethod",
        "FlightControlComputer",
        10.0 * 1e6, // 10ms in nanoseconds
        DevelopmentAssuranceLevel::DAL_A,
        "Safety-critical FCC method timing requirement (DAL A)",
        true
    });
    
    // Verify the requirement
    bool meets_requirement = wcet_tools.verifyWCETRequirement("FlightControlComputer::exampleMethod");
    
    std::cout << "Safety-Critical FCC Timing Validation:" << std::endl;
    std::cout << "====================================" << std::endl;
    std::cout << "Function: FlightControlComputer::exampleMethod" << std::endl;
    std::cout << "WCET bound: " << result.wcet_bound_ns / 1e6 << " ms" << std::endl;
    std::cout << "Requirement: 10.0 ms" << std::endl;
    std::cout << "Meets requirement: " << (meets_requirement ? "YES" : "NO") << std::endl;
    std::cout << "Safety margin: " << (result.safety_margin * 100.0) << "%" << std::endl;
    std::cout << "Confidence level: " << (result.confidence_level * 100.0) << "%" << std::endl;
    
    if (!meets_requirement) {
        std::cout << "WARNING: Safety-critical function does not meet its timing requirement!" << std::endl;
        
        // Find bottlenecks
        std::vector<std::string> bottlenecks = wcet_tools.findBottlenecks("FlightControlComputer::exampleMethod");
        
        if (!bottlenecks.empty()) {
            std::cout << "Bottlenecks:" << std::endl;
            for (const auto& bottleneck : bottlenecks) {
                std::cout << "- " << bottleneck << std::endl;
            }
        }
        
        // Get optimization recommendations
        std::vector<std::string> recommendations = 
            wcet_tools.generateOptimizationRecommendations("FlightControlComputer::exampleMethod");
        
        if (!recommendations.empty()) {
            std::cout << "Optimization Recommendations:" << std::endl;
            for (const auto& rec : recommendations) {
                std::cout << "- " << rec << std::endl;
            }
        }
    }
    
    std::cout << std::endl;
}

// Main example function
int main() {
    std::cout << "==== WCET Analysis Tools Example ====" << std::endl;
    std::cout << std::endl;
    
    // Run the example function analysis
    analyzeFCCTiming();
    
    // Run the safety-critical timing validation
    validateFCCSafetyCriticalTimings();
    
    // Run a full autopilot system analysis
    std::cout << "Running full autopilot system analysis..." << std::endl;
    AutopilotWCETAnalysis::runWCETAnalysisTestSuite("autopilot_wcet_analysis.html");
    std::cout << "Analysis complete. See autopilot_wcet_analysis.html for results." << std::endl;
    
    return 0;
}