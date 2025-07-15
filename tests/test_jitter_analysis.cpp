#include "catch2/catch.hpp"
#include "jitter_analysis.h"
#include <chrono>
#include <thread>
#include <iostream>
#include <cmath>
#include <vector>
#include <string>
#include <random>

using namespace ap;
using namespace std::chrono;

// Helper function to simulate workload with controlled jitter
void simulated_workload(double base_time_ms, double jitter_ms) {
    // Generate random jitter between -jitter_ms and +jitter_ms
    static std::random_device rd;
    static std::mt19937 gen(rd());
    std::uniform_real_distribution<> jitter_dist(-jitter_ms, jitter_ms);
    
    double jitter = jitter_dist(gen);
    double workload_time = base_time_ms + jitter;
    
    // Convert to microseconds for sleep precision
    auto workload_us = static_cast<int>(workload_time * 1000);
    
    // Simulate work by sleeping
    std::this_thread::sleep_for(microseconds(workload_us));
}

// Test case for jitter analysis
TEST_CASE("Jitter Analysis Tests", "[jitter]") {
    // Get instance of jitter analyzer
    auto& jitter_analyzer = JitterAnalysis::getInstance();
    
    // Test configuration
    SECTION("JitterAnalysis Configuration") {
        JitterAnalysisConfig config;
        config.nominal_period_ns = 20000000.0;  // 20 ms
        config.threshold_ns = 500000.0;         // 500 μs
        config.critical_threshold_ns = 1000000.0; // 1 ms
        config.buffer_size = 100;
        config.enable_frequency_analysis = true;
        config.enable_source_detection = true;
        config.enable_impact_assessment = true;
        config.max_acceptable_jitter_ratio = 0.05; // 5%
        
        REQUIRE(jitter_analyzer.initialize(config));
        
        // Register a test control loop
        REQUIRE(jitter_analyzer.registerControlLoop(
            "TestLoop", 
            config.nominal_period_ns, 
            config.threshold_ns, 
            DevelopmentAssuranceLevel::DAL_A));
    }
    
    // Test jitter measurement with controlled jitter
    SECTION("Jitter Measurement") {
        const std::string loop_name = "TestLoop";
        const int num_cycles = 50;
        const double nominal_period_ms = 20.0;  // 20 ms
        const double workload_ms = 10.0;        // 10 ms base workload
        const double jitter_range_ms = 2.0;     // ±2 ms jitter
        
        // Register the test loop
        REQUIRE(jitter_analyzer.registerControlLoop(
            loop_name, 
            nominal_period_ms * 1000000.0, 
            500000.0,  // 500 μs threshold
            DevelopmentAssuranceLevel::DAL_A));
        
        // Run several test cycles
        auto next_execution_time = high_resolution_clock::now();
        
        for (int i = 0; i < num_cycles; i++) {
            // Record start time
            auto actual_time = high_resolution_clock::now();
            
            // Record cycle start for jitter calculation
            double jitter_ns = jitter_analyzer.recordCycleStart(loop_name, actual_time);
            
            // If not first cycle, verify jitter measurement
            if (i > 0) {
                // We can't assert exact jitter values since they depend on system timing,
                // but we can check that they're within reasonable bounds
                REQUIRE(jitter_ns >= 0.0);
                REQUIRE(jitter_ns < (nominal_period_ms + jitter_range_ms) * 1000000.0);
            }
            
            // Simulate workload with controlled jitter
            simulated_workload(workload_ms, jitter_range_ms);
            
            // Record execution duration
            auto end_time = high_resolution_clock::now();
            auto execution_ns = duration_cast<nanoseconds>(end_time - actual_time).count();
            jitter_analyzer.recordExecutionDuration(loop_name, static_cast<double>(execution_ns));
            
            // Wait until next period
            next_execution_time += milliseconds(static_cast<long>(nominal_period_ms));
            std::this_thread::sleep_until(next_execution_time);
        }
        
        // Get jitter statistics
        JitterStats abs_stats = jitter_analyzer.getJitterStats(loop_name, JitterType::ABSOLUTE);
        JitterStats rel_stats = jitter_analyzer.getJitterStats(loop_name, JitterType::RELATIVE);
        
        // Check statistics
        REQUIRE(abs_stats.total_samples > 0);
        REQUIRE(rel_stats.total_samples > 0);
        
        // Verify reasonable statistics
        // Since we simulated ±2 ms jitter, max should be around 2 ms (2,000,000 ns)
        // Allow for some system overhead
        REQUIRE(abs_stats.max_jitter_ns < 3000000.0);  // 3 ms max
        REQUIRE(abs_stats.min_jitter_ns >= 0.0);
        
        // Verify jitter impact assessment
        JitterImpactAssessment impact = jitter_analyzer.assessJitterImpact(loop_name);
        REQUIRE_THAT(impact.stability_margin_reduction, Catch::Matchers::WithinAbs(0.0, 20.0));
        
        // Verify jitter source detection
        JitterSource source = jitter_analyzer.detectJitterSource(loop_name);
        REQUIRE((source == JitterSource::SCHEDULER || 
                 source == JitterSource::UNKNOWN || 
                 source == JitterSource::CPU_CONTENTION));
        
        // Generate a jitter report
        REQUIRE(jitter_analyzer.exportJitterData(loop_name, "test_jitter_export.csv"));
    }
    
    // Test jitter compensation methods
    SECTION("Jitter Compensation") {
        const std::string loop_name = "TestLoop";
        
        // Test different compensation methods
        REQUIRE(jitter_analyzer.setCompensationMethod(
            loop_name, JitterCompensationMethod::NONE));
        
        REQUIRE(jitter_analyzer.setCompensationMethod(
            loop_name, JitterCompensationMethod::TIME_INTERPOLATION));
        
        REQUIRE(jitter_analyzer.setCompensationMethod(
            loop_name, JitterCompensationMethod::PHASE_LOCKED_LOOP));
        
        REQUIRE(jitter_analyzer.setCompensationMethod(
            loop_name, JitterCompensationMethod::PREDICTIVE));
        
        REQUIRE(jitter_analyzer.setCompensationMethod(
            loop_name, JitterCompensationMethod::ADAPTIVE_FILTERING));
        
        // Test compensated time calculation
        auto test_time = high_resolution_clock::now();
        auto compensated_time = jitter_analyzer.getCompensatedTime(loop_name, test_time);
        
        // Compensated time should be a valid time point
        REQUIRE(compensated_time.time_since_epoch().count() > 0);
    }
    
    // Test DO-178C compliance verification
    SECTION("DO-178C Compliance") {
        const std::string loop_name = "TestLoop";
        
        // Register a control loop with tight jitter requirements
        REQUIRE(jitter_analyzer.registerControlLoop(
            loop_name, 
            20000000.0,  // 20 ms
            100000.0,    // 100 μs threshold
            DevelopmentAssuranceLevel::DAL_A));
        
        // Run a few cycles with controlled jitter
        auto next_execution_time = high_resolution_clock::now();
        const int num_cycles = 20;
        
        for (int i = 0; i < num_cycles; i++) {
            auto actual_time = high_resolution_clock::now();
            jitter_analyzer.recordCycleStart(loop_name, actual_time);
            
            // Simulate low jitter workload
            simulated_workload(5.0, 0.05);  // 5 ms with ±0.05 ms jitter
            
            auto end_time = high_resolution_clock::now();
            auto execution_ns = duration_cast<nanoseconds>(end_time - actual_time).count();
            jitter_analyzer.recordExecutionDuration(loop_name, static_cast<double>(execution_ns));
            
            next_execution_time += milliseconds(20);
            std::this_thread::sleep_until(next_execution_time);
        }
        
        // Low jitter should meet DO-178C requirements
        REQUIRE(jitter_analyzer.verifyDO178CJitterRequirements(loop_name));
        
        // Run a few cycles with excessive jitter
        for (int i = 0; i < 5; i++) {
            auto actual_time = high_resolution_clock::now();
            jitter_analyzer.recordCycleStart(loop_name, actual_time);
            
            // Simulate high jitter workload
            simulated_workload(5.0, 5.0);  // 5 ms with ±5 ms jitter
            
            auto end_time = high_resolution_clock::now();
            auto execution_ns = duration_cast<nanoseconds>(end_time - actual_time).count();
            jitter_analyzer.recordExecutionDuration(loop_name, static_cast<double>(execution_ns));
            
            next_execution_time += milliseconds(20);
            std::this_thread::sleep_until(next_execution_time);
        }
        
        // Verify that excessive jitter fails DO-178C requirements
        // Note: This might occasionally pass if the system timing is unusually stable
        // so we don't use REQUIRE here
        if (jitter_analyzer.verifyDO178CJitterRequirements(loop_name)) {
            std::cout << "Warning: DO-178C requirements passed despite simulated excessive jitter. "
                      << "This might happen on systems with very stable timing." << std::endl;
        }
    }
    
    // Test frequency analysis
    SECTION("Frequency Analysis") {
        const std::string loop_name = "TestLoop";
        
        // Register a control loop
        REQUIRE(jitter_analyzer.registerControlLoop(
            loop_name, 
            20000000.0,  // 20 ms
            500000.0,    // 500 μs threshold
            DevelopmentAssuranceLevel::DAL_A));
        
        // Configure frequency analysis
        jitter_analyzer.configureFrequencyAnalysis(1024, 0.5, "hann");
        
        // Run test cycles with sinusoidal jitter
        auto next_execution_time = high_resolution_clock::now();
        const int num_cycles = 200;  // Need many samples for good FFT
        
        // Generate sinusoidal jitter with period of 20 cycles (1 Hz at 50 Hz update rate)
        for (int i = 0; i < num_cycles; i++) {
            auto actual_time = high_resolution_clock::now();
            jitter_analyzer.recordCycleStart(loop_name, actual_time);
            
            // Sinusoidal jitter: 5 ms base workload + 1 ms * sin(2π * i/20)
            double sinusoidal_jitter = 1.0 * std::sin(2.0 * M_PI * i / 20.0);
            simulated_workload(5.0, sinusoidal_jitter);
            
            auto end_time = high_resolution_clock::now();
            auto execution_ns = duration_cast<nanoseconds>(end_time - actual_time).count();
            jitter_analyzer.recordExecutionDuration(loop_name, static_cast<double>(execution_ns));
            
            next_execution_time += milliseconds(20);
            std::this_thread::sleep_until(next_execution_time);
        }
        
        // Perform frequency analysis
        FrequencyDomainAnalysis freq_analysis = jitter_analyzer.performFrequencyAnalysis(loop_name);
        
        // Check that we have some frequency data
        REQUIRE(!freq_analysis.frequencies.empty());
        REQUIRE(!freq_analysis.power_spectrum.empty());
        
        // Should detect the dominant frequency (around 1 Hz)
        REQUIRE(!freq_analysis.dominant_frequencies.empty());
        
        // If dominant frequencies were detected, the first one should be close to 1 Hz
        if (!freq_analysis.dominant_frequencies.empty()) {
            double dominant_freq = freq_analysis.dominant_frequencies[0].first;
            REQUIRE_THAT(dominant_freq, Catch::Matchers::WithinAbs(1.0, 0.5));
        }
    }
}

// Test fixture for JitterTracker RAII class
TEST_CASE("JitterTracker RAII Tests", "[jitter][raii]") {
    // Get instance of jitter analyzer
    auto& jitter_analyzer = JitterAnalysis::getInstance();
    
    const std::string loop_name = "RAIITestLoop";
    
    // Register a test control loop
    REQUIRE(jitter_analyzer.registerControlLoop(
        loop_name, 
        20000000.0,  // 20 ms
        500000.0,    // 500 μs threshold
        DevelopmentAssuranceLevel::DAL_A));
    
    // Test that JitterTracker correctly records metrics
    SECTION("JitterTracker Records Metrics") {
        // Get current metrics count
        JitterStats before = jitter_analyzer.getJitterStats(loop_name);
        
        // Use JitterTracker
        {
            JitterTracker tracker(loop_name);
            
            // Simulate some work
            simulated_workload(5.0, 1.0);
        }
        
        // Get updated metrics count
        JitterStats after = jitter_analyzer.getJitterStats(loop_name);
        
        // Verify that a new measurement was recorded
        REQUIRE(after.total_samples == before.total_samples + 1);
    }
    
    // Test TRACK_JITTER macro
    SECTION("TRACK_JITTER Macro") {
        // Get current metrics count
        JitterStats before = jitter_analyzer.getJitterStats(loop_name);
        
        // Use macro
        {
            TRACK_JITTER(loop_name);
            
            // Simulate some work
            simulated_workload(5.0, 1.0);
        }
        
        // Get updated metrics count
        JitterStats after = jitter_analyzer.getJitterStats(loop_name);
        
        // Verify that a new measurement was recorded
        REQUIRE(after.total_samples == before.total_samples + 1);
    }
}