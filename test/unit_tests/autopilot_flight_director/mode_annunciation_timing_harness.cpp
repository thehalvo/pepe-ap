#include <gtest/gtest.h>
#include "autopilot_flight_director.h"
#include "mode_annunciation_manager.h"
#include <chrono>
#include <thread>
#include <atomic>
#include <vector>
#include <algorithm>
#include <numeric>
#include <iomanip>
#include <fstream>

namespace ap {
namespace test {

/**
 * @brief Automated Test Harness for Mode Annunciation Timing
 * 
 * Verifies DO-178C requirement: Mode annunciations must update within 0.5 seconds
 * Includes comprehensive timing analysis and statistical reporting.
 */
class ModeAnnunciationTimingHarness : public ::testing::Test {
protected:
    struct TimingResult {
        AutopilotMode mode;
        std::chrono::milliseconds annunciation_time;
        bool passed;
        std::string test_scenario;
        std::chrono::system_clock::time_point timestamp;
    };

    struct TimingStatistics {
        double mean_ms;
        double median_ms;
        double stddev_ms;
        double min_ms;
        double max_ms;
        double percentile_95_ms;
        double percentile_99_ms;
        size_t total_tests;
        size_t passed_tests;
        size_t failed_tests;
        double pass_rate;
    };

    void SetUp() override {
        autopilot_ = std::make_unique<AutopilotFlightDirector>();
        annunciation_manager_ = std::make_unique<ModeAnnunciationManager>();
        
        ASSERT_EQ(StatusCode::OK, autopilot_->initialize());
        ASSERT_EQ(StatusCode::OK, annunciation_manager_->initialize());
        
        // Set up annunciation callback to measure timing
        annunciation_received_ = false;
        annunciation_manager_->registerAnnunciationCallback(
            [this](const std::string& mode, AnnunciationPriority priority) {
                annunciation_end_time_ = std::chrono::steady_clock::now();
                annunciation_received_ = true;
                annunciation_cv_.notify_all();
            });
    }

    void TearDown() override {
        generateDetailedReport();
    }

    // Core timing measurement function
    std::chrono::milliseconds measureAnnunciationTiming(
        AutopilotMode mode,
        bool engage,
        AnnunciationPriority priority = AnnunciationPriority::STATUS) {
        
        annunciation_received_ = false;
        
        // Start timing
        auto start_time = std::chrono::steady_clock::now();
        
        // Request mode annunciation
        EXPECT_EQ(StatusCode::OK, 
                  annunciation_manager_->requestModeAnnunciation(mode, engage, false, priority));
        
        // Wait for annunciation with timeout
        std::unique_lock<std::mutex> lock(annunciation_mutex_);
        bool received = annunciation_cv_.wait_for(lock, 
            std::chrono::milliseconds(1000),
            [this] { return annunciation_received_.load(); });
        
        if (!received) {
            return std::chrono::milliseconds(9999);  // Timeout indicator
        }
        
        return std::chrono::duration_cast<std::chrono::milliseconds>(
            annunciation_end_time_ - start_time);
    }

    // Run comprehensive timing test for all modes
    void runComprehensiveTimingTest() {
        const std::vector<AutopilotMode> test_modes = {
            AutopilotMode::ALTITUDE_HOLD,
            AutopilotMode::HEADING_HOLD,
            AutopilotMode::APPROACH,
            AutopilotMode::GO_AROUND,
            AutopilotMode::CLIMB,
            AutopilotMode::DESCENT,
            AutopilotMode::LNAV,
            AutopilotMode::VNAV,
            AutopilotMode::LNAV_VNAV,
            AutopilotMode::AUTOLAND,
            AutopilotMode::WINDSHEAR_ESCAPE,
            AutopilotMode::EMERGENCY_DESCENT
        };

        const std::vector<AnnunciationPriority> priorities = {
            AnnunciationPriority::STATUS,
            AnnunciationPriority::CAUTION,
            AnnunciationPriority::WARNING,
            AnnunciationPriority::CRITICAL
        };

        // Test each mode with different priorities
        for (const auto& mode : test_modes) {
            for (const auto& priority : priorities) {
                // Test engagement
                for (int i = 0; i < 10; ++i) {  // Multiple runs for statistics
                    auto timing = measureAnnunciationTiming(mode, true, priority);
                    
                    TimingResult result;
                    result.mode = mode;
                    result.annunciation_time = timing;
                    result.passed = (timing <= std::chrono::milliseconds(500));
                    result.test_scenario = "ENGAGE_" + std::to_string(static_cast<int>(priority));
                    result.timestamp = std::chrono::system_clock::now();
                    
                    timing_results_.push_back(result);
                    
                    // Small delay between tests
                    std::this_thread::sleep_for(std::chrono::milliseconds(50));
                }
                
                // Test disengagement
                for (int i = 0; i < 10; ++i) {
                    auto timing = measureAnnunciationTiming(mode, false, priority);
                    
                    TimingResult result;
                    result.mode = mode;
                    result.annunciation_time = timing;
                    result.passed = (timing <= std::chrono::milliseconds(500));
                    result.test_scenario = "DISENGAGE_" + std::to_string(static_cast<int>(priority));
                    result.timestamp = std::chrono::system_clock::now();
                    
                    timing_results_.push_back(result);
                    
                    std::this_thread::sleep_for(std::chrono::milliseconds(50));
                }
            }
        }
    }

    // Calculate statistics from timing results
    TimingStatistics calculateStatistics(const std::vector<TimingResult>& results) {
        TimingStatistics stats = {};
        
        if (results.empty()) return stats;
        
        // Extract timing values
        std::vector<double> timings;
        for (const auto& result : results) {
            timings.push_back(static_cast<double>(result.annunciation_time.count()));
        }
        
        // Sort for percentile calculations
        std::sort(timings.begin(), timings.end());
        
        // Basic statistics
        stats.total_tests = results.size();
        stats.passed_tests = std::count_if(results.begin(), results.end(),
            [](const TimingResult& r) { return r.passed; });
        stats.failed_tests = stats.total_tests - stats.passed_tests;
        stats.pass_rate = static_cast<double>(stats.passed_tests) / stats.total_tests * 100.0;
        
        // Mean
        stats.mean_ms = std::accumulate(timings.begin(), timings.end(), 0.0) / timings.size();
        
        // Median
        if (timings.size() % 2 == 0) {
            stats.median_ms = (timings[timings.size()/2-1] + timings[timings.size()/2]) / 2.0;
        } else {
            stats.median_ms = timings[timings.size()/2];
        }
        
        // Min/Max
        stats.min_ms = timings.front();
        stats.max_ms = timings.back();
        
        // Standard deviation
        double variance = 0.0;
        for (const auto& t : timings) {
            variance += std::pow(t - stats.mean_ms, 2);
        }
        stats.stddev_ms = std::sqrt(variance / timings.size());
        
        // Percentiles
        size_t idx_95 = static_cast<size_t>(timings.size() * 0.95);
        size_t idx_99 = static_cast<size_t>(timings.size() * 0.99);
        stats.percentile_95_ms = timings[idx_95];
        stats.percentile_99_ms = timings[idx_99];
        
        return stats;
    }

    // Generate detailed compliance report
    void generateDetailedReport() {
        if (timing_results_.empty()) return;
        
        // Overall statistics
        auto overall_stats = calculateStatistics(timing_results_);
        
        // Per-mode statistics
        std::map<AutopilotMode, std::vector<TimingResult>> mode_results;
        for (const auto& result : timing_results_) {
            mode_results[result.mode].push_back(result);
        }
        
        // Generate report
        std::stringstream report;
        report << "\n=== MODE ANNUNCIATION TIMING TEST REPORT ===\n";
        report << "DO-178C Requirement: All mode annunciations must update within 0.5 seconds\n\n";
        
        report << "OVERALL STATISTICS:\n";
        report << std::fixed << std::setprecision(2);
        report << "  Total Tests: " << overall_stats.total_tests << "\n";
        report << "  Passed: " << overall_stats.passed_tests << "\n";
        report << "  Failed: " << overall_stats.failed_tests << "\n";
        report << "  Pass Rate: " << overall_stats.pass_rate << "%\n";
        report << "  Mean Timing: " << overall_stats.mean_ms << " ms\n";
        report << "  Median Timing: " << overall_stats.median_ms << " ms\n";
        report << "  Std Dev: " << overall_stats.stddev_ms << " ms\n";
        report << "  Min Timing: " << overall_stats.min_ms << " ms\n";
        report << "  Max Timing: " << overall_stats.max_ms << " ms\n";
        report << "  95th Percentile: " << overall_stats.percentile_95_ms << " ms\n";
        report << "  99th Percentile: " << overall_stats.percentile_99_ms << " ms\n";
        
        report << "\nPER-MODE STATISTICS:\n";
        for (const auto& [mode, results] : mode_results) {
            auto mode_stats = calculateStatistics(results);
            report << "\n" << autopilotModeToString(mode) << ":\n";
            report << "  Tests: " << mode_stats.total_tests;
            report << ", Pass Rate: " << mode_stats.pass_rate << "%";
            report << ", Mean: " << mode_stats.mean_ms << " ms";
            report << ", Max: " << mode_stats.max_ms << " ms\n";
        }
        
        // Failures detail
        if (overall_stats.failed_tests > 0) {
            report << "\nFAILURE DETAILS:\n";
            for (const auto& result : timing_results_) {
                if (!result.passed) {
                    report << "  Mode: " << autopilotModeToString(result.mode);
                    report << ", Scenario: " << result.test_scenario;
                    report << ", Time: " << result.annunciation_time.count() << " ms";
                    report << " (EXCEEDS 500ms LIMIT)\n";
                }
            }
        }
        
        report << "\nCOMPLIANCE STATUS: ";
        if (overall_stats.pass_rate == 100.0) {
            report << "PASS - All annunciations within 500ms requirement\n";
        } else if (overall_stats.pass_rate >= 99.0) {
            report << "MARGINAL - " << overall_stats.failed_tests << " failures detected\n";
        } else {
            report << "FAIL - Significant timing violations detected\n";
        }
        
        report << "\n=== END OF REPORT ===\n";
        
        // Output to console and file
        std::cout << report.str();
        
        // Save to file for certification evidence
        std::ofstream file("mode_annunciation_timing_report.txt");
        if (file.is_open()) {
            file << report.str();
            file.close();
        }
    }

    // Member variables
    std::unique_ptr<AutopilotFlightDirector> autopilot_;
    std::unique_ptr<ModeAnnunciationManager> annunciation_manager_;
    
    std::atomic<bool> annunciation_received_;
    std::chrono::steady_clock::time_point annunciation_end_time_;
    std::mutex annunciation_mutex_;
    std::condition_variable annunciation_cv_;
    
    std::vector<TimingResult> timing_results_;
};

// Test cases
TEST_F(ModeAnnunciationTimingHarness, ComprehensiveTimingCompliance) {
    runComprehensiveTimingTest();
    
    // Verify overall compliance
    auto stats = calculateStatistics(timing_results_);
    EXPECT_GE(stats.pass_rate, 100.0) << "Some annunciations exceeded 500ms limit";
}

TEST_F(ModeAnnunciationTimingHarness, CriticalModesTiming) {
    // Test critical modes specifically
    const std::vector<AutopilotMode> critical_modes = {
        AutopilotMode::GO_AROUND,
        AutopilotMode::WINDSHEAR_ESCAPE,
        AutopilotMode::EMERGENCY_DESCENT
    };
    
    for (const auto& mode : critical_modes) {
        for (int i = 0; i < 20; ++i) {
            auto timing = measureAnnunciationTiming(mode, true, AnnunciationPriority::CRITICAL);
            
            // Critical modes should annunciate even faster (< 100ms)
            EXPECT_LE(timing.count(), 100) << "Critical mode " << autopilotModeToString(mode)
                                           << " exceeded 100ms timing requirement";
            
            TimingResult result;
            result.mode = mode;
            result.annunciation_time = timing;
            result.passed = (timing <= std::chrono::milliseconds(100));
            result.test_scenario = "CRITICAL_MODE_TEST";
            result.timestamp = std::chrono::system_clock::now();
            
            timing_results_.push_back(result);
        }
    }
}

TEST_F(ModeAnnunciationTimingHarness, StressTestTiming) {
    // Rapid mode changes to stress the system
    const int stress_iterations = 100;
    
    for (int i = 0; i < stress_iterations; ++i) {
        // Rapidly switch between modes
        auto timing1 = measureAnnunciationTiming(AutopilotMode::ALTITUDE_HOLD, true);
        auto timing2 = measureAnnunciationTiming(AutopilotMode::HEADING_HOLD, true);
        auto timing3 = measureAnnunciationTiming(AutopilotMode::ALTITUDE_HOLD, false);
        auto timing4 = measureAnnunciationTiming(AutopilotMode::HEADING_HOLD, false);
        
        // All should still meet timing requirements
        EXPECT_LE(timing1.count(), 500);
        EXPECT_LE(timing2.count(), 500);
        EXPECT_LE(timing3.count(), 500);
        EXPECT_LE(timing4.count(), 500);
        
        // No delay between changes to stress the system
    }
}

TEST_F(ModeAnnunciationTimingHarness, ConcurrentAnnunciationTiming) {
    // Test multiple simultaneous annunciation requests
    std::vector<std::thread> threads;
    std::atomic<int> violations(0);
    
    for (int i = 0; i < 10; ++i) {
        threads.emplace_back([this, i, &violations]() {
            AutopilotMode mode = static_cast<AutopilotMode>(i % 5 + 1);
            auto timing = measureAnnunciationTiming(mode, true);
            
            if (timing.count() > 500) {
                violations++;
            }
        });
    }
    
    for (auto& t : threads) {
        t.join();
    }
    
    EXPECT_EQ(violations.load(), 0) << "Concurrent annunciations had timing violations";
}

} // namespace test
} // namespace ap