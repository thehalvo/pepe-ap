#include "hil_test_executor.h"
#include "hil_test_framework.h"
#include "wcet_analysis_tools.h"
#include "performance_measurement_tools.h"
#include <iostream>
#include <fstream>
#include <sstream>
#include <iomanip>
#include <algorithm>
#include <numeric>
#include <cmath>
#include <chrono>
#include <thread>
#include <sys/resource.h>
#include <sys/mman.h>
#include <sched.h>

namespace ap {
namespace test {

HILTestExecutor::HILTestExecutor()
    : monitoring_active_(false), memory_pool_(nullptr), memory_pool_size_(0) {
    wcet_analyzer_ = &WCETAnalysisTools::getInstance();
}

HILTestExecutor::~HILTestExecutor() {
    stopContinuousMonitoring();
    teardownRealTimeEnvironment();
}

bool HILTestExecutor::configureRTExecution(const RTExecutionConfig& config) {
    rt_config_ = config;
    
    if (config.enable_real_time_priority && !setRealTimePriority(config.rt_priority_level)) {
        std::cerr << "Warning: Failed to set real-time priority" << std::endl;
        return false;
    }
    
    if (config.enable_cpu_affinity && !setCPUAffinity(config.cpu_core)) {
        std::cerr << "Warning: Failed to set CPU affinity" << std::endl;
        return false;
    }
    
    if (config.enable_memory_locking && !lockMemory(config.memory_pool_size_mb)) {
        std::cerr << "Warning: Failed to lock memory" << std::endl;
        return false;
    }
    
    return true;
}

void HILTestExecutor::configureWCETMonitoring(const WCETMonitoringConfig& config) {
    wcet_config_ = config;
    
    if (config.enable_online_monitoring) {
        startWCETMonitoring();
    }
}

bool HILTestExecutor::addHardwareInterface(const std::string& name,
                                          const HardwareInterfaceConfig& config) {
    hw_interfaces_[name] = config;
    return true;
}

HILTestExecutor::ExecutionStatistics 
HILTestExecutor::executeTest(HILTestFramework* test_framework,
                             const HILTestScenario& scenario) {
    ExecutionStatistics stats;

    stats.test_case_id = scenario.test_case_id.empty() ? scenario.name : scenario.test_case_id;
    stats.requirement_ids = scenario.requirement_ids;

    if (!test_framework) {
        stats.failed_cycles = 1;
        stats.hil_results.test_case_id = stats.test_case_id;
        stats.hil_results.test_name = scenario.name;
        stats.hil_results.requirement_ids = scenario.requirement_ids;
        stats.hil_results.error_messages.push_back("HIL test framework is null");
        stats.test_passed = false;
        std::lock_guard<std::mutex> lock(stats_mutex_);
        current_stats_ = stats;
        return stats;
    }

    if (!std::isfinite(scenario.config.update_frequency_hz) ||
        scenario.config.update_frequency_hz <= 0.0 ||
        !std::isfinite(scenario.config.max_test_duration_sec) ||
        scenario.config.max_test_duration_sec <= 0.0) {
        stats.failed_cycles = 1;
        stats.hil_results.test_case_id = stats.test_case_id;
        stats.hil_results.test_name = scenario.name;
        stats.hil_results.requirement_ids = scenario.requirement_ids;
        stats.hil_results.error_messages.push_back("Invalid HIL timing configuration");
        stats.test_passed = false;
        std::lock_guard<std::mutex> lock(stats_mutex_);
        current_stats_ = stats;
        return stats;
    }

    if (!setupRealTimeEnvironment()) {
        std::cerr << "Warning: Real-time setup incomplete" << std::endl;
    }

    if (!initializeHardwareInterfaces()) {
        std::cerr << "Warning: Hardware interface initialization incomplete" << std::endl;
    }

    {
        std::lock_guard<std::mutex> lock(stats_mutex_);
        current_stats_ = ExecutionStatistics{};
        current_stats_.test_case_id = stats.test_case_id;
        current_stats_.requirement_ids = stats.requirement_ids;
    }

    const auto start_time = std::chrono::high_resolution_clock::now();
    HILTestResults hil_results;
    try {
        hil_results = test_framework->runScenario(scenario);
    } catch (const std::exception& error) {
        hil_results.test_case_id = stats.test_case_id;
        hil_results.test_name = scenario.name;
        hil_results.requirement_ids = scenario.requirement_ids;
        hil_results.error_messages.push_back(
            std::string("HIL scenario execution failed: ") + error.what());
        hil_results.test_passed = false;
    } catch (...) {
        hil_results.test_case_id = stats.test_case_id;
        hil_results.test_name = scenario.name;
        hil_results.requirement_ids = scenario.requirement_ids;
        hil_results.error_messages.push_back("HIL scenario execution failed with an unknown error");
        hil_results.test_passed = false;
    }
    const auto end_time = std::chrono::high_resolution_clock::now();

    stats.test_case_id = hil_results.test_case_id.empty()
        ? stats.test_case_id
        : hil_results.test_case_id;
    stats.requirement_ids = hil_results.requirement_ids.empty()
        ? scenario.requirement_ids
        : hil_results.requirement_ids;
    stats.hil_results = hil_results;
    stats.test_passed = hil_results.test_passed;
    stats.total_cycles_executed = hil_results.total_cycles;
    stats.failed_cycles = hil_results.failed_cycles;
    stats.successful_cycles = std::max(0, stats.total_cycles_executed - stats.failed_cycles);
    stats.min_cycle_time_ms = hil_results.total_cycles > 0
        ? hil_results.min_loop_latency_ms
        : 0.0;
    stats.max_cycle_time_ms = hil_results.max_loop_latency_ms;
    stats.mean_cycle_time_ms = hil_results.avg_loop_latency_ms;
    stats.jitter_ms = stats.max_cycle_time_ms >= stats.min_cycle_time_ms
        ? stats.max_cycle_time_ms - stats.min_cycle_time_ms
        : 0.0;
    stats.cpu_utilization_percent = hil_results.max_cpu_utilization_percent;
    stats.total_execution_time = end_time - start_time;

    test_framework->shutdown();
    shutdownHardwareInterfaces();

    {
        std::lock_guard<std::mutex> lock(stats_mutex_);
        current_stats_ = stats;
    }

    return stats;
}

std::map<std::string, HILTestExecutor::ExecutionStatistics>
HILTestExecutor::executeCertificationSuite(HILTestFramework* test_framework) {
    std::map<std::string, ExecutionStatistics> results;
    
    // Get all certification scenarios
    auto scenarios = HILCertificationScenarioBuilder::buildCertificationSuite();
    
    for (const auto& scenario : scenarios) {
        std::cout << "Executing certification test: " << scenario.name << std::endl;
        
        auto stats = executeTest(test_framework, scenario);
        results[scenario.name] = stats;
        
        // Validate against requirements
        if (!HILPerformanceAnalyzer::validateCertificationRequirements(stats)) {
            std::cerr << "WARNING: Test " << scenario.name 
                     << " failed certification requirements!" << std::endl;
        }
        
        // Brief pause between tests
        std::this_thread::sleep_for(std::chrono::seconds(5));
    }
    
    return results;
}

void HILTestExecutor::generateCertificationEvidence(const std::string& output_file) {
    std::ofstream report(output_file);
    if (!report.is_open()) {
        return;
    }
    
    report << "HIL Test Certification Evidence Report\n";
    report << "=====================================\n\n";
    auto now_time = std::chrono::system_clock::to_time_t(std::chrono::system_clock::now());
    report << "Generated: " << std::put_time(std::localtime(&now_time), "%Y-%m-%d %H:%M:%S") << "\n\n";
    
    auto stats = getCurrentStatistics();
    
    report << "Test Execution Summary\n";
    report << "---------------------\n";
    report << "Total cycles executed: " << stats.total_cycles_executed << "\n";
    report << "Successful cycles: " << stats.successful_cycles << "\n";
    report << "Failed cycles: " << stats.failed_cycles << "\n";
    report << "Total execution time: " << stats.total_execution_time.count() << " seconds\n\n";
    
    report << "Timing Performance\n";
    report << "-----------------\n";
    report << "Min cycle time: " << stats.min_cycle_time_ms << " ms\n";
    report << "Max cycle time: " << stats.max_cycle_time_ms << " ms\n";
    report << "Mean cycle time: " << stats.mean_cycle_time_ms << " ms\n";
    report << "Std deviation: " << stats.stddev_cycle_time_ms << " ms\n";
    report << "Jitter: " << stats.jitter_ms << " ms\n\n";
    
    report << "WCET Analysis Results\n";
    report << "--------------------\n";
    for (const auto& [func, time] : stats.max_execution_times_ns) {
        report << func << ": " << time / 1000.0 << " us";
        
        auto violations = stats.wcet_violation_counts.find(func);
        if (violations != stats.wcet_violation_counts.end() && violations->second > 0) {
            report << " [VIOLATIONS: " << violations->second << "]";
        }
        report << "\n";
    }
    
    report << "\nResource Utilization\n";
    report << "-------------------\n";
    report << "CPU utilization: " << stats.cpu_utilization_percent << "%\n";
    report << "Memory usage: " << stats.memory_usage_mb << " MB\n";
    report << "Context switches: " << stats.context_switches << "\n";
    report << "Cache misses: " << stats.cache_misses << "\n";
    
    report << "\nCertification Compliance\n";
    report << "-----------------------\n";
    report << "DO-178C timing requirements: ";
    report << (HILPerformanceAnalyzer::validateCertificationRequirements(stats) ? "PASS" : "FAIL");
    report << "\n";
    
    report.close();
}

// Real-time environment setup
bool HILTestExecutor::setupRealTimeEnvironment() {
    return rt_config_.enable_real_time_priority || 
           rt_config_.enable_cpu_affinity || 
           rt_config_.enable_memory_locking;
}

void HILTestExecutor::teardownRealTimeEnvironment() {
    if (memory_pool_) {
        munlock(memory_pool_, memory_pool_size_);
        free(memory_pool_);
        memory_pool_ = nullptr;
    }
}

bool HILTestExecutor::setRealTimePriority(int priority) {
#ifdef __linux__
    struct sched_param param;
    param.sched_priority = priority;
    return sched_setscheduler(0, SCHED_FIFO, &param) == 0;
#else
    (void)priority;
    return true;
#endif
}

bool HILTestExecutor::setCPUAffinity(int cpu_core) {
#ifdef __linux__
    cpu_set_t cpuset;
    CPU_ZERO(&cpuset);
    CPU_SET(cpu_core, &cpuset);
    return sched_setaffinity(0, sizeof(cpu_set_t), &cpuset) == 0;
#else
    (void)cpu_core;
    return true;
#endif
}

bool HILTestExecutor::lockMemory(size_t size_mb) {
    memory_pool_size_ = size_mb * 1024 * 1024;
    memory_pool_ = malloc(memory_pool_size_);

    if (!memory_pool_) {
        return false;
    }

#ifdef __linux__
    return mlock(memory_pool_, memory_pool_size_) == 0;
#elif defined(__APPLE__)
    return mlock(memory_pool_, memory_pool_size_) == 0;
#else
    return true;
#endif
}

// Statistics update
void HILTestExecutor::updateStatistics(double cycle_time_ms) {
    std::lock_guard<std::mutex> lock(stats_mutex_);

    current_stats_.total_cycles_executed++;
    current_stats_.successful_cycles++;
    current_stats_.min_cycle_time_ms = std::min(current_stats_.min_cycle_time_ms, cycle_time_ms);
    current_stats_.max_cycle_time_ms = std::max(current_stats_.max_cycle_time_ms, cycle_time_ms);

    double n = current_stats_.total_cycles_executed;
    double delta = cycle_time_ms - current_stats_.mean_cycle_time_ms;
    current_stats_.mean_cycle_time_ms += delta / n;
    
    if (n > 1) {
        double delta2 = cycle_time_ms - current_stats_.mean_cycle_time_ms;
        current_stats_.stddev_cycle_time_ms = sqrt(
            ((n - 1) * pow(current_stats_.stddev_cycle_time_ms, 2) + delta * delta2) / n);
    }
    
    current_stats_.jitter_ms = current_stats_.max_cycle_time_ms - current_stats_.min_cycle_time_ms;
}

HILTestExecutor::ExecutionStatistics HILTestExecutor::getCurrentStatistics() const {
    std::lock_guard<std::mutex> lock(stats_mutex_);
    return current_stats_;
}

// HIL Certification Scenario Builder implementations
HILTestScenario HILCertificationScenarioBuilder::buildFCCLatencyScenario() {
    HILTestScenario scenario;
    scenario.test_case_id = "HIL_VR_FCC_03_EXECUTOR";
    scenario.name = "FCC_Latency_Validation";
    scenario.description = "Validate FCC execution time meets 20ms requirement";
    scenario.requirement_ids = {"VR-FCC-03", "PR-FCC-01", "CR-PT-03"};
    
    scenario.config.update_frequency_hz = 50.0; // 20ms period
    scenario.config.max_test_duration_sec = 60.0;
    scenario.config.enable_timing_validation = true;
    scenario.config.max_loop_latency_ms = 20.0;
    scenario.config.max_fcc_execution_time_ms = 20.0;
    
    scenario.setup_function = []() {
        setupNominalFlightConditions();
    };
    
    scenario.completion_criteria = []() {
        // Run for full test duration
        return false;
    };
    
    scenario.validation_function = [](HILTestResults& results) {
        // Check FCC timing requirements
        results.test_passed = results.total_cycles > 0 &&
                             results.fcc_samples > 0 &&
                             results.max_fcc_execution_time_ms < 20.0 &&
                             results.fcc_timing_violations == 0;
    };
    
    return scenario;
}

HILTestScenario HILCertificationScenarioBuilder::buildSensorFaultScenario() {
    HILTestScenario scenario;
    scenario.test_case_id = "HIL_VR_SIF_01_EXECUTOR";
    scenario.name = "Sensor_Fault_Detection";
    scenario.description = "Validate sensor fault detection within 200ms";
    scenario.requirement_ids = {"VR-SIF-01", "PR-SIF-05", "SR-SIF-06"};
    
    scenario.config.update_frequency_hz = 50.0;
    scenario.config.max_test_duration_sec = 120.0;
    scenario.config.enable_fault_injection = true;
    scenario.config.max_fault_detection_time_ms = 200.0;
    
    scenario.setup_function = []() {
        setupNominalFlightConditions();
        // Schedule fault injection at 10 seconds
        std::thread([](){ 
            std::this_thread::sleep_for(std::chrono::seconds(10));
            injectSensorFaults();
        }).detach();
    };
    
    scenario.completion_criteria = []() {
        return false; // Run full duration
    };
    
    scenario.validation_function = [](HILTestResults& results) {
        results.test_passed = results.sensor_faults_injected > 0 &&
                             results.sensor_faults_detected == results.sensor_faults_injected &&
                             results.fault_detection_time_ms > 0.0 &&
                             results.fault_detection_time_ms < 200.0;
    };
    
    return scenario;
}

HILTestScenario HILCertificationScenarioBuilder::buildEnvelopeProtectionScenario() {
    HILTestScenario scenario;
    scenario.test_case_id = "HIL_VR_FEP_01_EXECUTOR";
    scenario.name = "Flight_Envelope_Protection";
    scenario.description = "Validate FEP response within 200ms of envelope exceedance";
    scenario.requirement_ids = {"VR-FEP-01", "PR-FEP-01", "FR-FEP-05"};
    
    scenario.config.update_frequency_hz = 50.0;
    scenario.config.max_test_duration_sec = 90.0;
    scenario.config.max_fep_response_time_ms = 200.0;
    
    scenario.setup_function = []() {
        setupCriticalFlightConditions();
        // Schedule envelope exceedance
        std::thread([](){
            std::this_thread::sleep_for(std::chrono::seconds(20));
            triggerEnvelopeExceedance();
        }).detach();
    };
    
    scenario.validation_function = [](HILTestResults& results) {
        results.test_passed = results.envelope_protection_triggered &&
                             results.max_fep_response_time_ms > 0.0 &&
                             results.max_fep_response_time_ms < 200.0 &&
                             results.safety_intervention_count > 0;
    };
    
    return scenario;
}

HILTestScenario HILCertificationScenarioBuilder::buildStallProtectionScenario() {
    HILTestScenario scenario;
    scenario.test_case_id = "HIL_VR_SP_01_EXECUTOR";
    scenario.name = "Stall_Protection_Timing";
    scenario.description = "Validate stall protection activation timing";
    scenario.requirement_ids = {"VR-SP-01", "PR-SP-03", "PR-SP-04"};
    
    scenario.config.update_frequency_hz = 50.0;
    scenario.config.max_test_duration_sec = 60.0;
    scenario.config.max_sps_shaker_response_ms = 100.0;
    scenario.config.max_sps_pusher_response_ms = 1000.0;
    
    scenario.setup_function = []() {
        setupCriticalFlightConditions();
        std::thread([](){
            std::this_thread::sleep_for(std::chrono::seconds(15));
            triggerStallCondition();
        }).detach();
    };
    
    scenario.validation_function = [](HILTestResults& results) {
        results.test_passed = results.stall_protection_triggered &&
                             results.max_sps_response_time_ms > 0.0 &&
                             results.max_sps_response_time_ms < 1000.0;
    };
    
    return scenario;
}

HILTestScenario HILCertificationScenarioBuilder::buildModeTransitionScenario() {
    HILTestScenario scenario;
    scenario.test_case_id = "HIL_VR_AFDM_02_EXECUTOR";
    scenario.name = "Mode_Transition_Validation";
    scenario.description = "Validate mode transition and pilot override timing";
    scenario.requirement_ids = {"VR-AFDM-02", "VR-AFDM-03", "PR-AFDM-01", "PR-AFDM-05"};

    scenario.config.update_frequency_hz = 50.0;
    scenario.config.max_test_duration_sec = 60.0;
    scenario.config.max_mode_transition_time_ms = 1000.0;
    scenario.config.max_pilot_override_response_ms = 100.0;

    scenario.setup_function = []() {
        setupNominalFlightConditions();
    };

    scenario.completion_criteria = []() {
        return false;
    };

    scenario.validation_function = [](HILTestResults& results) {
        const bool transition_measured = results.max_mode_transition_time_ms > 0.0;
        const bool override_measured = results.pilot_override_response_time_ms > 0.0;
        results.test_passed = transition_measured && override_measured &&
            results.max_mode_transition_time_ms <= 1000.0 &&
            results.pilot_override_response_time_ms <= 100.0;
        if (!transition_measured) {
            results.error_messages.push_back("Mode transition timing was not measured");
        }
        if (!override_measured) {
            results.error_messages.push_back("Pilot override timing was not measured");
        }
    };

    return scenario;
}

HILTestScenario HILCertificationScenarioBuilder::buildCPUUtilizationScenario() {
    HILTestScenario scenario;
    scenario.test_case_id = "HIL_PR_FCC_05_EXECUTOR";
    scenario.name = "CPU_Utilization_Validation";
    scenario.description = "Validate CPU utilization remains below 70%";
    scenario.requirement_ids = {"PR-FCC-05", "CR-PT-03"};
    
    scenario.config.update_frequency_hz = 50.0;
    scenario.config.max_test_duration_sec = 300.0; // 5 minute stress test
    scenario.config.enable_cpu_monitoring = true;
    scenario.config.max_cpu_utilization_percent = 70.0;
    
    scenario.setup_function = []() {
        // Setup high-workload conditions
        setupCriticalFlightConditions();
    };
    
    scenario.validation_function = [](HILTestResults& results) {
        results.test_passed = results.total_cycles > 0 &&
                             results.max_cpu_utilization_percent > 0.0 &&
                             results.max_cpu_utilization_percent < 70.0 &&
                             results.cpu_utilization_violations == 0;
    };
    
    return scenario;
}

std::vector<HILTestScenario> HILCertificationScenarioBuilder::buildCertificationSuite() {
    return {
        buildFCCLatencyScenario(),
        buildSensorFaultScenario(),
        buildEnvelopeProtectionScenario(),
        buildStallProtectionScenario(),
        buildModeTransitionScenario(),
        buildCPUUtilizationScenario()
    };
}

void HILCertificationScenarioBuilder::setupNominalFlightConditions() {
}

void HILCertificationScenarioBuilder::setupCriticalFlightConditions() {
}

void HILCertificationScenarioBuilder::injectSensorFaults() {
}

void HILCertificationScenarioBuilder::triggerEnvelopeExceedance() {
}

void HILCertificationScenarioBuilder::triggerStallCondition() {
}

// HIL Performance Analyzer implementations
bool HILPerformanceAnalyzer::validateCertificationRequirements(
    const HILTestExecutor::ExecutionStatistics& stats) {
    if (!stats.test_passed || stats.total_cycles_executed <= 0) return false;

    if (stats.max_cycle_time_ms > 20.0) return false;  // FCC 20ms requirement
    
    // Check CPU utilization
    if (stats.cpu_utilization_percent > 70.0) return false;  // 70% requirement
    
    // Check WCET violations
    for (const auto& [func, violations] : stats.wcet_violation_counts) {
        if (violations > 0) return false;
    }
    
    // Check jitter
    if (stats.jitter_ms > 2.0) return false;  // Reasonable jitter limit
    
    return true;
}

void HILPerformanceAnalyzer::generateDO178CEvidence(
    const std::map<std::string, HILTestExecutor::ExecutionStatistics>& test_results,
    const std::string& output_dir) {
    
    // Create output directory
    std::system(("mkdir -p " + output_dir).c_str());
    
    // Generate main report
    std::ofstream report(output_dir + "/hil_do178c_evidence.txt");
    report << "DO-178C HIL Test Evidence Package\n";
    report << "=================================\n\n";
    
    // Summary of all tests
    report << "Test Execution Summary\n";
    report << "---------------------\n";
    
    int passed = 0, failed = 0;
    for (const auto& [test_name, stats] : test_results) {
        bool test_passed = validateCertificationRequirements(stats);
        report << test_name << ": " << (test_passed ? "PASS" : "FAIL") << "\n";
        
        if (test_passed) passed++;
        else failed++;
    }
    
    report << "\nTotal: " << passed << " passed, " << failed << " failed\n\n";
    
    // Detailed results for each test
    for (const auto& [test_name, stats] : test_results) {
        report << "\nTest: " << test_name << "\n";
        report << "==================\n";
        report << "Cycles executed: " << stats.total_cycles_executed << "\n";
        report << "Max cycle time: " << stats.max_cycle_time_ms << " ms\n";
        report << "CPU utilization: " << stats.cpu_utilization_percent << "%\n";
        report << "WCET violations: ";
        
        int total_violations = 0;
        for (const auto& [func, count] : stats.wcet_violation_counts) {
            total_violations += count;
        }
        report << total_violations << "\n";
    }
    
    report.close();
    
    // Generate CSV data file
    std::ofstream csv(output_dir + "/hil_performance_data.csv");
    csv << "Test,MaxCycleTime_ms,MeanCycleTime_ms,Jitter_ms,CPU_%,WCETViolations\n";
    
    for (const auto& [test_name, stats] : test_results) {
        int violations = 0;
        for (const auto& [func, count] : stats.wcet_violation_counts) {
            violations += count;
        }
        
        csv << test_name << ","
            << stats.max_cycle_time_ms << ","
            << stats.mean_cycle_time_ms << ","
            << stats.jitter_ms << ","
            << stats.cpu_utilization_percent << ","
            << violations << "\n";
    }
    
    csv.close();
}

} // namespace test
} // namespace ap
