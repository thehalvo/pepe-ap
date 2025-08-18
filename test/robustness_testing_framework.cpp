#include "robustness_testing_framework.h"
#include <fstream>
#include <sstream>
#include <iomanip>
#include <algorithm>
#include <numeric>
#include <cmath>
#include <sys/resource.h>

namespace autopilot {
namespace testing {

// =============================================================================
// Fault Injector Implementation
// =============================================================================

void FaultInjector::configureFault(const std::string& target, const FaultConfig& config) {
    fault_configs_[target] = config;
}

void FaultInjector::injectFault(const std::string& target) {
    auto it = fault_configs_.find(target);
    if (it == fault_configs_.end()) {
        return;
    }
    
    const FaultConfig& config = it->second;
    
    // Check probability
    std::uniform_real_distribution<> dis(0.0, 1.0);
    if (dis(rng_) > config.probability) {
        return;
    }
    
    // Delay before onset if specified
    if (config.onset_delay.count() > 0) {
        std::this_thread::sleep_for(config.onset_delay);
    }
    
    // Update statistics
    {
        std::lock_guard<std::mutex> lock(stats_mutex_);
        statistics_.fault_counts[config.type]++;
        statistics_.total_faults_injected++;
    }
    
    auto start_time = std::chrono::steady_clock::now();
    
    // Inject fault based on type
    switch (config.type) {
        case FaultType::SENSOR_STUCK_VALUE:
        case FaultType::SENSOR_DRIFT:
        case FaultType::SENSOR_NOISE:
        case FaultType::SENSOR_SPIKE:
        case FaultType::SENSOR_OSCILLATION:
        case FaultType::SENSOR_TOTAL_FAILURE:
            if (sensor_targets_.count(target) > 0) {
                sensor_targets_[target](config);
            }
            break;
            
        case FaultType::COMM_PACKET_LOSS:
        case FaultType::COMM_BIT_ERROR:
        case FaultType::COMM_DELAY:
        case FaultType::COMM_REORDERING:
        case FaultType::COMM_DUPLICATION:
        case FaultType::COMM_CORRUPTION:
            injectCommFault(target, config);
            break;
            
        case FaultType::TIMING_JITTER:
        case FaultType::TIMING_DEADLINE_MISS:
        case FaultType::TIMING_CLOCK_DRIFT:
        case FaultType::TIMING_RACE_CONDITION:
            injectTimingFault(config);
            break;
            
        case FaultType::MEMORY_CORRUPTION:
        case FaultType::MEMORY_LEAK:
        case FaultType::MEMORY_EXHAUSTION:
        case FaultType::STACK_OVERFLOW:
            injectMemoryFault(config);
            break;
            
        case FaultType::CPU_OVERLOAD:
        case FaultType::ARITHMETIC_OVERFLOW:
        case FaultType::DIVIDE_BY_ZERO:
        case FaultType::NULL_POINTER:
            injectProcessingFault(config);
            break;
            
        case FaultType::POWER_BROWNOUT:
        case FaultType::POWER_SPIKE:
        case FaultType::TEMPERATURE_EXTREME:
        case FaultType::VIBRATION_EXCESSIVE:
        case FaultType::EMI_INTERFERENCE:
            injectSystemFault(config);
            break;
            
        default:
            break;
    }
    
    // Maintain fault for specified duration
    std::this_thread::sleep_for(config.duration);
    
    auto end_time = std::chrono::steady_clock::now();
    auto duration = std::chrono::duration_cast<std::chrono::microseconds>(end_time - start_time);
    
    // Update duration statistics
    {
        std::lock_guard<std::mutex> lock(stats_mutex_);
        statistics_.total_durations[config.type] += duration;
    }
}

void FaultInjector::injectMultipleFaults(const std::vector<std::string>& targets) {
    std::vector<std::thread> threads;
    for (const auto& target : targets) {
        threads.emplace_back([this, target]() {
            injectFault(target);
        });
    }
    
    for (auto& thread : threads) {
        thread.join();
    }
}

void FaultInjector::startContinuousInjection(const std::string& target, 
                                            std::chrono::milliseconds interval) {
    injection_active_ = true;
    injection_threads_.emplace_back([this, target, interval]() {
        while (injection_active_) {
            injectFault(target);
            std::this_thread::sleep_for(interval);
        }
    });
}

void FaultInjector::stopAllInjection() {
    injection_active_ = false;
    for (auto& thread : injection_threads_) {
        if (thread.joinable()) {
            thread.join();
        }
    }
    injection_threads_.clear();
}

void FaultInjector::registerCommChannel(const std::string& name, 
                                       std::function<void(const FaultConfig&)> injector) {
    comm_targets_[name] = injector;
}

template<typename T>
void FaultInjector::injectSensorFault(T* sensor, const FaultConfig& config) {
    // This is a template implementation that would be specialized for specific sensor types
    // For demonstration, we'll show the general pattern
    
    switch (config.type) {
        case FaultType::SENSOR_STUCK_VALUE:
            // Freeze sensor at current value
            if (config.parameters.count("stuck_value") > 0) {
                // sensor->setStuckValue(config.parameters.at("stuck_value"));
            }
            break;
            
        case FaultType::SENSOR_DRIFT:
            // Add gradual drift to sensor readings
            if (config.parameters.count("drift_rate") > 0) {
                // sensor->addDrift(config.parameters.at("drift_rate"));
            }
            break;
            
        case FaultType::SENSOR_NOISE:
            // Add random noise to sensor readings
            if (config.parameters.count("noise_amplitude") > 0) {
                // sensor->addNoise(config.parameters.at("noise_amplitude"));
            }
            break;
            
        case FaultType::SENSOR_SPIKE:
            // Inject sudden spike in reading
            if (config.parameters.count("spike_magnitude") > 0) {
                // sensor->injectSpike(config.parameters.at("spike_magnitude"));
            }
            break;
            
        case FaultType::SENSOR_OSCILLATION:
            // Add oscillation to readings
            if (config.parameters.count("frequency") > 0 && 
                config.parameters.count("amplitude") > 0) {
                // sensor->addOscillation(config.parameters.at("frequency"),
                //                        config.parameters.at("amplitude"));
            }
            break;
            
        case FaultType::SENSOR_TOTAL_FAILURE:
            // Simulate complete sensor failure
            // sensor->simulateFailure();
            break;
            
        default:
            break;
    }
}

void FaultInjector::injectCommFault(const std::string& channel, const FaultConfig& config) {
    if (comm_targets_.count(channel) > 0) {
        comm_targets_[channel](config);
    }
}

void FaultInjector::injectTimingFault(const FaultConfig& config) {
    switch (config.type) {
        case FaultType::TIMING_JITTER:
            // Add random delays to simulate jitter
            if (config.parameters.count("jitter_ms") > 0) {
                std::uniform_int_distribution<> dis(0, config.parameters.at("jitter_ms"));
                std::this_thread::sleep_for(std::chrono::milliseconds(dis(rng_)));
            }
            break;
            
        case FaultType::TIMING_DEADLINE_MISS:
            // Simulate missed deadline by adding delay
            if (config.parameters.count("delay_ms") > 0) {
                std::this_thread::sleep_for(
                    std::chrono::milliseconds(
                        static_cast<int>(config.parameters.at("delay_ms"))));
            }
            break;
            
        default:
            break;
    }
}

void FaultInjector::injectMemoryFault(const FaultConfig& config) {
    switch (config.type) {
        case FaultType::MEMORY_LEAK:
            // Allocate memory without freeing
            if (config.parameters.count("leak_size_mb") > 0) {
                size_t leak_size = config.parameters.at("leak_size_mb") * 1024 * 1024;
                volatile char* leak = new char[leak_size];
                // Don't delete - intentional leak for testing
                (void)leak;
            }
            break;
            
        case FaultType::MEMORY_EXHAUSTION:
            // Allocate large amounts of memory
            if (config.parameters.count("allocation_size_mb") > 0) {
                size_t alloc_size = config.parameters.at("allocation_size_mb") * 1024 * 1024;
                std::vector<std::unique_ptr<char[]>> allocations;
                try {
                    while (true) {
                        allocations.push_back(std::make_unique<char[]>(alloc_size));
                    }
                } catch (const std::bad_alloc&) {
                    // Expected - memory exhausted
                }
            }
            break;
            
        default:
            break;
    }
}

void FaultInjector::injectProcessingFault(const FaultConfig& config) {
    switch (config.type) {
        case FaultType::CPU_OVERLOAD:
            // Create CPU-intensive workload
            if (config.parameters.count("load_percentage") > 0) {
                double load = config.parameters.at("load_percentage");
                auto end_time = std::chrono::steady_clock::now() + config.duration;
                
                while (std::chrono::steady_clock::now() < end_time) {
                    // Busy work to consume CPU
                    volatile double result = 0;
                    for (int i = 0; i < 1000000; ++i) {
                        result += std::sin(i) * std::cos(i);
                    }
                    
                    // Sleep to achieve desired load percentage
                    std::this_thread::sleep_for(
                        std::chrono::microseconds(
                            static_cast<int>(1000 * (1.0 - load))));
                }
            }
            break;
            
        default:
            break;
    }
}

void FaultInjector::injectSystemFault(const FaultConfig& config) {
    // System-level faults would typically require hardware support or simulation
    // For testing purposes, we can simulate their effects
    
    switch (config.type) {
        case FaultType::POWER_BROWNOUT:
            // Simulate reduced performance due to power issues
            if (config.parameters.count("voltage_drop") > 0) {
                // Reduce CPU frequency simulation
                // This would need platform-specific implementation
            }
            break;
            
        case FaultType::TEMPERATURE_EXTREME:
            // Simulate thermal throttling
            if (config.parameters.count("temperature_c") > 0) {
                // Add delays to simulate thermal throttling
                std::this_thread::sleep_for(
                    std::chrono::milliseconds(
                        static_cast<int>(config.parameters.at("temperature_c") / 10)));
            }
            break;
            
        default:
            break;
    }
}

// =============================================================================
// Boundary Tester Implementation
// =============================================================================

void BoundaryTester::addParameter(const BoundaryTestConfig& config) {
    parameters_[config.parameter_name] = config;
}

std::vector<RobustnessTestResult> BoundaryTester::runBoundaryTests() {
    std::vector<RobustnessTestResult> results;
    
    for (const auto& [param_name, config] : parameters_) {
        auto result = testParameter(param_name);
        results.push_back(result);
    }
    
    return results;
}

RobustnessTestResult BoundaryTester::testParameter(const std::string& parameter_name) {
    RobustnessTestResult result;
    result.test_name = "Boundary Test: " + parameter_name;
    
    auto it = parameters_.find(parameter_name);
    if (it == parameters_.end()) {
        result.passed = false;
        result.errors.push_back("Parameter not found: " + parameter_name);
        return result;
    }
    
    const BoundaryTestConfig& config = it->second;
    auto test_vectors = generateTestVectors(config);
    
    auto start_time = std::chrono::steady_clock::now();
    bool all_passed = true;
    
    for (double value : test_vectors) {
        bool test_passed = testValue(parameter_name, value);
        
        if (!test_passed) {
            all_passed = false;
            result.errors.push_back("Failed at value: " + std::to_string(value));
        }
        
        // Validate expected behavior
        if (config.validation_function) {
            bool expected = config.validation_function(value);
            if (test_passed != expected) {
                all_passed = false;
                result.errors.push_back(
                    "Unexpected behavior at value: " + std::to_string(value) +
                    " (expected: " + (expected ? "pass" : "fail") + ")");
            }
        }
    }
    
    auto end_time = std::chrono::steady_clock::now();
    result.total_test_time = std::chrono::duration_cast<std::chrono::microseconds>(
        end_time - start_time);
    
    result.passed = all_passed;
    result.safe_state_maintained = all_passed;
    result.requirement_tested = "Boundary Value Analysis";
    result.meets_dal_a_criteria = all_passed;
    
    return result;
}

bool BoundaryTester::testValue(const std::string& parameter_name, double value) {
    if (!system_test_function_) {
        return false;
    }
    
    return system_test_function_(parameter_name, value);
}

std::vector<double> BoundaryTester::generateTestVectors(const BoundaryTestConfig& config) {
    std::vector<double> vectors;
    
    // Always test nominal value
    vectors.push_back(config.nominal_value);
    
    // Test minimum boundary
    if (config.test_min) {
        vectors.push_back(config.min_value);
    }
    
    // Test maximum boundary
    if (config.test_max) {
        vectors.push_back(config.max_value);
    }
    
    // Test below minimum
    if (config.test_below_min) {
        vectors.push_back(config.min_value - std::abs(config.min_value * config.boundary_margin));
    }
    
    // Test above maximum
    if (config.test_above_max) {
        vectors.push_back(config.max_value + std::abs(config.max_value * config.boundary_margin));
    }
    
    // Test near boundaries
    if (config.test_near_boundaries) {
        // Near minimum
        vectors.push_back(config.min_value + std::abs(config.min_value * config.boundary_margin));
        // Near maximum
        vectors.push_back(config.max_value - std::abs(config.max_value * config.boundary_margin));
    }
    
    // Add additional test vectors based on range
    double range = config.max_value - config.min_value;
    if (range > 0) {
        // Add some intermediate values
        for (int i = 1; i < 4; ++i) {
            vectors.push_back(config.min_value + (range * i / 4.0));
        }
    }
    
    // Remove duplicates
    std::sort(vectors.begin(), vectors.end());
    vectors.erase(std::unique(vectors.begin(), vectors.end()), vectors.end());
    
    return vectors;
}

template<typename System>
bool BoundaryTester::testSystemWithValue(System* system, 
                                        const std::string& param, 
                                        double value) {
    // This would be specialized for specific system types
    // General pattern:
    try {
        // Set parameter value
        // system->setParameter(param, value);
        
        // Run system
        // bool success = system->execute();
        
        // Verify system state
        // return success && system->isInSafeState();
        
        return true;  // Placeholder
    } catch (...) {
        return false;
    }
}

// =============================================================================
// Stress Tester Implementation
// =============================================================================

void StressTester::configure(const StressTestConfig& config) {
    config_ = config;
}

RobustnessTestResult StressTester::runStressTest() {
    RobustnessTestResult result;
    result.test_name = "Stress Test";
    
    auto start_time = std::chrono::steady_clock::now();
    
    test_running_ = true;
    metrics_history_.clear();
    
    // Start resource monitoring
    monitor_thread_ = std::thread(&StressTester::monitorResources, this);
    
    // Execute workload pattern
    executeWorkloadPattern();
    
    test_running_ = false;
    
    // Wait for monitoring to complete
    if (monitor_thread_.joinable()) {
        monitor_thread_.join();
    }
    
    // Wait for all workload threads to complete
    for (auto& thread : workload_threads_) {
        if (thread.joinable()) {
            thread.join();
        }
    }
    workload_threads_.clear();
    
    auto end_time = std::chrono::steady_clock::now();
    result.total_test_time = std::chrono::duration_cast<std::chrono::microseconds>(
        end_time - start_time);
    
    // Analyze results
    if (!metrics_history_.empty()) {
        double max_cpu = 0.0;
        double max_memory = 0.0;
        std::chrono::microseconds max_response_time{0};
        
        for (const auto& metrics : metrics_history_) {
            max_cpu = std::max(max_cpu, metrics.cpu_usage);
            max_memory = std::max(max_memory, metrics.memory_usage);
            max_response_time = std::max(max_response_time, metrics.response_time);
        }
        
        result.passed = (max_cpu <= max_cpu_usage_) && (max_memory <= max_memory_usage_);
        result.performance_impact = max_cpu * 100.0;
        result.performance_degraded = max_cpu > config_.target_cpu_usage;
        
        if (max_cpu > max_cpu_usage_) {
            result.errors.push_back("CPU usage exceeded limit: " + 
                                  std::to_string(max_cpu * 100) + "%");
        }
        
        if (max_memory > max_memory_usage_) {
            result.errors.push_back("Memory usage exceeded limit: " + 
                                  std::to_string(max_memory * 100) + "%");
        }
    }
    
    result.safe_state_maintained = result.passed;
    result.system_recovered = true;
    result.requirement_tested = "System Stress Testing";
    result.meets_dal_a_criteria = result.passed;
    
    return result;
}

void StressTester::registerWorkload(const std::string& name, 
                                   std::function<void()> workload) {
    workloads_[name] = workload;
}

StressTester::ResourceMetrics StressTester::getCurrentMetrics() const {
    std::lock_guard<std::mutex> lock(metrics_mutex_);
    if (!metrics_history_.empty()) {
        return metrics_history_.back();
    }
    return ResourceMetrics{};
}

void StressTester::setResourceLimits(double max_cpu, double max_memory) {
    max_cpu_usage_ = max_cpu;
    max_memory_usage_ = max_memory;
}

void StressTester::executeWorkloadPattern() {
    auto test_start = std::chrono::steady_clock::now();
    
    while (test_running_) {
        auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(
            std::chrono::steady_clock::now() - test_start);
        
        if (elapsed >= config_.test_duration) {
            break;
        }
        
        double load_factor = calculateLoad(elapsed);
        int active_threads = static_cast<int>(config_.concurrent_operations * load_factor);
        
        // Adjust number of active workload threads
        while (workload_threads_.size() < active_threads && !workloads_.empty()) {
            for (const auto& [name, workload] : workloads_) {
                workload_threads_.emplace_back(workload);
                if (workload_threads_.size() >= active_threads) {
                    break;
                }
            }
        }
        
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
}

void StressTester::monitorResources() {
    while (test_running_) {
        ResourceMetrics metrics;
        
        // Get CPU usage
        // This is platform-specific; shown for Linux
        struct rusage usage;
        if (getrusage(RUSAGE_SELF, &usage) == 0) {
            static auto last_time = std::chrono::steady_clock::now();
            static struct timeval last_cpu = usage.ru_utime;
            
            auto current_time = std::chrono::steady_clock::now();
            auto time_diff = std::chrono::duration_cast<std::chrono::microseconds>(
                current_time - last_time).count();
            
            if (time_diff > 0) {
                long cpu_diff = (usage.ru_utime.tv_sec - last_cpu.tv_sec) * 1000000 +
                               (usage.ru_utime.tv_usec - last_cpu.tv_usec);
                metrics.cpu_usage = static_cast<double>(cpu_diff) / time_diff;
            }
            
            last_time = current_time;
            last_cpu = usage.ru_utime;
        }
        
        // Get memory usage
        long rss = usage.ru_maxrss;
        #ifdef __APPLE__
        rss = rss / 1024;  // macOS reports in bytes
        #endif
        metrics.memory_usage = static_cast<double>(rss) / (1024 * 1024);  // Convert to MB
        
        // Get thread count
        metrics.thread_count = workload_threads_.size();
        
        // Store metrics
        {
            std::lock_guard<std::mutex> lock(metrics_mutex_);
            metrics_history_.push_back(metrics);
        }
        
        // Log if callback provided
        if (config_.log_callback) {
            std::stringstream ss;
            ss << "CPU: " << std::fixed << std::setprecision(1) 
               << (metrics.cpu_usage * 100) << "%, "
               << "Memory: " << metrics.memory_usage << " MB, "
               << "Threads: " << metrics.thread_count;
            config_.log_callback(ss.str());
        }
        
        std::this_thread::sleep_for(config_.monitoring_interval);
    }
}

double StressTester::calculateLoad(std::chrono::milliseconds elapsed) {
    double progress = static_cast<double>(elapsed.count()) / 
                     static_cast<double>(config_.test_duration.count());
    
    switch (config_.pattern) {
        case StressTestConfig::Pattern::CONSTANT:
            return 1.0;
            
        case StressTestConfig::Pattern::RAMP_UP:
            return progress;
            
        case StressTestConfig::Pattern::RAMP_DOWN:
            return 1.0 - progress;
            
        case StressTestConfig::Pattern::SPIKE:
            // Spike at 25%, 50%, and 75%
            if (std::abs(progress - 0.25) < 0.05 ||
                std::abs(progress - 0.50) < 0.05 ||
                std::abs(progress - 0.75) < 0.05) {
                return 1.0;
            }
            return 0.5;
            
        case StressTestConfig::Pattern::WAVE:
            return 0.5 + 0.5 * std::sin(2 * M_PI * progress * 3);
            
        case StressTestConfig::Pattern::RANDOM:
            return 0.5 + 0.5 * (rand() / static_cast<double>(RAND_MAX));
            
        case StressTestConfig::Pattern::BURST:
            // 5 second bursts every 20 seconds
            int cycle_time = elapsed.count() % 20000;
            return (cycle_time < 5000) ? 1.0 : 0.2;
    }
    
    return 1.0;
}

// =============================================================================
// Robustness Test Suite Implementation
// =============================================================================

void RobustnessTestSuite::addScenario(const std::string& name, 
                                     std::function<RobustnessTestResult()> test) {
    test_scenarios_[name] = test;
}

std::vector<RobustnessTestResult> RobustnessTestSuite::runAllTests() {
    test_results_.clear();
    
    for (const auto& [name, test] : test_scenarios_) {
        auto result = runScenario(name);
        test_results_.push_back(result);
    }
    
    validateTestCoverage();
    
    return test_results_;
}

RobustnessTestResult RobustnessTestSuite::runScenario(const std::string& name) {
    auto it = test_scenarios_.find(name);
    if (it == test_scenarios_.end()) {
        RobustnessTestResult result;
        result.test_name = name;
        result.passed = false;
        result.errors.push_back("Test scenario not found");
        return result;
    }
    
    auto result = it->second();
    
    // Generate certification evidence
    generateDO178CEvidence(result);
    
    return result;
}

void RobustnessTestSuite::generateCertificationReport(const std::string& filename) {
    RobustnessTestReport report;
    
    for (const auto& result : test_results_) {
        report.addResult(result);
    }
    
    // Generate multiple report formats
    std::string base_name = filename.substr(0, filename.find_last_of('.'));
    
    report.generateHTMLReport(base_name + ".html");
    report.generateJSONReport(base_name + ".json");
    report.generateCertificationEvidence(base_name + "_certification.xml");
}

void RobustnessTestSuite::generateDO178CEvidence(const RobustnessTestResult& result) {
    // This would generate specific evidence required for DO-178C compliance
    // including traceability to requirements, test procedures, and results
}

void RobustnessTestSuite::validateTestCoverage() {
    // Verify that all required robustness tests have been executed
    // for the configured DAL level
}

// =============================================================================
// Robustness Test Report Implementation
// =============================================================================

void RobustnessTestReport::addResult(const RobustnessTestResult& result) {
    results_.push_back(result);
}

void RobustnessTestReport::generateHTMLReport(const std::string& filename) {
    std::ofstream out(filename);
    if (!out) {
        return;
    }
    
    out << "<!DOCTYPE html>\n";
    out << "<html>\n<head>\n";
    out << "<title>Robustness Test Report</title>\n";
    out << "<style>\n";
    out << "body { font-family: Arial, sans-serif; margin: 20px; }\n";
    out << ".summary { background-color: #f0f0f0; padding: 15px; margin: 20px 0; }\n";
    out << ".pass { color: green; font-weight: bold; }\n";
    out << ".fail { color: red; font-weight: bold; }\n";
    out << "table { border-collapse: collapse; width: 100%; margin: 20px 0; }\n";
    out << "th, td { border: 1px solid #ddd; padding: 8px; text-align: left; }\n";
    out << "th { background-color: #4CAF50; color: white; }\n";
    out << "</style>\n</head>\n<body>\n";
    
    out << "<h1>Robustness Test Report</h1>\n";
    out << "<p>Generated: " << std::chrono::system_clock::now() << "</p>\n";
    
    generateExecutiveSummary(out);
    generateDetailedResults(out);
    generateComplianceMatrix(out);
    
    out << "</body>\n</html>\n";
}

void RobustnessTestReport::generateJSONReport(const std::string& filename) {
    std::ofstream out(filename);
    if (!out) {
        return;
    }
    
    auto summary = getSummary();
    
    out << "{\n";
    out << "  \"summary\": {\n";
    out << "    \"total_tests\": " << summary.total_tests << ",\n";
    out << "    \"passed_tests\": " << summary.passed_tests << ",\n";
    out << "    \"failed_tests\": " << summary.failed_tests << ",\n";
    out << "    \"pass_rate\": " << summary.pass_rate << ",\n";
    out << "    \"meets_dal_a_requirements\": " 
        << (summary.meets_dal_a_requirements ? "true" : "false") << "\n";
    out << "  },\n";
    
    out << "  \"results\": [\n";
    for (size_t i = 0; i < results_.size(); ++i) {
        const auto& result = results_[i];
        out << "    {\n";
        out << "      \"test_name\": \"" << result.test_name << "\",\n";
        out << "      \"passed\": " << (result.passed ? "true" : "false") << ",\n";
        out << "      \"detection_time_us\": " << result.detection_time.count() << ",\n";
        out << "      \"recovery_time_us\": " << result.recovery_time.count() << ",\n";
        out << "      \"safe_state_maintained\": " 
            << (result.safe_state_maintained ? "true" : "false") << "\n";
        out << "    }";
        if (i < results_.size() - 1) {
            out << ",";
        }
        out << "\n";
    }
    out << "  ]\n";
    out << "}\n";
}

void RobustnessTestReport::generateCertificationEvidence(const std::string& filename) {
    std::ofstream out(filename);
    if (!out) {
        return;
    }
    
    out << "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n";
    out << "<RobustnessTestEvidence standard=\"DO-178C\" level=\"DAL-A\">\n";
    
    auto summary = getSummary();
    
    out << "  <Summary>\n";
    out << "    <TotalTests>" << summary.total_tests << "</TotalTests>\n";
    out << "    <PassedTests>" << summary.passed_tests << "</PassedTests>\n";
    out << "    <PassRate>" << summary.pass_rate << "</PassRate>\n";
    out << "    <Compliant>" << (summary.meets_dal_a_requirements ? "true" : "false") 
        << "</Compliant>\n";
    out << "  </Summary>\n";
    
    out << "  <TestResults>\n";
    for (const auto& result : results_) {
        out << "    <Test name=\"" << result.test_name << "\">\n";
        out << "      <Result>" << (result.passed ? "PASS" : "FAIL") << "</Result>\n";
        out << "      <Requirement>" << result.requirement_tested << "</Requirement>\n";
        out << "      <Evidence>" << result.evidence_collected << "</Evidence>\n";
        out << "    </Test>\n";
    }
    out << "  </TestResults>\n";
    
    out << "</RobustnessTestEvidence>\n";
}

RobustnessTestReport::Summary RobustnessTestReport::getSummary() const {
    Summary summary;
    
    summary.total_tests = results_.size();
    summary.passed_tests = std::count_if(results_.begin(), results_.end(),
                                        [](const RobustnessTestResult& r) { return r.passed; });
    summary.failed_tests = summary.total_tests - summary.passed_tests;
    summary.pass_rate = (summary.total_tests > 0) ? 
                       static_cast<double>(summary.passed_tests) / summary.total_tests : 0.0;
    
    // Calculate timing statistics
    if (!results_.empty()) {
        std::chrono::microseconds total_detection{0};
        std::chrono::microseconds total_recovery{0};
        
        for (const auto& result : results_) {
            total_detection += result.detection_time;
            total_recovery += result.recovery_time;
            summary.max_recovery_time = std::max(summary.max_recovery_time, 
                                               result.recovery_time);
        }
        
        summary.avg_detection_time = total_detection / results_.size();
        summary.avg_recovery_time = total_recovery / results_.size();
    }
    
    // Check DAL-A compliance
    summary.meets_dal_a_requirements = (summary.pass_rate >= 1.0);
    
    return summary;
}

void RobustnessTestReport::generateExecutiveSummary(std::ostream& out) {
    auto summary = getSummary();
    
    out << "<div class=\"summary\">\n";
    out << "<h2>Executive Summary</h2>\n";
    out << "<p>Total Tests: " << summary.total_tests << "</p>\n";
    out << "<p>Passed: <span class=\"pass\">" << summary.passed_tests << "</span></p>\n";
    out << "<p>Failed: <span class=\"fail\">" << summary.failed_tests << "</span></p>\n";
    out << "<p>Pass Rate: " << std::fixed << std::setprecision(1) 
        << (summary.pass_rate * 100) << "%</p>\n";
    out << "<p>DAL-A Compliance: <span class=\"" 
        << (summary.meets_dal_a_requirements ? "pass" : "fail") << "\">"
        << (summary.meets_dal_a_requirements ? "COMPLIANT" : "NON-COMPLIANT") 
        << "</span></p>\n";
    out << "</div>\n";
}

void RobustnessTestReport::generateDetailedResults(std::ostream& out) {
    out << "<h2>Detailed Test Results</h2>\n";
    out << "<table>\n";
    out << "<tr><th>Test Name</th><th>Result</th><th>Detection Time</th>"
        << "<th>Recovery Time</th><th>Safe State</th></tr>\n";
    
    for (const auto& result : results_) {
        out << "<tr>\n";
        out << "<td>" << result.test_name << "</td>\n";
        out << "<td class=\"" << (result.passed ? "pass" : "fail") << "\">"
            << (result.passed ? "PASS" : "FAIL") << "</td>\n";
        out << "<td>" << result.detection_time.count() << " μs</td>\n";
        out << "<td>" << result.recovery_time.count() << " μs</td>\n";
        out << "<td>" << (result.safe_state_maintained ? "YES" : "NO") << "</td>\n";
        out << "</tr>\n";
    }
    
    out << "</table>\n";
}

void RobustnessTestReport::generateComplianceMatrix(std::ostream& out) {
    out << "<h2>DO-178C Compliance Matrix</h2>\n";
    out << "<table>\n";
    out << "<tr><th>Requirement</th><th>Test Coverage</th><th>Status</th></tr>\n";
    
    // Group results by requirement
    std::map<std::string, std::vector<const RobustnessTestResult*>> req_map;
    for (const auto& result : results_) {
        req_map[result.requirement_tested].push_back(&result);
    }
    
    for (const auto& [req, tests] : req_map) {
        int passed = std::count_if(tests.begin(), tests.end(),
                                  [](const RobustnessTestResult* r) { return r->passed; });
        bool all_passed = (passed == tests.size());
        
        out << "<tr>\n";
        out << "<td>" << req << "</td>\n";
        out << "<td>" << passed << "/" << tests.size() << "</td>\n";
        out << "<td class=\"" << (all_passed ? "pass" : "fail") << "\">"
            << (all_passed ? "COMPLETE" : "INCOMPLETE") << "</td>\n";
        out << "</tr>\n";
    }
    
    out << "</table>\n";
}

} // namespace testing
} // namespace autopilot