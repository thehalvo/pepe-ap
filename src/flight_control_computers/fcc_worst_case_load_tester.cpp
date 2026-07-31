#include "fcc_worst_case_load_tester.h"
#include "aircraft_dynamics_model.h"
#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <numeric>
#include <sstream>

namespace ap {
namespace fcc {
namespace test {

using SimAirData = ::ap::test::AirData;
using SimInertialData = ::ap::test::InertialData;

FCCWorstCaseLoadTester::FCCWorstCaseLoadTester()
    : test_running_(false),
      stop_requested_(false),
      rng_(std::chrono::steady_clock::now().time_since_epoch().count()),
      uniform_dist_(0.0, 1.0) {
}

FCCWorstCaseLoadTester::~FCCWorstCaseLoadTester() {
    if (test_running_) {
        stopLoadTest();
    }
}

StatusCode FCCWorstCaseLoadTester::initialize(
    std::shared_ptr<FlightControlComputer> fcc,
    const WorstCaseLoadConfig& config) {

    if (!fcc) {
        return StatusCode::INVALID_PARAMETER;
    }

    fcc_ = fcc;
    config_ = config;

    // Initialize custom tasks based on configuration
    custom_tasks_.clear();
    custom_tasks_.push_back(createControlLawTask(0.8));
    custom_tasks_.push_back(createSensorFusionTask(10));
    custom_tasks_.push_back(createFaultDetectionTask());
    custom_tasks_.push_back(createModeTransitionTask());
    custom_tasks_.push_back(createRedundancyCheckTask());

    // Pre-allocate memory pools to avoid allocation during test
    memory_allocations_.reserve(100);

    return StatusCode::SUCCESS;
}

bool FCCWorstCaseLoadTester::startLoadTest() {
    if (test_running_) {
        return false;
    }

    test_running_ = true;
    stop_requested_ = false;
    test_start_time_ = std::chrono::steady_clock::now();

    // Reset metrics
    current_metrics_ = LoadTestMetrics();

    // Start load generation threads
    size_t num_threads = std::min(config_.max_concurrent_tasks / 10,
                                  static_cast<size_t>(std::thread::hardware_concurrency()));

    for (size_t i = 0; i < num_threads; ++i) {
        load_threads_.emplace_back(&FCCWorstCaseLoadTester::loadGenerationLoop, this);
    }

    // Start monitoring thread
    monitor_thread_ = std::thread(&FCCWorstCaseLoadTester::monitoringLoop, this);

    // Start profile executor thread
    profile_executor_thread_ = std::thread(
        &FCCWorstCaseLoadTester::executeLoadProfile, this, config_.profile_type);

    return true;
}

void FCCWorstCaseLoadTester::stopLoadTest() {
    stop_requested_ = true;

    // Wait for threads to complete
    for (auto& thread : load_threads_) {
        if (thread.joinable()) {
            thread.join();
        }
    }
    load_threads_.clear();

    if (monitor_thread_.joinable()) {
        monitor_thread_.join();
    }

    if (profile_executor_thread_.joinable()) {
        profile_executor_thread_.join();
    }

    test_running_ = false;
    test_end_time_ = std::chrono::steady_clock::now();

    // Final metrics update
    updateMetrics();
}

LoadTestMetrics FCCWorstCaseLoadTester::getCurrentMetrics() const {
    std::lock_guard<std::mutex> lock(metrics_mutex_);
    return current_metrics_;
}

LoadTestMetrics FCCWorstCaseLoadTester::getFinalResults() const {
    if (test_running_) {
        return getCurrentMetrics();
    }

    std::lock_guard<std::mutex> lock(metrics_mutex_);
    return current_metrics_;
}

void FCCWorstCaseLoadTester::applyLoadProfile(
    LoadProfileType profile, Milliseconds duration_ms) {

    auto start_time = std::chrono::steady_clock::now();
    auto end_time = start_time + std::chrono::milliseconds(static_cast<int>(duration_ms));

    while (std::chrono::steady_clock::now() < end_time && !stop_requested_) {
        switch (profile) {
            case LoadProfileType::CONSTANT_HIGH:
                generateCPUSpike(0.9, Milliseconds(100));
                break;

            case LoadProfileType::BURST:
                generateCPUSpike(0.95, Milliseconds(200));
                std::this_thread::sleep_for(std::chrono::milliseconds(800));
                break;

            case LoadProfileType::RANDOM_SPIKES:
                if (uniform_dist_(rng_) < 0.1) {
                    generateCPUSpike(0.98, Milliseconds(50));
                }
                break;

            case LoadProfileType::OSCILLATING:
                {
                    auto elapsed = std::chrono::steady_clock::now() - start_time;
                    double phase = std::chrono::duration<double>(elapsed).count();
                    double intensity = 0.5 + 0.4 * std::sin(phase);
                    generateCPUSpike(intensity, Milliseconds(100));
                }
                break;

            case LoadProfileType::REALISTIC_WORST_CASE:
                // Simulate realistic worst-case: high baseline with occasional spikes
                generateCPUSpike(0.7, Milliseconds(50));
                if (uniform_dist_(rng_) < 0.05) {
                    generateCPUSpike(0.95, Milliseconds(100));
                }
                break;

            default:
                generateCPUSpike(0.8, Milliseconds(100));
                break;
        }

        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
}

void FCCWorstCaseLoadTester::generateCPUSpike(double intensity, Milliseconds duration_ms) {
    auto start_time = std::chrono::steady_clock::now();
    auto end_time = start_time + std::chrono::milliseconds(static_cast<int>(duration_ms));

    while (std::chrono::steady_clock::now() < end_time) {
        performIntensiveCalculation(intensity);

        // Brief yield to allow measurement
        if (intensity < 1.0) {
            std::this_thread::sleep_for(
                std::chrono::microseconds(static_cast<int>((1.0 - intensity) * 1000)));
        }
    }
}

void FCCWorstCaseLoadTester::generateMemoryPressure(
    size_t allocation_mb, const std::string& pattern) {

    std::lock_guard<std::mutex> lock(task_mutex_);

    if (pattern == "fragmented") {
        // Create fragmented allocations
        for (size_t i = 0; i < allocation_mb; ++i) {
            size_t size_kb = (i % 4 == 0) ? 1024 : 64;
            allocateAndTouchMemory(size_kb);
        }
    } else if (pattern == "large_blocks") {
        // Allocate large contiguous blocks
        for (size_t i = 0; i < allocation_mb / 10; ++i) {
            allocateAndTouchMemory(10 * 1024); // 10MB blocks
        }
    } else {
        // Default: uniform allocations
        for (size_t i = 0; i < allocation_mb; ++i) {
            allocateAndTouchMemory(1024); // 1MB blocks
        }
    }
}

void FCCWorstCaseLoadTester::simulateSensorFlood(
    size_t sensor_count, double update_rate_hz) {

    auto update_period = std::chrono::microseconds(
        static_cast<int>(1000000.0 / update_rate_hz));

    for (size_t i = 0; i < sensor_count && !stop_requested_; ++i) {
        LoadTask sensor_task = createSensorFusionTask(1);

        std::lock_guard<std::mutex> lock(task_mutex_);
        task_queue_.push(sensor_task);

        std::this_thread::sleep_for(update_period);
    }
}

void FCCWorstCaseLoadTester::loadGenerationLoop() {
    while (!stop_requested_) {
        LoadTask task;

        {
            std::lock_guard<std::mutex> lock(task_mutex_);
            if (!task_queue_.empty()) {
                task = task_queue_.front();
                task_queue_.pop();
            } else {
                // Generate random task
                size_t task_index = rng_() % custom_tasks_.size();
                task = custom_tasks_[task_index];
            }
        }

        executeTask(task);

        // Record execution
        {
            std::lock_guard<std::mutex> lock(metrics_mutex_);
            current_metrics_.tasks_executed[task.type]++;
            current_metrics_.total_cycles_executed++;
        }

        // Brief pause between tasks
        std::this_thread::sleep_for(std::chrono::microseconds(100));
    }
}

void FCCWorstCaseLoadTester::monitoringLoop() {
    while (!stop_requested_) {
        updateMetrics();

        // Check for deadline misses
        if (fcc_) {
            Milliseconds last_cycle_time = fcc_->getLastCycleTime();

            std::lock_guard<std::mutex> lock(metrics_mutex_);

            if (last_cycle_time > config_.max_acceptable_latency_ms) {
                current_metrics_.deadline_misses++;
            } else {
                current_metrics_.cycles_meeting_deadline++;
            }

            current_metrics_.execution_time_history.push_back(last_cycle_time);

            if (last_cycle_time > current_metrics_.worst_case_execution_time_ms) {
                current_metrics_.worst_case_execution_time_ms = last_cycle_time;
            }
        }

        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
}

void FCCWorstCaseLoadTester::executeLoadProfile(LoadProfileType profile) {
    applyLoadProfile(profile, config_.test_duration_ms);
}

void FCCWorstCaseLoadTester::executeTask(const LoadTask& task) {
    auto start_time = std::chrono::high_resolution_clock::now();

    // Execute task function if provided
    if (task.task_function) {
        task.task_function();
    } else {
        // Default task execution based on type
        switch (task.type) {
            case ComputationalTaskType::CONTROL_LAW_CALCULATION:
                generateControlLawLoad();
                break;
            case ComputationalTaskType::SENSOR_FUSION:
                generateSensorFusionLoad();
                break;
            case ComputationalTaskType::FAULT_DETECTION:
                generateFaultDetectionLoad();
                break;
            case ComputationalTaskType::REDUNDANCY_CHECK:
                generateRedundancyCheckLoad();
                break;
            case ComputationalTaskType::ENVELOPE_PROTECTION:
                generateEnvelopeProtectionLoad();
                break;
            case ComputationalTaskType::DIAGNOSTIC_SELF_TEST:
                generateDiagnosticLoad();
                break;
            default:
                performIntensiveCalculation(task.computational_complexity);
                break;
        }
    }

    // Memory allocation if required
    if (task.memory_allocation_kb > 0) {
        allocateAndTouchMemory(task.memory_allocation_kb);
    }

    // Synchronization overhead if required
    if (task.requires_synchronization) {
        static std::mutex sync_mutex;
        std::lock_guard<std::mutex> lock(sync_mutex);
        std::this_thread::sleep_for(std::chrono::microseconds(100));
    }

    auto end_time = std::chrono::high_resolution_clock::now();
    auto duration = std::chrono::duration_cast<std::chrono::milliseconds>(
        end_time - start_time);

    {
        std::lock_guard<std::mutex> lock(metrics_mutex_);
        current_metrics_.task_execution_times[task.type] = Milliseconds(duration.count());
    }
}

void FCCWorstCaseLoadTester::generateControlLawLoad() {
    // Simulate complex control law calculations
    ControlCommands commands;
    for (int i = 0; i < 100; ++i) {
        double angle = i * 0.1;
        commands.elevator = 10.0 * std::sin(angle);
        commands.aileron = 15.0 * std::cos(angle);
        commands.rudder = 5.0 * std::sin(angle * 2);

        if (fcc_) {
            fcc_->setControlCommands(commands);
        }

        performIntensiveCalculation(0.7);
    }
}

void FCCWorstCaseLoadTester::generateSensorFusionLoad() {
    // Simulate sensor data fusion processing
    for (int i = 0; i < 50; ++i) {
        // Generate synthetic sensor data
        SimAirData air_data;
        air_data.indicated_airspeed = 250.0 + uniform_dist_(rng_) * 50.0;
        air_data.pressure_altitude = 10000.0 + uniform_dist_(rng_) * 1000.0;

        SimInertialData inertial_data;
        inertial_data.pitch_deg = uniform_dist_(rng_) * 20.0 - 10.0;
        inertial_data.roll_deg = uniform_dist_(rng_) * 60.0 - 30.0;

        // Kalman filter simulation
        performIntensiveCalculation(0.8);
    }
}

void FCCWorstCaseLoadTester::generateFaultDetectionLoad() {
    // Simulate fault detection algorithms
    for (int i = 0; i < 200; ++i) {
        // Simulate various fault checks
        bool sensor_fault = uniform_dist_(rng_) < 0.01;
        bool actuator_fault = uniform_dist_(rng_) < 0.005;
        bool communication_fault = uniform_dist_(rng_) < 0.002;

        // Voting logic simulation
        performIntensiveCalculation(0.5);

        if (sensor_fault || actuator_fault || communication_fault) {
            std::lock_guard<std::mutex> lock(metrics_mutex_);
            current_metrics_.recoverable_errors++;
        }
    }
}

void FCCWorstCaseLoadTester::updateMetrics() {
    std::lock_guard<std::mutex> lock(metrics_mutex_);

    // Update CPU utilization
    double cpu_util = measureCPUUtilization();
    current_metrics_.cpu_utilization_history.push_back(cpu_util);
    current_metrics_.actual_cpu_utilization_percent = cpu_util;

    if (cpu_util > current_metrics_.peak_cpu_utilization_percent) {
        current_metrics_.peak_cpu_utilization_percent = cpu_util;
    }

    // Calculate averages
    if (!current_metrics_.cpu_utilization_history.empty()) {
        current_metrics_.average_cpu_utilization_percent =
            std::accumulate(current_metrics_.cpu_utilization_history.begin(),
                          current_metrics_.cpu_utilization_history.end(), 0.0) /
            current_metrics_.cpu_utilization_history.size();
    }

    if (!current_metrics_.execution_time_history.empty()) {
        double sum = 0.0;
        for (const auto& time : current_metrics_.execution_time_history) {
            sum += time;
        }
        current_metrics_.average_execution_time_ms = sum / current_metrics_.execution_time_history.size();
    }

    // Update memory metrics
    current_metrics_.peak_memory_usage_mb = std::max(
        current_metrics_.peak_memory_usage_mb, measureMemoryUsage());
}

double FCCWorstCaseLoadTester::measureCPUUtilization() {
    // Simplified CPU utilization measurement
    static auto last_time = std::chrono::high_resolution_clock::now();
    static std::clock_t last_cpu_time = std::clock();

    auto now = std::chrono::high_resolution_clock::now();
    std::clock_t current_cpu_time = std::clock();

    auto wall_time_elapsed = std::chrono::duration<double>(now - last_time).count();
    double cpu_time_elapsed = double(current_cpu_time - last_cpu_time) / CLOCKS_PER_SEC;

    double utilization = (cpu_time_elapsed / wall_time_elapsed) * 100.0;

    last_time = now;
    last_cpu_time = current_cpu_time;

    return std::min(100.0, std::max(0.0, utilization));
}

size_t FCCWorstCaseLoadTester::measureMemoryUsage() {
    // Return current allocated memory in MB
    return total_allocated_memory_ / (1024 * 1024);
}

void FCCWorstCaseLoadTester::performIntensiveCalculation(double complexity) {
    // Scale iterations based on complexity
    size_t iterations = static_cast<size_t>(complexity * 100000);
    double result = 1.0;

    for (size_t i = 0; i < iterations; ++i) {
        result = std::sin(result) * std::cos(i) + std::sqrt(std::abs(result));

        // Prevent optimization
        if (result > 1e10) result = 1.0;
    }

    // Force side effect to prevent optimization
    if (result == 0.0) {
        std::lock_guard<std::mutex> lock(metrics_mutex_);
        current_metrics_.critical_errors++;
    }
}

void FCCWorstCaseLoadTester::allocateAndTouchMemory(size_t size_kb) {
    try {
        auto allocation = std::make_unique<uint8_t[]>(size_kb * 1024);

        // Touch pages to ensure physical allocation
        for (size_t i = 0; i < size_kb * 1024; i += 4096) {
            allocation[i] = static_cast<uint8_t>(i & 0xFF);
        }

        total_allocated_memory_ += size_kb * 1024;

        if (config_.enable_cache_thrashing) {
            // Random access pattern to stress cache
            for (size_t j = 0; j < 100; ++j) {
                size_t index = (rng_() % (size_kb * 1024));
                allocation[index] ^= 0xFF;
            }
        }

        // Store allocation to prevent deallocation
        if (memory_allocations_.size() < 1000) {
            memory_allocations_.push_back(std::move(allocation));
        }
    } catch (const std::bad_alloc&) {
        std::lock_guard<std::mutex> lock(metrics_mutex_);
        current_metrics_.memory_allocation_failures++;
    }
}

LoadTask FCCWorstCaseLoadTester::createControlLawTask(double complexity) {
    LoadTask task;
    task.type = ComputationalTaskType::CONTROL_LAW_CALCULATION;
    task.computational_complexity = complexity;
    task.execution_time_ms = Milliseconds(5.0 + complexity * 15.0);
    task.memory_allocation_kb = 64;
    task.requires_synchronization = true;
    return task;
}

LoadTask FCCWorstCaseLoadTester::createSensorFusionTask(size_t sensor_count) {
    LoadTask task;
    task.type = ComputationalTaskType::SENSOR_FUSION;
    task.computational_complexity = 0.6 + sensor_count * 0.02;
    task.execution_time_ms = Milliseconds(2.0 + sensor_count * 0.5);
    task.memory_allocation_kb = sensor_count * 8;
    task.requires_synchronization = false;
    return task;
}

std::string FCCWorstCaseLoadTester::validatePerformanceRequirements(
    const LoadTestMetrics& metrics) const {

    std::stringstream report;
    report << "FCC Performance Validation Report\n";
    report << "================================\n\n";

    bool timing_ok = validateTimingRequirements(metrics);
    bool cpu_ok = validateCPURequirements(metrics);
    bool memory_ok = validateMemoryRequirements(metrics);
    bool stability_ok = validateStabilityRequirements(metrics);

    report << "Timing Requirements: " << (timing_ok ? "PASS" : "FAIL") << "\n";
    report << "CPU Requirements: " << (cpu_ok ? "PASS" : "FAIL") << "\n";
    report << "Memory Requirements: " << (memory_ok ? "PASS" : "FAIL") << "\n";
    report << "Stability Requirements: " << (stability_ok ? "PASS" : "FAIL") << "\n\n";

    report << "Detailed Results:\n";
    report << "- Peak CPU Utilization: " << metrics.peak_cpu_utilization_percent << "%\n";
    report << "- Worst-case Execution Time: " << metrics.worst_case_execution_time_ms << " ms\n";
    report << "- Deadline Misses: " << metrics.deadline_misses << "\n";
    report << "- Memory Allocation Failures: " << metrics.memory_allocation_failures << "\n";

    return report.str();
}

bool FCCWorstCaseLoadTester::generateLoadTestReport(const std::string& output_file) const {
    std::ofstream report_file(output_file);
    if (!report_file.is_open()) {
        return false;
    }

    auto metrics = getFinalResults();

    report_file << "# FCC Worst-Case Load Test Report\n\n";
    report_file << "## Test Configuration\n";
    report_file << "- Profile Type: " << static_cast<int>(config_.profile_type) << "\n";
    report_file << "- Target CPU Utilization: " << config_.target_cpu_utilization_percent << "%\n";
    report_file << "- Test Duration: " << config_.test_duration_ms << " ms\n\n";

    report_file << "## Test Results Summary\n";
    report_file << validatePerformanceRequirements(metrics) << "\n\n";

    report_file << "## Detailed Metrics\n";
    report_file << "### CPU Performance\n";
    report_file << "- Peak Utilization: " << std::fixed << std::setprecision(2)
                << metrics.peak_cpu_utilization_percent << "%\n";
    report_file << "- Average Utilization: " << metrics.average_cpu_utilization_percent << "%\n\n";

    report_file << "### Timing Performance\n";
    report_file << "- Total Cycles: " << metrics.total_cycles_executed << "\n";
    report_file << "- Cycles Meeting Deadline: " << metrics.cycles_meeting_deadline << "\n";
    report_file << "- Deadline Misses: " << metrics.deadline_misses << "\n";
    report_file << "- Worst-case Time: " << metrics.worst_case_execution_time_ms << " ms\n\n";

    report_file << "### Task Execution Summary\n";
    for (const auto& [task_type, count] : metrics.tasks_executed) {
        report_file << "- " << static_cast<int>(task_type) << ": " << count << " executions\n";
    }

    report_file.close();
    return true;
}

// LoadTestScenarioFactory implementations
WorstCaseLoadConfig LoadTestScenarioFactory::createCertificationTestConfig() {
    WorstCaseLoadConfig config;

    config.profile_type = LoadProfileType::REALISTIC_WORST_CASE;
    config.target_cpu_utilization_percent = 95.0;
    config.peak_cpu_utilization_percent = 99.0;
    config.test_duration_ms = 300000;  // 5 minutes

    config.max_concurrent_tasks = 100;
    config.sensor_update_rate_multiplier = 2;
    config.target_memory_usage_mb = 512;

    config.enforce_hard_real_time = true;
    config.max_acceptable_latency_ms = 20.0;  // DO-178C requirement

    return config;
}

WorstCaseLoadConfig LoadTestScenarioFactory::createStressTestConfig() {
    WorstCaseLoadConfig config;

    config.profile_type = LoadProfileType::STRESS_TEST;
    config.target_cpu_utilization_percent = 99.0;
    config.peak_cpu_utilization_percent = 100.0;
    config.test_duration_ms = 60000;  // 1 minute

    config.max_concurrent_tasks = 200;
    config.memory_fragmentation_factor = 0.5;
    config.enable_cache_thrashing = true;

    return config;
}

} // namespace test
} // namespace fcc
} // namespace ap