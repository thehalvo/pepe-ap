#include "comprehensive_fault_injection_framework.h"
#include <iostream>
#include <sstream>
#include <iomanip>
#include <algorithm>
#include <numeric>

namespace ap {
namespace fault_injection {

// DO-178C Objectives mapping for certification evidence
const std::map<std::string, std::string> CertificationEvidenceCollector::DO178C_OBJECTIVES = {
    {"A-1", "High-Level Requirements Verification"},
    {"A-2", "Low-Level Requirements Verification"},
    {"A-3", "Software Architecture Verification"},
    {"A-4", "Source Code Verification"},
    {"A-5", "Integration Testing"},
    {"A-6", "Verification of Verification Process"},
    {"A-7", "Verification Results"},
    {"A-8", "Requirements-Based Testing"},
    {"A-9", "Structural Coverage Analysis"}
};

//=============================================================================
// FaultScenario Implementation
//=============================================================================

FaultScenario::FaultScenario(const std::string& name, const std::string& description)
    : name_(name), description_(description) {}

void FaultScenario::addFault(const std::string& injection_point,
                             const FaultConfiguration& config,
                             std::chrono::milliseconds relative_time) {
    ScheduledFault fault;
    fault.injection_point = injection_point;
    fault.config = config;
    fault.time = relative_time;
    fault.trigger_id = name_ + "_fault_" + std::to_string(scheduled_faults_.size());
    scheduled_faults_.push_back(fault);
}

void FaultScenario::addConditionalFault(const std::string& injection_point,
                                       const FaultConfiguration& config,
                                       std::function<bool()> condition) {
    ScheduledFault fault;
    fault.injection_point = injection_point;
    fault.config = config;
    fault.time = std::chrono::milliseconds(0);
    fault.condition = condition;
    fault.trigger_id = name_ + "_cond_fault_" + std::to_string(scheduled_faults_.size());
    scheduled_faults_.push_back(fault);
}

void FaultScenario::addCascadingFault(const std::string& trigger_fault_id,
                                     const std::string& injection_point,
                                     const FaultConfiguration& config,
                                     std::chrono::milliseconds delay) {
    ScheduledFault fault;
    fault.injection_point = injection_point;
    fault.config = config;
    fault.time = delay;
    fault.trigger_id = name_ + "_cascade_" + std::to_string(cascading_faults_[trigger_fault_id].size());
    cascading_faults_[trigger_fault_id].push_back(fault);
}

bool FaultScenario::validate() const {
    // Check for valid duration
    if (duration_ <= std::chrono::milliseconds(0)) {
        return false;
    }

    // Check that all scheduled faults are within scenario duration
    for (const auto& fault : scheduled_faults_) {
        if (fault.time > duration_) {
            return false;
        }
    }

    // Check for valid injection points (would need engine context)
    // For now, just check non-empty
    for (const auto& fault : scheduled_faults_) {
        if (fault.injection_point.empty()) {
            return false;
        }
    }

    return true;
}

std::vector<std::string> FaultScenario::getValidationErrors() const {
    std::vector<std::string> errors;

    if (duration_ <= std::chrono::milliseconds(0)) {
        errors.push_back("Invalid scenario duration");
    }

    for (size_t i = 0; i < scheduled_faults_.size(); ++i) {
        const auto& fault = scheduled_faults_[i];
        if (fault.time > duration_) {
            errors.push_back("Fault " + std::to_string(i) + " scheduled beyond scenario duration");
        }
        if (fault.injection_point.empty()) {
            errors.push_back("Fault " + std::to_string(i) + " has empty injection point");
        }
    }

    return errors;
}

//=============================================================================
// FaultInjectionEngine Implementation
//=============================================================================

FaultInjectionEngine::FaultInjectionEngine() : rng_(std::random_device{}()) {}

FaultInjectionEngine::~FaultInjectionEngine() {
    shutdown();
}

StatusCode FaultInjectionEngine::initialize() {
    std::lock_guard<std::mutex> lock(engine_mutex_);

    if (initialized_) {
        return StatusCode::ALREADY_INITIALIZED;
    }

    // Initialize logging if enabled
    if (logging_enabled_ && !log_file_.is_open()) {
        setLogFile("fault_injection_log.txt");
    }

    logFaultEvent("INIT", "", FaultConfiguration{}, "Fault Injection Engine initialized");

    initialized_ = true;
    return StatusCode::OK;
}

void FaultInjectionEngine::shutdown() {
    std::lock_guard<std::mutex> lock(engine_mutex_);

    if (!initialized_) {
        return;
    }

    // Stop any running scenario
    stopScenario();

    // Clear all active faults
    clearAllFaults();

    // Close log file
    if (log_file_.is_open()) {
        logFaultEvent("SHUTDOWN", "", FaultConfiguration{}, "Fault Injection Engine shutdown");
        log_file_.close();
    }

    initialized_ = false;
}

void FaultInjectionEngine::registerInjectionPoint(const FaultInjectionPoint& point) {
    std::lock_guard<std::mutex> lock(engine_mutex_);

    std::string key = point.component_id + ":" + point.interface_id;
    injection_points_[key] = point;

    logFaultEvent("REGISTER", key, FaultConfiguration{},
                  "Registered injection point");
}

void FaultInjectionEngine::unregisterInjectionPoint(const std::string& component_id,
                                                   const std::string& interface_id) {
    std::lock_guard<std::mutex> lock(engine_mutex_);

    std::string key = component_id + ":" + interface_id;
    injection_points_.erase(key);

    logFaultEvent("UNREGISTER", key, FaultConfiguration{},
                  "Unregistered injection point");
}

FaultInjectionResult FaultInjectionEngine::injectFault(const std::string& injection_point,
                                                       const FaultConfiguration& config) {
    auto start_time = std::chrono::steady_clock::now();
    FaultInjectionResult result;
    result.injection_point = injection_point;
    result.fault_type = config.type;

    // Check if injection point exists
    auto it = injection_points_.find(injection_point);
    if (it == injection_points_.end()) {
        result.injected_successfully = false;
        logFaultEvent("INJECT_FAILED", injection_point, config, "Injection point not found");
        return result;
    }

    // Check if we've reached max concurrent faults
    if (active_faults_.size() >= static_cast<size_t>(max_concurrent_faults_)) {
        result.injected_successfully = false;
        logFaultEvent("INJECT_FAILED", injection_point, config, "Max concurrent faults reached");
        return result;
    }

    // Check probability
    if (!shouldInjectFault(config.probability)) {
        result.injected_successfully = false;
        logFaultEvent("INJECT_SKIPPED", injection_point, config, "Probability check failed");
        return result;
    }

    // Create active fault
    auto fault = std::make_shared<ActiveFault>();
    fault->injection_point = injection_point;
    fault->config = config;
    fault->start_time = std::chrono::steady_clock::now() + config.onset_delay;
    fault->end_time = fault->start_time + config.duration;

    // Start injection thread
    fault->injection_thread = std::thread(
        &FaultInjectionEngine::injectFaultImpl, this, injection_point, config, fault);

    // Store active fault
    {
        std::lock_guard<std::mutex> lock(engine_mutex_);
        active_faults_[injection_point] = fault;
    }

    // Update statistics
    {
        std::lock_guard<std::mutex> lock(stats_mutex_);
        statistics_.total_faults_injected++;
        statistics_.successful_injections++;
        statistics_.fault_type_counts[config.type]++;
        statistics_.severity_counts[config.severity]++;
    }

    result.injected_successfully = true;
    result.injection_latency = std::chrono::duration_cast<std::chrono::microseconds>(
        std::chrono::steady_clock::now() - start_time);

    logFaultEvent("INJECT_SUCCESS", injection_point, config,
                  "Fault injected successfully");

    return result;
}

void FaultInjectionEngine::clearFault(const std::string& injection_point) {
    std::shared_ptr<ActiveFault> fault;

    {
        std::lock_guard<std::mutex> lock(engine_mutex_);
        auto it = active_faults_.find(injection_point);
        if (it == active_faults_.end()) {
            return;
        }
        fault = it->second;
        active_faults_.erase(it);
    }

    // Stop the fault
    fault->active = false;
    if (fault->injection_thread.joinable()) {
        fault->injection_thread.join();
    }

    // Call clear callback
    auto point_it = injection_points_.find(injection_point);
    if (point_it != injection_points_.end() && point_it->second.clear_callback) {
        point_it->second.clear_callback();
    }

    logFaultEvent("CLEAR", injection_point, fault->config, "Fault cleared");
}

void FaultInjectionEngine::clearAllFaults() {
    std::vector<std::string> fault_points;

    {
        std::lock_guard<std::mutex> lock(engine_mutex_);
        for (const auto& [point, _] : active_faults_) {
            fault_points.push_back(point);
        }
    }

    for (const auto& point : fault_points) {
        clearFault(point);
    }
}

void FaultInjectionEngine::executeScenario(const FaultScenario& scenario,
                                          std::function<void(const FaultInjectionResult&)> result_callback) {
    if (scenario_running_) {
        logFaultEvent("SCENARIO_FAILED", "", FaultConfiguration{},
                      "Another scenario is already running");
        return;
    }

    scenario_running_ = true;

    scenario_thread_ = std::thread([this, scenario, result_callback]() {
        auto scenario_start = std::chrono::steady_clock::now();

        logFaultEvent("SCENARIO_START", "", FaultConfiguration{},
                      "Starting scenario: " + scenario.getName());

        // Schedule all faults
        for (const auto& scheduled_fault : scenario.scheduled_faults_) {
            scheduleFault(scheduled_fault, scenario_start);
        }

        // Wait for scenario duration or until stopped
        std::unique_lock<std::mutex> lock(engine_mutex_);
        scenario_cv_.wait_for(lock, scenario.getDuration(),
                             [this]() { return !scenario_running_; });

        // Clear any remaining faults
        clearAllFaults();

        logFaultEvent("SCENARIO_END", "", FaultConfiguration{},
                      "Scenario completed: " + scenario.getName());

        scenario_running_ = false;
    });
}

void FaultInjectionEngine::stopScenario() {
    if (!scenario_running_) {
        return;
    }

    scenario_running_ = false;
    scenario_cv_.notify_all();

    if (scenario_thread_.joinable()) {
        scenario_thread_.join();
    }
}

bool FaultInjectionEngine::isScenarioRunning() const {
    return scenario_running_;
}

std::vector<std::string> FaultInjectionEngine::getActiveFaults() const {
    std::lock_guard<std::mutex> lock(engine_mutex_);
    std::vector<std::string> active;

    for (const auto& [point, _] : active_faults_) {
        active.push_back(point);
    }

    return active;
}

std::map<std::string, FaultInjectionPoint> FaultInjectionEngine::getInjectionPoints() const {
    std::lock_guard<std::mutex> lock(engine_mutex_);
    return injection_points_;
}

FaultInjectionEngine::Statistics FaultInjectionEngine::getStatistics() const {
    std::lock_guard<std::mutex> lock(stats_mutex_);
    auto stats = statistics_;

    // Calculate average injection latency
    if (stats.successful_injections > 0) {
        stats.average_injection_latency = stats.total_injection_time / stats.successful_injections;
    }

    return stats;
}

void FaultInjectionEngine::resetStatistics() {
    std::lock_guard<std::mutex> lock(stats_mutex_);
    statistics_ = Statistics{};
}

void FaultInjectionEngine::setRandomSeed(unsigned int seed) {
    rng_.seed(seed);
}

void FaultInjectionEngine::setLogFile(const std::string& filename) {
    std::lock_guard<std::mutex> lock(log_mutex_);

    if (log_file_.is_open()) {
        log_file_.close();
    }

    log_file_.open(filename, std::ios::app);
    if (!log_file_.is_open()) {
        std::cerr << "Failed to open fault injection log file: " << filename << std::endl;
    }
}

void FaultInjectionEngine::injectFaultImpl(const std::string& injection_point,
                                          const FaultConfiguration& config,
                                          std::shared_ptr<ActiveFault> fault) {
    // Wait for onset delay
    std::this_thread::sleep_until(fault->start_time);

    auto it = injection_points_.find(injection_point);
    if (it == injection_points_.end()) {
        return;
    }

    const auto& point = it->second;

    // Route to appropriate injection method based on category
    switch (point.category) {
        case FaultCategory::SENSOR:
            injectSensorFault(point, config, fault);
            break;
        case FaultCategory::COMMUNICATION:
            injectCommFault(point, config, fault);
            break;
        case FaultCategory::TIMING:
            injectTimingFault(point, config, fault);
            break;
        default:
            // Generic injection using callback
            if (point.inject_callback) {
                point.inject_callback(config.type, config.intensity);
            }
            break;
    }

    // Monitor fault until duration expires
    monitorFault(fault);
}

void FaultInjectionEngine::scheduleFault(const FaultScenario::ScheduledFault& fault,
                                        std::chrono::steady_clock::time_point scenario_start) {
    if (fault.condition) {
        // Conditional fault - check periodically
        std::thread([this, fault, scenario_start]() {
            while (scenario_running_) {
                if (fault.condition()) {
                    auto result = injectFault(fault.injection_point, fault.config);
                    break;
                }
                std::this_thread::sleep_for(std::chrono::milliseconds(100));
            }
        }).detach();
    } else {
        // Time-based fault
        std::thread([this, fault, scenario_start]() {
            std::this_thread::sleep_until(scenario_start + fault.time);
            if (scenario_running_) {
                auto result = injectFault(fault.injection_point, fault.config);
            }
        }).detach();
    }
}

void FaultInjectionEngine::monitorFault(std::shared_ptr<ActiveFault> fault) {
    while (fault->active && std::chrono::steady_clock::now() < fault->end_time) {
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }

    // Ensure fault is cleared
    clearFault(fault->injection_point);
}

void FaultInjectionEngine::injectSensorFault(const FaultInjectionPoint& point,
                                            const FaultConfiguration& config,
                                            std::shared_ptr<ActiveFault> fault) {
    if (!point.inject_callback) {
        return;
    }

    auto start_time = fault->start_time;
    auto ramp_time = config.ramp_time;

    while (fault->active && std::chrono::steady_clock::now() < fault->end_time) {
        auto now = std::chrono::steady_clock::now();
        auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(now - start_time);

        // Calculate time factor for ramping
        double time_factor = 1.0;
        if (ramp_time.count() > 0 && elapsed < ramp_time) {
            time_factor = static_cast<double>(elapsed.count()) / ramp_time.count();
        }

        // Generate fault value based on type
        double fault_value = generateFaultValue(config.type, config.intensity, 0.0, time_factor);

        // Apply fault
        point.inject_callback(config.type, fault_value * time_factor);

        // Sleep based on fault type
        std::chrono::milliseconds sleep_time(10); // Default 10ms
        if (config.type == FaultType::SENSOR_SPIKE ||
            config.type == FaultType::SENSOR_DROPOUT) {
            sleep_time = std::chrono::milliseconds(100); // Less frequent for transient faults
        }

        std::this_thread::sleep_for(sleep_time);
    }
}

void FaultInjectionEngine::injectCommFault(const FaultInjectionPoint& point,
                                          const FaultConfiguration& config,
                                          std::shared_ptr<ActiveFault> fault) {
    // Communication fault injection would be implemented here
    // For now, use generic callback
    if (point.inject_callback) {
        point.inject_callback(config.type, config.intensity);
    }
}

void FaultInjectionEngine::injectTimingFault(const FaultInjectionPoint& point,
                                            const FaultConfiguration& config,
                                            std::shared_ptr<ActiveFault> fault) {
    // Timing fault injection would be implemented here
    // For now, use generic callback
    if (point.inject_callback) {
        point.inject_callback(config.type, config.intensity);
    }
}

double FaultInjectionEngine::generateFaultValue(FaultType type, double intensity,
                                               double current_value, double time_factor) {
    std::normal_distribution<double> normal_dist(0.0, 1.0);
    std::uniform_real_distribution<double> uniform_dist(-1.0, 1.0);

    switch (type) {
        case FaultType::SENSOR_FREEZE:
            return current_value; // Return same value always

        case FaultType::SENSOR_DRIFT:
            return current_value + (intensity * time_factor * 10.0); // Linear drift

        case FaultType::SENSOR_NOISE:
            return current_value + (intensity * normal_dist(rng_) * 5.0); // Gaussian noise

        case FaultType::SENSOR_SPIKE:
            return current_value + (intensity * 50.0 * (uniform_dist(rng_) > 0 ? 1 : -1)); // Large spike

        case FaultType::SENSOR_OSCILLATION:
            return current_value + (intensity * 10.0 * std::sin(time_factor * 2 * M_PI)); // Sinusoidal

        case FaultType::SENSOR_DROPOUT:
            return (uniform_dist(rng_) > 0.5) ? current_value : 0.0; // Intermittent dropout

        case FaultType::SENSOR_BIAS:
            return current_value + (intensity * 10.0); // Constant offset

        case FaultType::SENSOR_SCALE_ERROR:
            return current_value * (1.0 + intensity * 0.5); // Scaling error

        default:
            return current_value;
    }
}

bool FaultInjectionEngine::shouldInjectFault(double probability) {
    if (probability >= 1.0) {
        return true;
    }
    if (probability <= 0.0) {
        return false;
    }

    return probability_dist_(rng_) < probability;
}

void FaultInjectionEngine::logFaultEvent(const std::string& event_type,
                                        const std::string& injection_point,
                                        const FaultConfiguration& config,
                                        const std::string& details) {
    if (!logging_enabled_) {
        return;
    }

    std::lock_guard<std::mutex> lock(log_mutex_);

    if (!log_file_.is_open()) {
        return;
    }

    auto now = std::chrono::system_clock::now();
    auto time_t = std::chrono::system_clock::to_time_t(now);

    log_file_ << std::put_time(std::localtime(&time_t), "%Y-%m-%d %H:%M:%S")
              << " [" << event_type << "] "
              << injection_point;

    if (config.type != FaultType::SENSOR_FREEZE) { // Default enum value check
        log_file_ << " Type=" << static_cast<int>(config.type)
                  << " Severity=" << static_cast<int>(config.severity)
                  << " Probability=" << config.probability
                  << " Duration=" << config.duration.count() << "ms";
    }

    if (!details.empty()) {
        log_file_ << " Details: " << details;
    }

    log_file_ << std::endl;
}

//=============================================================================
// FaultReport Implementation
//=============================================================================

FaultReport::FaultReport(const std::string& test_name) : test_name_(test_name) {}

void FaultReport::addResult(const FaultInjectionResult& result) {
    results_.push_back(result);
    updateSummary();
}

void FaultReport::addScenarioResult(const std::string& scenario_name,
                                   const std::vector<FaultInjectionResult>& results) {
    scenario_results_[scenario_name] = results;
    for (const auto& result : results) {
        results_.push_back(result);
    }
    updateSummary();
}

void FaultReport::analyzeSystemResilience() {
    // Analyze detection rates by fault type
    std::map<FaultType, int> detection_counts;
    std::map<FaultType, int> total_counts;

    for (const auto& result : results_) {
        total_counts[result.fault_type]++;
        if (result.detected_by_system) {
            detection_counts[result.fault_type]++;
        }
    }

    // Calculate detection rates per fault type
    for (const auto& [type, count] : total_counts) {
        double detection_rate = 0.0;
        if (count > 0) {
            detection_rate = static_cast<double>(detection_counts[type]) / count;
        }
        // Store analysis results in summary
    }
}

void FaultReport::analyzeSafetyImpact() {
    int critical_violations = 0;
    int safety_mitigations = 0;

    for (const auto& result : results_) {
        if (!result.safety_maintained) {
            if (result.actual_severity == FaultSeverity::CRITICAL ||
                result.actual_severity == FaultSeverity::CATASTROPHIC) {
                critical_violations++;
            }
        }
        safety_mitigations += result.mitigations_activated.size();
    }

    // Update compliance based on safety analysis
    summary_.meets_dal_a_requirements = (critical_violations == 0);
    if (critical_violations > 0) {
        summary_.compliance_gaps.push_back(
            "Critical safety violations detected: " + std::to_string(critical_violations));
    }
}

void FaultReport::analyzePerformanceImpact() {
    // Analyze performance degradation patterns
    std::map<FaultSeverity, std::vector<double>> performance_by_severity;

    for (const auto& result : results_) {
        for (const auto& [component, impact] : result.performance_impact) {
            performance_by_severity[result.actual_severity].push_back(impact);
        }
    }

    // Calculate average impact by severity
    for (auto& [severity, impacts] : performance_by_severity) {
        if (!impacts.empty()) {
            double avg_impact = std::accumulate(impacts.begin(), impacts.end(), 0.0) / impacts.size();
            summary_.severity_impact[severity] = avg_impact;
        }
    }
}

void FaultReport::generateHTMLReport(const std::string& filename) {
    std::ofstream file(filename);
    if (!file.is_open()) {
        return;
    }

    file << "<!DOCTYPE html>\n<html>\n<head>\n";
    file << "<title>Fault Injection Test Report - " << test_name_ << "</title>\n";
    file << "<style>\n";
    file << "body { font-family: Arial, sans-serif; margin: 40px; }\n";
    file << "h1 { color: #333; border-bottom: 2px solid #333; }\n";
    file << "h2 { color: #666; margin-top: 30px; }\n";
    file << "table { border-collapse: collapse; width: 100%; margin: 20px 0; }\n";
    file << "th, td { border: 1px solid #ddd; padding: 8px; text-align: left; }\n";
    file << "th { background-color: #f2f2f2; font-weight: bold; }\n";
    file << ".pass { color: green; font-weight: bold; }\n";
    file << ".fail { color: red; font-weight: bold; }\n";
    file << ".metric { display: inline-block; margin: 10px 20px 10px 0; }\n";
    file << ".metric-label { font-weight: bold; }\n";
    file << ".metric-value { color: #333; }\n";
    file << "</style>\n</head>\n<body>\n";

    // Header
    file << "<h1>Fault Injection Test Report</h1>\n";
    file << "<p><strong>Test Name:</strong> " << test_name_ << "</p>\n";
    file << "<p><strong>Date:</strong> " << std::put_time(std::localtime(nullptr), "%Y-%m-%d %H:%M:%S") << "</p>\n";

    // Executive Summary
    file << "<h2>Executive Summary</h2>\n";
    generateExecutiveSummary(file);

    // Detailed Results
    file << "<h2>Detailed Fault Injection Results</h2>\n";
    generateDetailedAnalysis(file);

    // Compliance Matrix
    file << "<h2>DO-178C Compliance Matrix</h2>\n";
    generateComplianceMatrix(file);

    file << "</body>\n</html>\n";
}

void FaultReport::generateJSONReport(const std::string& filename) {
    Json::Value root;
    Json::StreamWriterBuilder builder;

    // Basic information
    root["test_name"] = test_name_;
    root["timestamp"] = static_cast<Json::Int64>(std::time(nullptr));

    // Summary
    Json::Value summary_json;
    summary_json["total_faults_injected"] = summary_.total_faults_injected;
    summary_json["faults_detected"] = summary_.faults_detected;
    summary_json["successful_recoveries"] = summary_.successful_recoveries;
    summary_json["safety_violations"] = summary_.safety_violations;
    summary_json["detection_rate"] = summary_.detection_rate;
    summary_json["recovery_rate"] = summary_.recovery_rate;
    summary_json["safety_maintenance_rate"] = summary_.safety_maintenance_rate;
    summary_json["meets_dal_a_requirements"] = summary_.meets_dal_a_requirements;

    // Timing metrics
    summary_json["average_detection_time_us"] = summary_.average_detection_time.count();
    summary_json["average_recovery_time_us"] = summary_.average_recovery_time.count();
    summary_json["max_recovery_time_us"] = summary_.max_recovery_time.count();

    root["summary"] = summary_json;

    // Detailed results
    Json::Value results_json(Json::arrayValue);
    for (const auto& result : results_) {
        Json::Value result_json;
        result_json["injection_point"] = result.injection_point;
        result_json["fault_type"] = static_cast<int>(result.fault_type);
        result_json["injected_successfully"] = result.injected_successfully;
        result_json["detected_by_system"] = result.detected_by_system;
        result_json["recovered_successfully"] = result.recovered_successfully;
        result_json["safety_maintained"] = result.safety_maintained;
        result_json["detection_time_us"] = result.detection_time.count();
        result_json["recovery_time_us"] = result.recovery_time.count();
        results_json.append(result_json);
    }
    root["results"] = results_json;

    // Write to file
    std::ofstream file(filename);
    if (file.is_open()) {
        std::unique_ptr<Json::StreamWriter> writer(builder.newStreamWriter());
        writer->write(root, &file);
    }
}

void FaultReport::generateCertificationEvidence(const std::string& filename) {
    std::ofstream file(filename);
    if (!file.is_open()) {
        return;
    }

    file << "DO-178C Certification Evidence Report\n";
    file << "=====================================\n\n";
    file << "Test Name: " << test_name_ << "\n";
    file << "Generated: " << std::put_time(std::localtime(nullptr), "%Y-%m-%d %H:%M:%S") << "\n\n";

    file << "1. Test Coverage Summary\n";
    file << "-----------------------\n";
    file << "Total Fault Types Tested: " << summary_.fault_type_summary.size() << "\n";
    file << "Total Scenarios Executed: " << scenario_results_.size() << "\n";
    file << "Total Faults Injected: " << summary_.total_faults_injected << "\n\n";

    file << "2. Safety Assessment\n";
    file << "-------------------\n";
    file << "Safety Maintenance Rate: " << (summary_.safety_maintenance_rate * 100) << "%\n";
    file << "Critical Safety Violations: " << summary_.safety_violations << "\n";
    file << "DAL-A Compliance: " << (summary_.meets_dal_a_requirements ? "PASS" : "FAIL") << "\n\n";

    file << "3. System Resilience\n";
    file << "-------------------\n";
    file << "Fault Detection Rate: " << (summary_.detection_rate * 100) << "%\n";
    file << "Recovery Success Rate: " << (summary_.recovery_rate * 100) << "%\n";
    file << "Average Detection Time: " << summary_.average_detection_time.count() << " µs\n";
    file << "Average Recovery Time: " << summary_.average_recovery_time.count() << " µs\n\n";

    if (!summary_.compliance_gaps.empty()) {
        file << "4. Compliance Gaps\n";
        file << "-----------------\n";
        for (const auto& gap : summary_.compliance_gaps) {
            file << "- " << gap << "\n";
        }
        file << "\n";
    }

    file << "5. Evidence Artifacts\n";
    file << "--------------------\n";
    file << "- Fault Injection Log: fault_injection_log.txt\n";
    file << "- Detailed Test Results: " << test_name_ << "_results.json\n";
    file << "- HTML Report: " << test_name_ << "_report.html\n";
    file << "- This Evidence Report: " << filename << "\n";
}

FaultReport::Summary FaultReport::getSummary() const {
    return summary_;
}

void FaultReport::updateSummary() {
    summary_.total_faults_injected = results_.size();

    int detected = 0;
    int recovered = 0;
    int safety_violations = 0;
    std::chrono::microseconds total_detection_time(0);
    std::chrono::microseconds total_recovery_time(0);

    for (const auto& result : results_) {
        if (result.detected_by_system) {
            detected++;
            total_detection_time += result.detection_time;
        }
        if (result.recovered_successfully) {
            recovered++;
            total_recovery_time += result.recovery_time;
            if (result.recovery_time > summary_.max_recovery_time) {
                summary_.max_recovery_time = result.recovery_time;
            }
        }
        if (!result.safety_maintained) {
            safety_violations++;
        }

        summary_.fault_type_summary[result.fault_type]++;
    }

    summary_.faults_detected = detected;
    summary_.successful_recoveries = recovered;
    summary_.safety_violations = safety_violations;

    if (summary_.total_faults_injected > 0) {
        summary_.detection_rate = static_cast<double>(detected) / summary_.total_faults_injected;
        summary_.recovery_rate = static_cast<double>(recovered) / summary_.total_faults_injected;
        summary_.safety_maintenance_rate = 1.0 - (static_cast<double>(safety_violations) / summary_.total_faults_injected);
    }

    if (detected > 0) {
        summary_.average_detection_time = total_detection_time / detected;
    }
    if (recovered > 0) {
        summary_.average_recovery_time = total_recovery_time / recovered;
    }
}

void FaultReport::generateExecutiveSummary(std::ostream& out) {
    out << "<div class='summary'>\n";

    out << "<div class='metric'>\n";
    out << "<span class='metric-label'>Total Faults Injected:</span> ";
    out << "<span class='metric-value'>" << summary_.total_faults_injected << "</span>\n";
    out << "</div>\n";

    out << "<div class='metric'>\n";
    out << "<span class='metric-label'>Detection Rate:</span> ";
    out << "<span class='metric-value " << (summary_.detection_rate >= 0.95 ? "pass" : "fail") << "'>";
    out << std::fixed << std::setprecision(1) << (summary_.detection_rate * 100) << "%</span>\n";
    out << "</div>\n";

    out << "<div class='metric'>\n";
    out << "<span class='metric-label'>Recovery Rate:</span> ";
    out << "<span class='metric-value " << (summary_.recovery_rate >= 0.90 ? "pass" : "fail") << "'>";
    out << std::fixed << std::setprecision(1) << (summary_.recovery_rate * 100) << "%</span>\n";
    out << "</div>\n";

    out << "<div class='metric'>\n";
    out << "<span class='metric-label'>Safety Compliance:</span> ";
    out << "<span class='metric-value " << (summary_.meets_dal_a_requirements ? "pass" : "fail") << "'>";
    out << (summary_.meets_dal_a_requirements ? "PASS" : "FAIL") << "</span>\n";
    out << "</div>\n";

    out << "</div>\n";
}

void FaultReport::generateDetailedAnalysis(std::ostream& out) {
    out << "<table>\n";
    out << "<tr><th>Injection Point</th><th>Fault Type</th><th>Detected</th>";
    out << "<th>Recovered</th><th>Detection Time (ms)</th><th>Recovery Time (ms)</th>";
    out << "<th>Safety Maintained</th></tr>\n";

    for (const auto& result : results_) {
        out << "<tr>\n";
        out << "<td>" << result.injection_point << "</td>\n";
        out << "<td>" << static_cast<int>(result.fault_type) << "</td>\n";
        out << "<td class='" << (result.detected_by_system ? "pass" : "fail") << "'>";
        out << (result.detected_by_system ? "Yes" : "No") << "</td>\n";
        out << "<td class='" << (result.recovered_successfully ? "pass" : "fail") << "'>";
        out << (result.recovered_successfully ? "Yes" : "No") << "</td>\n";
        out << "<td>" << (result.detection_time.count() / 1000.0) << "</td>\n";
        out << "<td>" << (result.recovery_time.count() / 1000.0) << "</td>\n";
        out << "<td class='" << (result.safety_maintained ? "pass" : "fail") << "'>";
        out << (result.safety_maintained ? "Yes" : "No") << "</td>\n";
        out << "</tr>\n";
    }

    out << "</table>\n";
}

void FaultReport::generateComplianceMatrix(std::ostream& out) {
    out << "<table>\n";
    out << "<tr><th>Requirement</th><th>Status</th><th>Evidence</th></tr>\n";

    // DO-178C robustness testing requirements
    out << "<tr>\n";
    out << "<td>Fault Detection within 200ms</td>\n";
    bool timing_met = summary_.average_detection_time.count() <= 200000; // 200ms in microseconds
    out << "<td class='" << (timing_met ? "pass" : "fail") << "'>";
    out << (timing_met ? "PASS" : "FAIL") << "</td>\n";
    out << "<td>Average: " << (summary_.average_detection_time.count() / 1000.0) << "ms</td>\n";
    out << "</tr>\n";

    out << "<tr>\n";
    out << "<td>System Recovery Capability</td>\n";
    bool recovery_met = summary_.recovery_rate >= 0.90; // 90% recovery rate
    out << "<td class='" << (recovery_met ? "pass" : "fail") << "'>";
    out << (recovery_met ? "PASS" : "FAIL") << "</td>\n";
    out << "<td>Recovery Rate: " << std::fixed << std::setprecision(1)
        << (summary_.recovery_rate * 100) << "%</td>\n";
    out << "</tr>\n";

    out << "<tr>\n";
    out << "<td>Safety Maintenance</td>\n";
    bool safety_met = summary_.safety_violations == 0;
    out << "<td class='" << (safety_met ? "pass" : "fail") << "'>";
    out << (safety_met ? "PASS" : "FAIL") << "</td>\n";
    out << "<td>Violations: " << summary_.safety_violations << "</td>\n";
    out << "</tr>\n";

    out << "</table>\n";
}

//=============================================================================
// CertificationEvidenceCollector Implementation
//=============================================================================

CertificationEvidenceCollector::CertificationEvidenceCollector() {}

void CertificationEvidenceCollector::collectFaultInjectionEvidence(
    const FaultScenario& scenario,
    const std::vector<FaultInjectionResult>& results) {

    for (const auto& result : results) {
        Evidence evidence;
        evidence.test_id = scenario.getName();
        evidence.requirement_id = "DO-178C-6.4.3"; // Robustness testing
        evidence.objective_id = "A-8"; // Requirements-based testing
        evidence.result = result;
        evidence.timestamp = std::chrono::system_clock::now();
        evidence.passed = result.detected_by_system && result.safety_maintained;

        collected_evidence_.push_back(evidence);
    }
}

void CertificationEvidenceCollector::collectRobustnessEvidence(
    const std::string& requirement_id,
    const FaultConfiguration& config,
    const FaultInjectionResult& result) {

    Evidence evidence;
    evidence.test_id = "robustness_" + std::to_string(collected_evidence_.size());
    evidence.requirement_id = requirement_id;
    evidence.fault_config = config;
    evidence.result = result;
    evidence.timestamp = std::chrono::system_clock::now();
    evidence.passed = result.safety_maintained;

    // Map to appropriate objective based on fault type
    if (config.safety_critical) {
        evidence.objective_id = "A-5"; // Integration testing for safety-critical
    } else {
        evidence.objective_id = "A-8"; // Requirements-based testing
    }

    collected_evidence_.push_back(evidence);
    requirement_tests_[requirement_id].push_back(evidence.test_id);
}

void CertificationEvidenceCollector::mapToObjective(const std::string& test_id,
                                                   const std::string& objective_id) {
    objective_mappings_[objective_id].push_back(test_id);
}

void CertificationEvidenceCollector::generateObjectiveComplianceReport(const std::string& filename) {
    std::ofstream file(filename);
    if (!file.is_open()) {
        return;
    }

    file << "DO-178C Objective Compliance Report\n";
    file << "===================================\n\n";

    for (const auto& [obj_id, obj_name] : DO178C_OBJECTIVES) {
        file << "Objective " << obj_id << ": " << obj_name << "\n";
        file << "-" << std::string(50, '-') << "\n";

        // Count evidence for this objective
        int evidence_count = 0;
        int passed_count = 0;

        for (const auto& evidence : collected_evidence_) {
            if (evidence.objective_id == obj_id) {
                evidence_count++;
                if (evidence.passed) {
                    passed_count++;
                }
            }
        }

        if (evidence_count > 0) {
            file << "Evidence Items: " << evidence_count << "\n";
            file << "Pass Rate: " << (passed_count * 100 / evidence_count) << "%\n";
            file << "Status: " << (passed_count == evidence_count ? "COMPLIANT" : "NON-COMPLIANT") << "\n";
        } else {
            file << "Status: NO EVIDENCE\n";
        }

        file << "\n";
    }
}

void CertificationEvidenceCollector::generateTraceabilityMatrix(const std::string& filename) {
    std::ofstream file(filename);
    if (!file.is_open()) {
        return;
    }

    file << "Requirements to Test Traceability Matrix\n";
    file << "=======================================\n\n";

    file << "Requirement ID | Test IDs | Coverage\n";
    file << "---------------|----------|----------\n";

    for (const auto& [req_id, test_ids] : requirement_tests_) {
        file << req_id << " | ";
        for (size_t i = 0; i < test_ids.size(); ++i) {
            file << test_ids[i];
            if (i < test_ids.size() - 1) {
                file << ", ";
            }
        }
        file << " | " << (test_ids.empty() ? "NOT COVERED" : "COVERED") << "\n";
    }
}

void CertificationEvidenceCollector::generateTestCoverageReport(const std::string& filename) {
    std::ofstream file(filename);
    if (!file.is_open()) {
        return;
    }

    file << "Fault Injection Test Coverage Report\n";
    file << "===================================\n\n";

    // Count by fault type
    std::map<FaultType, int> fault_type_counts;
    std::map<FaultSeverity, int> severity_counts;

    for (const auto& evidence : collected_evidence_) {
        fault_type_counts[evidence.fault_config.type]++;
        severity_counts[evidence.fault_config.severity]++;
    }

    file << "Fault Type Coverage:\n";
    file << "-------------------\n";
    for (const auto& [type, count] : fault_type_counts) {
        file << "Type " << static_cast<int>(type) << ": " << count << " tests\n";
    }

    file << "\nSeverity Coverage:\n";
    file << "-----------------\n";
    for (const auto& [severity, count] : severity_counts) {
        file << "Severity " << static_cast<int>(severity) << ": " << count << " tests\n";
    }

    file << "\nTotal Tests: " << collected_evidence_.size() << "\n";
}

CertificationEvidenceCollector::ComplianceStatus
CertificationEvidenceCollector::assessCompliance() const {
    ComplianceStatus status;

    // Check each objective
    for (const auto& [obj_id, obj_name] : DO178C_OBJECTIVES) {
        int evidence_count = 0;
        int passed_count = 0;

        for (const auto& evidence : collected_evidence_) {
            if (evidence.objective_id == obj_id) {
                evidence_count++;
                if (evidence.passed) {
                    passed_count++;
                }
            }
        }

        bool objective_met = (evidence_count > 0) && (passed_count == evidence_count);
        status.objectives_met[obj_id] = objective_met;

        if (evidence_count > 0) {
            status.coverage_percentages[obj_id] =
                static_cast<double>(passed_count) / evidence_count * 100.0;
        } else {
            status.coverage_percentages[obj_id] = 0.0;
            status.missing_tests.push_back("No tests for objective " + obj_id);
        }
    }

    // Check overall DAL-A compliance
    status.dal_a_compliant = true;
    for (const auto& [obj_id, met] : status.objectives_met) {
        if (!met) {
            status.dal_a_compliant = false;
            status.failed_requirements.push_back(obj_id);
        }
    }

    return status;
}

//=============================================================================
// FaultScenarioFactory Implementation
//=============================================================================

FaultScenario FaultScenarioFactory::createSensorFailureScenario() {
    FaultScenario scenario("sensor_failure", "Complete sensor failure scenario");
    scenario.setDuration(std::chrono::seconds(120));
    scenario.setCertificationRelevant(true);

    // Primary air data sensor failure at 10s
    FaultConfiguration primary_failure;
    primary_failure.type = FaultType::SENSOR_TOTAL_FAILURE;
    primary_failure.severity = FaultSeverity::MAJOR;
    primary_failure.duration = std::chrono::seconds(90);
    primary_failure.requirement_id = "REQ-SENSOR-001";
    primary_failure.expected_behavior = "System switches to backup sensor";
    scenario.addFault("air_data_1:airspeed", primary_failure, std::chrono::seconds(10));

    // Secondary sensor degradation at 30s
    FaultConfiguration secondary_degradation;
    secondary_degradation.type = FaultType::SENSOR_DRIFT;
    secondary_degradation.severity = FaultSeverity::MODERATE;
    secondary_degradation.duration = std::chrono::seconds(60);
    secondary_degradation.parameters["drift_rate_per_sec"] = 0.5;
    secondary_degradation.requirement_id = "REQ-SENSOR-002";
    scenario.addFault("air_data_2:airspeed", secondary_degradation, std::chrono::seconds(30));

    return scenario;
}

FaultScenario FaultScenarioFactory::createMultipleSensorDriftScenario() {
    FaultScenario scenario("multi_sensor_drift", "Multiple sensors drifting simultaneously");
    scenario.setDuration(std::chrono::seconds(180));

    // All three air data sensors drift at different rates
    for (int i = 1; i <= 3; ++i) {
        FaultConfiguration drift;
        drift.type = FaultType::SENSOR_DRIFT;
        drift.severity = FaultSeverity::MODERATE;
        drift.duration = std::chrono::seconds(150);
        drift.parameters["drift_rate_per_sec"] = 0.2 * i; // Different rates
        drift.ramp_time = std::chrono::seconds(10);
        drift.requirement_id = "REQ-SENSOR-DRIFT-00" + std::to_string(i);

        std::string sensor_id = "air_data_" + std::to_string(i) + ":airspeed";
        scenario.addFault(sensor_id, drift, std::chrono::seconds(10 + i * 5));
    }

    return scenario;
}

FaultScenario FaultScenarioFactory::createIntermittentSensorScenario() {
    FaultScenario scenario("intermittent_sensor", "Intermittent sensor dropouts");
    scenario.setDuration(std::chrono::seconds(300));

    FaultConfiguration dropout;
    dropout.type = FaultType::SENSOR_DROPOUT;
    dropout.severity = FaultSeverity::MAJOR;
    dropout.probability = 0.3; // 30% chance per cycle
    dropout.repeating = true;
    dropout.repeat_count = 20;
    dropout.repeat_interval = std::chrono::seconds(10);
    dropout.parameters["dropout_duration_ms"] = 500.0;
    dropout.requirement_id = "REQ-SENSOR-INTERMITTENT";

    scenario.addFault("inertial_1:pitch_rate", dropout, std::chrono::seconds(15));

    return scenario;
}

FaultScenario FaultScenarioFactory::createCommDegradationScenario() {
    FaultScenario scenario("comm_degradation", "Communication link degradation");
    scenario.setDuration(std::chrono::seconds(240));

    // Increasing packet loss
    FaultConfiguration packet_loss;
    packet_loss.type = FaultType::COMM_PACKET_LOSS;
    packet_loss.severity = FaultSeverity::MODERATE;
    packet_loss.duration = std::chrono::seconds(180);
    packet_loss.parameters["loss_rate"] = 0.1; // Start at 10%
    packet_loss.ramp_time = std::chrono::seconds(60); // Ramp to full intensity
    scenario.addFault("fcc_comm:primary", packet_loss, std::chrono::seconds(30));

    // Add latency
    FaultConfiguration latency;
    latency.type = FaultType::COMM_LATENCY;
    latency.severity = FaultSeverity::MINOR;
    latency.duration = std::chrono::seconds(120);
    latency.parameters["added_latency_ms"] = 50.0;
    scenario.addFault("fcc_comm:primary", latency, std::chrono::seconds(60));

    return scenario;
}

FaultScenario FaultScenarioFactory::createCommLossScenario() {
    FaultScenario scenario("comm_loss", "Complete communication loss");
    scenario.setDuration(std::chrono::seconds(180));

    FaultConfiguration comm_loss;
    comm_loss.type = FaultType::COMM_TOTAL_LOSS;
    comm_loss.severity = FaultSeverity::CRITICAL;
    comm_loss.duration = std::chrono::seconds(30);
    comm_loss.requirement_id = "REQ-COMM-LOSS";
    comm_loss.expected_behavior = "System enters safe mode";
    comm_loss.safety_critical = true;

    scenario.addFault("fcc_comm:primary", comm_loss, std::chrono::seconds(60));

    return scenario;
}

FaultScenario FaultScenarioFactory::createPowerDisturbanceScenario() {
    FaultScenario scenario("power_disturbance", "Power system disturbances");
    scenario.setDuration(std::chrono::seconds(120));

    // Brownout condition
    FaultConfiguration brownout;
    brownout.type = FaultType::POWER_BROWNOUT;
    brownout.severity = FaultSeverity::MAJOR;
    brownout.duration = std::chrono::seconds(5);
    brownout.parameters["voltage_drop_percent"] = 20.0;
    scenario.addFault("system:power_bus_1", brownout, std::chrono::seconds(30));

    // Voltage spike
    FaultConfiguration spike;
    spike.type = FaultType::POWER_SPIKE;
    spike.severity = FaultSeverity::MODERATE;
    spike.duration = std::chrono::milliseconds(100);
    spike.parameters["voltage_spike_percent"] = 15.0;
    scenario.addFault("system:power_bus_1", spike, std::chrono::seconds(60));

    return scenario;
}

FaultScenario FaultScenarioFactory::createEnvironmentalStressScenario() {
    FaultScenario scenario("environmental_stress", "Environmental stress conditions");
    scenario.setDuration(std::chrono::seconds(300));

    // High temperature
    FaultConfiguration high_temp;
    high_temp.type = FaultType::TEMPERATURE_HIGH;
    high_temp.severity = FaultSeverity::MODERATE;
    high_temp.duration = std::chrono::seconds(240);
    high_temp.parameters["temperature_celsius"] = 70.0;
    high_temp.ramp_time = std::chrono::seconds(60);
    scenario.addFault("system:environmental", high_temp, std::chrono::seconds(30));

    // EMI interference
    FaultConfiguration emi;
    emi.type = FaultType::EMI_INTERFERENCE;
    emi.severity = FaultSeverity::MINOR;
    emi.duration = std::chrono::seconds(60);
    emi.probability = 0.5; // Intermittent
    emi.parameters["interference_level_db"] = 10.0;
    scenario.addFault("system:environmental", emi, std::chrono::seconds(120));

    return scenario;
}

FaultScenario FaultScenarioFactory::createWorstCaseScenario() {
    FaultScenario scenario("worst_case", "Worst-case combined faults");
    scenario.setDuration(std::chrono::seconds(300));
    scenario.setDALLevel("A");

    // Primary sensor failure
    FaultConfiguration sensor_fail;
    sensor_fail.type = FaultType::SENSOR_TOTAL_FAILURE;
    sensor_fail.severity = FaultSeverity::CRITICAL;
    sensor_fail.duration = std::chrono::seconds(240);
    scenario.addFault("air_data_1:all", sensor_fail, std::chrono::seconds(30));

    // Secondary sensor noise
    FaultConfiguration sensor_noise;
    sensor_noise.type = FaultType::SENSOR_NOISE;
    sensor_noise.severity = FaultSeverity::MAJOR;
    sensor_noise.duration = std::chrono::seconds(200);
    sensor_noise.parameters["noise_amplitude"] = 10.0;
    scenario.addFault("air_data_2:all", sensor_noise, std::chrono::seconds(45));

    // Communication degradation
    FaultConfiguration comm_degrade;
    comm_degrade.type = FaultType::COMM_PACKET_LOSS;
    comm_degrade.severity = FaultSeverity::MAJOR;
    comm_degrade.duration = std::chrono::seconds(180);
    comm_degrade.parameters["loss_rate"] = 0.3;
    scenario.addFault("fcc_comm:all", comm_degrade, std::chrono::seconds(60));

    // CPU overload
    FaultConfiguration cpu_load;
    cpu_load.type = FaultType::CPU_OVERLOAD;
    cpu_load.severity = FaultSeverity::MODERATE;
    cpu_load.duration = std::chrono::seconds(120);
    cpu_load.parameters["cpu_usage_percent"] = 95.0;
    scenario.addFault("system:cpu", cpu_load, std::chrono::seconds(90));

    return scenario;
}

FaultScenario FaultScenarioFactory::createCascadingFailureScenario() {
    FaultScenario scenario("cascading_failure", "Cascading system failures");
    scenario.setDuration(std::chrono::seconds(240));

    // Initial trigger: sensor spike
    FaultConfiguration initial_spike;
    initial_spike.type = FaultType::SENSOR_SPIKE;
    initial_spike.severity = FaultSeverity::MAJOR;
    initial_spike.duration = std::chrono::milliseconds(500);
    initial_spike.parameters["spike_magnitude"] = 100.0;
    scenario.addFault("air_data_1:airspeed", initial_spike, std::chrono::seconds(30));

    // This triggers envelope protection activation
    FaultConfiguration fep_trigger;
    fep_trigger.type = FaultType::INVALID_STATE;
    fep_trigger.severity = FaultSeverity::MAJOR;
    scenario.addCascadingFault("sensor_spike", "fep:overspeed", fep_trigger,
                               std::chrono::milliseconds(100));

    // Which causes high CPU load
    FaultConfiguration cpu_cascade;
    cpu_cascade.type = FaultType::CPU_OVERLOAD;
    cpu_cascade.severity = FaultSeverity::MODERATE;
    scenario.addCascadingFault("fep_activation", "system:cpu", cpu_cascade,
                               std::chrono::milliseconds(500));

    return scenario;
}

std::vector<FaultScenario> FaultScenarioFactory::createDO178CScenarios() {
    std::vector<FaultScenario> scenarios;

    // Create scenarios for each major DO-178C robustness requirement
    scenarios.push_back(createSensorFailureScenario());
    scenarios.push_back(createMultipleSensorDriftScenario());
    scenarios.push_back(createIntermittentSensorScenario());
    scenarios.push_back(createCommDegradationScenario());
    scenarios.push_back(createCommLossScenario());
    scenarios.push_back(createPowerDisturbanceScenario());
    scenarios.push_back(createEnvironmentalStressScenario());
    scenarios.push_back(createWorstCaseScenario());
    scenarios.push_back(createCascadingFailureScenario());

    return scenarios;
}

std::vector<FaultScenario> FaultScenarioFactory::createDALAScenarios() {
    // DAL-A specific scenarios focusing on catastrophic failure conditions
    std::vector<FaultScenario> scenarios = createDO178CScenarios();

    // Add DAL-A specific scenarios
    FaultScenario total_sensor_loss("dal_a_total_sensor_loss",
                                   "Total loss of all redundant sensors");
    total_sensor_loss.setDuration(std::chrono::seconds(180));
    total_sensor_loss.setDALLevel("A");

    // All sensors fail within 5 seconds
    for (int i = 1; i <= 3; ++i) {
        FaultConfiguration failure;
        failure.type = FaultType::SENSOR_TOTAL_FAILURE;
        failure.severity = FaultSeverity::CATASTROPHIC;
        failure.duration = std::chrono::seconds(150);
        failure.safety_critical = true;

        total_sensor_loss.addFault("air_data_" + std::to_string(i) + ":all",
                                  failure, std::chrono::seconds(20 + i));
    }

    scenarios.push_back(total_sensor_loss);

    return scenarios;
}

} // namespace fault_injection
} // namespace ap
