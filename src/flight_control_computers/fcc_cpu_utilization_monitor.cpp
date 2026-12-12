#include "fcc_cpu_utilization_monitor.h"
#include "logger.h"
#include "fcc_report_metadata.h"
#include "subsystem_errors.h"
#include <cmath>
#include <limits>
#include <fstream>
#include <iomanip>
#include <algorithm>
#include <numeric>

#if defined(__unix__) || defined(__APPLE__)
#include <sys/resource.h>
#endif

namespace ap {

FCCCpuUtilizationMonitor::FCCCpuUtilizationMonitor()
    : monitoring_active_(false),
      continuous_monitoring_(false),
      total_violations_(0),
      monitoring_start_time_(std::chrono::steady_clock::now()),
      current_utilization_(0.0),
      current_temperature_(0.0),
      current_memory_usage_(0.0),
      worst_case_utilization_(0.0) {
    
    // Initialize requirement tracking
    requirement_violations_["FCC-1.3-CPU"] = 0;
    
    // Initialize worst case sample
    worst_case_sample_.utilization_percent = 0.0;
    worst_case_sample_.meets_requirement = true;
}

FCCCpuUtilizationMonitor::~FCCCpuUtilizationMonitor() {
    if (monitoring_active_) {
        stopMonitoring();
    }
}

StatusCode FCCCpuUtilizationMonitor::initialize() {
    AP_REQUIREMENT_TRACE("FCC-1.3", "Initialize CPU utilization monitoring for 70% threshold");
    
    std::lock_guard<std::mutex> lock(samples_mutex_);
    samples_.clear();
    total_violations_ = 0;
    stats_valid_ = false;
    worst_case_utilization_ = 0.0;
    worst_case_sample_ = {};
    processor_utilization_meter_.reset();
    current_utilization_ = 0.0;
    
    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL,
        "FCC CPU Utilization Monitor initialized with " +
        std::to_string(MAX_CPU_UTILIZATION_PERCENT) + "% threshold");
    
    return StatusCode::OK;
}

StatusCode FCCCpuUtilizationMonitor::startMonitoring() {
    if (monitoring_active_) {
        return StatusCode::ERROR_ALREADY_EXISTS;
    }
    
    monitoring_active_ = true;
    monitor_thread_ = std::make_unique<std::thread>(&FCCCpuUtilizationMonitor::monitoringThread, this);
    
    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL, "CPU utilization monitoring started");
    
    return StatusCode::OK;
}

StatusCode FCCCpuUtilizationMonitor::stopMonitoring() {
    if (!monitoring_active_) {
        return StatusCode::ERROR_INVALID_STATE;
    }
    
    monitoring_active_ = false;
    
    if (monitor_thread_ && monitor_thread_->joinable()) {
        monitor_thread_->join();
    }
    
    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL, "CPU utilization monitoring stopped");
    
    return StatusCode::OK;
}

void FCCCpuUtilizationMonitor::monitoringThread() {
    while (monitoring_active_) {
        // Calculate current CPU utilization
        double utilization = calculateCpuUtilization();
        current_utilization_ = utilization;
        
        // Get temperature and memory usage
        current_temperature_ = getCpuTemperature();
        current_memory_usage_ = getMemoryUsage();
        
        // Sleep for sampling interval (100ms)
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
}

StatusCode FCCCpuUtilizationMonitor::recordSample(
    FlightPhase flight_phase,
    AutopilotMode autopilot_mode,
    bool protection_active,
    Milliseconds cycle_time) {
    
    CpuUtilizationSample sample{};
    sample.timestamp = std::chrono::steady_clock::now();
    sample.utilization_percent = calculateCpuUtilization();
    sample.flight_phase = flight_phase;
    sample.autopilot_mode = autopilot_mode;
    sample.protection_active = protection_active;
    sample.cycle_time = cycle_time;
    return recordMeasurement(sample);
}

StatusCode FCCCpuUtilizationMonitor::recordMeasurement(CpuUtilizationSample sample) {
    if (!std::isfinite(sample.utilization_percent) || sample.utilization_percent < 0.0 ||
        sample.utilization_percent > 100.0 || !std::isfinite(sample.cycle_time) ||
        sample.cycle_time < 0.0 || sample.timestamp == TimePoint{}) {
        return StatusCode::ERROR_DATA_INVALID;
    }
    sample.meets_requirement = sample.utilization_percent <= MAX_CPU_UTILIZATION_PERCENT;
    sample.cpu_temperature_celsius = getCpuTemperature();
    sample.memory_usage_percent = getMemoryUsage();
    current_utilization_ = sample.utilization_percent;
    if (!sample.meets_requirement && continuous_monitoring_) {
        logComplianceViolation("FCC-1.3-CPU", sample);
    }
    std::lock_guard<std::mutex> lock(samples_mutex_);
    if (!sample.meets_requirement) {
        ++total_violations_;
        ++requirement_violations_["FCC-1.3-CPU"];
    }
    if (samples_.empty() || sample.utilization_percent > worst_case_utilization_) {
        worst_case_utilization_ = sample.utilization_percent;
        worst_case_sample_ = sample;
    }
    samples_.push_back(sample);
    if (samples_.size() > ROLLING_WINDOW_SIZE) {
        samples_.pop_front();
    }
    stats_valid_ = false;
    return StatusCode::OK;
}

double FCCCpuUtilizationMonitor::calculateCpuUtilization() {
    const auto sample = processor_utilization_meter_.sample();
    return sample.has_value() ? sample->utilization_percent : current_utilization_.load();
}

size_t FCCCpuUtilizationMonitor::getCoreUtilizations(double* core_utils, size_t num_cores) {
    if (core_utils == nullptr || num_cores == 0) {
        return 0;
    }

    std::fill(core_utils, core_utils + num_cores, 0.0);
    return 0;
}

double FCCCpuUtilizationMonitor::getMemoryUsage() {
    return std::numeric_limits<double>::quiet_NaN();
}

double FCCCpuUtilizationMonitor::getCpuTemperature() {
    return std::numeric_limits<double>::quiet_NaN();
}

CpuUtilizationStatistics FCCCpuUtilizationMonitor::getStatistics() const {
    std::lock_guard<std::mutex> stats_lock(stats_mutex_);
    
    if (!stats_valid_) {
        calculateStatistics();
    }
    
    return cached_stats_;
}

void FCCCpuUtilizationMonitor::calculateStatistics() const {
    std::lock_guard<std::mutex> samples_lock(samples_mutex_);
    
    CpuUtilizationStatistics stats = {};
    
    if (samples_.empty()) {
        cached_stats_ = stats;
        stats_valid_ = true;
        return;
    }
    
    // Extract utilization values
    std::vector<double> utilizations;
    std::vector<double> memory_usages;
    std::vector<double> temperatures;
    size_t violations = 0;
    
    // Per-phase tracking
    std::map<FlightPhase, std::vector<double>> phase_utilizations;
    
    for (const auto& sample : samples_) {
        utilizations.push_back(sample.utilization_percent);
        if (std::isfinite(sample.memory_usage_percent)) memory_usages.push_back(sample.memory_usage_percent);
        if (std::isfinite(sample.cpu_temperature_celsius)) temperatures.push_back(sample.cpu_temperature_celsius);
        
        if (!sample.meets_requirement) {
            violations++;
        }
        
        phase_utilizations[sample.flight_phase].push_back(sample.utilization_percent);
    }
    
    // Calculate basic statistics
    stats.total_samples = utilizations.size();
    stats.violations = violations;
    stats.compliance_rate = 1.0 - (static_cast<double>(violations) / utilizations.size());
    
    // Sort for percentile calculations
    std::sort(utilizations.begin(), utilizations.end());
    
    stats.min_utilization = utilizations.front();
    stats.max_utilization = utilizations.back();
    stats.median_utilization = utilizations[utilizations.size() / 2];
    
    // Calculate mean
    double sum = std::accumulate(utilizations.begin(), utilizations.end(), 0.0);
    stats.mean_utilization = sum / utilizations.size();
    
    // Calculate standard deviation
    double variance = 0.0;
    for (const auto& util : utilizations) {
        variance += std::pow(util - stats.mean_utilization, 2);
    }
    stats.std_deviation = std::sqrt(variance / utilizations.size());
    
    // Calculate percentiles
    size_t p95_index = static_cast<size_t>(utilizations.size() * 0.95);
    size_t p99_index = static_cast<size_t>(utilizations.size() * 0.99);
    stats.p95_utilization = utilizations[p95_index];
    stats.p99_utilization = utilizations[p99_index];
    
    // Calculate per-phase statistics
    for (const auto& [phase, utils] : phase_utilizations) {
        if (!utils.empty()) {
            double phase_sum = std::accumulate(utils.begin(), utils.end(), 0.0);
            stats.mean_utilization_by_phase[phase] = phase_sum / utils.size();
            stats.max_utilization_by_phase[phase] = *std::max_element(utils.begin(), utils.end());
        }
    }
    
    stats.mean_memory_usage = stats.max_memory_usage = std::numeric_limits<double>::quiet_NaN();
    stats.mean_temperature = stats.max_temperature = std::numeric_limits<double>::quiet_NaN();
    if (!memory_usages.empty()) {
        double mem_sum = std::accumulate(memory_usages.begin(), memory_usages.end(), 0.0);
        stats.mean_memory_usage = mem_sum / memory_usages.size();
        stats.max_memory_usage = *std::max_element(memory_usages.begin(), memory_usages.end());
    }
    
    if (!temperatures.empty()) {
        double temp_sum = std::accumulate(temperatures.begin(), temperatures.end(), 0.0);
        stats.mean_temperature = temp_sum / temperatures.size();
        stats.max_temperature = *std::max_element(temperatures.begin(), temperatures.end());
    }
    
    // Calculate analysis period
    if (!samples_.empty()) {
        auto duration = samples_.back().timestamp - samples_.front().timestamp;
        stats.analysis_period = duration;
    }
    
    cached_stats_ = stats;
    stats_valid_ = true;
    last_stats_update_ = std::chrono::steady_clock::now();
}

bool FCCCpuUtilizationMonitor::validateCpuUtilization() const {
    auto stats = getStatistics();
    
    if (stats.total_samples < MIN_SAMPLES_FOR_VALIDATION) {
        AP_LOG_WARNING(Subsystem::FLIGHT_CONTROL,
            "Insufficient samples for CPU utilization validation: " +
            std::to_string(stats.total_samples) + " < " +
            std::to_string(MIN_SAMPLES_FOR_VALIDATION));
        return false;
    }
    
    bool compliant = stats.max_utilization <= MAX_CPU_UTILIZATION_PERCENT && total_violations_ == 0;
    
    if (!compliant) {
        AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL,
            "CPU utilization validation FAILED: Compliance rate " +
            std::to_string(stats.compliance_rate * 100) + "% < " +
            std::to_string(MIN_COMPLIANCE_RATE * 100) + "% required");
    } else {
        AP_LOG_INFO(Subsystem::FLIGHT_CONTROL,
            "CPU utilization validation PASSED: Compliance rate " +
            std::to_string(stats.compliance_rate * 100) + "%");
    }
    
    return compliant;
}

std::vector<CpuUtilizationSample> FCCCpuUtilizationMonitor::getRecentViolations(size_t count) const {
    std::lock_guard<std::mutex> lock(samples_mutex_);
    std::vector<CpuUtilizationSample> violations;
    
    // Iterate in reverse to get most recent first
    for (auto it = samples_.rbegin(); 
         it != samples_.rend() && violations.size() < count; 
         ++it) {
        if (!it->meets_requirement) {
            violations.push_back(*it);
        }
    }
    
    return violations;
}

bool FCCCpuUtilizationMonitor::generateCertificationReport(const std::string& filename) const {
    std::ofstream report(filename);
    if (!report.is_open()) {
        AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL,
            "Failed to create certification report: " + filename);
        return false;
    }
    
    auto stats = getStatistics();
    if (stats.total_samples == 0) {
        return fcc_report::writeUnavailable(report, "CPU utilization");
    }
    auto evidence = generateCertificationEvidence();
    
    const auto worst = getWorstCaseUtilization();
    report << "=============================================================\n";
    report << "FCC CPU UTILIZATION CERTIFICATION REPORT\n";
    report << "DO-178C DAL A Compliance Evidence\n";
    report << "=============================================================\n\n";
    
    report << "Report Generated: " << fcc_report::generatedAt() << "\n";
    report << "Analysis Period: " <<
        std::chrono::duration_cast<std::chrono::hours>(stats.analysis_period).count()
        << " hours\n";
    report << "Total Samples: " << stats.total_samples << "\n\n";
    
    report << "REQUIREMENTS COMPLIANCE\n";
    report << "=======================\n";
    report << "FCC-1.3: CPU utilization shall not exceed 70% of available\n";
    report << "         processing power at peak demand\n\n";
    
    report << "CPU UTILIZATION ANALYSIS\n";
    report << "========================\n";
    report << std::fixed << std::setprecision(2);
    report << "Min Utilization: " << stats.min_utilization << "%\n";
    report << "Max Utilization: " << stats.max_utilization << "%\n";
    report << "Mean Utilization: " << stats.mean_utilization << "%\n";
    report << "Median Utilization: " << stats.median_utilization << "%\n";
    report << "Std Deviation: " << stats.std_deviation << "%\n";
    report << "95th Percentile: " << stats.p95_utilization << "%\n";
    report << "99th Percentile: " << stats.p99_utilization << "%\n";
    report << "Compliance Rate: " << stats.compliance_rate * 100 << "%\n";
    report << "Total Violations: " << stats.violations << "\n";
    report << "Requirement Status: " <<
        (validateCpuUtilization() ? "PASS" : "FAIL") << "\n\n";
    
    report << "PER-PHASE UTILIZATION\n";
    report << "=====================\n";
    for (const auto& [phase, util] : stats.mean_utilization_by_phase) {
        report << "Phase " << static_cast<int>(phase) << ":\n";
        report << "  Mean: " << util << "%\n";
        report << "  Max: " << stats.max_utilization_by_phase.at(phase) << "%\n";
    }
    
    report << "\nRESOURCE UTILIZATION\n";
    report << "====================\n";
    if (std::isfinite(stats.max_memory_usage)) {
        report << "Maximum memory usage " << stats.max_memory_usage << "%\n";
    }
    if (std::isfinite(stats.max_temperature)) {
        report << "Maximum temperature " << stats.max_temperature << " C\n";
    }

    report << "\nWORST CASE ANALYSIS\n";
    report << "===================\n";
    report << "Worst Case Utilization: " << worst.utilization_percent << "%\n";
    report << "Flight Phase: " << static_cast<int>(worst.flight_phase) << "\n";
    report << "Protection Active: " << (worst.protection_active ? "Yes" : "No") << "\n";
    if (worst.active_threads) report << "Active threads " << worst.active_threads << "\n";
    report << "Cycle Time: " << worst.cycle_time << " ms\n";
    
    report << "\nCERTIFICATION EVIDENCE\n";
    report << "======================\n";
    fcc_report::writeMetadata(report, evidence);
    
    report << "RECENT VIOLATIONS\n";
    report << "=================\n";
    auto violations = getRecentViolations(10);
    for (const auto& violation : violations) {
        report << "Utilization: " << violation.utilization_percent << "% at "
               << "Phase " << static_cast<int>(violation.flight_phase) << "\n";
    }
    
    report << "\n=============================================================\n";
    report << "End of Report\n";
    report << "=============================================================\n";
    
    report.close();
    if (!report) return false;
    
    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL,
        "Certification report generated: " + filename);
    
    return true;
}

std::map<std::string, bool> FCCCpuUtilizationMonitor::getComplianceStatus() const {
    std::map<std::string, bool> status;
    
    auto stats = getStatistics();
    status["FCC-1.3-CPU"] = stats.total_samples >= MIN_SAMPLES_FOR_VALIDATION && total_violations_ == 0;
    status["FCC-1.3-CPU-P99"] = stats.total_samples >= MIN_SAMPLES_FOR_VALIDATION &&
        stats.p99_utilization <= MAX_CPU_UTILIZATION_PERCENT;
    if (stats.total_samples > 0 && std::isfinite(stats.max_temperature)) {
        status["FCC-1.3-THERMAL"] = stats.max_temperature <= MAX_TEMPERATURE_CELSIUS;
    }
    
    return status;
}

void FCCCpuUtilizationMonitor::clearSamples() {
    std::lock_guard<std::mutex> lock(samples_mutex_);
    samples_.clear();
    stats_valid_ = false;
    total_violations_ = 0;
    worst_case_utilization_ = 0.0;
    worst_case_sample_ = {};
    requirement_violations_.clear();
}

size_t FCCCpuUtilizationMonitor::getSampleCount() const {
    std::lock_guard<std::mutex> lock(samples_mutex_);
    return samples_.size();
}

double FCCCpuUtilizationMonitor::getPeakSince(TimePoint start) const {
    std::lock_guard<std::mutex> lock(samples_mutex_);
    double peak = 0.0;
    for (const auto& sample : samples_) {
        if (sample.timestamp >= start) {
            peak = std::max(peak, sample.utilization_percent);
        }
    }
    return peak;
}

double FCCCpuUtilizationMonitor::getCurrentUtilization() const {
    return current_utilization_;
}

std::vector<ThreadUtilization> FCCCpuUtilizationMonitor::getThreadUtilization() const {
    return getThreadInfo();
}

void FCCCpuUtilizationMonitor::setContinuousMonitoring(bool enabled) {
    continuous_monitoring_ = enabled;
    
    if (enabled) {
        AP_LOG_INFO(Subsystem::FLIGHT_CONTROL,
            "Continuous CPU utilization monitoring enabled");
    }
}

CpuUtilizationSample FCCCpuUtilizationMonitor::getWorstCaseUtilization() const {
    std::lock_guard<std::mutex> lock(samples_mutex_);
    return worst_case_sample_;
}

StatusCode FCCCpuUtilizationMonitor::setCpuAffinity(uint32_t core_mask) {
    return core_mask == 0U ? StatusCode::ERROR_INVALID_PARAMETER : StatusCode::ERROR_NOT_SUPPORTED;
}

void FCCCpuUtilizationMonitor::logComplianceViolation(
    const std::string& requirement_id,
    const CpuUtilizationSample& sample) {
    
    AP_LOG_WARNING(Subsystem::FLIGHT_CONTROL,
        "CPU utilization violation [" + requirement_id + "]: " +
        std::to_string(sample.utilization_percent) + "% > " +
        std::to_string(MAX_CPU_UTILIZATION_PERCENT) + "% requirement");
}

certification::CertificationEvidence FCCCpuUtilizationMonitor::generateCertificationEvidence() const {
    return fcc_report::metadata("PR-FCC-05",
        "FCC CPU Utilization Monitoring (70% threshold)");
}

bool FCCCpuUtilizationMonitor::checkThermalConstraints(double temperature) const {
    return temperature <= MAX_TEMPERATURE_CELSIUS;
}

void FCCCpuUtilizationMonitor::applyCpuFrequencyScaling(double utilization) {
    // This would implement dynamic frequency scaling to reduce CPU load
    // Platform-specific implementation required
    
    if (utilization > MAX_CPU_UTILIZATION_PERCENT) {
        AP_LOG_INFO(Subsystem::FLIGHT_CONTROL,
            "Applying CPU frequency scaling due to high utilization: " +
            std::to_string(utilization) + "%");
    }
}

std::vector<ThreadUtilization> FCCCpuUtilizationMonitor::getThreadInfo() const {
    // The process meter does not expose individual thread counters.
    return {};
}

} // namespace ap
