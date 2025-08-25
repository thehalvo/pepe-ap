#include "worst_case_execution_validator.h"
#include "logger.h"
#include "subsystem_errors.h"
#include "performance_metrics.h"
#include <algorithm>
#include <chrono>
#include <sstream>
#include <iomanip>
#include <numeric>
#include <cmath>

namespace ap {

WorstCaseExecutionValidator::WorstCaseExecutionValidator()
    : validation_enabled_(true),
      sample_count_(0),
      violations_detected_(0) {
    
    // Initialize DO-178C timing requirements
    requirements_.max_cycle_time_ms = 20.0;
    requirements_.max_sensor_to_actuator_ms = 40.0;
    requirements_.max_fault_detection_ms = 100.0;
    requirements_.max_channel_switch_ms = 100.0;
    requirements_.max_cpu_utilization = 70.0;
    requirements_.max_jitter_percentage = 5.0;
    
    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL,
                "Worst-Case Execution Time Validator initialized with DO-178C requirements");
}

StatusCode WorstCaseExecutionValidator::initialize() {
    AP_REQUIREMENT_TRACE("FCC-2.1", "Initialize worst-case execution time validation");
    
    std::lock_guard<std::mutex> lock(mutex_);
    
    // Clear all measurement data
    cycle_measurements_.clear();
    latency_measurements_.clear();
    fault_detection_measurements_.clear();
    channel_switch_measurements_.clear();
    cpu_measurements_.clear();
    jitter_measurements_.clear();
    
    // Reset statistics
    sample_count_ = 0;
    violations_detected_ = 0;
    
    // Reset worst-case tracking
    worst_case_metrics_ = WorstCaseMetrics();
    
    validation_enabled_ = true;
    
    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL,
                "WCET Validator initialized and ready for measurements");
    return StatusCode::OK;
}

void WorstCaseExecutionValidator::recordCycleTime(
    Milliseconds cycle_time,
    FlightPhase flight_phase,
    AutopilotMode mode) {
    
    if (!validation_enabled_) return;
    
    std::lock_guard<std::mutex> lock(mutex_);
    
    // Create measurement record
    TimingMeasurement measurement;
    measurement.timestamp = std::chrono::steady_clock::now();
    measurement.value = cycle_time;
    measurement.flight_phase = flight_phase;
    measurement.autopilot_mode = mode;
    measurement.meets_requirement = (cycle_time <= requirements_.max_cycle_time_ms);
    
    // Add to measurements
    cycle_measurements_.push_back(measurement);
    if (cycle_measurements_.size() > MAX_MEASUREMENTS) {
        cycle_measurements_.erase(cycle_measurements_.begin());
    }
    
    // Update worst-case tracking
    if (cycle_time > worst_case_metrics_.cycle_time_ms) {
        worst_case_metrics_.cycle_time_ms = cycle_time;
        worst_case_metrics_.cycle_time_phase = flight_phase;
        worst_case_metrics_.cycle_time_mode = mode;
        worst_case_metrics_.cycle_time_timestamp = measurement.timestamp;
    }
    
    // Check for violation
    if (!measurement.meets_requirement) {
        violations_detected_++;
        AP_LOG_WARNING(Subsystem::FLIGHT_CONTROL,
                      "WCET violation: Cycle time %.2fms exceeds requirement %.2fms",
                      cycle_time, requirements_.max_cycle_time_ms);
    }
    
    sample_count_++;
}

void WorstCaseExecutionValidator::recordSensorToActuatorLatency(
    Milliseconds latency,
    FlightPhase flight_phase) {
    
    if (!validation_enabled_) return;
    
    std::lock_guard<std::mutex> lock(mutex_);
    
    TimingMeasurement measurement;
    measurement.timestamp = std::chrono::steady_clock::now();
    measurement.value = latency;
    measurement.flight_phase = flight_phase;
    measurement.meets_requirement = (latency <= requirements_.max_sensor_to_actuator_ms);
    
    latency_measurements_.push_back(measurement);
    if (latency_measurements_.size() > MAX_MEASUREMENTS) {
        latency_measurements_.erase(latency_measurements_.begin());
    }
    
    if (latency > worst_case_metrics_.sensor_to_actuator_ms) {
        worst_case_metrics_.sensor_to_actuator_ms = latency;
        worst_case_metrics_.latency_phase = flight_phase;
        worst_case_metrics_.latency_timestamp = measurement.timestamp;
    }
    
    if (!measurement.meets_requirement) {
        violations_detected_++;
        AP_LOG_WARNING(Subsystem::FLIGHT_CONTROL,
                      "WCET violation: Latency %.2fms exceeds requirement %.2fms",
                      latency, requirements_.max_sensor_to_actuator_ms);
    }
}

void WorstCaseExecutionValidator::recordFaultDetectionTime(
    Milliseconds detection_time,
    FaultSeverity severity) {
    
    if (!validation_enabled_) return;
    
    std::lock_guard<std::mutex> lock(mutex_);
    
    FaultDetectionMeasurement measurement;
    measurement.timestamp = std::chrono::steady_clock::now();
    measurement.detection_time = detection_time;
    measurement.severity = severity;
    measurement.meets_requirement = (detection_time <= requirements_.max_fault_detection_ms);
    
    fault_detection_measurements_.push_back(measurement);
    if (fault_detection_measurements_.size() > MAX_MEASUREMENTS) {
        fault_detection_measurements_.erase(fault_detection_measurements_.begin());
    }
    
    if (detection_time > worst_case_metrics_.fault_detection_ms) {
        worst_case_metrics_.fault_detection_ms = detection_time;
        worst_case_metrics_.fault_severity = severity;
        worst_case_metrics_.fault_detection_timestamp = measurement.timestamp;
    }
    
    if (!measurement.meets_requirement) {
        violations_detected_++;
        AP_LOG_WARNING(Subsystem::FLIGHT_CONTROL,
                      "WCET violation: Fault detection %.2fms exceeds requirement %.2fms",
                      detection_time, requirements_.max_fault_detection_ms);
    }
}

void WorstCaseExecutionValidator::recordChannelSwitchTime(
    Milliseconds switch_time,
    SwitchUrgency urgency) {
    
    if (!validation_enabled_) return;
    
    std::lock_guard<std::mutex> lock(mutex_);
    
    ChannelSwitchMeasurement measurement;
    measurement.timestamp = std::chrono::steady_clock::now();
    measurement.switch_time = switch_time;
    measurement.urgency = urgency;
    measurement.meets_requirement = (switch_time <= requirements_.max_channel_switch_ms);
    
    channel_switch_measurements_.push_back(measurement);
    if (channel_switch_measurements_.size() > MAX_MEASUREMENTS) {
        channel_switch_measurements_.erase(channel_switch_measurements_.begin());
    }
    
    if (switch_time > worst_case_metrics_.channel_switch_ms) {
        worst_case_metrics_.channel_switch_ms = switch_time;
        worst_case_metrics_.switch_urgency = urgency;
        worst_case_metrics_.channel_switch_timestamp = measurement.timestamp;
    }
    
    if (!measurement.meets_requirement) {
        violations_detected_++;
        AP_LOG_WARNING(Subsystem::FLIGHT_CONTROL,
                      "WCET violation: Channel switch %.2fms exceeds requirement %.2fms",
                      switch_time, requirements_.max_channel_switch_ms);
    }
}

void WorstCaseExecutionValidator::recordCpuUtilization(
    double cpu_percentage,
    FlightPhase flight_phase) {
    
    if (!validation_enabled_) return;
    
    std::lock_guard<std::mutex> lock(mutex_);
    
    CpuMeasurement measurement;
    measurement.timestamp = std::chrono::steady_clock::now();
    measurement.cpu_percentage = cpu_percentage;
    measurement.flight_phase = flight_phase;
    measurement.meets_requirement = (cpu_percentage <= requirements_.max_cpu_utilization);
    
    cpu_measurements_.push_back(measurement);
    if (cpu_measurements_.size() > MAX_MEASUREMENTS) {
        cpu_measurements_.erase(cpu_measurements_.begin());
    }
    
    if (cpu_percentage > worst_case_metrics_.cpu_utilization) {
        worst_case_metrics_.cpu_utilization = cpu_percentage;
        worst_case_metrics_.cpu_phase = flight_phase;
        worst_case_metrics_.cpu_timestamp = measurement.timestamp;
    }
    
    if (!measurement.meets_requirement) {
        violations_detected_++;
        AP_LOG_WARNING(Subsystem::FLIGHT_CONTROL,
                      "WCET violation: CPU utilization %.1f%% exceeds requirement %.1f%%",
                      cpu_percentage, requirements_.max_cpu_utilization);
    }
}

void WorstCaseExecutionValidator::recordJitter(
    double jitter_percentage,
    const std::string& loop_name) {
    
    if (!validation_enabled_) return;
    
    std::lock_guard<std::mutex> lock(mutex_);
    
    JitterMeasurement measurement;
    measurement.timestamp = std::chrono::steady_clock::now();
    measurement.jitter_percentage = jitter_percentage;
    measurement.loop_name = loop_name;
    measurement.meets_requirement = (jitter_percentage <= requirements_.max_jitter_percentage);
    
    jitter_measurements_.push_back(measurement);
    if (jitter_measurements_.size() > MAX_MEASUREMENTS) {
        jitter_measurements_.erase(jitter_measurements_.begin());
    }
    
    if (jitter_percentage > worst_case_metrics_.jitter_percentage) {
        worst_case_metrics_.jitter_percentage = jitter_percentage;
        worst_case_metrics_.jitter_loop_name = loop_name;
        worst_case_metrics_.jitter_timestamp = measurement.timestamp;
    }
    
    if (!measurement.meets_requirement) {
        violations_detected_++;
        AP_LOG_WARNING(Subsystem::FLIGHT_CONTROL,
                      "WCET violation: Jitter %.1f%% exceeds requirement %.1f%% in %s",
                      jitter_percentage, requirements_.max_jitter_percentage, loop_name.c_str());
    }
}

WorstCaseMetrics WorstCaseExecutionValidator::getWorstCaseMetrics() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return worst_case_metrics_;
}

WCETStatistics WorstCaseExecutionValidator::getStatistics() const {
    std::lock_guard<std::mutex> lock(mutex_);
    
    WCETStatistics stats;
    stats.total_samples = sample_count_;
    stats.total_violations = violations_detected_;
    
    // Calculate cycle time statistics
    if (!cycle_measurements_.empty()) {
        stats.cycle_time_violations = std::count_if(
            cycle_measurements_.begin(), cycle_measurements_.end(),
            [](const auto& m) { return !m.meets_requirement; });
        
        std::vector<double> values;
        for (const auto& m : cycle_measurements_) {
            values.push_back(m.value);
        }
        stats.avg_cycle_time = calculateAverage(values);
        stats.cycle_time_95th_percentile = calculatePercentile(values, 95.0);
        stats.cycle_time_99th_percentile = calculatePercentile(values, 99.0);
    }
    
    // Calculate latency statistics
    if (!latency_measurements_.empty()) {
        stats.latency_violations = std::count_if(
            latency_measurements_.begin(), latency_measurements_.end(),
            [](const auto& m) { return !m.meets_requirement; });
        
        std::vector<double> values;
        for (const auto& m : latency_measurements_) {
            values.push_back(m.value);
        }
        stats.avg_latency = calculateAverage(values);
        stats.latency_95th_percentile = calculatePercentile(values, 95.0);
        stats.latency_99th_percentile = calculatePercentile(values, 99.0);
    }
    
    // Calculate fault detection statistics
    if (!fault_detection_measurements_.empty()) {
        stats.fault_detection_violations = std::count_if(
            fault_detection_measurements_.begin(), fault_detection_measurements_.end(),
            [](const auto& m) { return !m.meets_requirement; });
    }
    
    // Calculate channel switch statistics
    if (!channel_switch_measurements_.empty()) {
        stats.channel_switch_violations = std::count_if(
            channel_switch_measurements_.begin(), channel_switch_measurements_.end(),
            [](const auto& m) { return !m.meets_requirement; });
    }
    
    // Calculate CPU statistics
    if (!cpu_measurements_.empty()) {
        stats.cpu_violations = std::count_if(
            cpu_measurements_.begin(), cpu_measurements_.end(),
            [](const auto& m) { return !m.meets_requirement; });
    }
    
    // Calculate jitter statistics
    if (!jitter_measurements_.empty()) {
        stats.jitter_violations = std::count_if(
            jitter_measurements_.begin(), jitter_measurements_.end(),
            [](const auto& m) { return !m.meets_requirement; });
    }
    
    return stats;
}

WCETAnalysis WorstCaseExecutionValidator::performAnalysis() const {
    std::lock_guard<std::mutex> lock(mutex_);
    
    WCETAnalysis analysis;
    analysis.timestamp = std::chrono::system_clock::now();
    analysis.worst_case_metrics = worst_case_metrics_;
    analysis.statistics = getStatistics();
    analysis.all_requirements_met = (violations_detected_ == 0);
    
    // Analyze cycle time trends
    if (!cycle_measurements_.empty()) {
        analysis.cycle_time_trend = analyzeTrend(cycle_measurements_);
        
        // Find conditions for worst cycle times
        std::unordered_map<FlightPhase, std::vector<double>> phase_times;
        std::unordered_map<AutopilotMode, std::vector<double>> mode_times;
        
        for (const auto& m : cycle_measurements_) {
            phase_times[m.flight_phase].push_back(m.value);
            mode_times[m.autopilot_mode].push_back(m.value);
        }
        
        // Identify worst phases
        for (const auto& [phase, times] : phase_times) {
            double avg = calculateAverage(times);
            if (avg > analysis.cycle_time_trend) {
                analysis.critical_flight_phases.push_back(phase);
            }
        }
        
        // Identify worst modes
        for (const auto& [mode, times] : mode_times) {
            double avg = calculateAverage(times);
            if (avg > analysis.cycle_time_trend) {
                analysis.critical_autopilot_modes.push_back(mode);
            }
        }
    }
    
    // Generate recommendations
    analysis.recommendations = generateRecommendations(analysis);
    
    return analysis;
}

std::string WorstCaseExecutionValidator::generateReport() const {
    auto analysis = performAnalysis();
    
    std::stringstream report;
    report << "=== Worst-Case Execution Time Validation Report ===\n";
    report << "Generated: " << formatTimestamp(analysis.timestamp) << "\n";
    report << "Total Samples: " << analysis.statistics.total_samples << "\n";
    report << "Total Violations: " << analysis.statistics.total_violations << "\n";
    report << "Requirements Met: " << (analysis.all_requirements_met ? "YES" : "NO") << "\n\n";
    
    report << "--- DO-178C Timing Requirements ---\n";
    report << "Max Cycle Time: " << requirements_.max_cycle_time_ms << " ms\n";
    report << "Max Sensor-to-Actuator: " << requirements_.max_sensor_to_actuator_ms << " ms\n";
    report << "Max Fault Detection: " << requirements_.max_fault_detection_ms << " ms\n";
    report << "Max Channel Switch: " << requirements_.max_channel_switch_ms << " ms\n";
    report << "Max CPU Utilization: " << requirements_.max_cpu_utilization << "%\n";
    report << "Max Jitter: " << requirements_.max_jitter_percentage << "%\n\n";
    
    report << "--- Worst-Case Measurements ---\n";
    const auto& wcm = analysis.worst_case_metrics;
    
    report << std::fixed << std::setprecision(2);
    report << "Cycle Time: " << wcm.cycle_time_ms << " ms";
    if (wcm.cycle_time_ms > requirements_.max_cycle_time_ms) {
        report << " [VIOLATION]";
    }
    report << "\n  Phase: " << flightPhaseToString(wcm.cycle_time_phase);
    report << ", Mode: " << autopilotModeToString(wcm.cycle_time_mode);
    report << "\n  Time: " << formatTimestamp(wcm.cycle_time_timestamp) << "\n\n";
    
    report << "Sensor-to-Actuator Latency: " << wcm.sensor_to_actuator_ms << " ms";
    if (wcm.sensor_to_actuator_ms > requirements_.max_sensor_to_actuator_ms) {
        report << " [VIOLATION]";
    }
    report << "\n  Phase: " << flightPhaseToString(wcm.latency_phase);
    report << "\n  Time: " << formatTimestamp(wcm.latency_timestamp) << "\n\n";
    
    report << "Fault Detection: " << wcm.fault_detection_ms << " ms";
    if (wcm.fault_detection_ms > requirements_.max_fault_detection_ms) {
        report << " [VIOLATION]";
    }
    report << "\n  Severity: " << faultSeverityToString(wcm.fault_severity);
    report << "\n  Time: " << formatTimestamp(wcm.fault_detection_timestamp) << "\n\n";
    
    report << "Channel Switch: " << wcm.channel_switch_ms << " ms";
    if (wcm.channel_switch_ms > requirements_.max_channel_switch_ms) {
        report << " [VIOLATION]";
    }
    report << "\n  Urgency: " << switchUrgencyToString(wcm.switch_urgency);
    report << "\n  Time: " << formatTimestamp(wcm.channel_switch_timestamp) << "\n\n";
    
    report << "CPU Utilization: " << wcm.cpu_utilization << "%";
    if (wcm.cpu_utilization > requirements_.max_cpu_utilization) {
        report << " [VIOLATION]";
    }
    report << "\n  Phase: " << flightPhaseToString(wcm.cpu_phase);
    report << "\n  Time: " << formatTimestamp(wcm.cpu_timestamp) << "\n\n";
    
    report << "Jitter: " << wcm.jitter_percentage << "%";
    if (wcm.jitter_percentage > requirements_.max_jitter_percentage) {
        report << " [VIOLATION]";
    }
    report << "\n  Loop: " << wcm.jitter_loop_name;
    report << "\n  Time: " << formatTimestamp(wcm.jitter_timestamp) << "\n\n";
    
    report << "--- Statistical Analysis ---\n";
    const auto& stats = analysis.statistics;
    report << "Cycle Time:\n";
    report << "  Average: " << stats.avg_cycle_time << " ms\n";
    report << "  95th percentile: " << stats.cycle_time_95th_percentile << " ms\n";
    report << "  99th percentile: " << stats.cycle_time_99th_percentile << " ms\n";
    report << "  Violations: " << stats.cycle_time_violations << "\n\n";
    
    report << "Latency:\n";
    report << "  Average: " << stats.avg_latency << " ms\n";
    report << "  95th percentile: " << stats.latency_95th_percentile << " ms\n";
    report << "  99th percentile: " << stats.latency_99th_percentile << " ms\n";
    report << "  Violations: " << stats.latency_violations << "\n\n";
    
    report << "Fault Detection Violations: " << stats.fault_detection_violations << "\n";
    report << "Channel Switch Violations: " << stats.channel_switch_violations << "\n";
    report << "CPU Violations: " << stats.cpu_violations << "\n";
    report << "Jitter Violations: " << stats.jitter_violations << "\n\n";
    
    report << "--- Critical Conditions ---\n";
    if (!analysis.critical_flight_phases.empty()) {
        report << "Flight Phases with Elevated Timing:\n";
        for (auto phase : analysis.critical_flight_phases) {
            report << "  - " << flightPhaseToString(phase) << "\n";
        }
    }
    
    if (!analysis.critical_autopilot_modes.empty()) {
        report << "Autopilot Modes with Elevated Timing:\n";
        for (auto mode : analysis.critical_autopilot_modes) {
            report << "  - " << autopilotModeToString(mode) << "\n";
        }
    }
    
    report << "\n--- Recommendations ---\n";
    for (const auto& rec : analysis.recommendations) {
        report << "- " << rec << "\n";
    }
    
    report << "\n=== End of Report ===\n";
    
    return report.str();
}

double WorstCaseExecutionValidator::calculateAverage(const std::vector<double>& values) const {
    if (values.empty()) return 0.0;
    
    double sum = std::accumulate(values.begin(), values.end(), 0.0);
    return sum / values.size();
}

double WorstCaseExecutionValidator::calculatePercentile(
    const std::vector<double>& values, 
    double percentile) const {
    
    if (values.empty()) return 0.0;
    
    std::vector<double> sorted = values;
    std::sort(sorted.begin(), sorted.end());
    
    size_t index = static_cast<size_t>((percentile / 100.0) * (sorted.size() - 1));
    return sorted[index];
}

double WorstCaseExecutionValidator::analyzeTrend(
    const std::vector<TimingMeasurement>& measurements) const {
    
    if (measurements.size() < 2) return 0.0;
    
    // Simple linear regression to detect trend
    double sum_x = 0.0, sum_y = 0.0, sum_xy = 0.0, sum_x2 = 0.0;
    size_t n = measurements.size();
    
    for (size_t i = 0; i < n; i++) {
        double x = static_cast<double>(i);
        double y = measurements[i].value;
        
        sum_x += x;
        sum_y += y;
        sum_xy += x * y;
        sum_x2 += x * x;
    }
    
    double slope = (n * sum_xy - sum_x * sum_y) / (n * sum_x2 - sum_x * sum_x);
    return slope;  // Positive slope indicates increasing trend
}

std::vector<std::string> WorstCaseExecutionValidator::generateRecommendations(
    const WCETAnalysis& analysis) const {
    
    std::vector<std::string> recommendations;
    
    // Check cycle time violations
    if (analysis.worst_case_metrics.cycle_time_ms > requirements_.max_cycle_time_ms) {
        recommendations.push_back(
            "Optimize control law computations to reduce cycle time below " +
            std::to_string(requirements_.max_cycle_time_ms) + "ms");
    }
    
    // Check latency violations
    if (analysis.worst_case_metrics.sensor_to_actuator_ms > requirements_.max_sensor_to_actuator_ms) {
        recommendations.push_back(
            "Reduce sensor processing and command generation latency to meet " +
            std::to_string(requirements_.max_sensor_to_actuator_ms) + "ms requirement");
    }
    
    // Check CPU utilization
    if (analysis.worst_case_metrics.cpu_utilization > requirements_.max_cpu_utilization) {
        recommendations.push_back(
            "Optimize algorithms or upgrade hardware to reduce CPU utilization below " +
            std::to_string(requirements_.max_cpu_utilization) + "%");
    }
    
    // Check jitter
    if (analysis.worst_case_metrics.jitter_percentage > requirements_.max_jitter_percentage) {
        recommendations.push_back(
            "Investigate and eliminate sources of timing jitter in " +
            analysis.worst_case_metrics.jitter_loop_name);
    }
    
    // Check for critical phases
    if (!analysis.critical_flight_phases.empty()) {
        recommendations.push_back(
            "Optimize performance during critical flight phases, especially " +
            flightPhaseToString(analysis.critical_flight_phases[0]));
    }
    
    // General recommendations based on violation rate
    double violation_rate = static_cast<double>(analysis.statistics.total_violations) / 
                           analysis.statistics.total_samples;
    
    if (violation_rate > 0.01) {  // More than 1% violations
        recommendations.push_back(
            "High violation rate (" + std::to_string(violation_rate * 100.0) + 
            "%) indicates systemic timing issues requiring immediate attention");
    }
    
    return recommendations;
}

std::string WorstCaseExecutionValidator::formatTimestamp(
    const std::chrono::steady_clock::time_point& tp) const {
    
    auto now = std::chrono::steady_clock::now();
    auto elapsed = std::chrono::duration_cast<std::chrono::seconds>(now - tp).count();
    
    if (elapsed < 60) {
        return std::to_string(elapsed) + "s ago";
    } else if (elapsed < 3600) {
        return std::to_string(elapsed / 60) + "m ago";
    } else {
        return std::to_string(elapsed / 3600) + "h ago";
    }
}

std::string WorstCaseExecutionValidator::formatTimestamp(
    const std::chrono::system_clock::time_point& tp) const {
    
    auto time_t = std::chrono::system_clock::to_time_t(tp);
    std::tm tm = *std::localtime(&time_t);
    
    std::stringstream ss;
    ss << std::put_time(&tm, "%Y-%m-%d %H:%M:%S");
    return ss.str();
}

std::string WorstCaseExecutionValidator::flightPhaseToString(FlightPhase phase) const {
    switch (phase) {
        case FlightPhase::GROUND: return "GROUND";
        case FlightPhase::TAKEOFF: return "TAKEOFF";
        case FlightPhase::CLIMB: return "CLIMB";
        case FlightPhase::CRUISE: return "CRUISE";
        case FlightPhase::DESCENT: return "DESCENT";
        case FlightPhase::APPROACH: return "APPROACH";
        case FlightPhase::LANDING: return "LANDING";
        case FlightPhase::GO_AROUND: return "GO_AROUND";
        default: return "UNKNOWN";
    }
}

std::string WorstCaseExecutionValidator::autopilotModeToString(AutopilotMode mode) const {
    switch (mode) {
        case AutopilotMode::NONE: return "NONE";
        case AutopilotMode::ALTITUDE_HOLD: return "ALTITUDE_HOLD";
        case AutopilotMode::HEADING_HOLD: return "HEADING_HOLD";
        case AutopilotMode::APPROACH: return "APPROACH";
        case AutopilotMode::GO_AROUND: return "GO_AROUND";
        default: return "UNKNOWN";
    }
}

std::string WorstCaseExecutionValidator::faultSeverityToString(FaultSeverity severity) const {
    switch (severity) {
        case FaultSeverity::NONE: return "NONE";
        case FaultSeverity::WARNING: return "WARNING";
        case FaultSeverity::CAUTION: return "CAUTION";
        case FaultSeverity::MAJOR: return "MAJOR";
        case FaultSeverity::CRITICAL: return "CRITICAL";
        default: return "UNKNOWN";
    }
}

std::string WorstCaseExecutionValidator::switchUrgencyToString(SwitchUrgency urgency) const {
    switch (urgency) {
        case SwitchUrgency::LOW: return "LOW";
        case SwitchUrgency::MEDIUM: return "MEDIUM";
        case SwitchUrgency::HIGH: return "HIGH";
        case SwitchUrgency::IMMEDIATE: return "IMMEDIATE";
        default: return "UNKNOWN";
    }
}

} // namespace ap