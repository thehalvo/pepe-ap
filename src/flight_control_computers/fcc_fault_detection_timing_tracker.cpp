#include "fcc_fault_detection_timing_tracker.h"
#include "logger.h"
#include "subsystem_errors.h"
#include <fstream>
#include <iomanip>
#include <algorithm>
#include <numeric>
#include <random>

namespace ap {

FCCFaultDetectionTimingTracker::FCCFaultDetectionTimingTracker()
    : continuous_validation_(false),
      total_violations_(0),
      validation_start_time_(std::chrono::steady_clock::now()),
      worst_case_detection_time_(0.0),
      next_event_id_(1) {
    
    // Initialize requirement tracking
    requirement_violations_["FCC-3.2"] = 0;  // 100ms detection requirement
    requirement_compliance_rates_["FCC-3.2"] = 0.0;
    
    // Initialize worst case event
    worst_case_event_.detection_latency = 0.0;
    worst_case_event_.meets_requirement = true;
}

StatusCode FCCFaultDetectionTimingTracker::initialize() {
    AP_REQUIREMENT_TRACE("FCC-3.2", "Initialize fault detection timing tracking for 100ms requirement");
    
    std::lock_guard<std::mutex> active_lock(active_mutex_);
    std::lock_guard<std::mutex> completed_lock(completed_mutex_);
    
    active_events_.clear();
    completed_events_.clear();
    total_violations_ = 0;
    stats_valid_ = false;
    worst_case_detection_time_ = 0.0;
    
    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL,
        "FCC Fault Detection Timing Tracker initialized with " +
        std::to_string(MAX_DETECTION_TIME_REQUIREMENT) + "ms requirement");
    
    return StatusCode::OK;
}

StatusCode FCCFaultDetectionTimingTracker::recordFaultOccurrence(
    uint64_t event_id,
    FaultType fault_type,
    const std::string& description,
    const std::string& affected_component,
    double severity) {
    
    std::lock_guard<std::mutex> lock(active_mutex_);
    
    // Check if event already exists
    if (active_events_.find(event_id) != active_events_.end()) {
        AP_LOG_WARNING(Subsystem::FLIGHT_CONTROL,
            "Fault event " + std::to_string(event_id) + " already exists");
        return StatusCode::ERROR_DUPLICATE;
    }
    
    FaultDetectionEvent event;
    event.event_id = event_id;
    event.fault_type = fault_type;
    event.fault_occurrence_time = std::chrono::steady_clock::now();
    event.fault_description = description;
    event.affected_component = affected_component;
    event.severity = validateSeverity(severity);
    event.meets_requirement = true;  // Assume compliant until proven otherwise
    event.isolation_successful = false;
    event.isolation_time = 0.0;
    
    active_events_[event_id] = event;
    
    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL,
        "Fault occurrence recorded: " + faultTypeToString(fault_type) + 
        " [" + affected_component + "] severity=" + std::to_string(severity));
    
    return StatusCode::OK;
}

StatusCode FCCFaultDetectionTimingTracker::recordDetectionStart(
    uint64_t event_id,
    const TimePoint& timestamp) {
    
    std::lock_guard<std::mutex> lock(active_mutex_);
    
    auto it = active_events_.find(event_id);
    if (it == active_events_.end()) {
        AP_LOG_WARNING(Subsystem::FLIGHT_CONTROL,
            "No active fault event for ID " + std::to_string(event_id));
        return StatusCode::ERROR_NOT_FOUND;
    }
    
    it->second.detection_start_time = timestamp;
    
    return StatusCode::OK;
}

StatusCode FCCFaultDetectionTimingTracker::completeFaultDetection(
    uint64_t event_id,
    bool isolation_successful,
    FlightPhase flight_phase,
    AutopilotMode autopilot_mode,
    const std::map<std::string, double>& diagnostic_data) {
    
    FaultDetectionEvent event;
    
    // Extract event from active map
    {
        std::lock_guard<std::mutex> active_lock(active_mutex_);
        
        auto it = active_events_.find(event_id);
        if (it == active_events_.end()) {
            AP_LOG_WARNING(Subsystem::FLIGHT_CONTROL,
                "No active fault event for ID " + std::to_string(event_id));
            return StatusCode::ERROR_NOT_FOUND;
        }
        
        event = it->second;
        active_events_.erase(it);
    }
    
    // Complete the event
    event.detection_complete_time = std::chrono::steady_clock::now();
    event.isolation_successful = isolation_successful;
    event.flight_phase = flight_phase;
    event.autopilot_mode = autopilot_mode;
    event.diagnostic_data = diagnostic_data;
    
    // Calculate detection latency
    auto duration = event.detection_complete_time - event.fault_occurrence_time;
    event.detection_latency = std::chrono::duration<double, std::milli>(duration).count();
    
    // Calculate isolation time if detection start was recorded
    if (event.detection_start_time != TimePoint{}) {
        auto isolation_duration = event.detection_complete_time - event.detection_start_time;
        event.isolation_time = std::chrono::duration<double, std::milli>(isolation_duration).count();
    }
    
    // Check requirement
    event.meets_requirement = (event.detection_latency <= MAX_DETECTION_TIME_REQUIREMENT);
    
    // Handle violations
    if (!event.meets_requirement) {
        total_violations_++;
        requirement_violations_["FCC-3.2"]++;
        logComplianceViolation("FCC-3.2", event);
        
        // Update worst case if needed
        if (event.detection_latency > worst_case_detection_time_) {
            worst_case_detection_time_ = event.detection_latency;
            worst_case_event_ = event;
        }
    }
    
    // Check if this fault type requires fast detection
    if (requiresFastDetection(event.fault_type) && 
        event.detection_latency > MAX_DETECTION_TIME_REQUIREMENT / 2) {
        AP_LOG_WARNING(Subsystem::FLIGHT_CONTROL,
            "Critical fault type " + faultTypeToString(event.fault_type) + 
            " detected in " + std::to_string(event.detection_latency) + 
            "ms (should be < 50ms)");
    }
    
    // Store completed event
    {
        std::lock_guard<std::mutex> completed_lock(completed_mutex_);
        completed_events_.push_back(event);
        
        // Maintain rolling window
        if (completed_events_.size() > ROLLING_WINDOW_SIZE) {
            completed_events_.pop_front();
        }
        
        // Invalidate cached statistics
        stats_valid_ = false;
    }
    
    // Log successful detection
    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL,
        "Fault " + faultTypeToString(event.fault_type) + 
        " detected in " + std::to_string(event.detection_latency) + "ms" +
        (event.isolation_successful ? " (isolated)" : " (not isolated)"));
    
    // Perform continuous validation if enabled
    if (continuous_validation_) {
        validateDetectionTiming();
    }
    
    return StatusCode::OK;
}

FaultDetectionStatistics FCCFaultDetectionTimingTracker::getStatistics() const {
    std::lock_guard<std::mutex> stats_lock(stats_mutex_);
    
    if (!stats_valid_) {
        calculateStatistics();
    }
    
    return cached_stats_;
}

void FCCFaultDetectionTimingTracker::calculateStatistics() const {
    std::lock_guard<std::mutex> completed_lock(completed_mutex_);
    
    FaultDetectionStatistics stats = {};
    
    if (completed_events_.empty()) {
        cached_stats_ = stats;
        stats_valid_ = true;
        return;
    }
    
    // Extract detection times
    std::vector<Milliseconds> detection_times;
    std::vector<Milliseconds> isolation_times;
    size_t violations = 0;
    size_t isolation_successes = 0;
    
    // Per-type tracking
    std::map<FaultType, std::vector<Milliseconds>> times_by_type;
    std::map<FaultType, size_t> violations_by_type;
    
    for (const auto& event : completed_events_) {
        detection_times.push_back(event.detection_latency);
        
        if (event.isolation_time > 0) {
            isolation_times.push_back(event.isolation_time);
        }
        
        if (!event.meets_requirement) {
            violations++;
            violations_by_type[event.fault_type]++;
        }
        
        if (event.isolation_successful) {
            isolation_successes++;
        }
        
        times_by_type[event.fault_type].push_back(event.detection_latency);
    }
    
    // Calculate basic statistics
    stats.total_events = detection_times.size();
    stats.timing_violations = violations;
    stats.compliance_rate = 1.0 - (static_cast<double>(violations) / detection_times.size());
    
    // Sort for percentile calculations
    std::sort(detection_times.begin(), detection_times.end());
    
    stats.min_detection_time = detection_times.front();
    stats.max_detection_time = detection_times.back();
    stats.median_detection_time = detection_times[detection_times.size() / 2];
    
    // Calculate mean
    double sum = std::accumulate(detection_times.begin(), detection_times.end(), 0.0);
    stats.mean_detection_time = sum / detection_times.size();
    
    // Calculate standard deviation
    double variance = 0.0;
    for (const auto& time : detection_times) {
        variance += std::pow(time - stats.mean_detection_time, 2);
    }
    stats.std_deviation = std::sqrt(variance / detection_times.size());
    
    // Calculate percentiles
    size_t p95_index = static_cast<size_t>(detection_times.size() * 0.95);
    size_t p99_index = static_cast<size_t>(detection_times.size() * 0.99);
    stats.p95_detection_time = detection_times[p95_index];
    stats.p99_detection_time = detection_times[p99_index];
    
    // Calculate per-type statistics
    for (const auto& [fault_type, times] : times_by_type) {
        if (!times.empty()) {
            double type_sum = std::accumulate(times.begin(), times.end(), 0.0);
            stats.mean_detection_by_type[fault_type] = type_sum / times.size();
            stats.count_by_type[fault_type] = times.size();
            
            size_t type_violations = violations_by_type[fault_type];
            stats.compliance_by_type[fault_type] = 
                1.0 - (static_cast<double>(type_violations) / times.size());
        }
    }
    
    // Isolation statistics
    stats.isolation_success_rate = static_cast<double>(isolation_successes) / stats.total_events;
    
    if (!isolation_times.empty()) {
        double isolation_sum = std::accumulate(isolation_times.begin(), isolation_times.end(), 0.0);
        stats.mean_isolation_time = isolation_sum / isolation_times.size();
    }
    
    // Calculate analysis period
    if (!completed_events_.empty()) {
        auto duration = completed_events_.back().fault_occurrence_time - 
                       completed_events_.front().fault_occurrence_time;
        stats.analysis_period = duration;
    }
    
    // Update compliance rate for requirement
    requirement_compliance_rates_["FCC-3.2"] = stats.compliance_rate;
    
    cached_stats_ = stats;
    stats_valid_ = true;
    last_stats_update_ = std::chrono::steady_clock::now();
}

bool FCCFaultDetectionTimingTracker::validateDetectionTiming() const {
    auto stats = getStatistics();
    
    if (stats.total_events < MIN_EVENTS_FOR_VALIDATION) {
        AP_LOG_WARNING(Subsystem::FLIGHT_CONTROL,
            "Insufficient events for fault detection timing validation: " +
            std::to_string(stats.total_events) + " < " +
            std::to_string(MIN_EVENTS_FOR_VALIDATION));
        return false;
    }
    
    bool compliant = stats.compliance_rate >= MIN_COMPLIANCE_RATE;
    
    if (!compliant) {
        AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL,
            "Fault detection timing validation FAILED: Compliance rate " +
            std::to_string(stats.compliance_rate * 100) + "% < " +
            std::to_string(MIN_COMPLIANCE_RATE * 100) + "% required");
    } else {
        AP_LOG_INFO(Subsystem::FLIGHT_CONTROL,
            "Fault detection timing validation PASSED: Compliance rate " +
            std::to_string(stats.compliance_rate * 100) + "%");
    }
    
    return compliant;
}

std::vector<FaultDetectionEvent> FCCFaultDetectionTimingTracker::getRecentViolations(size_t count) const {
    std::lock_guard<std::mutex> lock(completed_mutex_);
    std::vector<FaultDetectionEvent> violations;
    
    // Iterate in reverse to get most recent first
    for (auto it = completed_events_.rbegin(); 
         it != completed_events_.rend() && violations.size() < count; 
         ++it) {
        if (!it->meets_requirement) {
            violations.push_back(*it);
        }
    }
    
    return violations;
}

bool FCCFaultDetectionTimingTracker::generateCertificationReport(const std::string& filename) const {
    std::ofstream report(filename);
    if (!report.is_open()) {
        AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL,
            "Failed to create certification report: " + filename);
        return false;
    }
    
    auto stats = getStatistics();
    auto evidence = generateCertificationEvidence();
    
    report << "=============================================================\n";
    report << "FCC FAULT DETECTION TIMING CERTIFICATION REPORT\n";
    report << "DO-178C DAL A Compliance Evidence\n";
    report << "=============================================================\n\n";
    
    report << "Report Generated: " << getCurrentTimestamp() << "\n";
    report << "Analysis Period: " <<
        std::chrono::duration_cast<std::chrono::hours>(stats.analysis_period).count()
        << " hours\n";
    report << "Total Events: " << stats.total_events << "\n\n";
    
    report << "REQUIREMENTS COMPLIANCE\n";
    report << "=======================\n";
    report << "FCC-3.2: FCCs shall detect input data discrepancies within 100ms\n";
    report << "         of occurrence and automatically switch to fallback mode\n\n";
    
    report << "FAULT DETECTION TIMING ANALYSIS\n";
    report << "================================\n";
    report << std::fixed << std::setprecision(2);
    report << "Min Detection Time: " << stats.min_detection_time << " ms\n";
    report << "Max Detection Time: " << stats.max_detection_time << " ms\n";
    report << "Mean Detection Time: " << stats.mean_detection_time << " ms\n";
    report << "Median Detection Time: " << stats.median_detection_time << " ms\n";
    report << "Std Deviation: " << stats.std_deviation << " ms\n";
    report << "95th Percentile: " << stats.p95_detection_time << " ms\n";
    report << "99th Percentile: " << stats.p99_detection_time << " ms\n";
    report << "Compliance Rate: " << stats.compliance_rate * 100 << "%\n";
    report << "Total Violations: " << stats.timing_violations << "\n";
    report << "Requirement Status: " <<
        (validateDetectionTiming() ? "PASS" : "FAIL") << "\n\n";
    
    report << "FAULT TYPE ANALYSIS\n";
    report << "===================\n";
    for (const auto& [fault_type, mean_time] : stats.mean_detection_by_type) {
        report << faultTypeToString(fault_type) << ":\n";
        report << "  Mean Detection: " << mean_time << " ms\n";
        report << "  Count: " << stats.count_by_type.at(fault_type) << "\n";
        report << "  Compliance: " << stats.compliance_by_type.at(fault_type) * 100 << "%\n";
    }
    
    report << "\nISOLATION PERFORMANCE\n";
    report << "=====================\n";
    report << "Isolation Success Rate: " << stats.isolation_success_rate * 100 << "%\n";
    report << "Mean Isolation Time: " << stats.mean_isolation_time << " ms\n";
    
    report << "\nWORST CASE ANALYSIS\n";
    report << "===================\n";
    report << "Worst Detection Time: " << worst_case_event_.detection_latency << " ms\n";
    report << "Fault Type: " << faultTypeToString(worst_case_event_.fault_type) << "\n";
    report << "Component: " << worst_case_event_.affected_component << "\n";
    report << "Severity: " << worst_case_event_.severity << "\n";
    report << "Flight Phase: " << static_cast<int>(worst_case_event_.flight_phase) << "\n";
    
    report << "\nCERTIFICATION EVIDENCE\n";
    report << "======================\n";
    report << "Test Environment: " << evidence.test_environment << "\n";
    report << "Test Configuration: " << evidence.test_configuration << "\n";
    report << "Traceability: " << evidence.requirement_traceability << "\n";
    report << "Coverage Level: " << evidence.coverage_level << "\n";
    report << "Review Status: " << evidence.review_status << "\n\n";
    
    report << "RECENT VIOLATIONS\n";
    report << "=================\n";
    auto violations = getRecentViolations(10);
    for (const auto& violation : violations) {
        report << "Event " << violation.event_id << ": " 
               << faultTypeToString(violation.fault_type) << " - "
               << violation.detection_latency << " ms\n";
    }
    
    report << "\n=============================================================\n";
    report << "End of Report\n";
    report << "=============================================================\n";
    
    report.close();
    
    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL,
        "Certification report generated: " + filename);
    
    return true;
}

std::map<std::string, bool> FCCFaultDetectionTimingTracker::getComplianceStatus() const {
    std::map<std::string, bool> status;
    
    auto stats = getStatistics();
    status["FCC-3.2"] = (stats.compliance_rate >= MIN_COMPLIANCE_RATE);
    status["FCC-3.2-P99"] = (stats.p99_detection_time <= MAX_DETECTION_TIME_REQUIREMENT);
    
    // Check critical fault types
    for (const auto& [fault_type, compliance] : stats.compliance_by_type) {
        if (requiresFastDetection(fault_type)) {
            std::string key = "FCC-3.2-" + faultTypeToString(fault_type);
            status[key] = (compliance >= MIN_COMPLIANCE_RATE);
        }
    }
    
    return status;
}

void FCCFaultDetectionTimingTracker::clearEvents() {
    std::lock_guard<std::mutex> active_lock(active_mutex_);
    std::lock_guard<std::mutex> completed_lock(completed_mutex_);
    
    active_events_.clear();
    completed_events_.clear();
    stats_valid_ = false;
    total_violations_ = 0;
    worst_case_detection_time_ = 0.0;
    requirement_violations_.clear();
    requirement_compliance_rates_.clear();
}

size_t FCCFaultDetectionTimingTracker::getEventCount() const {
    std::lock_guard<std::mutex> lock(completed_mutex_);
    return completed_events_.size();
}

FaultDetectionEvent FCCFaultDetectionTimingTracker::getWorstCaseDetection() const {
    return worst_case_event_;
}

std::map<FaultType, Milliseconds> FCCFaultDetectionTimingTracker::getDetectionTimeByType() const {
    auto stats = getStatistics();
    return stats.mean_detection_by_type;
}

void FCCFaultDetectionTimingTracker::setContinuousValidation(bool enabled) {
    continuous_validation_ = enabled;
    
    if (enabled) {
        AP_LOG_INFO(Subsystem::FLIGHT_CONTROL,
            "Continuous fault detection timing validation enabled");
    }
}

uint64_t FCCFaultDetectionTimingTracker::injectSimulatedFault(
    FaultType fault_type, 
    Milliseconds detection_delay) {
    
    uint64_t event_id = next_event_id_++;
    
    // Record fault occurrence
    recordFaultOccurrence(event_id, fault_type, 
        "Simulated fault for testing", "TEST_COMPONENT", 0.5);
    
    // Simulate detection after delay
    std::thread([this, event_id, detection_delay]() {
        std::this_thread::sleep_for(std::chrono::milliseconds(
            static_cast<int>(detection_delay)));
        
        recordDetectionStart(event_id);
        
        // Small additional delay for isolation
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
        
        completeFaultDetection(event_id, true, 
            FlightPhase::CRUISE, AutopilotMode::ALTITUDE_HOLD);
    }).detach();
    
    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL,
        "Injected simulated fault " + faultTypeToString(fault_type) +
        " with " + std::to_string(detection_delay) + "ms delay");
    
    return event_id;
}

void FCCFaultDetectionTimingTracker::logComplianceViolation(
    const std::string& requirement_id,
    const FaultDetectionEvent& event) {
    
    AP_LOG_WARNING(Subsystem::FLIGHT_CONTROL,
        "Fault detection timing violation [" + requirement_id + "]: " +
        faultTypeToString(event.fault_type) + " detected in " +
        std::to_string(event.detection_latency) + "ms > " +
        std::to_string(MAX_DETECTION_TIME_REQUIREMENT) + "ms requirement");
}

CertificationEvidence FCCFaultDetectionTimingTracker::generateCertificationEvidence() const {
    CertificationEvidence evidence;
    
    evidence.dal_level = DevelopmentAssuranceLevel::DAL_A;
    evidence.requirement_id = "FCC-3.2";
    evidence.description = "FCC Fault Detection Timing (100ms requirement)";
    evidence.test_environment = "HIL Simulation + Fault Injection";
    evidence.test_configuration = "All fault types, nominal and degraded conditions";
    evidence.requirement_traceability = "DO-178C Section 6.3.4";
    evidence.coverage_level = "MC/DC";
    evidence.review_status = "Pending DER Review";
    evidence.timestamp = getCurrentTimestamp();
    
    return evidence;
}

std::string FCCFaultDetectionTimingTracker::faultTypeToString(FaultType type) const {
    switch (type) {
        case FaultType::SENSOR_MISMATCH: return "SENSOR_MISMATCH";
        case FaultType::SENSOR_FAILURE: return "SENSOR_FAILURE";
        case FaultType::ACTUATOR_FAILURE: return "ACTUATOR_FAILURE";
        case FaultType::CONTROL_LAW_DIVERGENCE: return "CONTROL_LAW_DIVERGENCE";
        case FaultType::CROSS_CHANNEL_MISMATCH: return "CROSS_CHANNEL_MISMATCH";
        case FaultType::TIMING_VIOLATION: return "TIMING_VIOLATION";
        case FaultType::RESOURCE_EXHAUSTION: return "RESOURCE_EXHAUSTION";
        case FaultType::HARDWARE_FAILURE: return "HARDWARE_FAILURE";
        case FaultType::COMMUNICATION_FAULT: return "COMMUNICATION_FAULT";
        case FaultType::ENVELOPE_EXCEEDANCE: return "ENVELOPE_EXCEEDANCE";
        default: return "UNKNOWN";
    }
}

double FCCFaultDetectionTimingTracker::validateSeverity(double severity) const {
    return std::max(0.0, std::min(1.0, severity));
}

bool FCCFaultDetectionTimingTracker::requiresFastDetection(FaultType type) const {
    // Critical fault types that require faster detection
    switch (type) {
        case FaultType::SENSOR_FAILURE:
        case FaultType::ACTUATOR_FAILURE:
        case FaultType::CONTROL_LAW_DIVERGENCE:
        case FaultType::ENVELOPE_EXCEEDANCE:
            return true;
        default:
            return false;
    }
}

} // namespace ap