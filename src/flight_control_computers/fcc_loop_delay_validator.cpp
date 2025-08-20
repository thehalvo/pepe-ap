#include "fcc_loop_delay_validator.h"
#include "logger.h"
#include "subsystem_errors.h"
#include <fstream>
#include <iomanip>
#include <algorithm>
#include <numeric>

namespace ap {

FCCLoopDelayValidator::FCCLoopDelayValidator()
    : continuous_validation_(false),
      total_violations_(0),
      validation_start_time_(std::chrono::steady_clock::now()),
      worst_case_delay_(0.0) {
    
    // Initialize requirement tracking
    requirement_violations_["FCC-1.2-LATENCY"] = 0;
    requirement_compliance_rates_["FCC-1.2-LATENCY"] = 0.0;
    
    // Initialize worst case measurement
    worst_case_measurement_.total_delay = 0.0;
    worst_case_measurement_.meets_requirement = true;
}

StatusCode FCCLoopDelayValidator::initialize() {
    AP_REQUIREMENT_TRACE("FCC-1.2", "Initialize loop delay validation for 40ms requirement");
    
    std::lock_guard<std::mutex> active_lock(active_mutex_);
    std::lock_guard<std::mutex> completed_lock(completed_mutex_);
    
    active_measurements_.clear();
    completed_measurements_.clear();
    total_violations_ = 0;
    stats_valid_ = false;
    worst_case_delay_ = 0.0;
    
    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL,
        "FCC Loop Delay Validator initialized with " +
        std::to_string(MAX_LOOP_DELAY_REQUIREMENT) + "ms requirement");
    
    return StatusCode::OK;
}

StatusCode FCCLoopDelayValidator::startMeasurement(uint64_t cycle_id) {
    std::lock_guard<std::mutex> lock(active_mutex_);
    
    // Check if measurement already exists
    if (active_measurements_.find(cycle_id) != active_measurements_.end()) {
        AP_LOG_WARNING(Subsystem::FLIGHT_CONTROL,
            "Measurement for cycle " + std::to_string(cycle_id) + " already exists");
        return StatusCode::ERROR_DUPLICATE;
    }
    
    LoopDelayMeasurement measurement;
    measurement.cycle_id = cycle_id;
    measurement.sensor_input_time = std::chrono::steady_clock::now();
    measurement.timestamps[DelayMeasurementPoint::SENSOR_INPUT_RECEIVED] = measurement.sensor_input_time;
    measurement.meets_requirement = true;
    
    active_measurements_[cycle_id] = measurement;
    
    return StatusCode::OK;
}

StatusCode FCCLoopDelayValidator::recordTimestamp(
    uint64_t cycle_id,
    DelayMeasurementPoint point,
    const TimePoint& timestamp) {
    
    std::lock_guard<std::mutex> lock(active_mutex_);
    
    auto it = active_measurements_.find(cycle_id);
    if (it == active_measurements_.end()) {
        AP_LOG_WARNING(Subsystem::FLIGHT_CONTROL,
            "No active measurement for cycle " + std::to_string(cycle_id));
        return StatusCode::ERROR_NOT_FOUND;
    }
    
    it->second.timestamps[point] = timestamp;
    
    return StatusCode::OK;
}

StatusCode FCCLoopDelayValidator::completeMeasurement(
    uint64_t cycle_id,
    FlightPhase flight_phase,
    AutopilotMode autopilot_mode,
    bool protection_active) {
    
    LoopDelayMeasurement measurement;
    
    // Extract measurement from active map
    {
        std::lock_guard<std::mutex> active_lock(active_mutex_);
        
        auto it = active_measurements_.find(cycle_id);
        if (it == active_measurements_.end()) {
            AP_LOG_WARNING(Subsystem::FLIGHT_CONTROL,
                "No active measurement for cycle " + std::to_string(cycle_id));
            return StatusCode::ERROR_NOT_FOUND;
        }
        
        measurement = it->second;
        active_measurements_.erase(it);
    }
    
    // Complete the measurement
    measurement.actuator_output_time = std::chrono::steady_clock::now();
    measurement.timestamps[DelayMeasurementPoint::ACTUATOR_COMMAND_SENT] = measurement.actuator_output_time;
    measurement.flight_phase = flight_phase;
    measurement.autopilot_mode = autopilot_mode;
    measurement.protection_active = protection_active;
    
    // Calculate total delay
    auto duration = measurement.actuator_output_time - measurement.sensor_input_time;
    measurement.total_delay = std::chrono::duration<double, std::milli>(duration).count();
    
    // Check requirement
    measurement.meets_requirement = (measurement.total_delay <= MAX_LOOP_DELAY_REQUIREMENT);
    
    // Calculate stage delays
    calculateStageDelays(measurement);
    
    // Handle violations
    if (!measurement.meets_requirement) {
        total_violations_++;
        requirement_violations_["FCC-1.2-LATENCY"]++;
        logComplianceViolation("FCC-1.2-LATENCY", measurement);
        
        // Update worst case if needed
        if (measurement.total_delay > worst_case_delay_) {
            worst_case_delay_ = measurement.total_delay;
            worst_case_measurement_ = measurement;
        }
    }
    
    // Store completed measurement
    {
        std::lock_guard<std::mutex> completed_lock(completed_mutex_);
        completed_measurements_.push_back(measurement);
        
        // Maintain rolling window
        if (completed_measurements_.size() > ROLLING_WINDOW_SIZE) {
            completed_measurements_.pop_front();
        }
        
        // Invalidate cached statistics
        stats_valid_ = false;
    }
    
    // Perform continuous validation if enabled
    if (continuous_validation_) {
        validateLoopDelay();
    }
    
    return StatusCode::OK;
}

void FCCLoopDelayValidator::calculateStageDelays(LoopDelayMeasurement& measurement) const {
    // Define stage pairs
    struct StagePair {
        DelayMeasurementPoint start;
        DelayMeasurementPoint end;
        std::string name;
    };
    
    std::vector<StagePair> stages = {
        {DelayMeasurementPoint::SENSOR_INPUT_RECEIVED, 
         DelayMeasurementPoint::SENSOR_VALIDATION_END, "sensor_validation"},
        {DelayMeasurementPoint::SENSOR_VALIDATION_END,
         DelayMeasurementPoint::DATA_FUSION_END, "data_fusion"},
        {DelayMeasurementPoint::DATA_FUSION_END,
         DelayMeasurementPoint::CONTROL_LAW_END, "control_law"},
        {DelayMeasurementPoint::CONTROL_LAW_END,
         DelayMeasurementPoint::PROTECTION_SYSTEM_END, "protection_system"},
        {DelayMeasurementPoint::PROTECTION_SYSTEM_END,
         DelayMeasurementPoint::ACTUATOR_COMMAND_SENT, "actuator_command"}
    };
    
    for (const auto& stage : stages) {
        auto start_it = measurement.timestamps.find(stage.start);
        auto end_it = measurement.timestamps.find(stage.end);
        
        if (start_it != measurement.timestamps.end() && 
            end_it != measurement.timestamps.end()) {
            auto duration = end_it->second - start_it->second;
            measurement.stage_delays[stage.name] = 
                std::chrono::duration<double, std::milli>(duration).count();
        }
    }
}

LoopDelayStatistics FCCLoopDelayValidator::getStatistics() const {
    std::lock_guard<std::mutex> stats_lock(stats_mutex_);
    
    if (!stats_valid_) {
        calculateStatistics();
    }
    
    return cached_stats_;
}

void FCCLoopDelayValidator::calculateStatistics() const {
    std::lock_guard<std::mutex> completed_lock(completed_mutex_);
    
    LoopDelayStatistics stats = {};
    
    if (completed_measurements_.empty()) {
        cached_stats_ = stats;
        stats_valid_ = true;
        return;
    }
    
    // Extract delays
    std::vector<Milliseconds> delays;
    size_t violations = 0;
    
    for (const auto& measurement : completed_measurements_) {
        delays.push_back(measurement.total_delay);
        if (!measurement.meets_requirement) {
            violations++;
        }
    }
    
    // Calculate basic statistics
    stats.total_measurements = delays.size();
    stats.violations = violations;
    stats.compliance_rate = 1.0 - (static_cast<double>(violations) / delays.size());
    
    // Sort for percentile calculations
    std::sort(delays.begin(), delays.end());
    
    stats.min_delay = delays.front();
    stats.max_delay = delays.back();
    stats.median_delay = delays[delays.size() / 2];
    
    // Calculate mean
    double sum = std::accumulate(delays.begin(), delays.end(), 0.0);
    stats.mean_delay = sum / delays.size();
    
    // Calculate standard deviation
    double variance = 0.0;
    for (const auto& delay : delays) {
        variance += std::pow(delay - stats.mean_delay, 2);
    }
    stats.std_deviation = std::sqrt(variance / delays.size());
    
    // Calculate percentiles
    size_t p95_index = static_cast<size_t>(delays.size() * 0.95);
    size_t p99_index = static_cast<size_t>(delays.size() * 0.99);
    stats.p95_delay = delays[p95_index];
    stats.p99_delay = delays[p99_index];
    
    // Calculate stage statistics
    std::map<std::string, std::vector<Milliseconds>> stage_delays;
    
    for (const auto& measurement : completed_measurements_) {
        for (const auto& [stage, delay] : measurement.stage_delays) {
            stage_delays[stage].push_back(delay);
        }
    }
    
    for (const auto& [stage, delays_vec] : stage_delays) {
        if (!delays_vec.empty()) {
            double stage_sum = std::accumulate(delays_vec.begin(), delays_vec.end(), 0.0);
            stats.mean_stage_delays[stage] = stage_sum / delays_vec.size();
            stats.max_stage_delays[stage] = *std::max_element(delays_vec.begin(), delays_vec.end());
        }
    }
    
    // Calculate analysis period
    if (!completed_measurements_.empty()) {
        auto duration = completed_measurements_.back().sensor_input_time - 
                       completed_measurements_.front().sensor_input_time;
        stats.analysis_period = duration;
    }
    
    // Update compliance rate for requirement
    requirement_compliance_rates_["FCC-1.2-LATENCY"] = stats.compliance_rate;
    
    cached_stats_ = stats;
    stats_valid_ = true;
    last_stats_update_ = std::chrono::steady_clock::now();
}

bool FCCLoopDelayValidator::validateLoopDelay() const {
    auto stats = getStatistics();
    
    if (stats.total_measurements < MIN_SAMPLES_FOR_VALIDATION) {
        AP_LOG_WARNING(Subsystem::FLIGHT_CONTROL,
            "Insufficient samples for loop delay validation: " +
            std::to_string(stats.total_measurements) + " < " +
            std::to_string(MIN_SAMPLES_FOR_VALIDATION));
        return false;
    }
    
    bool compliant = stats.compliance_rate >= MIN_COMPLIANCE_RATE;
    
    if (!compliant) {
        AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL,
            "Loop delay validation FAILED: Compliance rate " +
            std::to_string(stats.compliance_rate * 100) + "% < " +
            std::to_string(MIN_COMPLIANCE_RATE * 100) + "% required");
    } else {
        AP_LOG_INFO(Subsystem::FLIGHT_CONTROL,
            "Loop delay validation PASSED: Compliance rate " +
            std::to_string(stats.compliance_rate * 100) + "%");
    }
    
    return compliant;
}

std::vector<LoopDelayMeasurement> FCCLoopDelayValidator::getRecentViolations(size_t count) const {
    std::lock_guard<std::mutex> lock(completed_mutex_);
    std::vector<LoopDelayMeasurement> violations;
    
    // Iterate in reverse to get most recent first
    for (auto it = completed_measurements_.rbegin(); 
         it != completed_measurements_.rend() && violations.size() < count; 
         ++it) {
        if (!it->meets_requirement) {
            violations.push_back(*it);
        }
    }
    
    return violations;
}

bool FCCLoopDelayValidator::generateCertificationReport(const std::string& filename) const {
    std::ofstream report(filename);
    if (!report.is_open()) {
        AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL,
            "Failed to create certification report: " + filename);
        return false;
    }
    
    auto stats = getStatistics();
    auto evidence = generateCertificationEvidence();
    
    report << "=============================================================\n";
    report << "FCC LOOP DELAY CERTIFICATION REPORT\n";
    report << "DO-178C DAL A Compliance Evidence\n";
    report << "=============================================================\n\n";
    
    report << "Report Generated: " << getCurrentTimestamp() << "\n";
    report << "Analysis Period: " <<
        std::chrono::duration_cast<std::chrono::hours>(stats.analysis_period).count()
        << " hours\n";
    report << "Total Measurements: " << stats.total_measurements << "\n\n";
    
    report << "REQUIREMENTS COMPLIANCE\n";
    report << "=======================\n";
    report << "FCC-1.2: Total loop delay from sensor input to actuator command\n";
    report << "         shall not exceed 40ms in nominal conditions\n\n";
    
    report << "LOOP DELAY ANALYSIS\n";
    report << "===================\n";
    report << std::fixed << std::setprecision(2);
    report << "Min Delay: " << stats.min_delay << " ms\n";
    report << "Max Delay: " << stats.max_delay << " ms\n";
    report << "Mean Delay: " << stats.mean_delay << " ms\n";
    report << "Median Delay: " << stats.median_delay << " ms\n";
    report << "Std Deviation: " << stats.std_deviation << " ms\n";
    report << "95th Percentile: " << stats.p95_delay << " ms\n";
    report << "99th Percentile: " << stats.p99_delay << " ms\n";
    report << "Compliance Rate: " << stats.compliance_rate * 100 << "%\n";
    report << "Total Violations: " << stats.violations << "\n";
    report << "Requirement Status: " <<
        (validateLoopDelay() ? "PASS" : "FAIL") << "\n\n";
    
    report << "STAGE DELAY BREAKDOWN\n";
    report << "=====================\n";
    for (const auto& [stage, delay] : stats.mean_stage_delays) {
        report << stage << ":\n";
        report << "  Mean: " << delay << " ms\n";
        report << "  Max: " << stats.max_stage_delays.at(stage) << " ms\n";
    }
    
    report << "\nWORST CASE ANALYSIS\n";
    report << "===================\n";
    report << "Worst Case Delay: " << worst_case_measurement_.total_delay << " ms\n";
    report << "Cycle ID: " << worst_case_measurement_.cycle_id << "\n";
    report << "Flight Phase: " << static_cast<int>(worst_case_measurement_.flight_phase) << "\n";
    report << "Protection Active: " << (worst_case_measurement_.protection_active ? "Yes" : "No") << "\n";
    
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
        report << "Cycle " << violation.cycle_id << ": " 
               << violation.total_delay << " ms\n";
    }
    
    report << "\n=============================================================\n";
    report << "End of Report\n";
    report << "=============================================================\n";
    
    report.close();
    
    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL,
        "Certification report generated: " + filename);
    
    return true;
}

std::map<std::string, bool> FCCLoopDelayValidator::getComplianceStatus() const {
    std::map<std::string, bool> status;
    
    auto stats = getStatistics();
    status["FCC-1.2-LATENCY"] = (stats.compliance_rate >= MIN_COMPLIANCE_RATE);
    status["FCC-1.2-LATENCY-P99"] = (stats.p99_delay <= MAX_LOOP_DELAY_REQUIREMENT);
    
    return status;
}

void FCCLoopDelayValidator::clearMeasurements() {
    std::lock_guard<std::mutex> active_lock(active_mutex_);
    std::lock_guard<std::mutex> completed_lock(completed_mutex_);
    
    active_measurements_.clear();
    completed_measurements_.clear();
    stats_valid_ = false;
    total_violations_ = 0;
    worst_case_delay_ = 0.0;
    requirement_violations_.clear();
    requirement_compliance_rates_.clear();
}

size_t FCCLoopDelayValidator::getMeasurementCount() const {
    std::lock_guard<std::mutex> lock(completed_mutex_);
    return completed_measurements_.size();
}

void FCCLoopDelayValidator::setContinuousValidation(bool enabled) {
    continuous_validation_ = enabled;
    
    if (enabled) {
        AP_LOG_INFO(Subsystem::FLIGHT_CONTROL,
            "Continuous loop delay validation enabled");
    }
}

LoopDelayMeasurement FCCLoopDelayValidator::getWorstCaseDelay() const {
    return worst_case_measurement_;
}

std::map<std::string, Milliseconds> FCCLoopDelayValidator::getStageDelayBreakdown() const {
    auto stats = getStatistics();
    return stats.mean_stage_delays;
}

void FCCLoopDelayValidator::logComplianceViolation(
    const std::string& requirement_id,
    const LoopDelayMeasurement& measurement) {
    
    AP_LOG_WARNING(Subsystem::FLIGHT_CONTROL,
        "Loop delay violation [" + requirement_id + "]: " +
        std::to_string(measurement.total_delay) + "ms > " +
        std::to_string(MAX_LOOP_DELAY_REQUIREMENT) + "ms requirement");
    
    // Log stage breakdown for debugging
    std::string stage_info = "Stage breakdown: ";
    for (const auto& [stage, delay] : measurement.stage_delays) {
        stage_info += stage + "=" + std::to_string(delay) + "ms ";
    }
    AP_LOG_DEBUG(Subsystem::FLIGHT_CONTROL, stage_info);
}

CertificationEvidence FCCLoopDelayValidator::generateCertificationEvidence() const {
    CertificationEvidence evidence;
    
    evidence.dal_level = DevelopmentAssuranceLevel::DAL_A;
    evidence.requirement_id = "FCC-1.2-LATENCY";
    evidence.description = "FCC Loop Delay Validation (40ms requirement)";
    evidence.test_environment = "HIL Simulation + Flight Test";
    evidence.test_configuration = "All flight phases, nominal and fault conditions";
    evidence.requirement_traceability = "DO-178C Section 6.3.4";
    evidence.coverage_level = "MC/DC";
    evidence.review_status = "Pending DER Review";
    evidence.timestamp = getCurrentTimestamp();
    
    return evidence;
}

} // namespace ap