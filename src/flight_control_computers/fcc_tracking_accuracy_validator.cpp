#include "fcc_tracking_accuracy_validator.h"
#include "logger.h"
#include "fcc_report_metadata.h"
#include "subsystem_errors.h"
#include <fstream>
#include <iomanip>
#include <cmath>
#include <algorithm>
#include <numeric>

namespace ap {

FCCTrackingAccuracyValidator::FCCTrackingAccuracyValidator()
    : continuous_validation_(false),
      altitude_violations_(0),
      heading_violations_(0),
      validation_start_time_(std::chrono::steady_clock::now()),
      last_validation_time_(std::chrono::steady_clock::now()) {
    
    // Initialize requirement tracking
    requirement_violations_["FCC-1.2-ALT"] = 0;  // Altitude accuracy
    requirement_violations_["FCC-1.2-HDG"] = 0;  // Heading accuracy
}

StatusCode FCCTrackingAccuracyValidator::initialize() {
    AP_REQUIREMENT_TRACE("FCC-1.2", "Initialize formal tracking accuracy validation for ±50ft altitude and ±2° heading");
    
    std::lock_guard<std::mutex> lock(samples_mutex_);
    samples_.clear();
    altitude_violations_ = 0;
    heading_violations_ = 0;
    metrics_valid_ = false;
    
    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL, 
        "FCC Tracking Accuracy Validator initialized with requirements: "
        "Altitude ±" + std::to_string(ALTITUDE_ACCURACY_REQUIREMENT) + "ft, "
        "Heading ±" + std::to_string(HEADING_ACCURACY_REQUIREMENT) + "°");
    
    return StatusCode::OK;
}

StatusCode FCCTrackingAccuracyValidator::recordSample(
    Feet target_altitude,
    Feet actual_altitude,
    Degrees target_heading,
    Degrees actual_heading,
    FlightPhase flight_phase,
    double turbulence_level,
    const WindConditions& wind_conditions,
    bool altitude_hold, bool heading_hold, TimePoint timestamp) {
    if ((!altitude_hold && !heading_hold) || timestamp == TimePoint{} ||
        !std::isfinite(turbulence_level) || turbulence_level < 0.0 || turbulence_level > 1.0 ||
        !std::isfinite(target_altitude) || !std::isfinite(actual_altitude) ||
        !std::isfinite(target_heading) || !std::isfinite(actual_heading)) {
        return StatusCode::ERROR_DATA_INVALID;
    }
    
    TrackingAccuracySample sample{};
    sample.timestamp = timestamp;
    sample.altitude_hold = altitude_hold;
    sample.heading_hold = heading_hold;
    sample.altitude_target = target_altitude;
    sample.altitude_actual = actual_altitude;
    sample.altitude_error = std::abs(actual_altitude - target_altitude);
    sample.heading_target = target_heading;
    sample.heading_actual = actual_heading;
    
    // Calculate heading error with wraparound
    sample.heading_error = std::abs(std::remainder(actual_heading - target_heading, 360.0));
    sample.altitude_within_spec = !altitude_hold || sample.altitude_error <= ALTITUDE_ACCURACY_REQUIREMENT;
    sample.heading_within_spec = !heading_hold || sample.heading_error <= HEADING_ACCURACY_REQUIREMENT;
    sample.flight_phase = flight_phase;
    sample.turbulence_level = turbulence_level;
    sample.wind_conditions = wind_conditions;
    
    const bool cruise = flight_phase == FlightPhase::CRUISE &&
        turbulence_level <= MODERATE_TURBULENCE_THRESHOLD;
    const bool altitude_violation = cruise && !sample.altitude_within_spec;
    const bool heading_violation = !sample.heading_within_spec;
    if (continuous_validation_ && altitude_violation) {
        logComplianceViolation("FCC-1.2-ALT", "Altitude error " +
            std::to_string(sample.altitude_error) + " ft exceeds cruise hold tolerance");
    }
    if (continuous_validation_ && heading_violation) {
        logComplianceViolation("FCC-1.2-HDG", "Heading error " +
            std::to_string(sample.heading_error) + " degrees exceeds hold tolerance");
    }
    std::lock_guard<std::mutex> lock(samples_mutex_);
    if (altitude_violation) {
        ++altitude_violations_;
        ++requirement_violations_["FCC-1.2-ALT"];
    }
    if (heading_violation) {
        ++heading_violations_;
        ++requirement_violations_["FCC-1.2-HDG"];
    }
    samples_.push_back(sample);
    if (samples_.size() > max_samples_) {
        samples_.pop_front();
    }
    metrics_valid_ = false;
    last_validation_time_ = timestamp;
    return StatusCode::OK;
}

TrackingAccuracyMetrics FCCTrackingAccuracyValidator::getMetrics() const {
    std::lock_guard<std::mutex> metrics_lock(metrics_mutex_);
    
    if (!metrics_valid_) {
        calculateMetrics();
    }
    
    return cached_metrics_;
}

void FCCTrackingAccuracyValidator::calculateMetrics() const {
    std::lock_guard<std::mutex> samples_lock(samples_mutex_);
    
    TrackingAccuracyMetrics metrics = {};
    
    if (samples_.empty()) {
        cached_metrics_ = metrics;
        metrics_valid_ = true;
        return;
    }
    
    // Convert deque to vector for easier processing
    std::vector<TrackingAccuracySample> all_samples(samples_.begin(), samples_.end());
    
    // Filter for steady cruise conditions
    auto steady_cruise_samples = filterSteadyCruiseSamples(all_samples);
    
    // Calculate altitude metrics
    std::vector<double> altitude_errors;
    size_t altitude_compliant = 0;
    
    for (const auto& sample : steady_cruise_samples) {
        if (!sample.altitude_hold) continue;
        altitude_errors.push_back(sample.altitude_error);
        if (sample.altitude_within_spec) {
            altitude_compliant++;
        }
    }
    
    if (!altitude_errors.empty()) {
        metrics.altitude_mean_error = std::accumulate(altitude_errors.begin(), 
            altitude_errors.end(), 0.0) / altitude_errors.size();
        
        double variance = 0.0;
        for (double error : altitude_errors) {
            variance += std::pow(error - metrics.altitude_mean_error, 2);
        }
        metrics.altitude_std_deviation = std::sqrt(variance / altitude_errors.size());
        
        metrics.altitude_max_error = *std::max_element(altitude_errors.begin(), 
            altitude_errors.end());
        
        metrics.altitude_rms_error = calculateRmsError(altitude_errors);
        
        metrics.altitude_compliance_rate = 
            static_cast<double>(altitude_compliant) / altitude_errors.size();
    }
    
    // Calculate heading metrics
    std::vector<double> heading_errors;
    size_t heading_compliant = 0;
    
    for (const auto& sample : all_samples) {
        if (!sample.heading_hold) continue;
        heading_errors.push_back(sample.heading_error);
        if (sample.heading_within_spec) {
            heading_compliant++;
        }
    }
    
    if (!heading_errors.empty()) {
        metrics.heading_mean_error = std::accumulate(heading_errors.begin(), 
            heading_errors.end(), 0.0) / heading_errors.size();
        
        double variance = 0.0;
        for (double error : heading_errors) {
            variance += std::pow(error - metrics.heading_mean_error, 2);
        }
        metrics.heading_std_deviation = std::sqrt(variance / heading_errors.size());
        
        metrics.heading_max_error = *std::max_element(heading_errors.begin(), 
            heading_errors.end());
        
        metrics.heading_rms_error = calculateRmsError(heading_errors);
        
        metrics.heading_compliance_rate = 
            static_cast<double>(heading_compliant) / heading_errors.size();
    }
    
    // Combined metrics
    size_t combined_compliant = 0;
    for (const auto& sample : steady_cruise_samples) {
        if (sample.altitude_within_spec && sample.heading_within_spec) {
            combined_compliant++;
        }
    }
    
    if (!steady_cruise_samples.empty()) {
        metrics.combined_compliance_rate = 
            static_cast<double>(combined_compliant) / steady_cruise_samples.size();
    }
    
    metrics.altitude_samples = altitude_errors.size();
    metrics.heading_samples = heading_errors.size();
    metrics.total_samples = all_samples.size();
    metrics.steady_cruise_samples = steady_cruise_samples.size();
    
    if (!all_samples.empty()) {
        auto duration = all_samples.back().timestamp - all_samples.front().timestamp;
        metrics.analysis_duration = duration;
    }
    
    cached_metrics_ = metrics;
    metrics_valid_ = true;
    last_metrics_update_ = std::chrono::steady_clock::now();
}

std::vector<TrackingAccuracySample> FCCTrackingAccuracyValidator::filterSteadyCruiseSamples(
    const std::vector<TrackingAccuracySample>& samples) const {
    
    std::vector<TrackingAccuracySample> filtered;
    
    for (const auto& sample : samples) {
        // Steady cruise conditions: cruise phase with no more than moderate turbulence
        if (sample.flight_phase == FlightPhase::CRUISE && 
            sample.turbulence_level <= MODERATE_TURBULENCE_THRESHOLD) {
            filtered.push_back(sample);
        }
    }
    
    return filtered;
}

double FCCTrackingAccuracyValidator::calculateRmsError(const std::vector<double>& errors) const {
    if (errors.empty()) return 0.0;
    
    double sum_squares = 0.0;
    for (double error : errors) {
        sum_squares += error * error;
    }
    
    return std::sqrt(sum_squares / errors.size());
}

bool FCCTrackingAccuracyValidator::validateAltitudeAccuracy() const {
    auto metrics = getMetrics();
    
    if (metrics.altitude_samples < MIN_SAMPLES_FOR_VALIDATION) {
        AP_LOG_WARNING(Subsystem::FLIGHT_CONTROL,
            "Insufficient samples for altitude accuracy validation: " + 
            std::to_string(metrics.altitude_samples) + " < " +
            std::to_string(MIN_SAMPLES_FOR_VALIDATION));
        return false;
    }
    
    bool compliant = metrics.altitude_compliance_rate == 1.0 && altitude_violations_ == 0;
    
    if (!compliant) {
        AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL,
            "Altitude accuracy validation FAILED: Compliance rate " + 
            std::to_string(metrics.altitude_compliance_rate * 100) + "% < " + 
            std::to_string(MIN_COMPLIANCE_RATE * 100) + "% required");
    } else {
        AP_LOG_INFO(Subsystem::FLIGHT_CONTROL,
            "Altitude accuracy validation PASSED: Compliance rate " + 
            std::to_string(metrics.altitude_compliance_rate * 100) + "%");
    }
    
    return compliant;
}

bool FCCTrackingAccuracyValidator::validateHeadingAccuracy() const {
    auto metrics = getMetrics();
    
    if (metrics.heading_samples < MIN_SAMPLES_FOR_VALIDATION) {
        AP_LOG_WARNING(Subsystem::FLIGHT_CONTROL,
            "Insufficient samples for heading accuracy validation: " + 
            std::to_string(metrics.heading_samples) + " < " +
            std::to_string(MIN_SAMPLES_FOR_VALIDATION));
        return false;
    }
    
    bool compliant = metrics.heading_compliance_rate == 1.0 && heading_violations_ == 0;
    
    if (!compliant) {
        AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL,
            "Heading accuracy validation FAILED: Compliance rate " + 
            std::to_string(metrics.heading_compliance_rate * 100) + "% < " + 
            std::to_string(MIN_COMPLIANCE_RATE * 100) + "% required");
    } else {
        AP_LOG_INFO(Subsystem::FLIGHT_CONTROL,
            "Heading accuracy validation PASSED: Compliance rate " + 
            std::to_string(metrics.heading_compliance_rate * 100) + "%");
    }
    
    return compliant;
}

bool FCCTrackingAccuracyValidator::validateCombinedAccuracy() const {
    return validateAltitudeAccuracy() && validateHeadingAccuracy();
}

bool FCCTrackingAccuracyValidator::generateCertificationReport(const std::string& filename) const {
    std::ofstream report(filename);
    if (!report.is_open()) {
        AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL, 
            "Failed to create certification report: " + filename);
        return false;
    }
    
    auto metrics = getMetrics();
    if (metrics.total_samples == 0) {
        return fcc_report::writeUnavailable(report, "Tracking accuracy");
    }
    auto evidence = generateCertificationEvidence();
    
    report << "=============================================================\n";
    report << "FCC TRACKING ACCURACY CERTIFICATION REPORT\n";
    report << "DO-178C DAL A Compliance Evidence\n";
    report << "=============================================================\n\n";
    
    report << "Report Generated: " << fcc_report::generatedAt() << "\n";
    report << "Analysis Duration: " << 
        std::chrono::duration_cast<std::chrono::hours>(metrics.analysis_duration).count() 
        << " hours\n";
    report << "Total Samples: " << metrics.total_samples << "\n";
    report << "Steady Cruise Samples: " << metrics.steady_cruise_samples << "\n\n";
    
    report << "REQUIREMENTS COMPLIANCE\n";
    report << "=======================\n";
    report << "FCC-1.2: Tracking Accuracy Requirements\n";
    report << "  - Altitude Hold: ±50 ft in steady cruise\n";
    report << "  - Heading Hold: ±2° in steady cruise\n\n";
    
    report << "ALTITUDE ACCURACY ANALYSIS\n";
    report << "==========================\n";
    report << std::fixed << std::setprecision(2);
    report << "Mean Error: " << metrics.altitude_mean_error << " ft\n";
    report << "Std Deviation: " << metrics.altitude_std_deviation << " ft\n";
    report << "Max Error: " << metrics.altitude_max_error << " ft\n";
    report << "RMS Error: " << metrics.altitude_rms_error << " ft\n";
    report << "Compliance Rate: " << metrics.altitude_compliance_rate * 100 << "%\n";
    report << "Requirement Status: " << 
        (validateAltitudeAccuracy() ? "PASS" : "FAIL") << "\n\n";
    
    report << "HEADING ACCURACY ANALYSIS\n";
    report << "=========================\n";
    report << "Mean Error: " << metrics.heading_mean_error << "°\n";
    report << "Std Deviation: " << metrics.heading_std_deviation << "°\n";
    report << "Max Error: " << metrics.heading_max_error << "°\n";
    report << "RMS Error: " << metrics.heading_rms_error << "°\n";
    report << "Compliance Rate: " << metrics.heading_compliance_rate * 100 << "%\n";
    report << "Requirement Status: " << 
        (validateHeadingAccuracy() ? "PASS" : "FAIL") << "\n\n";
    
    report << "COMBINED ACCURACY ANALYSIS\n";
    report << "==========================\n";
    report << "Combined Compliance Rate: " << metrics.combined_compliance_rate * 100 << "%\n";
    report << "Overall Status: " << 
        (validateCombinedAccuracy() ? "PASS" : "FAIL") << "\n\n";
    
    report << "CERTIFICATION EVIDENCE\n";
    report << "======================\n";
    fcc_report::writeMetadata(report, evidence);
    
    report << "VIOLATIONS LOG\n";
    report << "==============\n";
    std::lock_guard<std::mutex> samples_lock(samples_mutex_);
    for (const auto& [req_id, count] : requirement_violations_) {
        report << req_id << ": " << count << " violations\n";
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

std::map<std::string, bool> FCCTrackingAccuracyValidator::getComplianceStatus() const {
    std::map<std::string, bool> status;
    
    status["FCC-1.2-ALT"] = validateAltitudeAccuracy();
    status["FCC-1.2-HDG"] = validateHeadingAccuracy();
    status["FCC-1.2-COMBINED"] = status["FCC-1.2-ALT"] && status["FCC-1.2-HDG"];
    return status;
}

void FCCTrackingAccuracyValidator::clearSamples() {
    std::lock_guard<std::mutex> lock(samples_mutex_);
    samples_.clear();
    metrics_valid_ = false;
    altitude_violations_ = 0;
    heading_violations_ = 0;
    requirement_violations_.clear();
}

size_t FCCTrackingAccuracyValidator::getSampleCount() const {
    std::lock_guard<std::mutex> lock(samples_mutex_);
    return samples_.size();
}

std::vector<TrackingAccuracySample> FCCTrackingAccuracyValidator::getSamplesForPhase(
    FlightPhase phase) const {
    
    std::lock_guard<std::mutex> lock(samples_mutex_);
    std::vector<TrackingAccuracySample> filtered;
    
    for (const auto& sample : samples_) {
        if (sample.flight_phase == phase) {
            filtered.push_back(sample);
        }
    }
    
    return filtered;
}

void FCCTrackingAccuracyValidator::setContinuousValidation(bool enabled) {
    continuous_validation_ = enabled;
    
    if (enabled) {
        AP_LOG_INFO(Subsystem::FLIGHT_CONTROL,
            "Continuous tracking accuracy validation enabled");
    }
}

TimePoint FCCTrackingAccuracyValidator::getLastValidationTime() const {
    std::lock_guard<std::mutex> lock(samples_mutex_);
    return last_validation_time_;
}

certification::CertificationEvidence FCCTrackingAccuracyValidator::generateCertificationEvidence() const {
    return fcc_report::metadata("PR-FCC-03 PR-FCC-04",
        "FCC Tracking Accuracy Validation");
}

void FCCTrackingAccuracyValidator::logComplianceViolation(
    const std::string& requirement_id,
    const std::string& violation_details) {
    
    AP_LOG_WARNING(Subsystem::FLIGHT_CONTROL,
        "Compliance violation [" + requirement_id + "]: " + violation_details);
    
    // In production, this would also:
    // - Write to certification audit log
    // - Trigger alerts if violation rate exceeds threshold
    // - Update real-time monitoring dashboard
}

} // namespace ap