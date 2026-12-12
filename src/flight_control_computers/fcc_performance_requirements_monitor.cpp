#include "fcc_performance_requirements_monitor.h"
#include "logger.h"
#include "fcc_report_metadata.h"
#include "subsystem_errors.h"
#include <fstream>
#include <iomanip>
#include <sstream>
#include <algorithm>
#include <numeric>
#include <cmath>
#include <filesystem>

namespace ap {

FCCPerformanceRequirementsMonitor::FCCPerformanceRequirementsMonitor()
    : initialized_(false),
      continuous_monitoring_active_(false),
      shutdown_requested_(false),
      alert_notifications_enabled_(true) {

    // Initialize requirement violations tracking
    requirement_violations_["FCC-1.2-ALT-CONTINUOUS"] = 0;
    requirement_violations_["FCC-1.2-HDG-CONTINUOUS"] = 0;
    requirement_violations_["FCC-1.2-CPU-HEADROOM"] = 0;

    // Initialize current status
    current_status_ = {};
    current_status_.all_requirements_met = false;
    current_status_.last_update = std::chrono::steady_clock::now();
}

FCCPerformanceRequirementsMonitor::~FCCPerformanceRequirementsMonitor() {
    stopContinuousMonitoring();
}

StatusCode FCCPerformanceRequirementsMonitor::initialize(
    std::shared_ptr<FCCTrackingAccuracyValidator> tracking_validator,
    std::shared_ptr<FCCCpuUtilizationMonitor> cpu_monitor,
    std::shared_ptr<FCCLoopDelayValidator> delay_validator) {
    std::lock_guard<std::mutex> lifecycle(lifecycle_mutex_);
    if (continuous_monitoring_active_) {
        return StatusCode::ERROR_INVALID_STATE;
    }

    AP_REQUIREMENT_TRACE("FCC-1.2", "Initialize continuous performance requirements monitoring");

    if (!tracking_validator || !cpu_monitor) {
        AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL,
            "Invalid component pointers provided to performance monitor");
        return StatusCode::ERROR_INVALID_PARAMETER;
    }

    tracking_validator_ = tracking_validator;
    cpu_monitor_ = cpu_monitor;
    delay_validator_ = std::move(delay_validator);

    // Enable continuous validation on components
    tracking_validator_->setContinuousValidation(true);
    cpu_monitor_->setContinuousMonitoring(true);

    initialized_ = true;

    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL,
        "FCC Performance Requirements Monitor initialized successfully");

    return StatusCode::OK;
}

StatusCode FCCPerformanceRequirementsMonitor::startContinuousMonitoring() {
    std::lock_guard<std::mutex> lifecycle(lifecycle_mutex_);
    if (!initialized_) {
        return StatusCode::ERROR_NOT_INITIALIZED;
    }
    if (continuous_monitoring_active_) {
        return StatusCode::OK;
    }
    shutdown_requested_ = false;
    try {
        monitor_thread_ = std::make_unique<std::thread>(
            &FCCPerformanceRequirementsMonitor::continuousMonitoringThread, this);
    } catch (const std::exception& error) {
        AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL,
                     std::string("Cannot start FCC monitoring. ") + error.what());
        return StatusCode::ERROR_GENERAL;
    }
    continuous_monitoring_active_ = true;
    return StatusCode::OK;
}

StatusCode FCCPerformanceRequirementsMonitor::stopContinuousMonitoring() {
    std::lock_guard<std::mutex> lifecycle(lifecycle_mutex_);
    if (!continuous_monitoring_active_) {
        return StatusCode::OK;
    }
    if (monitor_thread_->get_id() == std::this_thread::get_id()) {
        return StatusCode::ERROR_INVALID_STATE;
    }
    continuous_monitoring_active_ = false;
    while (recording_.test_and_set(std::memory_order_acquire)) {
        std::this_thread::yield();
    }
    {
        std::lock_guard<std::mutex> lock(wait_mutex_);
        shutdown_requested_ = true;
    }
    recording_.clear(std::memory_order_release);
    stop_requested_.notify_one();
    monitor_thread_->join();
    monitor_thread_.reset();
    return StatusCode::OK;
}

bool FCCPerformanceRequirementsMonitor::recordCycle(const FCCCycleObservation& observation) noexcept {
    if (recording_.test_and_set(std::memory_order_acquire)) {
        lost_observations_.fetch_add(1, std::memory_order_relaxed);
        return false;
    }
    const auto write = write_index_.load(std::memory_order_relaxed);
    const auto next = (write + 1) % CAPACITY;
    const bool available = continuous_monitoring_active_ &&
        next != read_index_.load(std::memory_order_acquire);
    if (available) {
        observations_[write] = observation;
        write_index_.store(next, std::memory_order_release);
    } else {
        lost_observations_.fetch_add(1, std::memory_order_relaxed);
    }
    recording_.clear(std::memory_order_release);
    return available;
}

void FCCPerformanceRequirementsMonitor::consumeObservations() {
    auto read = read_index_.load(std::memory_order_relaxed);
    const auto end = write_index_.load(std::memory_order_acquire);
    while (read != end) {
        const auto observation = observations_[read];
        read = (read + 1) % CAPACITY;
        read_index_.store(read, std::memory_order_release);
        try {
            recordObservation(observation);
        } catch (const std::exception& error) {
            lost_observations_.fetch_add(1, std::memory_order_relaxed);
            AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL,
                         std::string("Cannot store FCC observation. ") + error.what());
        }
    }
}

void FCCPerformanceRequirementsMonitor::recordObservation(const FCCCycleObservation& value) {
    phase_ = value.phase;
    bool success = true;
    if (value.cpu_percent) {
        CpuUtilizationSample cpu{};
        cpu.timestamp = value.cycle_end;
        cpu.utilization_percent = *value.cpu_percent;
        cpu.flight_phase = value.phase;
        cpu.autopilot_mode = value.mode;
        cpu.protection_active = value.protection_active;
        cpu.cycle_time = value.execution_ms;
        success = cpu_monitor_->recordMeasurement(cpu) == StatusCode::OK;
    }
    if (value.sensor_input != TimePoint{} && value.actuator_sent != TimePoint{}) {
        if (!delay_validator_ || value.actuator_sent < value.sensor_input ||
            delay_validator_->startMeasurement(value.cycle_id, value.sensor_input) != StatusCode::OK ||
            delay_validator_->recordTimestamp(value.cycle_id, DelayMeasurementPoint::ACTUATOR_COMMAND_SENT,
                                              value.actuator_sent) != StatusCode::OK ||
            delay_validator_->completeMeasurement(value.cycle_id, value.phase, value.mode,
                                                  value.protection_active) != StatusCode::OK) {
            success = false;
        }
        if (value.altitude_hold || value.heading_hold) {
            const bool nominal = value.conditions == EnvironmentalCondition::CALM ||
                value.conditions == EnvironmentalCondition::LIGHT_TURBULENCE ||
                value.conditions == EnvironmentalCondition::MODERATE_TURBULENCE;
            if (nominal) {
                const auto level = value.conditions == EnvironmentalCondition::CALM ? 0.0 :
                    (value.conditions == EnvironmentalCondition::LIGHT_TURBULENCE ? 0.25 :
                        FCCTrackingAccuracyValidator::MODERATE_TURBULENCE_THRESHOLD);
                const auto status = tracking_validator_->recordSample(
                    value.target_altitude, value.altitude, value.target_heading, value.heading,
                    value.phase, level, WindConditions{}, value.altitude_hold, value.heading_hold,
                    value.sensor_input);
                success = success && status == StatusCode::OK;
            }
        }
    }
    if (!success) {
        lost_observations_.fetch_add(1, std::memory_order_relaxed);
    }
}

void FCCPerformanceRequirementsMonitor::continuousMonitoringThread() {
    using Clock = std::chrono::steady_clock;
    auto next_check = Clock::now() + std::chrono::seconds(1);
    while (!shutdown_requested_) {
        consumeObservations();
        const auto now = Clock::now();
        if (now >= next_check) {
            try {
                checkAltitudeHoldAccuracy();
                checkHeadingHoldAccuracy();
                checkCpuUtilizationHeadroom();
                clearExpiredAlerts();
                std::lock_guard<std::mutex> lock(status_mutex_);
                current_status_.last_update = now;
            } catch (const std::exception& error) {
                lost_observations_.fetch_add(1, std::memory_order_relaxed);
                AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL,
                             std::string("FCC performance check failed. ") + error.what());
            }
            next_check = now + std::chrono::seconds(1);
        }
        std::unique_lock<std::mutex> lock(wait_mutex_);
        stop_requested_.wait_for(lock, std::chrono::milliseconds(50),
            [this] { return shutdown_requested_.load(); });
    }
    consumeObservations();
}

void FCCPerformanceRequirementsMonitor::checkAltitudeHoldAccuracy() {
    auto metrics = tracking_validator_->getMetrics();
    auto now = std::chrono::steady_clock::now();

    // Get recent samples for real-time analysis
    auto samples = tracking_validator_->getSamplesForPhase(FlightPhase::CRUISE);

    // Calculate violations in the last minute
    size_t recent_violations = 0;
    for (const auto& sample : samples) {
        auto age = std::chrono::duration_cast<std::chrono::seconds>(
            now - sample.timestamp).count();

        if (age >= 0 && age <= std::chrono::seconds(CONTINUOUS_MONITOR_WINDOW_SEC).count() &&
            sample.altitude_hold && !sample.altitude_within_spec) {
            recent_violations++;
        }
    }

    // Update altitude trend data
    double trend;
    {
        std::lock_guard<std::mutex> lock(trend_mutex_);
        altitude_trend_data_.values.push_back({now, metrics.altitude_mean_error});

        // Keep only recent trend data
        while (!altitude_trend_data_.values.empty()) {
            auto age = std::chrono::duration_cast<std::chrono::seconds>(
                now - altitude_trend_data_.values.front().first).count();

            if (age > std::chrono::seconds(TREND_ANALYSIS_WINDOW_SEC).count()) {
                altitude_trend_data_.values.pop_front();
            } else {
                break;
            }
        }

        // Calculate trend
        trend = altitude_trend_data_.calculate_trend();
    }

    // Update status
    {
        std::lock_guard<std::mutex> lock(status_mutex_);
        current_status_.altitude_accuracy_compliant =
            metrics.altitude_samples > 0 && metrics.altitude_compliance_rate == 1.0;
        current_status_.altitude_accuracy_current = metrics.altitude_mean_error;
        current_status_.altitude_accuracy_trend = trend;
        current_status_.altitude_violations_last_minute = recent_violations;
    }

    // Check for violations requiring alerts
    if (metrics.altitude_mean_error > ALTITUDE_HOLD_ACCURACY_REQ) {
        auto alert = createAlert(
            "FCC-1.2-ALT-CONTINUOUS",
            "ALTITUDE_ACCURACY_VIOLATION",
            "Altitude hold accuracy exceeds ±50ft requirement during operation",
            metrics.altitude_mean_error,
            ALTITUDE_HOLD_ACCURACY_REQ,
            true  // Critical
        );
        triggerAlert(alert);

        logPerformanceViolation("FCC-1.2-ALT-CONTINUOUS",
            "Mean altitude error: " + std::to_string(metrics.altitude_mean_error) +
            "ft, Compliance rate: " + std::to_string(metrics.altitude_compliance_rate * 100) + "%");
    }

    // Warn if trending toward violation
    if (trend > 0 && metrics.altitude_mean_error > 40.0) {  // 80% of limit
        auto alert = createAlert(
            "FCC-1.2-ALT-CONTINUOUS",
            "ALTITUDE_ACCURACY_DEGRADING",
            "Altitude hold accuracy trending toward limit",
            metrics.altitude_mean_error,
            ALTITUDE_HOLD_ACCURACY_REQ,
            false  // Warning
        );
        triggerAlert(alert);
    }
}

void FCCPerformanceRequirementsMonitor::checkHeadingHoldAccuracy() {
    auto metrics = tracking_validator_->getMetrics();
    auto now = std::chrono::steady_clock::now();

    // Get recent samples for real-time analysis
    auto samples = tracking_validator_->getSamplesForPhase(FlightPhase::CRUISE);

    // Calculate violations in the last minute
    size_t recent_violations = 0;
    for (const auto& sample : samples) {
        auto age = std::chrono::duration_cast<std::chrono::seconds>(
            now - sample.timestamp).count();

        if (age >= 0 && age <= std::chrono::seconds(CONTINUOUS_MONITOR_WINDOW_SEC).count() &&
            sample.heading_hold && !sample.heading_within_spec) {
            recent_violations++;
        }
    }

    // Update heading trend data
    double trend;
    {
        std::lock_guard<std::mutex> lock(trend_mutex_);
        heading_trend_data_.values.push_back({now, metrics.heading_mean_error});

        // Keep only recent trend data
        while (!heading_trend_data_.values.empty()) {
            auto age = std::chrono::duration_cast<std::chrono::seconds>(
                now - heading_trend_data_.values.front().first).count();

            if (age > std::chrono::seconds(TREND_ANALYSIS_WINDOW_SEC).count()) {
                heading_trend_data_.values.pop_front();
            } else {
                break;
            }
        }

        // Calculate trend
        trend = heading_trend_data_.calculate_trend();
    }

    // Update status
    {
        std::lock_guard<std::mutex> lock(status_mutex_);
        current_status_.heading_accuracy_compliant =
            metrics.heading_samples > 0 && metrics.heading_compliance_rate == 1.0;
        current_status_.heading_accuracy_current = metrics.heading_mean_error;
        current_status_.heading_accuracy_trend = trend;
        current_status_.heading_violations_last_minute = recent_violations;
    }

    // Check for violations requiring alerts
    if (metrics.heading_mean_error > HEADING_HOLD_ACCURACY_REQ) {
        auto alert = createAlert(
            "FCC-1.2-HDG-CONTINUOUS",
            "HEADING_ACCURACY_VIOLATION",
            "Heading hold accuracy exceeds ±2° requirement during operation",
            metrics.heading_mean_error,
            HEADING_HOLD_ACCURACY_REQ,
            true  // Critical
        );
        triggerAlert(alert);

        logPerformanceViolation("FCC-1.2-HDG-CONTINUOUS",
            "Mean heading error: " + std::to_string(metrics.heading_mean_error) +
            "°, Compliance rate: " + std::to_string(metrics.heading_compliance_rate * 100) + "%");
    }
}

void FCCPerformanceRequirementsMonitor::checkCpuUtilizationHeadroom() {
    auto cpu_stats = cpu_monitor_->getStatistics();
    auto current_utilization = cpu_monitor_->getCurrentUtilization();
    auto now = std::chrono::steady_clock::now();

    // Calculate headroom
    const auto peak = cpu_monitor_->getPeakSince(
        now - std::chrono::seconds(CONTINUOUS_MONITOR_WINDOW_SEC));
    const double headroom = cpu_stats.total_samples ? 100.0 - cpu_stats.max_utilization : 0.0;
    bool sufficient_headroom = cpu_stats.total_samples > 0 && headroom >= MIN_CPU_HEADROOM_REQ;

    // Update CPU trend data
    {
        std::lock_guard<std::mutex> lock(trend_mutex_);
        cpu_trend_data_.values.push_back({now, current_utilization});

        // Keep only recent trend data
        while (!cpu_trend_data_.values.empty()) {
            auto age = std::chrono::duration_cast<std::chrono::seconds>(
                now - cpu_trend_data_.values.front().first).count();

            if (age > std::chrono::seconds(TREND_ANALYSIS_WINDOW_SEC).count()) {
                cpu_trend_data_.values.pop_front();
            } else {
                break;
            }
        }
    }
    // Update status
    {
        std::lock_guard<std::mutex> lock(status_mutex_);
        current_status_.cpu_headroom_compliant = sufficient_headroom;
        current_status_.cpu_utilization_current = current_utilization;
        current_status_.cpu_utilization_peak_last_minute = peak;
        current_status_.cpu_headroom_percent = headroom;
    }

    // Check for insufficient headroom
    if (cpu_stats.total_samples > 0 && !sufficient_headroom) {
        auto alert = createAlert(
            "FCC-1.2-CPU-HEADROOM",
            "INSUFFICIENT_CPU_HEADROOM",
            "CPU utilization exceeds 70% limit - insufficient headroom for fault detection",
            cpu_stats.max_utilization,
            MAX_CPU_UTILIZATION_REQ,
            true  // Critical
        );
        triggerAlert(alert);

        logPerformanceViolation("FCC-1.2-CPU-HEADROOM",
            "Peak CPU utilization: " + std::to_string(cpu_stats.max_utilization) +
            "%, Available headroom: " + std::to_string(headroom) + "%");
    }

    // Warn if approaching limit
    if (cpu_stats.p95_utilization > 65.0) {  // Warning threshold
        auto alert = createAlert(
            "FCC-1.2-CPU-HEADROOM",
            "CPU_UTILIZATION_HIGH",
            "CPU utilization approaching 70% limit",
            cpu_stats.p95_utilization,
            MAX_CPU_UTILIZATION_REQ,
            false  // Warning
        );
        triggerAlert(alert);
    }
}

PerformanceAlert FCCPerformanceRequirementsMonitor::createAlert(
    const std::string& req_id,
    const std::string& type,
    const std::string& desc,
    double measured,
    double required,
    bool critical) {

    PerformanceAlert alert;
    alert.timestamp = std::chrono::steady_clock::now();
    alert.requirement_id = req_id;
    alert.alert_type = type;
    alert.description = desc;
    alert.measured_value = measured;
    alert.required_value = required;
    alert.is_critical = critical;

    alert.flight_phase = phase_.load();
    return alert;
}

void FCCPerformanceRequirementsMonitor::triggerAlert(const PerformanceAlert& alert) {
    std::function<void(const PerformanceAlert&)> callback;
    {
        std::lock_guard<std::mutex> lock(alerts_mutex_);

        // Check if similar alert already active
        auto it = std::find_if(active_alerts_.begin(), active_alerts_.end(),
            [&alert](const PerformanceAlert& existing) {
                return existing.requirement_id == alert.requirement_id &&
                       existing.alert_type == alert.alert_type;
            });

        if (it != active_alerts_.end()) {
            // Update existing alert
            *it = alert;
        } else {
            // Add new alert
            active_alerts_.push_back(alert);
        }
        callback = alert_callback_;
        requirement_violations_[alert.requirement_id]++;
        last_violation_time_[alert.requirement_id] = alert.timestamp;
        std::lock_guard<std::mutex> status_lock(status_mutex_);
        current_status_.active_alerts = active_alerts_.size();
    }

    // Log alert
    AP_LOG_WARNING(Subsystem::FLIGHT_CONTROL,
        "Performance Alert [" + alert.requirement_id + "] " + alert.alert_type +
        ": " + alert.description);

    // Call alert callback if enabled
    if (alert_notifications_enabled_ && callback) {
        callback(alert);
    }
}

void FCCPerformanceRequirementsMonitor::clearExpiredAlerts() {
    std::lock_guard<std::mutex> lock(alerts_mutex_);

    auto now = std::chrono::steady_clock::now();

    // Remove alerts older than 5 minutes
    active_alerts_.erase(
        std::remove_if(active_alerts_.begin(), active_alerts_.end(),
            [&now](const PerformanceAlert& alert) {
                auto age = std::chrono::duration_cast<std::chrono::minutes>(
                    now - alert.timestamp).count();
                return age > 5;
            }),
        active_alerts_.end()
    );

    std::lock_guard<std::mutex> status_lock(status_mutex_);
    current_status_.active_alerts = active_alerts_.size();
}

PerformanceRequirementsStatus FCCPerformanceRequirementsMonitor::getStatus() const {
    std::lock_guard<std::mutex> lock(status_mutex_);

    auto status = current_status_;
    status.all_requirements_met = status.altitude_accuracy_compliant &&
        status.heading_accuracy_compliant && status.cpu_headroom_compliant && getLostObservationCount() == 0;
    return status;
}

bool FCCPerformanceRequirementsMonitor::isAltitudeAccuracyCompliant() const {
    std::lock_guard<std::mutex> lock(status_mutex_);
    return current_status_.altitude_accuracy_compliant;
}

bool FCCPerformanceRequirementsMonitor::isHeadingAccuracyCompliant() const {
    std::lock_guard<std::mutex> lock(status_mutex_);
    return current_status_.heading_accuracy_compliant;
}

bool FCCPerformanceRequirementsMonitor::isCpuHeadroomSufficient() const {
    std::lock_guard<std::mutex> lock(status_mutex_);
    return current_status_.cpu_headroom_compliant;
}

std::vector<PerformanceAlert> FCCPerformanceRequirementsMonitor::getActiveAlerts() const {
    std::lock_guard<std::mutex> lock(alerts_mutex_);
    return active_alerts_;
}

bool FCCPerformanceRequirementsMonitor::generateCertificationEvidence(
    const std::string& output_dir) {

    if (!initialized_) {
        AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL,
            "Performance monitor not initialized");
        return false;
    }

    // Create output directory
    std::filesystem::create_directories(output_dir);

    bool success = true;

    // Generate tracking accuracy report
    std::string tracking_report = output_dir + "/FCC_Tracking_Accuracy_Certification.txt";
    if (!generateTrackingAccuracyReport(tracking_report)) {
        success = false;
    }

    // Generate CPU headroom report
    std::string cpu_report = output_dir + "/FCC_CPU_Headroom_Certification.txt";
    if (!generateCpuHeadroomReport(cpu_report)) {
        success = false;
    }

    // Generate combined performance report
    std::string combined_report = output_dir + "/FCC_Performance_Requirements_Summary.txt";
    std::ofstream report(combined_report);
    if (report.is_open()) {
        report << "=============================================================\n";
        report << "FCC PERFORMANCE REQUIREMENTS CERTIFICATION SUMMARY\n";
        report << "DO-178C DAL A/B Compliance Evidence\n";
        report << "=============================================================\n\n";

        report << "Report Generated: " << fcc_report::generatedAt() << "\n\n";

        report << "COMPLIANCE STATUS SUMMARY\n";
        report << "========================\n";
        report << getComplianceSummary() << "\n\n";

        report << "PERFORMANCE TRENDS\n";
        report << "==================\n";
        auto trends = getPerformanceTrends();
        for (const auto& [metric, trend] : trends) {
            report << metric << ": ";
            if (trend > 0) report << "Degrading";
            else if (trend < 0) report << "Improving";
            else report << "Stable";
            report << " (trend: " << std::fixed << std::setprecision(3)
                  << trend << ")\n";
        }

        report << "\nVIOLATION HISTORY\n";
        report << "=================\n";
        std::lock_guard<std::mutex> lock(alerts_mutex_);
        for (const auto& [req_id, count] : requirement_violations_) {
            report << req_id << ": " << count << " violations";

            auto it = last_violation_time_.find(req_id);
            if (it != last_violation_time_.end()) {
                report << " (last: " << fcc_report::sampleTime(it->second) << ")";
            }
            report << "\n";
        }

        report.close();
        if (!report) success = false;
    } else {
        success = false;
    }

    if (success) {
        AP_LOG_INFO(Subsystem::FLIGHT_CONTROL,
            "Certification evidence generated successfully in: " + output_dir);
    }

    return success;
}

bool FCCPerformanceRequirementsMonitor::generateTrackingAccuracyReport(
    const std::string& filename) {

    std::ofstream report(filename);
    if (!report.is_open()) {
        AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL,
            "Failed to create tracking accuracy report: " + filename);
        return false;
    }

    auto status = getStatus();
    auto tracking_metrics = tracking_validator_->getMetrics();
    if (tracking_metrics.total_samples == 0) {
        return fcc_report::writeUnavailable(report, "Hold accuracy monitoring");
    }

    report << "=============================================================\n";
    report << "FCC TRACKING ACCURACY CERTIFICATION REPORT\n";
    report << "Continuous Operation Monitoring Evidence\n";
    report << "=============================================================\n\n";

    report << "Report Generated: " << fcc_report::generatedAt() << "\n";
    report << "Monitoring Duration: " <<
        std::chrono::duration_cast<std::chrono::hours>(
            tracking_metrics.analysis_duration).count() << " hours\n\n";

    report << "CONTINUOUS MONITORING RESULTS\n";
    report << "============================\n";
    report << "Real-time Compliance Monitoring: ACTIVE\n";
    report << "Monitoring Frequency: 1 Hz\n";
    report << "Trend Analysis Window: 5 minutes\n\n";

    report << "ALTITUDE HOLD ACCURACY (±50ft requirement)\n";
    report << "==========================================\n";
    report << std::fixed << std::setprecision(2);
    report << "Current Mean Error: " << status.altitude_accuracy_current << " ft\n";
    report << "Compliance Status: " <<
        (status.altitude_accuracy_compliant ? "COMPLIANT" : "NON-COMPLIANT") << "\n";
    report << "Violations (last minute): " << status.altitude_violations_last_minute << "\n";
    report << "Performance Trend: ";
    if (status.altitude_accuracy_trend > 0) report << "DEGRADING";
    else if (status.altitude_accuracy_trend < 0) report << "IMPROVING";
    else report << "STABLE";
    report << "\n\n";

    report << "Statistical Analysis:\n";
    report << "  Mean Error: " << tracking_metrics.altitude_mean_error << " ft\n";
    report << "  Std Deviation: " << tracking_metrics.altitude_std_deviation << " ft\n";
    report << "  Max Error: " << tracking_metrics.altitude_max_error << " ft\n";
    report << "  RMS Error: " << tracking_metrics.altitude_rms_error << " ft\n";
    report << "  Compliance Rate: " << tracking_metrics.altitude_compliance_rate * 100 << "%\n\n";

    report << "HEADING HOLD ACCURACY (±2° requirement)\n";
    report << "=======================================\n";
    report << "Current Mean Error: " << status.heading_accuracy_current << "°\n";
    report << "Compliance Status: " <<
        (status.heading_accuracy_compliant ? "COMPLIANT" : "NON-COMPLIANT") << "\n";
    report << "Violations (last minute): " << status.heading_violations_last_minute << "\n";
    report << "Performance Trend: ";
    if (status.heading_accuracy_trend > 0) report << "DEGRADING";
    else if (status.heading_accuracy_trend < 0) report << "IMPROVING";
    else report << "STABLE";
    report << "\n\n";

    report << "Statistical Analysis:\n";
    report << "  Mean Error: " << tracking_metrics.heading_mean_error << "°\n";
    report << "  Std Deviation: " << tracking_metrics.heading_std_deviation << "°\n";
    report << "  Max Error: " << tracking_metrics.heading_max_error << "°\n";
    report << "  RMS Error: " << tracking_metrics.heading_rms_error << "°\n";
    report << "  Compliance Rate: " << tracking_metrics.heading_compliance_rate * 100 << "%\n\n";

    report << "CERTIFICATION EVIDENCE\n";
    report << "=====================\n";
    report << "Measured altitude hold samples " << tracking_metrics.altitude_samples << "\n";
    report << "Measured heading hold samples " << tracking_metrics.heading_samples << "\n";
    report << "Lost observations " << getLostObservationCount() << "\n";
    report << "Results cover only the samples in this report.\n";

    report << "\n=============================================================\n";
    report << "End of Report\n";
    report << "=============================================================\n";

    report.close();
    if (!report) return false;

    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL,
        "Tracking accuracy certification report generated: " + filename);

    return true;
}

bool FCCPerformanceRequirementsMonitor::generateCpuHeadroomReport(
    const std::string& filename) {

    std::ofstream report(filename);
    if (!report.is_open()) {
        AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL,
            "Failed to create CPU headroom report: " + filename);
        return false;
    }

    auto status = getStatus();
    auto cpu_stats = cpu_monitor_->getStatistics();
    if (cpu_stats.total_samples == 0) {
        return fcc_report::writeUnavailable(report, "CPU headroom monitoring");
    }
    auto worst_case = cpu_monitor_->getWorstCaseUtilization();
    auto thread_utils = cpu_monitor_->getThreadUtilization();

    report << "=============================================================\n";
    report << "FCC CPU UTILIZATION HEADROOM CERTIFICATION REPORT\n";
    report << "Fault Detection & Health Monitoring Capability Validation\n";
    report << "=============================================================\n\n";

    report << "Report Generated: " << fcc_report::generatedAt() << "\n";
    report << "Analysis Duration: " <<
        std::chrono::duration_cast<std::chrono::hours>(
            cpu_stats.analysis_period).count() << " hours\n\n";

    report << "CPU HEADROOM VALIDATION RESULTS\n";
    report << "================================\n";
    report << std::fixed << std::setprecision(2);
    report << "DO-178C Requirement: ≤70% utilization (≥30% headroom)\n";
    report << "Current Utilization: " << status.cpu_utilization_current << "%\n";
    report << "Peak Utilization (last minute): " << status.cpu_utilization_peak_last_minute << "%\n";
    report << "Available Headroom: " << status.cpu_headroom_percent << "%\n";
    report << "Compliance Status: " <<
        (status.cpu_headroom_compliant ? "COMPLIANT" : "NON-COMPLIANT") << "\n\n";

    report << "STATISTICAL ANALYSIS\n";
    report << "====================\n";
    report << "Mean Utilization: " << cpu_stats.mean_utilization << "%\n";
    report << "Median Utilization: " << cpu_stats.median_utilization << "%\n";
    report << "95th Percentile: " << cpu_stats.p95_utilization << "%\n";
    report << "99th Percentile: " << cpu_stats.p99_utilization << "%\n";
    report << "Maximum Observed: " << cpu_stats.max_utilization << "%\n";
    report << "Std Deviation: " << cpu_stats.std_deviation << "%\n";
    report << "Compliance Rate: " << cpu_stats.compliance_rate * 100 << "%\n\n";

    report << "WORST-CASE SCENARIO\n";
    report << "===================\n";
    report << "Timestamp: " << fcc_report::sampleTime(worst_case.timestamp) << "\n";
    report << "Utilization: " << worst_case.utilization_percent << "%\n";
    report << "Flight Phase: " << static_cast<unsigned>(worst_case.flight_phase) << "\n";
    report << "Autopilot Mode: " << static_cast<unsigned>(worst_case.autopilot_mode) << "\n";
    report << "Protection Active: " << (worst_case.protection_active ? "YES" : "NO") << "\n";
    report << "Cycle Time: " << worst_case.cycle_time << " ms\n\n";

    report << "THREAD UTILIZATION BREAKDOWN\n";
    report << "============================\n";
    for (const auto& thread : thread_utils) {
        report << thread.thread_name << ":\n";
        report << "  CPU Usage: " << thread.cpu_percent << "%\n";
        report << "  Priority: " << thread.priority << "\n";
        report << "  Critical: " << (thread.is_critical ? "YES" : "NO") << "\n";
    }

    report << "Observed processor samples " << cpu_stats.total_samples << "\n";
    report << "Lost observations " << getLostObservationCount() << "\n";
    report << "Timing and fault recovery require independent verification.\n";

    report << "\n=============================================================\n";
    report << "End of Report\n";
    report << "=============================================================\n";

    report.close();
    if (!report) return false;

    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL,
        "CPU headroom certification report generated: " + filename);

    return true;
}

std::string FCCPerformanceRequirementsMonitor::getComplianceSummary() const {
    std::stringstream summary;
    auto status = getStatus();

    summary << "Overall Compliance: " <<
        (status.all_requirements_met ? "PASS" : "FAIL") << "\n\n";

    summary << "Individual Requirements:\n";
    summary << "  Altitude Hold Accuracy (±50ft): " <<
        (status.altitude_accuracy_compliant ? "PASS" : "FAIL") <<
        " (current: " << std::fixed << std::setprecision(2) <<
        status.altitude_accuracy_current << "ft)\n";

    summary << "  Heading Hold Accuracy (±2°): " <<
        (status.heading_accuracy_compliant ? "PASS" : "FAIL") <<
        " (current: " << status.heading_accuracy_current << "°)\n";

    summary << "  CPU Utilization Headroom (≥30%): " <<
        (status.cpu_headroom_compliant ? "PASS" : "FAIL") <<
        " (current: " << status.cpu_headroom_percent << "%)\n";

    summary << "\nActive Alerts: " << status.active_alerts;

    return summary.str();
}

std::map<std::string, double> FCCPerformanceRequirementsMonitor::getPerformanceTrends() const {
    std::map<std::string, double> trends;

    std::lock_guard<std::mutex> lock(trend_mutex_);
    trends["altitude_accuracy"] = altitude_trend_data_.calculate_trend();
    trends["heading_accuracy"] = heading_trend_data_.calculate_trend();
    trends["cpu_utilization"] = cpu_trend_data_.calculate_trend();

    return trends;
}

bool FCCPerformanceRequirementsMonitor::validateAllRequirements() const {
    auto status = getStatus();
    return status.all_requirements_met;
}

void FCCPerformanceRequirementsMonitor::setAlertNotifications(bool enabled) {
    alert_notifications_enabled_ = enabled;
}

void FCCPerformanceRequirementsMonitor::setAlertCallback(
    std::function<void(const PerformanceAlert&)> callback) {
    std::lock_guard<std::mutex> lock(alerts_mutex_);
    alert_callback_ = std::move(callback);
}

StatusCode FCCPerformanceRequirementsMonitor::performRealtimeCheck(
    FlightPhase flight_phase,
    AutopilotMode autopilot_mode) {

    if (!initialized_) {
        return StatusCode::ERROR_NOT_INITIALIZED;
    }

    phase_ = flight_phase;
    if (autopilot_mode == AutopilotMode::ALTITUDE_HOLD && flight_phase == FlightPhase::CRUISE) {
        checkAltitudeHoldAccuracy();
    }
    if (autopilot_mode == AutopilotMode::HEADING_HOLD) {
        checkHeadingHoldAccuracy();
    }
    checkCpuUtilizationHeadroom();

    // Update last check time
    std::lock_guard<std::mutex> lock(status_mutex_);
    current_status_.last_update = std::chrono::steady_clock::now();

    return StatusCode::OK;
}

FCCCertificationEvidencePackage FCCPerformanceRequirementsMonitor::createEvidencePackage(
    const std::string& requirement_id) {

    FCCCertificationEvidencePackage package;
    package.requirement_id = requirement_id;
    package.generation_time = std::chrono::steady_clock::now();

    if (requirement_id == "FCC-1.2-ALT-CONTINUOUS") {
        package.description = "Altitude hold accuracy continuous monitoring";
        auto metrics = tracking_validator_->getMetrics();
        package.performance_metrics["mean_error"] = metrics.altitude_mean_error;
        package.performance_metrics["compliance_rate"] = metrics.altitude_compliance_rate;
        package.performance_metrics["max_error"] = metrics.altitude_max_error;
        package.performance_metrics["samples"] = tracking_validator_->getSampleCount();
    } else if (requirement_id == "FCC-1.2-CPU-HEADROOM") {
        package.description = "CPU utilization headroom validation";
        auto stats = cpu_monitor_->getStatistics();
        package.performance_metrics["max_utilization"] = stats.max_utilization;
        package.performance_metrics["p99_utilization"] = stats.p99_utilization;
        package.performance_metrics["headroom"] = 100.0 - stats.max_utilization;
        package.performance_metrics["samples"] = cpu_monitor_->getSampleCount();
    }

    package.approval_status = "Unreviewed";

    std::lock_guard<std::mutex> lock(status_mutex_);
    evidence_packages_[requirement_id] = package;

    return package;
}

void FCCPerformanceRequirementsMonitor::updatePerformanceTrends() {
    // Trends are updated in individual check functions
}

void FCCPerformanceRequirementsMonitor::logPerformanceViolation(
    const std::string& requirement_id,
    const std::string& details) {

    AP_LOG_WARNING(Subsystem::FLIGHT_CONTROL,
        "Performance violation [" + requirement_id + "]: " + details);

    // In production, this would also:
    // - Write to certification audit log
    // - Update violation database
    // - Trigger maintenance alerts if recurrent
}

// TrendData implementation
double FCCPerformanceRequirementsMonitor::TrendData::calculate_trend() const {
    if (values.size() < 2) {
        return 0.0;  // Not enough data
    }

    // Simple linear regression to calculate trend
    double sum_x = 0, sum_y = 0, sum_xy = 0, sum_x2 = 0;
    double n = static_cast<double>(values.size());

    auto start_time = values.front().first;

    for (const auto& [time, value] : values) {
        double x = std::chrono::duration_cast<std::chrono::seconds>(
            time - start_time).count();
        double y = value;

        sum_x += x;
        sum_y += y;
        sum_xy += x * y;
        sum_x2 += x * x;
    }

    // Calculate slope (trend)
    double slope = (n * sum_xy - sum_x * sum_y) / (n * sum_x2 - sum_x * sum_x);

    return slope;  // Positive = increasing, negative = decreasing
}

} // namespace ap