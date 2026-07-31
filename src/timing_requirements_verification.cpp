#include "timing_requirements_verification.h"
#include "logger.h"
#include "certification.h"
#include "performance_metrics.h"
#include "certification_test_framework.h"
#include <iostream>
#include <fstream>
#include <sstream>
#include <algorithm>
#include <numeric>
#include <iomanip>
#include <cmath>

namespace ap {

TimingRequirementsVerification::TimingRequirementsVerification()
    : fcc_monitoring_enabled_(true),
      sensor_monitoring_enabled_(true),
      fault_monitoring_enabled_(true),
      mode_monitoring_enabled_(true),
      override_monitoring_enabled_(true) {

    evidence_collector_ = std::make_shared<TimingCertificationEvidence>(CertificationLevel::DAL_A);
    realtime_monitor_ = std::make_unique<RealTimeTimingMonitor>(evidence_collector_);

    // Register critical timing constraints
    evidence_collector_->registerConstraint({
        "FCC_CYCLE_TIME",
        "Flight Control Computer cycle time shall not exceed 20ms",
        TimingRequirementType::WCET,
        CriticalTimingRequirements::FCC_CYCLE_TIME,
        "Required for stable control loop operation",
        "FCC-2.1",
        CertificationLevel::DAL_A
    });

    evidence_collector_->registerConstraint({
        "SENSOR_TO_ACTUATOR_LATENCY",
        "Total loop delay from sensor to actuator shall not exceed 40ms",
        TimingRequirementType::LATENCY,
        CriticalTimingRequirements::SENSOR_TO_ACTUATOR_LATENCY,
        "Required for system stability and response",
        "FCC-2.2",
        CertificationLevel::DAL_A
    });

    evidence_collector_->registerConstraint({
        "FAULT_DETECTION_TIME",
        "Fault detection shall occur within 200ms across all failure modes",
        TimingRequirementType::RESPONSE_TIME,
        CriticalTimingRequirements::FAULT_DETECTION_TIME,
        "Required for timely fault mitigation",
        "FCC-3.2",
        CertificationLevel::DAL_A
    });

    evidence_collector_->registerConstraint({
        "MODE_ENGAGEMENT_TIME",
        "Mode engagement shall occur within 1 second of pilot selection",
        TimingRequirementType::RESPONSE_TIME,
        CriticalTimingRequirements::MODE_ENGAGEMENT_TIME,
        "Required for pilot expectation and safety",
        "AFD-2.2",
        CertificationLevel::DAL_B
    });

    evidence_collector_->registerConstraint({
        "PILOT_OVERRIDE_DETECTION",
        "Pilot override shall be recognized within 100ms",
        TimingRequirementType::RESPONSE_TIME,
        CriticalTimingRequirements::PILOT_OVERRIDE_DETECTION,
        "Required for immediate pilot authority",
        "AFD-2.3",
        CertificationLevel::DAL_A
    });
}

TimingRequirementsVerification::~TimingRequirementsVerification() {
    stopMonitoring();
}

StatusCode TimingRequirementsVerification::initialize(const TimingMonitorConfig& config) {
    AP_REQUIREMENT_TRACE("TIM-001", "Initialize timing requirements verification system");

    std::lock_guard<std::mutex> lock(mutex_);

    config_ = config;

    // Clear any existing data
    active_measurements_.clear();
    timing_history_.clear();
    mode_queue_.clear();
    timing_statistics_.clear();
    violation_history_.clear();
    violation_counts_.clear();
    worst_case_measurements_.clear();

    // Start real-time monitor
    StatusCode status = realtime_monitor_->startMonitoring();
    if (status != StatusCode::OK) {
        AP_LOG_ERROR(Subsystem::CERTIFICATION, "Failed to start real-time timing monitor");
        return status;
    }

    AP_LOG_INFO(Subsystem::CERTIFICATION, "Timing requirements verification system initialized");
    return StatusCode::OK;
}

void TimingRequirementsVerification::registerFCC(std::shared_ptr<FlightControlComputer> fcc) {
    std::lock_guard<std::mutex> lock(mutex_);
    fcc_ = fcc;
    AP_LOG_INFO(Subsystem::CERTIFICATION, "Registered FCC for timing verification");
}

void TimingRequirementsVerification::registerSensorPipeline(std::shared_ptr<SensorPipelineLatency> sensor_pipeline) {
    std::lock_guard<std::mutex> lock(mutex_);
    sensor_pipeline_ = sensor_pipeline;
    AP_LOG_INFO(Subsystem::CERTIFICATION, "Registered sensor pipeline for timing verification");
}

void TimingRequirementsVerification::registerAutopilot(std::shared_ptr<AutopilotFlightDirector> autopilot) {
    std::lock_guard<std::mutex> lock(mutex_);
    autopilot_ = autopilot;
    AP_LOG_INFO(Subsystem::CERTIFICATION, "Registered autopilot for timing verification");
}

void TimingRequirementsVerification::registerOverrideDetector(std::shared_ptr<ForceBasedOverrideDetector> override_detector) {
    std::lock_guard<std::mutex> lock(mutex_);
    override_detector_ = override_detector;
    AP_LOG_INFO(Subsystem::CERTIFICATION, "Registered override detector for timing verification");
}

StatusCode TimingRequirementsVerification::startMonitoring() {
    AP_REQUIREMENT_TRACE("TIM-001", "Start real-time timing monitoring");

    std::lock_guard<std::mutex> lock(mutex_);

    if (monitoring_active_) {
        return StatusCode::OK; // Already monitoring
    }

    monitoring_active_ = true;

    // Start monitor threads
    if (config_.enable_fcc_monitoring && fcc_monitoring_enabled_) {
        monitor_threads_.emplace_back(std::make_unique<std::thread>(
            &TimingRequirementsVerification::fccMonitorThread, this));
    }

    if (config_.enable_sensor_latency_monitoring && sensor_monitoring_enabled_) {
        monitor_threads_.emplace_back(std::make_unique<std::thread>(
            &TimingRequirementsVerification::sensorLatencyMonitorThread, this));
    }

    if (config_.enable_fault_detection_monitoring && fault_monitoring_enabled_) {
        monitor_threads_.emplace_back(std::make_unique<std::thread>(
            &TimingRequirementsVerification::faultDetectionMonitorThread, this));
    }

    if (config_.enable_mode_timing_monitoring && mode_monitoring_enabled_) {
        monitor_threads_.emplace_back(std::make_unique<std::thread>(
            &TimingRequirementsVerification::modeTimingMonitorThread, this));
    }

    if (config_.enable_override_monitoring && override_monitoring_enabled_) {
        monitor_threads_.emplace_back(std::make_unique<std::thread>(
            &TimingRequirementsVerification::overrideMonitorThread, this));
    }

    AP_LOG_INFO(Subsystem::CERTIFICATION, "Started timing requirements monitoring");
    return StatusCode::OK;
}

StatusCode TimingRequirementsVerification::stopMonitoring() {
    std::lock_guard<std::mutex> lock(mutex_);

    if (!monitoring_active_) {
        return StatusCode::OK;
    }

    monitoring_active_ = false;

    // Join all monitor threads
    for (auto& thread : monitor_threads_) {
        if (thread && thread->joinable()) {
            thread->join();
        }
    }
    monitor_threads_.clear();

    // Stop real-time monitor
    realtime_monitor_->stopMonitoring();

    AP_LOG_INFO(Subsystem::CERTIFICATION, "Stopped timing requirements monitoring");
    return StatusCode::OK;
}

// FCC Cycle Time Monitoring
void TimingRequirementsVerification::recordFCCCycleStart(const std::string& fcc_id) {
    std::lock_guard<std::mutex> lock(measurement_mutex_);

    realtime_monitor_->recordTaskStart("FCC_" + fcc_id, std::chrono::steady_clock::now());

    active_measurements_[fcc_id] = {
        fcc_id,
        std::chrono::steady_clock::now(),
        "FCC_CYCLE",
        {{"fcc_id", fcc_id}}
    };
}

void TimingRequirementsVerification::recordFCCCycleEnd(const std::string& fcc_id) {
    std::lock_guard<std::mutex> lock(measurement_mutex_);

    auto it = active_measurements_.find(fcc_id);
    if (it == active_measurements_.end()) {
        return;
    }

    auto end_time = std::chrono::steady_clock::now();
    realtime_monitor_->recordTaskEnd("FCC_" + fcc_id, end_time);

    auto duration = std::chrono::duration<double, std::milli>(
        end_time - it->second.start_time).count();

    TimingMeasurementResult result = {
        "FCC_CYCLE_TIME_" + fcc_id,
        duration,
        CriticalTimingRequirements::FCC_CYCLE_TIME,
        duration <= CriticalTimingRequirements::FCC_CYCLE_TIME,
        CriticalTimingRequirements::FCC_CYCLE_TIME - duration,
        0.99, // High confidence for direct measurement
        end_time,
        "Normal operation"
    };

    recordMeasurement(result);
    updateStatistics("FCC_CYCLE_TIME", duration);
    checkForViolation("FCC_CYCLE_TIME", duration, CriticalTimingRequirements::FCC_CYCLE_TIME);

    active_measurements_.erase(it);
}

TimingMeasurementResult TimingRequirementsVerification::getFCCCycleTiming(const std::string& fcc_id) const {
    std::lock_guard<std::mutex> lock(mutex_);

    auto it = worst_case_measurements_.find("FCC_CYCLE_TIME_" + fcc_id);
    if (it != worst_case_measurements_.end()) {
        return it->second;
    }

    // Return default if not found
    return {
        "FCC_CYCLE_TIME_" + fcc_id,
        0.0,
        CriticalTimingRequirements::FCC_CYCLE_TIME,
        true,
        CriticalTimingRequirements::FCC_CYCLE_TIME,
        0.0,
        std::chrono::steady_clock::now(),
        "No measurements"
    };
}

// Sensor-to-Actuator Latency Monitoring
void TimingRequirementsVerification::recordSensorRead(const std::string& sensor_id,
                                                     const std::chrono::steady_clock::time_point& timestamp) {
    std::lock_guard<std::mutex> lock(measurement_mutex_);

    realtime_monitor_->recordEvent("SENSOR_READ_" + sensor_id, timestamp);

    active_measurements_["SENSOR_" + sensor_id] = {
        sensor_id,
        timestamp,
        "SENSOR_TO_ACTUATOR",
        {{"sensor_id", sensor_id}}
    };
}

void TimingRequirementsVerification::recordActuatorCommand(const std::string& actuator_id,
                                                          const std::string& sensor_id,
                                                          const std::chrono::steady_clock::time_point& timestamp) {
    std::lock_guard<std::mutex> lock(measurement_mutex_);

    realtime_monitor_->recordEvent("ACTUATOR_CMD_" + actuator_id, timestamp);

    auto it = active_measurements_.find("SENSOR_" + sensor_id);
    if (it == active_measurements_.end()) {
        return;
    }

    auto latency = std::chrono::duration<double, std::milli>(
        timestamp - it->second.start_time).count();

    TimingMeasurementResult result = {
        "SENSOR_TO_ACTUATOR_" + sensor_id + "_" + actuator_id,
        latency,
        CriticalTimingRequirements::SENSOR_TO_ACTUATOR_LATENCY,
        latency <= CriticalTimingRequirements::SENSOR_TO_ACTUATOR_LATENCY,
        CriticalTimingRequirements::SENSOR_TO_ACTUATOR_LATENCY - latency,
        0.95,
        timestamp,
        "Normal operation"
    };

    recordMeasurement(result);
    updateStatistics("SENSOR_TO_ACTUATOR_LATENCY", latency);
    checkForViolation("SENSOR_TO_ACTUATOR_LATENCY", latency,
                     CriticalTimingRequirements::SENSOR_TO_ACTUATOR_LATENCY);

    active_measurements_.erase(it);
}

TimingMeasurementResult TimingRequirementsVerification::getSensorToActuatorLatency(
    const std::string& chain_id) const {
    std::lock_guard<std::mutex> lock(mutex_);

    auto it = worst_case_measurements_.find("SENSOR_TO_ACTUATOR_" + chain_id);
    if (it != worst_case_measurements_.end()) {
        return it->second;
    }

    return {
        "SENSOR_TO_ACTUATOR_" + chain_id,
        0.0,
        CriticalTimingRequirements::SENSOR_TO_ACTUATOR_LATENCY,
        true,
        CriticalTimingRequirements::SENSOR_TO_ACTUATOR_LATENCY,
        0.0,
        std::chrono::steady_clock::now(),
        "No measurements"
    };
}

// Fault Detection Timing
void TimingRequirementsVerification::recordFaultInjection(const std::string& fault_id,
                                                         const std::chrono::steady_clock::time_point& timestamp) {
    std::lock_guard<std::mutex> lock(measurement_mutex_);

    realtime_monitor_->recordEvent("FAULT_INJECT_" + fault_id, timestamp);

    active_measurements_["FAULT_" + fault_id] = {
        fault_id,
        timestamp,
        "FAULT_DETECTION",
        {{"fault_id", fault_id}}
    };
}

void TimingRequirementsVerification::recordFaultDetection(const std::string& fault_id,
                                                         const std::chrono::steady_clock::time_point& timestamp) {
    std::lock_guard<std::mutex> lock(measurement_mutex_);

    realtime_monitor_->recordEvent("FAULT_DETECT_" + fault_id, timestamp);

    auto it = active_measurements_.find("FAULT_" + fault_id);
    if (it == active_measurements_.end()) {
        return;
    }

    auto detection_time = std::chrono::duration<double, std::milli>(
        timestamp - it->second.start_time).count();

    TimingMeasurementResult result = {
        "FAULT_DETECTION_" + fault_id,
        detection_time,
        CriticalTimingRequirements::FAULT_DETECTION_TIME,
        detection_time <= CriticalTimingRequirements::FAULT_DETECTION_TIME,
        CriticalTimingRequirements::FAULT_DETECTION_TIME - detection_time,
        0.98,
        timestamp,
        "Fault injection test"
    };

    recordMeasurement(result);
    updateStatistics("FAULT_DETECTION_TIME", detection_time);
    checkForViolation("FAULT_DETECTION_TIME", detection_time,
                     CriticalTimingRequirements::FAULT_DETECTION_TIME);

    active_measurements_.erase(it);
}

TimingMeasurementResult TimingRequirementsVerification::getFaultDetectionTiming(
    const std::string& fault_id) const {
    std::lock_guard<std::mutex> lock(mutex_);

    auto it = worst_case_measurements_.find("FAULT_DETECTION_" + fault_id);
    if (it != worst_case_measurements_.end()) {
        return it->second;
    }

    return {
        "FAULT_DETECTION_" + fault_id,
        0.0,
        CriticalTimingRequirements::FAULT_DETECTION_TIME,
        true,
        CriticalTimingRequirements::FAULT_DETECTION_TIME,
        0.0,
        std::chrono::steady_clock::now(),
        "No measurements"
    };
}

// Mode Engagement Timing with Queuing
void TimingRequirementsVerification::recordModeRequest(AutopilotMode mode,
                                                      const std::chrono::steady_clock::time_point& timestamp) {
    std::lock_guard<std::mutex> lock(measurement_mutex_);

    realtime_monitor_->recordEvent("MODE_REQUEST_" + std::to_string(static_cast<int>(mode)), timestamp);

    TimingModeEngagementRequest request = {
        mode,
        timestamp,
        timestamp + std::chrono::seconds(1), // 1 second deadline
        false,
        false,
        0.0
    };

    mode_queue_.push_back(request);

    // Maintain queue size limit
    while (mode_queue_.size() > MAX_QUEUE_SIZE) {
        mode_queue_.pop_front();
    }

    active_measurements_["MODE_" + std::to_string(static_cast<int>(mode))] = {
        std::to_string(static_cast<int>(mode)),
        timestamp,
        "MODE_ENGAGEMENT",
        {{"mode", std::to_string(static_cast<int>(mode))}}
    };
}

void TimingRequirementsVerification::recordModeEngaged(AutopilotMode mode,
                                                      const std::chrono::steady_clock::time_point& timestamp) {
    std::lock_guard<std::mutex> lock(measurement_mutex_);

    realtime_monitor_->recordEvent("MODE_ENGAGED_" + std::to_string(static_cast<int>(mode)), timestamp);

    // Find the corresponding request in the queue
    for (auto& request : mode_queue_) {
        if (request.requested_mode == mode && !request.completed) {
            auto engagement_time = std::chrono::duration<double, std::milli>(
                timestamp - request.request_time).count();

            request.completed = true;
            request.actual_time = engagement_time;

            TimingMeasurementResult result = {
                "MODE_ENGAGEMENT_" + std::to_string(static_cast<int>(mode)),
                engagement_time,
                CriticalTimingRequirements::MODE_ENGAGEMENT_TIME,
                engagement_time <= CriticalTimingRequirements::MODE_ENGAGEMENT_TIME,
                CriticalTimingRequirements::MODE_ENGAGEMENT_TIME - engagement_time,
                0.95,
                timestamp,
                "Mode engagement"
            };

            recordMeasurement(result);
            updateStatistics("MODE_ENGAGEMENT_TIME", engagement_time);
            checkForViolation("MODE_ENGAGEMENT_TIME", engagement_time,
                             CriticalTimingRequirements::MODE_ENGAGEMENT_TIME);

            break;
        }
    }

    auto it = active_measurements_.find("MODE_" + std::to_string(static_cast<int>(mode)));
    if (it != active_measurements_.end()) {
        active_measurements_.erase(it);
    }
}

TimingMeasurementResult TimingRequirementsVerification::getModeEngagementTiming(AutopilotMode mode) const {
    std::lock_guard<std::mutex> lock(mutex_);

    auto it = worst_case_measurements_.find("MODE_ENGAGEMENT_" + std::to_string(static_cast<int>(mode)));
    if (it != worst_case_measurements_.end()) {
        return it->second;
    }

    return {
        "MODE_ENGAGEMENT_" + std::to_string(static_cast<int>(mode)),
        0.0,
        CriticalTimingRequirements::MODE_ENGAGEMENT_TIME,
        true,
        CriticalTimingRequirements::MODE_ENGAGEMENT_TIME,
        0.0,
        std::chrono::steady_clock::now(),
        "No measurements"
    };
}

std::vector<TimingModeEngagementRequest> TimingRequirementsVerification::getModeQueue() const {
    std::lock_guard<std::mutex> lock(measurement_mutex_);
    return std::vector<TimingModeEngagementRequest>(mode_queue_.begin(), mode_queue_.end());
}

// Pilot Override Detection
void TimingRequirementsVerification::recordForceApplication(
    const std::chrono::steady_clock::time_point& timestamp) {
    std::lock_guard<std::mutex> lock(measurement_mutex_);

    realtime_monitor_->recordEvent("FORCE_APPLIED", timestamp);

    active_measurements_["OVERRIDE"] = {
        "OVERRIDE",
        timestamp,
        "PILOT_OVERRIDE",
        {}
    };
}

void TimingRequirementsVerification::recordOverrideDetected(
    const std::chrono::steady_clock::time_point& timestamp) {
    std::lock_guard<std::mutex> lock(measurement_mutex_);

    realtime_monitor_->recordEvent("OVERRIDE_DETECTED", timestamp);

    auto it = active_measurements_.find("OVERRIDE");
    if (it == active_measurements_.end()) {
        return;
    }

    auto detection_time = std::chrono::duration<double, std::milli>(
        timestamp - it->second.start_time).count();

    TimingMeasurementResult result = {
        "PILOT_OVERRIDE_DETECTION",
        detection_time,
        CriticalTimingRequirements::PILOT_OVERRIDE_DETECTION,
        detection_time <= CriticalTimingRequirements::PILOT_OVERRIDE_DETECTION,
        CriticalTimingRequirements::PILOT_OVERRIDE_DETECTION - detection_time,
        0.99,
        timestamp,
        "Force threshold exceeded"
    };

    recordMeasurement(result);
    updateStatistics("PILOT_OVERRIDE_DETECTION", detection_time);
    checkForViolation("PILOT_OVERRIDE_DETECTION", detection_time,
                     CriticalTimingRequirements::PILOT_OVERRIDE_DETECTION);

    active_measurements_.erase(it);
}

TimingMeasurementResult TimingRequirementsVerification::getPilotOverrideTiming() const {
    std::lock_guard<std::mutex> lock(mutex_);

    auto it = worst_case_measurements_.find("PILOT_OVERRIDE_DETECTION");
    if (it != worst_case_measurements_.end()) {
        return it->second;
    }

    return {
        "PILOT_OVERRIDE_DETECTION",
        0.0,
        CriticalTimingRequirements::PILOT_OVERRIDE_DETECTION,
        true,
        CriticalTimingRequirements::PILOT_OVERRIDE_DETECTION,
        0.0,
        std::chrono::steady_clock::now(),
        "No measurements"
    };
}

// Violation tracking
std::vector<TimingViolation> TimingRequirementsVerification::getCurrentViolations() const {
    std::lock_guard<std::mutex> lock(violation_mutex_);
    return std::vector<TimingViolation>(violation_history_.begin(), violation_history_.end());
}

bool TimingRequirementsVerification::allRequirementsMet() const {
    std::lock_guard<std::mutex> lock(mutex_);

    // Check each requirement
    for (const auto& [name, worst_case] : worst_case_measurements_) {
        if (!worst_case.requirement_met) {
            return false;
        }
    }

    return true;
}

std::map<std::string, TimingMeasurementResult> TimingRequirementsVerification::getWorstCaseAnalysis() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return worst_case_measurements_;
}

TimingCertificationReport TimingRequirementsVerification::generateCertificationReport() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return evidence_collector_->generateReport();
}

void TimingRequirementsVerification::setViolationCallback(
    std::function<void(const TimingViolation&)> callback) {
    std::lock_guard<std::mutex> lock(mutex_);
    violation_callback_ = callback;
}

TimingStatistics TimingRequirementsVerification::getTimingStatistics(const std::string& requirement_name) const {
    std::lock_guard<std::mutex> lock(mutex_);

    auto it = timing_statistics_.find(requirement_name);
    if (it != timing_statistics_.end()) {
        return it->second;
    }

    return TimingStatistics{};
}

// Monitor enable/disable functions
void TimingRequirementsVerification::setFCCMonitoringEnabled(bool enabled) {
    fcc_monitoring_enabled_ = enabled;
}

void TimingRequirementsVerification::setSensorLatencyMonitoringEnabled(bool enabled) {
    sensor_monitoring_enabled_ = enabled;
}

void TimingRequirementsVerification::setFaultDetectionMonitoringEnabled(bool enabled) {
    fault_monitoring_enabled_ = enabled;
}

void TimingRequirementsVerification::setModeTimingMonitoringEnabled(bool enabled) {
    mode_monitoring_enabled_ = enabled;
}

void TimingRequirementsVerification::setOverrideMonitoringEnabled(bool enabled) {
    override_monitoring_enabled_ = enabled;
}

StatusCode TimingRequirementsVerification::exportTimingData(const std::string& filename,
                                                           const std::string& format) const {
    std::lock_guard<std::mutex> lock(mutex_);

    if (format == "CSV") {
        std::ofstream file(filename);
        if (!file.is_open()) {
            return StatusCode::FILE_NOT_FOUND;
        }

        // Write header
        file << "Timestamp,Requirement,Measured_ms,Limit_ms,Met,Margin_ms,Confidence\n";

        // Write all measurements from history
        for (const auto& [req_name, history] : timing_history_) {
            for (const auto& entry : history) {
                auto time_t = std::chrono::system_clock::to_time_t(
                    std::chrono::system_clock::now());
                file << std::put_time(std::localtime(&time_t), "%Y-%m-%d %H:%M:%S") << ","
                     << req_name << ","
                     << entry.value << ","
                     << "N/A" << ","  // Limit would need to be looked up
                     << "N/A" << ","  // Met status
                     << "N/A" << ","  // Margin
                     << entry.conditions << "\n";
            }
        }

        file.close();
        return StatusCode::OK;
    }

    return StatusCode::NOT_IMPLEMENTED;
}

// Private implementation methods

void TimingRequirementsVerification::fccMonitorThread() {
    while (monitoring_active_) {
        auto fcc = fcc_.lock();
        if (fcc && fcc_monitoring_enabled_) {
            // Monitor FCC cycle time
            auto cycle_time = fcc->getLastCycleTime();
            if (cycle_time > 0) {
                updateStatistics("FCC_CYCLE_TIME", cycle_time);
                checkForViolation("FCC_CYCLE_TIME", cycle_time,
                                CriticalTimingRequirements::FCC_CYCLE_TIME);
            }
        }

        std::this_thread::sleep_for(config_.fcc_monitor_interval);
    }
}

void TimingRequirementsVerification::sensorLatencyMonitorThread() {
    while (monitoring_active_) {
        auto pipeline = sensor_pipeline_.lock();
        if (pipeline && sensor_monitoring_enabled_) {
            // Monitor sensor pipeline latency
            auto stats = pipeline->getLatencyStatistics("ALL",
                SensorPipelineLatency::MeasurementPoint::TOTAL_END_TO_END);

            if (stats.sample_count > 0) {
                updateStatistics("SENSOR_TO_ACTUATOR_LATENCY", stats.current_latency_ms);
                checkForViolation("SENSOR_TO_ACTUATOR_LATENCY", stats.current_latency_ms,
                                CriticalTimingRequirements::SENSOR_TO_ACTUATOR_LATENCY);
            }
        }

        std::this_thread::sleep_for(config_.sensor_monitor_interval);
    }
}

void TimingRequirementsVerification::faultDetectionMonitorThread() {
    while (monitoring_active_) {
        // Monitor fault detection timing
        // This would typically interface with the fault detection system

        std::this_thread::sleep_for(config_.fault_monitor_interval);
    }
}

void TimingRequirementsVerification::modeTimingMonitorThread() {
    while (monitoring_active_) {
        std::lock_guard<std::mutex> lock(measurement_mutex_);

        // Check for mode request timeouts
        auto now = std::chrono::steady_clock::now();
        for (auto& request : mode_queue_) {
            if (!request.completed && !request.timed_out && now > request.deadline) {
                request.timed_out = true;

                TimingViolation violation = {
                    "MODE_ENGAGEMENT_TIME",
                    1000.0, // Exceeded 1 second
                    CriticalTimingRequirements::MODE_ENGAGEMENT_TIME,
                    0.0, // No margin
                    now,
                    "Mode request timeout",
                    "Check mode transition logic and system load",
                    true // Critical violation
                };

                std::lock_guard<std::mutex> vlock(violation_mutex_);
                violation_history_.push_back(violation);
                if (violation_history_.size() > config_.violation_history_size) {
                    violation_history_.pop_front();
                }

                if (violation_callback_) {
                    violation_callback_(violation);
                }
            }
        }

        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
}

void TimingRequirementsVerification::overrideMonitorThread() {
    while (monitoring_active_) {
        auto detector = override_detector_.lock();
        if (detector && override_monitoring_enabled_) {
            // Monitor override detection metrics
            auto metrics = detector->getMetrics();
            if (metrics.average_detection_time_ms > 0) {
                updateStatistics("PILOT_OVERRIDE_DETECTION", metrics.average_detection_time_ms);
                checkForViolation("PILOT_OVERRIDE_DETECTION", metrics.max_detection_time_ms,
                                CriticalTimingRequirements::PILOT_OVERRIDE_DETECTION);
            }
        }

        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
}

void TimingRequirementsVerification::updateStatistics(const std::string& requirement_name,
                                                      Milliseconds value) {
    std::lock_guard<std::mutex> lock(mutex_);

    // Add to history
    TimingHistoryEntry entry = {
        value,
        std::chrono::steady_clock::now(),
        "Normal operation"
    };

    timing_history_[requirement_name].push_back(entry);
    while (timing_history_[requirement_name].size() > config_.measurement_history_size) {
        timing_history_[requirement_name].pop_front();
    }

    // Update statistics
    auto& stats = timing_statistics_[requirement_name];
    stats.task_name = requirement_name;
    stats.sample_count++;

    if (value < stats.min_time || stats.sample_count == 1) {
        stats.min_time = value;
    }
    if (value > stats.max_time) {
        stats.max_time = value;
    }

    // Update running average
    double delta = value - stats.mean_time;
    stats.mean_time += delta / stats.sample_count;

    // Update standard deviation (Welford's method)
    if (stats.sample_count > 1) {
        double delta2 = value - stats.mean_time;
        double variance = ((stats.sample_count - 1) * stats.std_deviation * stats.std_deviation +
                          delta * delta2) / stats.sample_count;
        stats.std_deviation = std::sqrt(variance);
    }

    // Update percentiles (simplified - would need full distribution for accuracy)
    stats.percentile_95 = stats.mean_time + 1.645 * stats.std_deviation;
    stats.percentile_99 = stats.mean_time + 2.326 * stats.std_deviation;
    stats.percentile_999 = stats.mean_time + 3.090 * stats.std_deviation;

    stats.coefficient_of_variation = (stats.mean_time > 0) ?
        (stats.std_deviation / stats.mean_time) : 0.0;

    // Record to evidence collector
    evidence_collector_->addStatistics(stats);
}

void TimingRequirementsVerification::checkForViolation(const std::string& requirement_name,
                                                       Milliseconds measured,
                                                       Milliseconds limit) {
    // Get tolerance for this requirement based on 5% tolerance band
    // Per DO-178C Section 6.3.4, timing requirements include explicit tolerance specification
    Milliseconds tolerance = 0.0;
    Milliseconds upper_limit = limit;
    Milliseconds lower_limit = 0.0;

    // Apply requirement specific tolerance bands per CriticalTimingRequirements
    if (requirement_name == "FCC_CYCLE_TIME") {
        tolerance = CriticalTimingRequirements::FCC_CYCLE_TOLERANCE;
        upper_limit = CriticalTimingRequirements::FCC_CYCLE_UPPER_LIMIT;
        lower_limit = CriticalTimingRequirements::FCC_CYCLE_LOWER_LIMIT;
    } else if (requirement_name == "SENSOR_TO_ACTUATOR_LATENCY") {
        tolerance = CriticalTimingRequirements::SENSOR_TO_ACTUATOR_TOLERANCE;
        upper_limit = CriticalTimingRequirements::SENSOR_TO_ACTUATOR_UPPER_LIMIT;
        lower_limit = CriticalTimingRequirements::SENSOR_TO_ACTUATOR_LOWER_LIMIT;
    } else if (requirement_name == "FAULT_DETECTION_TIME") {
        tolerance = CriticalTimingRequirements::FAULT_DETECTION_TOLERANCE;
        upper_limit = CriticalTimingRequirements::FAULT_DETECTION_UPPER_LIMIT;
        lower_limit = CriticalTimingRequirements::FAULT_DETECTION_LOWER_LIMIT;
    } else if (requirement_name == "MODE_ENGAGEMENT_TIME") {
        tolerance = CriticalTimingRequirements::MODE_ENGAGEMENT_TOLERANCE;
        upper_limit = CriticalTimingRequirements::MODE_ENGAGEMENT_UPPER_LIMIT;
        lower_limit = CriticalTimingRequirements::MODE_ENGAGEMENT_LOWER_LIMIT;
    } else if (requirement_name == "PILOT_OVERRIDE_DETECTION") {
        tolerance = CriticalTimingRequirements::PILOT_OVERRIDE_TOLERANCE;
        upper_limit = CriticalTimingRequirements::PILOT_OVERRIDE_UPPER_LIMIT;
        lower_limit = CriticalTimingRequirements::PILOT_OVERRIDE_LOWER_LIMIT;
    } else {
        tolerance = limit * 0.05;
        upper_limit = limit + tolerance;
        lower_limit = limit - tolerance;
    }

    // Check violation against tolerance band upper limit (primary concern for timing)
    bool violation = measured > upper_limit;
    bool warning = measured > (limit + (tolerance * config_.warning_threshold_percent / 100.0));
    bool critical = measured > (limit + (tolerance * config_.critical_threshold_percent / 100.0));

    if (violation || warning || critical) {
        std::string recommended_action;
        if (violation) {
            recommended_action = "Timing exceeded upper tolerance limit (" +
                std::to_string(upper_limit) + "ms). Reduce system load or optimize code.";
        } else if (critical) {
            recommended_action = "Approaching upper tolerance limit. Monitor closely.";
        } else {
            recommended_action = "Within tolerance band but trending high.";
        }

        TimingViolation v = {
            requirement_name,
            measured,
            limit,
            measured - limit,
            std::chrono::steady_clock::now(),
            "Normal operation",
            recommended_action,
            critical
        };

        std::lock_guard<std::mutex> lock(violation_mutex_);
        violation_history_.push_back(v);
        if (violation_history_.size() > config_.violation_history_size) {
            violation_history_.pop_front();
        }

        violation_counts_[requirement_name]++;

        if (violation_callback_) {
            violation_callback_(v);
        }

        AP_LOG_ERROR(Subsystem::CERTIFICATION,
                    "Timing violation: " + requirement_name +
                    " measured=" + std::to_string(measured) + "ms" +
                    " target=" + std::to_string(limit) + "ms" +
                    " tolerance=+/-" + std::to_string(tolerance) + "ms" +
                    " upper_limit=" + std::to_string(upper_limit) + "ms");
    }
}

void TimingRequirementsVerification::recordMeasurement(const TimingMeasurementResult& result) {
    std::lock_guard<std::mutex> lock(mutex_);

    // Update worst-case tracking
    auto it = worst_case_measurements_.find(result.measurement_name);
    if (it == worst_case_measurements_.end() ||
        result.measured_value > it->second.measured_value) {
        worst_case_measurements_[result.measurement_name] = result;
    }

    // Record to evidence collector
    TimingMeasurement measurement = {
        result.measurement_name,
        TimingRequirementType::RESPONSE_TIME,
        result.measured_value,
        result.required_value,
        result.margin,
        result.requirement_met,
        result.timestamp,
        result.conditions,
        result.confidence_level
    };

    evidence_collector_->recordMeasurement(measurement);
}

double TimingRequirementsVerification::calculateMarginPercent(Milliseconds measured,
                                                             Milliseconds limit) const {
    if (limit <= 0) return 0.0;
    return ((limit - measured) / limit) * 100.0;
}

} // namespace ap