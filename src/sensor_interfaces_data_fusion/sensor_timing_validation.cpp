#include "sensor_timing_validation.h"
#include "logger.h"
#include "performance_metrics.h"
#include "certification.h"
#include <fstream>
#include <iomanip>
#include <sstream>
#include <algorithm>
#include <numeric>
#include <cmath>
#include <cstring>

namespace ap {

// Constructor
SensorTimingValidation::SensorTimingValidation()
    : real_time_monitoring_enabled_(true),
      initialized_(false),
      global_sequence_number_(0),
      main_timing_validator_(TimingValidation::getInstance()) {
    system_start_time_ = std::chrono::steady_clock::now();
}

// Get singleton instance
SensorTimingValidation& SensorTimingValidation::getInstance() {
    static SensorTimingValidation instance;
    return instance;
}

// Initialize sensor timing validation
StatusCode SensorTimingValidation::initialize() {
    AP_REQUIREMENT_TRACE("FCC-1.2", "Initialize sensor processing at nominal 50Hz update rate");
    AP_REQUIREMENT_TRACE("FCC-3.2", "Initialize 100ms fault detection timing");

    std::lock_guard<std::mutex> lock(mutex_);

    if (initialized_) {
        return StatusCode::OK;
    }

    AP_LOG_INFO(Subsystem::SENSOR_INTERFACE,
                "Initializing sensor timing validation with requirements:");
    AP_LOG_INFO(Subsystem::SENSOR_INTERFACE,
                std::string(" Nominal update rate: ") + std::to_string(NOMINAL_SENSOR_UPDATE_RATE_HZ) + " Hz");
    AP_LOG_INFO(Subsystem::SENSOR_INTERFACE,
                std::string(" Min update rate: ") + std::to_string(MIN_SENSOR_UPDATE_RATE_HZ) + " Hz");
    AP_LOG_INFO(Subsystem::SENSOR_INTERFACE,
                std::string(" Max FCC cycle time: ") + std::to_string(MAX_FCC_CYCLE_TIME_MS) + " ms");
    AP_LOG_INFO(Subsystem::SENSOR_INTERFACE,
                std::string(" Max loop delay: ") + std::to_string(MAX_LOOP_DELAY_MS) + " ms");
    AP_LOG_INFO(Subsystem::SENSOR_INTERFACE,
                std::string(" Max pipeline latency: ") + std::to_string(MAX_PIPELINE_LATENCY_MS) + " ms");
    AP_LOG_INFO(Subsystem::SENSOR_INTERFACE,
                std::string(" Max fault detection time: ") + std::to_string(MAX_FAULT_DETECTION_TIME_MS) + " ms");

    // Register timing requirements with main timing validator
    TimingValidation::TimingRequirement sensor_rate_req{
        "SENSOR-RATE-50HZ",
        "SensorInterface",
        "SensorProcessing",
        NOMINAL_PERIOD_MS,  // 20ms for 50Hz
        NOMINAL_PERIOD_MS * 0.8,  // Warning at 80%
        DesignAssuranceLevel::DAL_A,
        "Sensor processing at 50Hz nominal rate",
        true
    };
    main_timing_validator_.registerRequirement(sensor_rate_req);

    TimingValidation::TimingRequirement pipeline_latency_req{
        "SENSOR-PIPELINE-LATENCY",
        "SensorInterface",
        "PipelineLatency",
        MAX_PIPELINE_LATENCY_MS,
        MAX_PIPELINE_LATENCY_MS * 0.8,
        DesignAssuranceLevel::DAL_A,
        "Sensor pipeline latency < 50ms",
        true
    };
    main_timing_validator_.registerRequirement(pipeline_latency_req);

    TimingValidation::TimingRequirement loop_delay_req{
        "SENSOR-LOOP-DELAY",
        "SensorInterface",
        "LoopDelay",
        MAX_LOOP_DELAY_MS,
        MAX_LOOP_DELAY_MS * 0.8,
        DesignAssuranceLevel::DAL_A,
        "Sensor to actuator loop delay < 40ms",
        true
    };
    main_timing_validator_.registerRequirement(loop_delay_req);

    TimingValidation::TimingRequirement fault_detection_req{
        "SENSOR-FAULT-DETECTION",
        "SensorInterface",
        "FaultDetection",
        MAX_FAULT_DETECTION_TIME_MS,
        MAX_FAULT_DETECTION_TIME_MS * 0.8,
        DesignAssuranceLevel::DAL_A,
        "Sensor fault detection < 100ms",
        true
    };
    main_timing_validator_.registerRequirement(fault_detection_req);

    initialized_ = true;

    AP_LOG_INFO(Subsystem::SENSOR_INTERFACE,
                "Sensor timing validation initialized successfully");

    return StatusCode::OK;
}

// Register a sensor for timing validation
StatusCode SensorTimingValidation::registerSensor(const std::string& sensor_id,
                                                  const std::string& sensor_type) {
    std::lock_guard<std::mutex> lock(mutex_);

    if (sensor_stats_.find(sensor_id) != sensor_stats_.end()) {
        AP_LOG_WARNING(Subsystem::SENSOR_INTERFACE,
                       std::string("Sensor ") + sensor_id + " already registered");
        return StatusCode::ERROR_ALREADY_EXISTS;
    }

    // Initialize statistics for this sensor
    SensorTimingStatistics stats{};
    stats.sensor_id = sensor_id;
    stats.sensor_type = sensor_type;
    stats.current_rate_hz = 0.0;
    stats.min_rate_hz = std::numeric_limits<double>::max();
    stats.max_rate_hz = 0.0;
    stats.avg_rate_hz = 0.0;
    stats.current_pipeline_latency_ms = 0.0;
    stats.max_pipeline_latency_ms = 0.0;
    stats.avg_pipeline_latency_ms = 0.0;
    stats.current_loop_delay_ms = 0.0;
    stats.max_loop_delay_ms = 0.0;
    stats.avg_loop_delay_ms = 0.0;
    stats.max_jitter_ms = 0.0;
    stats.avg_jitter_ms = 0.0;
    stats.total_measurements = 0;
    stats.rate_violations = 0;
    stats.latency_violations = 0;
    stats.loop_delay_violations = 0;
    stats.consecutive_violations = 0;
    stats.compliance_percentage = 100.0;
    stats.monitoring_start_time = std::chrono::steady_clock::now();

    sensor_stats_[sensor_id] = stats;
    refreshControlTimingSnapshotUnlocked();

    AP_LOG_INFO(Subsystem::SENSOR_INTERFACE,
                std::string("Registered sensor ") + sensor_id + " (type: " + sensor_type + ") for timing validation");

    return StatusCode::OK;
}

void SensorTimingValidation::unregisterSensor(const std::string& sensor_id) {
    std::lock_guard<std::mutex> lock(mutex_);
    sensor_stats_.erase(sensor_id);
    refreshControlTimingSnapshotUnlocked();
}

// Record sensor timing measurement
StatusCode SensorTimingValidation::recordMeasurement(const SensorTimingMeasurement& measurement) {
    std::lock_guard<std::mutex> lock(mutex_);

    auto it = sensor_stats_.find(measurement.sensor_id);
    if (it == sensor_stats_.end()) {
        AP_LOG_ERROR(Subsystem::SENSOR_INTERFACE,
                     std::string("Sensor ") + measurement.sensor_id + " not registered for timing validation");
        return StatusCode::ERROR_NOT_FOUND;
    }

    SensorTimingMeasurement recorded_measurement = measurement;
    recorded_measurement.sensor_type = it->second.sensor_type;
    if (recorded_measurement.sequence_number == 0) {
        recorded_measurement.sequence_number = it->second.total_measurements + 1;
    }
    if (recorded_measurement.read_start_time !=
        std::chrono::steady_clock::time_point{}) {
        const auto previous_update_time = it->second.last_update_time;
        if (previous_update_time != std::chrono::steady_clock::time_point{}) {
            recorded_measurement.update_period_ms =
                std::chrono::duration<double, std::milli>(
                    recorded_measurement.read_start_time - previous_update_time).count();
            recorded_measurement.instantaneous_rate_hz =
                recorded_measurement.update_period_ms > 0.0
                    ? 1000.0 / recorded_measurement.update_period_ms
                    : 0.0;
        } else {
            // The first sample establishes the cadence baseline, so no interval
            // is available yet. Use the nominal rate for startup statistics.
            recorded_measurement.update_period_ms = NOMINAL_PERIOD_MS;
            recorded_measurement.instantaneous_rate_hz = NOMINAL_SENSOR_UPDATE_RATE_HZ;
        }

        recorded_measurement.rate_compliant =
            recorded_measurement.instantaneous_rate_hz >= MIN_SENSOR_UPDATE_RATE_HZ;
        recorded_measurement.pipeline_latency_compliant =
            recorded_measurement.total_pipeline_latency_ms <= MAX_PIPELINE_LATENCY_MS;
        recorded_measurement.loop_delay_compliant =
            recorded_measurement.loop_delay_ms <= MAX_LOOP_DELAY_MS;
        recorded_measurement.overall_compliant =
            recorded_measurement.rate_compliant &&
            recorded_measurement.pipeline_latency_compliant &&
            recorded_measurement.loop_delay_compliant;
    }

    // Update statistics
    updateStatistics(recorded_measurement.sensor_id, recorded_measurement);

    // Check for violations
    checkViolations(recorded_measurement.sensor_id, recorded_measurement);
    refreshControlTimingSnapshotUnlocked();

    // Record performance metrics
    AP_RECORD_METRIC(MetricType::THROUGHPUT, recorded_measurement.instantaneous_rate_hz,
                     MetricUnit::HERTZ, "SensorTiming", recorded_measurement.sensor_id);
    AP_RECORD_METRIC(MetricType::LATENCY, recorded_measurement.total_pipeline_latency_ms,
                     MetricUnit::MILLISECONDS, "SensorPipeline", recorded_measurement.sensor_id);
    AP_RECORD_METRIC(MetricType::LATENCY, recorded_measurement.loop_delay_ms,
                     MetricUnit::MILLISECONDS, "SensorLoopDelay", recorded_measurement.sensor_id);

    // Report to main timing validator
    TimingValidation::TimingMeasurement timing_measure{
        recorded_measurement.read_start_time,
        recorded_measurement.processing_end_time,
        recorded_measurement.total_pipeline_latency_ms,
        "SensorInterface",
        recorded_measurement.sensor_id,
        recorded_measurement.overall_compliant,
        recorded_measurement.overall_compliant ? "" : "Timing violation",
        static_cast<size_t>(recorded_measurement.sequence_number)
    };
    main_timing_validator_.recordTiming(timing_measure);

    return StatusCode::OK;
}

// Validate sensor update rate
bool SensorTimingValidation::validateUpdateRate(const std::string& sensor_id,
                                               std::chrono::steady_clock::time_point current_time) {
    std::lock_guard<std::mutex> lock(mutex_);

    auto it = sensor_stats_.find(sensor_id);
    if (it == sensor_stats_.end()) {
        return false;
    }

    auto& stats = it->second;

    if (stats.last_update_time == std::chrono::steady_clock::time_point{}) {
        stats.last_update_time = current_time;
        return true;
    }

    const double period_ms = std::chrono::duration<double, std::milli>(
        current_time - stats.last_update_time).count();
    if (period_ms <= 0.0) {
        AP_LOG_WARNING(Subsystem::SENSOR_INTERFACE,
                       std::string("Sensor ") + sensor_id +
                       " update timestamp is not later than the previous update");
        return false;
    }

    // Advance the baseline for every valid sample, including samples that are
    // too slow, so each check measures one actual update interval.
    stats.last_update_time = current_time;
    const double rate_hz = 1000.0 / period_ms;
    const bool rate_compliant = rate_hz >= MIN_SENSOR_UPDATE_RATE_HZ;

    if (!rate_compliant) {
        AP_LOG_WARNING(Subsystem::SENSOR_INTERFACE,
                       std::string("Sensor ") + sensor_id + " update rate " +
                       std::to_string(rate_hz) + " Hz below minimum " +
                       std::to_string(MIN_SENSOR_UPDATE_RATE_HZ) + " Hz");
        main_timing_validator_.validateTiming("SensorInterface", sensor_id, period_ms);
    }

    return rate_compliant;
}

// Validate pipeline latency
bool SensorTimingValidation::validatePipelineLatency(const std::string& sensor_id,
                                                    double latency_ms) {
    bool compliant = latency_ms <= MAX_PIPELINE_LATENCY_MS;

    if (!compliant) {
        AP_LOG_WARNING(Subsystem::SENSOR_INTERFACE,
                      std::string("Sensor ") + sensor_id + " pipeline latency " + std::to_string(latency_ms) + " ms exceeds maximum " + std::to_string(MAX_PIPELINE_LATENCY_MS) + " ms");
    }

    return compliant;
}

// Validate loop delay
bool SensorTimingValidation::validateLoopDelay(const std::string& sensor_id,
                                              double loop_delay_ms) {
    bool compliant = loop_delay_ms <= MAX_LOOP_DELAY_MS;

    if (!compliant) {
        AP_LOG_WARNING(Subsystem::SENSOR_INTERFACE,
                      std::string("Sensor ") + sensor_id + " loop delay " + std::to_string(loop_delay_ms) + " ms exceeds maximum " + std::to_string(MAX_LOOP_DELAY_MS) + " ms");
    }

    return compliant;
}

// Enforce nominal 50Hz update rate
bool SensorTimingValidation::enforceNominalUpdateRate(const std::string& sensor_id) {
    std::lock_guard<std::mutex> lock(mutex_);

    auto it = sensor_stats_.find(sensor_id);
    if (it == sensor_stats_.end()) {
        return false;
    }

    auto& stats = it->second;

    // Check if current rate meets nominal requirement
    bool nominal_compliant = stats.current_rate_hz >= (NOMINAL_SENSOR_UPDATE_RATE_HZ * 0.95) &&
                            stats.current_rate_hz <= (NOMINAL_SENSOR_UPDATE_RATE_HZ * 1.05);

    if (!nominal_compliant) {
        AP_LOG_WARNING(Subsystem::SENSOR_INTERFACE,
                      std::string("Sensor ") + sensor_id + " rate " + std::to_string(stats.current_rate_hz) + " Hz outside nominal 50Hz ±5% tolerance");

        // Record enforcement attempt
        AP_RECORD_METRIC(MetricType::COMPLIANCE_STATUS, 0.0, MetricUnit::BOOLEAN,
                        "SensorRateEnforcement", sensor_id);
    }

    return nominal_compliant;
}

// Validate fault detection timing
bool SensorTimingValidation::validateFaultDetectionTiming(double fault_detection_time_ms) {
    bool compliant = fault_detection_time_ms <= MAX_FAULT_DETECTION_TIME_MS;

    if (!compliant) {
        AP_LOG_WARNING(Subsystem::SENSOR_INTERFACE,
                      std::string("Fault detection time ") + std::to_string(fault_detection_time_ms) + " ms exceeds requirement " + std::to_string(MAX_FAULT_DETECTION_TIME_MS) + " ms");
    }

    AP_RECORD_METRIC(MetricType::LATENCY, fault_detection_time_ms,
                    MetricUnit::MILLISECONDS, "SensorFaultDetection", "system");

    return compliant;
}

// Get timing statistics for a sensor
SensorTimingValidation::SensorTimingStatistics
SensorTimingValidation::getSensorStatistics(const std::string& sensor_id) const {
    std::lock_guard<std::mutex> lock(mutex_);

    auto it = sensor_stats_.find(sensor_id);
    if (it != sensor_stats_.end()) {
        return it->second;
    }

    return SensorTimingStatistics{};
}

// Get system-wide timing health
SensorTimingValidation::SystemSensorTimingHealth
SensorTimingValidation::getSystemHealth() const {
    std::lock_guard<std::mutex> lock(mutex_);

    SystemSensorTimingHealth health{};
    health.overall_compliant = true;
    health.system_min_rate_hz = std::numeric_limits<double>::max();
    health.system_avg_rate_hz = 0.0;
    health.system_max_latency_ms = 0.0;
    health.system_avg_latency_ms = 0.0;
    health.system_max_loop_delay_ms = 0.0;
    health.total_rate_violations = 0;
    health.total_latency_violations = 0;
    health.total_loop_delay_violations = 0;
    health.critical_timing_events = 0;

    double total_rates = 0.0;
    double total_latencies = 0.0;
    int sensor_count = 0;

    for (const auto& [sensor_id, stats] : sensor_stats_) {
        // Update per-sensor compliance
        bool sensor_compliant = (stats.consecutive_violations == 0) &&
                               (stats.compliance_percentage >= 95.0);
        health.sensor_compliance[sensor_id] = sensor_compliant;
        health.sensor_stats[sensor_id] = stats;

        if (!sensor_compliant) {
            health.overall_compliant = false;
        }

        // Update system-level statistics
        if (stats.min_rate_hz < health.system_min_rate_hz) {
            health.system_min_rate_hz = stats.min_rate_hz;
        }

        total_rates += stats.avg_rate_hz;
        total_latencies += stats.avg_pipeline_latency_ms;

        if (stats.max_pipeline_latency_ms > health.system_max_latency_ms) {
            health.system_max_latency_ms = stats.max_pipeline_latency_ms;
        }

        if (stats.max_loop_delay_ms > health.system_max_loop_delay_ms) {
            health.system_max_loop_delay_ms = stats.max_loop_delay_ms;
        }

        health.total_rate_violations += stats.rate_violations;
        health.total_latency_violations += stats.latency_violations;
        health.total_loop_delay_violations += stats.loop_delay_violations;

        if (stats.consecutive_violations >= MAX_CONSECUTIVE_TIMING_VIOLATIONS) {
            health.critical_timing_events++;
        }

        sensor_count++;
    }

    if (sensor_count > 0) {
        health.system_avg_rate_hz = total_rates / sensor_count;
        health.system_avg_latency_ms = total_latencies / sensor_count;
    }

    health.last_update_time = std::chrono::system_clock::now();

    auto duration = std::chrono::steady_clock::now() - system_start_time_;
    health.monitoring_duration_hours =
        std::chrono::duration<double, std::ratio<3600>>(duration).count();

    return health;
}

// Get recent timing violations
std::vector<SensorTimingValidation::TimingViolationEvent>
SensorTimingValidation::getRecentViolations(const std::string& sensor_id,
                                           size_t max_count) const {
    std::lock_guard<std::mutex> lock(mutex_);

    std::vector<TimingViolationEvent> violations;

    for (const auto& violation : violation_history_) {
        if (sensor_id.empty() || violation.sensor_id == sensor_id) {
            violations.push_back(violation);
            if (violations.size() >= max_count) {
                break;
            }
        }
    }

    return violations;
}

// Check if specific sensor timing is compliant
bool SensorTimingValidation::isSensorCompliant(const std::string& sensor_id) const {
    std::lock_guard<std::mutex> lock(mutex_);

    return isSensorCompliantUnlocked(sensor_id);
}

bool SensorTimingValidation::isSensorCompliantUnlocked(const std::string& sensor_id) const {

    auto it = sensor_stats_.find(sensor_id);
    if (it != sensor_stats_.end()) {
        const auto& stats = it->second;
        return stats.consecutive_violations == 0 &&
               stats.compliance_percentage >= 95.0 &&
               stats.avg_rate_hz >= MIN_SENSOR_UPDATE_RATE_HZ &&
               stats.max_pipeline_latency_ms <= MAX_PIPELINE_LATENCY_MS &&
               stats.max_loop_delay_ms <= MAX_LOOP_DELAY_MS;
    }

    return false;
}

// Check if system timing is compliant
bool SensorTimingValidation::isSystemCompliant() const {
    return system_compliant_snapshot_.load(std::memory_order_acquire);
}

uint32_t SensorTimingValidation::getCriticalTimingEventCount() const noexcept {
    return critical_timing_event_count_snapshot_.load(std::memory_order_acquire);
}

bool SensorTimingValidation::isNominalUpdateRateSnapshot(const char* sensor_id) const noexcept {
    if (sensor_id == nullptr) {
        return false;
    }
    if (std::strcmp(sensor_id, "AIR_DATA_PRIMARY") == 0) {
        return air_data_nominal_snapshot_.load(std::memory_order_acquire);
    }
    if (std::strcmp(sensor_id, "INERTIAL_PRIMARY") == 0) {
        return inertial_nominal_snapshot_.load(std::memory_order_acquire);
    }

    std::lock_guard<std::mutex> lock(mutex_);
    for (const auto& entry : sensor_stats_) {
        if (entry.first == sensor_id) {
            const double nominal_rate = NOMINAL_SENSOR_UPDATE_RATE_HZ;
            return entry.second.current_rate_hz >= nominal_rate * 0.95 &&
                   entry.second.current_rate_hz <= nominal_rate * 1.05;
        }
    }
    return false;
}

void SensorTimingValidation::refreshControlTimingSnapshotUnlocked() noexcept {
    bool system_compliant = true;
    bool air_data_found = false;
    bool inertial_found = false;
    bool air_data_nominal = true;
    bool inertial_nominal = true;
    uint32_t critical_event_count = 0;

    for (const auto& entry : sensor_stats_) {
        const auto& sensor_id = entry.first;
        const auto& stats = entry.second;
        system_compliant = system_compliant &&
            stats.consecutive_violations == 0 &&
            stats.compliance_percentage >= 95.0 &&
            stats.avg_rate_hz >= MIN_SENSOR_UPDATE_RATE_HZ &&
            stats.max_pipeline_latency_ms <= MAX_PIPELINE_LATENCY_MS &&
            stats.max_loop_delay_ms <= MAX_LOOP_DELAY_MS;
        if (stats.consecutive_violations >= MAX_CONSECUTIVE_TIMING_VIOLATIONS) {
            ++critical_event_count;
        }

        const bool nominal_rate =
            stats.current_rate_hz >= NOMINAL_SENSOR_UPDATE_RATE_HZ * 0.95 &&
            stats.current_rate_hz <= NOMINAL_SENSOR_UPDATE_RATE_HZ * 1.05;
        if (sensor_id == "AIR_DATA_PRIMARY" || sensor_id == "ARINC429_PRIMARY_AIR_DATA") {
            air_data_found = true;
            air_data_nominal = air_data_nominal && nominal_rate;
        } else if (sensor_id == "INERTIAL_PRIMARY" || sensor_id == "ARINC429_PRIMARY_INERTIAL") {
            inertial_found = true;
            inertial_nominal = inertial_nominal && nominal_rate;
        }
    }

    system_compliant_snapshot_.store(system_compliant, std::memory_order_release);
    air_data_nominal_snapshot_.store(air_data_found && air_data_nominal,
                                    std::memory_order_release);
    inertial_nominal_snapshot_.store(inertial_found && inertial_nominal,
                                     std::memory_order_release);
    critical_timing_event_count_snapshot_.store(
        critical_event_count, std::memory_order_release);
}

// Enable/disable real time monitoring
void SensorTimingValidation::enableRealTimeMonitoring(bool enable) {
    real_time_monitoring_enabled_ = enable;
    AP_LOG_INFO(Subsystem::SENSOR_INTERFACE,
                std::string("Real time sensor timing monitoring ") + (enable ? "enabled" : "disabled"));
}

// Set violation callback
void SensorTimingValidation::setViolationCallback(
    std::function<void(const TimingViolationEvent&)> callback) {
    std::lock_guard<std::mutex> lock(mutex_);
    violation_callback_ = callback;
}

// Generate compliance report
bool SensorTimingValidation::generateComplianceReport(const std::string& filename) const {
    std::lock_guard<std::mutex> lock(mutex_);

    std::ofstream report(filename);
    if (!report.is_open()) {
        AP_LOG_ERROR(Subsystem::SENSOR_INTERFACE,
                     std::string("Failed to open compliance report file: ") + filename);
        return false;
    }

    auto now = std::chrono::system_clock::now();
    auto now_time_t = std::chrono::system_clock::to_time_t(now);

    report << "=== SENSOR TIMING COMPLIANCE REPORT ===\n";
    report << "Generated: " << std::ctime(&now_time_t);
    report << "\nRequirements:\n";
    report << " - Nominal update rate: " << NOMINAL_SENSOR_UPDATE_RATE_HZ << " Hz\n";
    report << " - Minimum update rate: " << MIN_SENSOR_UPDATE_RATE_HZ << " Hz\n";
    report << " - Maximum pipeline latency: " << MAX_PIPELINE_LATENCY_MS << " ms\n";
    report << " - Maximum loop delay: " << MAX_LOOP_DELAY_MS << " ms\n";
    report << " - Maximum fault detection time: " << MAX_FAULT_DETECTION_TIME_MS << " ms\n";

    auto health = getSystemHealth();

    report << "\n=== SYSTEM HEALTH ===\n";
    report << "Overall Compliant: " << (health.overall_compliant ? "YES" : "NO") << "\n";
    report << "System Min Rate: " << std::fixed << std::setprecision(1)
           << health.system_min_rate_hz << " Hz\n";
    report << "System Avg Rate: " << health.system_avg_rate_hz << " Hz\n";
    report << "System Max Latency: " << health.system_max_latency_ms << " ms\n";
    report << "System Avg Latency: " << health.system_avg_latency_ms << " ms\n";
    report << "System Max Loop Delay: " << health.system_max_loop_delay_ms << " ms\n";
    report << "Total Rate Violations: " << health.total_rate_violations << "\n";
    report << "Total Latency Violations: " << health.total_latency_violations << "\n";
    report << "Total Loop Delay Violations: " << health.total_loop_delay_violations << "\n";
    report << "Critical Timing Events: " << health.critical_timing_events << "\n";
    report << "Monitoring Duration: " << std::fixed << std::setprecision(2)
           << health.monitoring_duration_hours << " hours\n";

    report << "\n=== SENSOR STATISTICS ===\n";
    for (const auto& [sensor_id, stats] : health.sensor_stats) {
        report << "\nSensor: " << sensor_id << " (" << stats.sensor_type << ")\n";
        report << "  Compliant: " << (health.sensor_compliance.at(sensor_id) ? "YES" : "NO") << "\n";
        report << "  Current Rate: " << std::fixed << std::setprecision(1)
               << stats.current_rate_hz << " Hz\n";
        report << "  Rate Range: [" << stats.min_rate_hz << ", " << stats.max_rate_hz << "] Hz\n";
        report << "  Avg Rate: " << stats.avg_rate_hz << " Hz\n";
        report << "  Max Latency: " << stats.max_pipeline_latency_ms << " ms\n";
        report << "  Avg Latency: " << stats.avg_pipeline_latency_ms << " ms\n";
        report << "  Max Loop Delay: " << stats.max_loop_delay_ms << " ms\n";
        report << "  Avg Loop Delay: " << stats.avg_loop_delay_ms << " ms\n";
        report << "  Max Jitter: " << stats.max_jitter_ms << " ms\n";
        report << "  Avg Jitter: " << stats.avg_jitter_ms << " ms\n";
        report << "  Compliance %: " << std::fixed << std::setprecision(2)
               << stats.compliance_percentage << "%\n";
        report << "  Violations: Rate=" << stats.rate_violations
               << ", Latency=" << stats.latency_violations
               << ", Loop=" << stats.loop_delay_violations << "\n";
        report << "  Consecutive Violations: " << stats.consecutive_violations << "\n";
        report << "  Total Measurements: " << stats.total_measurements << "\n";
    }

    report << "\n=== RECENT VIOLATIONS ===\n";
    auto violations = getRecentViolations("", 20);
    for (const auto& violation : violations) {
        auto violation_time = std::chrono::system_clock::to_time_t(violation.timestamp);
        report << "\n" << std::ctime(&violation_time) << " - " << violation.sensor_id << "\n";
        report << "  Type: " << violation.violation_type << "\n";
        report << "  Measured: " << std::fixed << std::setprecision(2)
               << violation.measured_value << "\n";
        report << "  Required: " << violation.required_value << "\n";
        report << "  Margin: " << violation.violation_margin << "\n";
        report << "  Critical: " << (violation.critical ? "YES" : "NO") << "\n";
        report << "  Details: " << violation.details << "\n";
    }

    report << "\n=== CERTIFICATION STATUS ===\n";
    report << "DO-178C DAL A Compliance: "
           << (health.overall_compliant ? "PASS" : "FAIL") << "\n";

    if (health.overall_compliant) {
        report << "All sensor timing requirements met for certification.\n";
    } else {
        report << "WARNING: Timing violations detected. Not compliant for certification.\n";
    }

    report.close();

    AP_LOG_INFO(Subsystem::SENSOR_INTERFACE,
                std::string("Generated sensor timing compliance report: ") + filename);

    return true;
}

// Export timing data for analysis
bool SensorTimingValidation::exportTimingData(const std::string& filename,
                                             const std::string& sensor_id) const {
    std::lock_guard<std::mutex> lock(mutex_);

    std::ofstream data_file(filename);
    if (!data_file.is_open()) {
        AP_LOG_ERROR(Subsystem::SENSOR_INTERFACE,
                     std::string("Failed to open timing data file: ") + filename);
        return false;
    }

    // Write CSV header
    data_file << "timestamp,sensor_id,sensor_type,sequence_number,"
              << "sensor_read_time_ms,validation_time_ms,processing_time_ms,"
              << "pipeline_latency_ms,loop_delay_ms,update_period_ms,"
              << "instantaneous_rate_hz,rate_compliant,latency_compliant,"
              << "loop_compliant,overall_compliant\n";

    // Write measurement data
    for (const auto& [sid, stats] : sensor_stats_) {
        if (!sensor_id.empty() && sid != sensor_id) {
            continue;
        }

        for (const auto& measurement : stats.recent_measurements) {
            data_file << std::fixed << std::setprecision(6)
                     << std::chrono::duration<double>(measurement.processing_end_time.time_since_epoch()).count()
                     << "," << measurement.sensor_id
                     << "," << measurement.sensor_type
                     << "," << measurement.sequence_number
                     << "," << measurement.sensor_read_time_ms
                     << "," << measurement.validation_time_ms
                     << "," << measurement.processing_time_ms
                     << "," << measurement.total_pipeline_latency_ms
                     << "," << measurement.loop_delay_ms
                     << "," << measurement.update_period_ms
                     << "," << measurement.instantaneous_rate_hz
                     << "," << (measurement.rate_compliant ? "1" : "0")
                     << "," << (measurement.pipeline_latency_compliant ? "1" : "0")
                     << "," << (measurement.loop_delay_compliant ? "1" : "0")
                     << "," << (measurement.overall_compliant ? "1" : "0")
                     << "\n";
        }
    }

    data_file.close();

    AP_LOG_INFO(Subsystem::SENSOR_INTERFACE,
                std::string("Exported sensor timing data to: ") + filename);

    return true;
}

// Reset timing statistics
void SensorTimingValidation::resetStatistics(const std::string& sensor_id) {
    std::lock_guard<std::mutex> lock(mutex_);

    if (sensor_id.empty()) {
        // Reset all sensors
        for (auto& [sid, stats] : sensor_stats_) {
            stats.current_rate_hz = 0.0;
            stats.min_rate_hz = std::numeric_limits<double>::max();
            stats.max_rate_hz = 0.0;
            stats.avg_rate_hz = 0.0;
            stats.current_pipeline_latency_ms = 0.0;
            stats.max_pipeline_latency_ms = 0.0;
            stats.avg_pipeline_latency_ms = 0.0;
            stats.current_loop_delay_ms = 0.0;
            stats.max_loop_delay_ms = 0.0;
            stats.avg_loop_delay_ms = 0.0;
            stats.max_jitter_ms = 0.0;
            stats.avg_jitter_ms = 0.0;
            stats.last_update_time = std::chrono::steady_clock::time_point{};
            stats.total_measurements = 0;
            stats.rate_violations = 0;
            stats.latency_violations = 0;
            stats.loop_delay_violations = 0;
            stats.consecutive_violations = 0;
            stats.compliance_percentage = 100.0;
            stats.recent_measurements.clear();
            stats.monitoring_start_time = std::chrono::steady_clock::now();
        }
        violation_history_.clear();
        AP_LOG_INFO(Subsystem::SENSOR_INTERFACE,
                    "Reset timing statistics for all sensors");
    } else {
        // Reset specific sensor
        auto it = sensor_stats_.find(sensor_id);
        if (it != sensor_stats_.end()) {
            auto& stats = it->second;
            stats.current_rate_hz = 0.0;
            stats.min_rate_hz = std::numeric_limits<double>::max();
            stats.max_rate_hz = 0.0;
            stats.avg_rate_hz = 0.0;
            stats.current_pipeline_latency_ms = 0.0;
            stats.max_pipeline_latency_ms = 0.0;
            stats.avg_pipeline_latency_ms = 0.0;
            stats.current_loop_delay_ms = 0.0;
            stats.max_loop_delay_ms = 0.0;
            stats.avg_loop_delay_ms = 0.0;
            stats.max_jitter_ms = 0.0;
            stats.avg_jitter_ms = 0.0;
            stats.last_update_time = std::chrono::steady_clock::time_point{};
            stats.total_measurements = 0;
            stats.rate_violations = 0;
            stats.latency_violations = 0;
            stats.loop_delay_violations = 0;
            stats.consecutive_violations = 0;
            stats.compliance_percentage = 100.0;
            stats.recent_measurements.clear();
            stats.monitoring_start_time = std::chrono::steady_clock::now();

            // Remove violations for this sensor
            violation_history_.erase(
                std::remove_if(violation_history_.begin(), violation_history_.end(),
                              [&sensor_id](const TimingViolationEvent& v) {
                                  return v.sensor_id == sensor_id;
                              }),
                violation_history_.end());

            AP_LOG_INFO(Subsystem::SENSOR_INTERFACE,
                        std::string("Reset timing statistics for sensor: ") + sensor_id);
        }
    }
    refreshControlTimingSnapshotUnlocked();
}

// Get timing requirement margins
std::unordered_map<std::string, double>
SensorTimingValidation::getTimingMargins(const std::string& sensor_id) const {
    std::lock_guard<std::mutex> lock(mutex_);

    std::unordered_map<std::string, double> margins;

    auto it = sensor_stats_.find(sensor_id);
    if (it != sensor_stats_.end()) {
        const auto& stats = it->second;

        // Calculate margins as percentage of requirement
        double rate_margin = ((stats.min_rate_hz - MIN_SENSOR_UPDATE_RATE_HZ) /
                             MIN_SENSOR_UPDATE_RATE_HZ) * 100.0;
        double latency_margin = ((MAX_PIPELINE_LATENCY_MS - stats.max_pipeline_latency_ms) /
                                MAX_PIPELINE_LATENCY_MS) * 100.0;
        double loop_margin = ((MAX_LOOP_DELAY_MS - stats.max_loop_delay_ms) /
                             MAX_LOOP_DELAY_MS) * 100.0;
        double jitter_margin = ((TIMING_JITTER_THRESHOLD_MS - stats.max_jitter_ms) /
                               TIMING_JITTER_THRESHOLD_MS) * 100.0;

        margins["update_rate"] = rate_margin;
        margins["pipeline_latency"] = latency_margin;
        margins["loop_delay"] = loop_margin;
        margins["timing_jitter"] = jitter_margin;
    }

    return margins;
}

// Update sensor statistics with new measurement
void SensorTimingValidation::updateStatistics(const std::string& sensor_id,
                                             const SensorTimingMeasurement& measurement) {
    auto& stats = sensor_stats_[sensor_id];

    // Update current values
    stats.current_rate_hz = measurement.instantaneous_rate_hz;
    stats.current_pipeline_latency_ms = measurement.total_pipeline_latency_ms;
    stats.current_loop_delay_ms = measurement.loop_delay_ms;
    if (measurement.read_start_time != std::chrono::steady_clock::time_point{} &&
        (stats.last_update_time == std::chrono::steady_clock::time_point{} ||
         measurement.read_start_time > stats.last_update_time)) {
        stats.last_update_time = measurement.read_start_time;
    }

    // Update rate statistics
    if (measurement.instantaneous_rate_hz < stats.min_rate_hz) {
        stats.min_rate_hz = measurement.instantaneous_rate_hz;
    }
    if (measurement.instantaneous_rate_hz > stats.max_rate_hz) {
        stats.max_rate_hz = measurement.instantaneous_rate_hz;
    }

    // Update latency statistics
    if (measurement.total_pipeline_latency_ms > stats.max_pipeline_latency_ms) {
        stats.max_pipeline_latency_ms = measurement.total_pipeline_latency_ms;
    }
    if (measurement.loop_delay_ms > stats.max_loop_delay_ms) {
        stats.max_loop_delay_ms = measurement.loop_delay_ms;
    }

    // Calculate jitter
    double jitter = calculateJitter(sensor_id, measurement.update_period_ms);
    if (jitter > stats.max_jitter_ms) {
        stats.max_jitter_ms = jitter;
    }

    // Update running averages
    stats.total_measurements++;
    double alpha = 1.0 / stats.total_measurements;  // Simple running average

    stats.avg_rate_hz = stats.avg_rate_hz * (1.0 - alpha) +
                        measurement.instantaneous_rate_hz * alpha;
    stats.avg_pipeline_latency_ms = stats.avg_pipeline_latency_ms * (1.0 - alpha) +
                                    measurement.total_pipeline_latency_ms * alpha;
    stats.avg_loop_delay_ms = stats.avg_loop_delay_ms * (1.0 - alpha) +
                             measurement.loop_delay_ms * alpha;
    stats.avg_jitter_ms = stats.avg_jitter_ms * (1.0 - alpha) + jitter * alpha;

    // Update compliance percentage
    int violations = stats.rate_violations + stats.latency_violations +
                    stats.loop_delay_violations;
    stats.compliance_percentage = (1.0 - static_cast<double>(violations) /
                                  stats.total_measurements) * 100.0;

    // Store recent measurements
    stats.recent_measurements.push_back(measurement);
    if (stats.recent_measurements.size() > TIMING_HISTORY_WINDOW) {
        stats.recent_measurements.pop_front();
    }

    // Clean up old data periodically
    if (stats.total_measurements % 1000 == 0) {
        cleanupOldData();
    }
}

// Check for timing violations
void SensorTimingValidation::checkViolations(const std::string& sensor_id,
                                           const SensorTimingMeasurement& measurement) {
    auto& stats = sensor_stats_[sensor_id];
    TimingViolationEvent violation;
    bool has_violation = false;

    // Check rate violation
    if (!measurement.rate_compliant) {
        violation.timestamp = std::chrono::system_clock::now();
        violation.sensor_id = sensor_id;
        violation.violation_type = "rate";
        violation.measured_value = measurement.instantaneous_rate_hz;
        violation.required_value = MIN_SENSOR_UPDATE_RATE_HZ;
        violation.violation_margin = MIN_SENSOR_UPDATE_RATE_HZ -
                                   measurement.instantaneous_rate_hz;
        violation.consecutive_count = ++stats.consecutive_violations;
        violation.critical = stats.consecutive_violations >= MAX_CONSECUTIVE_TIMING_VIOLATIONS;
        violation.details = "Update rate below minimum requirement";

        stats.rate_violations++;
        has_violation = true;
        recordViolation(violation);
    }

    // Check pipeline latency violation
    if (!measurement.pipeline_latency_compliant) {
        violation.timestamp = std::chrono::system_clock::now();
        violation.sensor_id = sensor_id;
        violation.violation_type = "latency";
        violation.measured_value = measurement.total_pipeline_latency_ms;
        violation.required_value = MAX_PIPELINE_LATENCY_MS;
        violation.violation_margin = measurement.total_pipeline_latency_ms -
                                   MAX_PIPELINE_LATENCY_MS;
        violation.consecutive_count = stats.consecutive_violations;
        violation.critical = measurement.total_pipeline_latency_ms >
                            (MAX_PIPELINE_LATENCY_MS * 1.2);  // 20% over
        violation.details = "Pipeline latency exceeds maximum";

        stats.latency_violations++;
        has_violation = true;
        recordViolation(violation);
    }

    // Check loop delay violation
    if (!measurement.loop_delay_compliant) {
        violation.timestamp = std::chrono::system_clock::now();
        violation.sensor_id = sensor_id;
        violation.violation_type = "loop_delay";
        violation.measured_value = measurement.loop_delay_ms;
        violation.required_value = MAX_LOOP_DELAY_MS;
        violation.violation_margin = measurement.loop_delay_ms - MAX_LOOP_DELAY_MS;
        violation.consecutive_count = stats.consecutive_violations;
        violation.critical = measurement.loop_delay_ms > (MAX_LOOP_DELAY_MS * 1.2);
        violation.details = "Sensor-to-actuator loop delay exceeds maximum";

        stats.loop_delay_violations++;
        has_violation = true;
        recordViolation(violation);
    }

    // Reset consecutive violations if compliant
    if (!has_violation) {
        stats.consecutive_violations = 0;
    }
}

// Record timing violation event
void SensorTimingValidation::recordViolation(const TimingViolationEvent& event) {
    violation_history_.push_back(event);

    // Keep violation history limited
    while (violation_history_.size() > 1000) {
        violation_history_.pop_front();
    }

    // Call violation callback if set
    if (violation_callback_ && real_time_monitoring_enabled_) {
        violation_callback_(event);
    }

    // Log critical violations
    if (event.critical) {
        AP_LOG_CRITICAL(Subsystem::SENSOR_INTERFACE,
                        std::string("Critical timing violation. Sensor: ") + event.sensor_id +
                        ", Type: " + event.violation_type +
                        ", Value: " + std::to_string(event.measured_value) +
                        " (Required: " + std::to_string(event.required_value) +
                        "), Consecutive: " + std::to_string(event.consecutive_count));
    }
}

// Calculate timing jitter
double SensorTimingValidation::calculateJitter(const std::string& sensor_id,
                                              double current_period_ms) {
    auto& stats = sensor_stats_[sensor_id];

    // Calculate jitter as deviation from nominal period
    double jitter = std::abs(current_period_ms - NOMINAL_PERIOD_MS);

    // For more accurate jitter calculation, use recent measurements
    if (stats.recent_measurements.size() >= 2) {
        // Calculate period standard deviation
        std::vector<double> recent_periods;
        for (const auto& m : stats.recent_measurements) {
            recent_periods.push_back(m.update_period_ms);
        }

        double mean_period = std::accumulate(recent_periods.begin(),
                                           recent_periods.end(), 0.0) /
                            recent_periods.size();

        double period_variance = 0.0;
        for (double period : recent_periods) {
            period_variance += std::pow(period - mean_period, 2);
        }
        period_variance /= recent_periods.size();

        double period_std_dev = std::sqrt(period_variance);
        jitter = period_std_dev;  // Use standard deviation as jitter metric
    }

    return jitter;
}

// Cleanup old data
void SensorTimingValidation::cleanupOldData() {
    // Keep violation history to last 24 hours
    auto cutoff_time = std::chrono::system_clock::now() - std::chrono::hours(24);

    violation_history_.erase(
        std::remove_if(violation_history_.begin(), violation_history_.end(),
                      [cutoff_time](const TimingViolationEvent& v) {
                          return v.timestamp < cutoff_time;
                      }),
        violation_history_.end());
}

// Calculate standard deviation
double SensorTimingValidation::calculateStdDev(const std::vector<double>& values,
                                              double mean) {
    if (values.empty()) {
        return 0.0;
    }

    double variance = 0.0;
    for (double value : values) {
        variance += std::pow(value - mean, 2);
    }
    variance /= values.size();

    return std::sqrt(variance);
}

// RealTimeSensorMonitor implementation
SensorTimingValidation::RealTimeSensorMonitor::RealTimeSensorMonitor(
    const std::string& sensor_id, SensorTimingValidation* validator)
    : sensor_id_(sensor_id), validator_(validator) {
    sequence_number_ = validator_->global_sequence_number_++;
}

SensorTimingValidation::RealTimeSensorMonitor::~RealTimeSensorMonitor() {
    // Automatically record measurement on destruction
    if (read_start_ != std::chrono::steady_clock::time_point{}) {
        recordLoopEnd();
    }
}

void SensorTimingValidation::RealTimeSensorMonitor::recordReadStart() {
    read_start_ = std::chrono::steady_clock::now();
}

void SensorTimingValidation::RealTimeSensorMonitor::recordValidationStart() {
    validation_start_ = std::chrono::steady_clock::now();
}

void SensorTimingValidation::RealTimeSensorMonitor::recordProcessingEnd() {
    processing_end_ = std::chrono::steady_clock::now();
}

void SensorTimingValidation::RealTimeSensorMonitor::recordLoopEnd() {
    using namespace std::chrono;

    loop_end_ = steady_clock::now();

    // Calculate timing measurements
    SensorTimingMeasurement measurement{};
    measurement.sensor_id = sensor_id_;
    measurement.sensor_type = "unknown";  // Would be set from sensor registration
    measurement.read_start_time = read_start_;
    measurement.validation_start_time = validation_start_;
    measurement.processing_end_time = processing_end_;
    measurement.loop_end_time = loop_end_;
    measurement.sequence_number = sequence_number_;

    // Calculate durations
    measurement.sensor_read_time_ms = duration_cast<duration<double, std::milli>>(
        validation_start_ - read_start_).count();
    measurement.validation_time_ms = duration_cast<duration<double, std::milli>>(
        processing_end_ - validation_start_).count();
    measurement.processing_time_ms = duration_cast<duration<double, std::milli>>(
        processing_end_ - read_start_).count();
    measurement.total_pipeline_latency_ms = duration_cast<duration<double, std::milli>>(
        processing_end_ - read_start_).count();
    measurement.loop_delay_ms = duration_cast<duration<double, std::milli>>(
        loop_end_ - read_start_).count();

    // The validator derives rate from consecutive read start timestamps.
    // This scope measures processing duration and pipeline latency only.
    measurement.update_period_ms = 0.0;
    measurement.instantaneous_rate_hz = 0.0;

    // Record the measurement
    validator_->recordMeasurement(measurement);
}

SensorTimingValidation::SensorTimingMeasurement
SensorTimingValidation::RealTimeSensorMonitor::getCurrentMeasurement() const {
    // Return partial measurement for monitoring
    SensorTimingMeasurement measurement{};
    measurement.sensor_id = sensor_id_;
    measurement.read_start_time = read_start_;
    measurement.validation_start_time = validation_start_;
    measurement.processing_end_time = processing_end_;
    measurement.loop_end_time = loop_end_;
    measurement.sequence_number = sequence_number_;

    return measurement;
}

bool SensorTimingValidation::RealTimeSensorMonitor::isTimingCompliant() const {
    return validator_->isSensorCompliant(sensor_id_);
}

// Create monitor instance
std::unique_ptr<SensorTimingValidation::RealTimeSensorMonitor>
SensorTimingValidation::createMonitor(const std::string& sensor_id) {
    return std::make_unique<RealTimeSensorMonitor>(sensor_id, this);
}

} // namespace ap
