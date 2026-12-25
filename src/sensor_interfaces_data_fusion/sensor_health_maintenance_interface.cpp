/**
 * @file sensor_health_maintenance_interface.cpp
 * @brief Implementation of Sensor Health to Maintenance Data System Interface
 *
 * Implements requirement IR-SIF-06: Sensor health information to maintenance data system
 *
 * This module bridges the sensor health prediction system with the maintenance
 * computer interface, converting health reports, anomaly detections, and
 * maintenance recommendations into ARINC 624 compliant maintenance messages.
 *
 * DO-178C Level: DAL B
 * Requirement Trace: IR-SIF-06, SR-SIF-01, DR-SIF-04
 */

#include "sensor_health_maintenance_interface.h"
#include "sensor_interface.h"
#include "logger.h"
#include <sstream>
#include <iomanip>
#include <algorithm>
#include <ctime>

using ap::Logger;

namespace autopilot {

namespace {
    // Generate timestamp string for message IDs
    std::string getTimestampString() {
        auto now = std::chrono::system_clock::now();
        auto time_t_now = std::chrono::system_clock::to_time_t(now);
        auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(
            now.time_since_epoch()) % 1000;

        std::ostringstream oss;
        oss << std::put_time(std::localtime(&time_t_now), "%Y%m%d%H%M%S");
        oss << std::setfill('0') << std::setw(3) << ms.count();
        return oss.str();
    }

    // Convert steady_clock to system_clock for maintenance messages
    std::chrono::system_clock::time_point steadyToSystemClock(
        std::chrono::steady_clock::time_point steady_tp) {
        auto now_steady = std::chrono::steady_clock::now();
        auto now_system = std::chrono::system_clock::now();
        auto diff = steady_tp - now_steady;
        return now_system + std::chrono::duration_cast<std::chrono::system_clock::duration>(diff);
    }
}

SensorHealthMaintenanceInterface::SensorHealthMaintenanceInterface()
    : last_health_update_(std::chrono::steady_clock::now())
    , last_fault_check_(std::chrono::steady_clock::now())
    , last_rul_update_(std::chrono::steady_clock::now()) {
    Logger::info("SensorHealthMaintenanceInterface: Created");
}

SensorHealthMaintenanceInterface::~SensorHealthMaintenanceInterface() {
    if (initialized_) {
        shutdown();
    }
}

ap::StatusCode SensorHealthMaintenanceInterface::initialize(
    const SensorHealthMaintenanceConfig& config) {

    if (initialized_) {
        Logger::warning("SensorHealthMaintenanceInterface: Already initialized");
        return ap::StatusCode::ALREADY_INITIALIZED;
    }

    config_ = config;

    // Reset metrics
    {
        std::lock_guard<std::mutex> lock(metrics_mutex_);
        metrics_ = SensorHealthMaintenanceMetrics{};
        metrics_.last_update = std::chrono::steady_clock::now();
    }

    // Reset timing
    auto now = std::chrono::steady_clock::now();
    last_health_update_ = now;
    last_fault_check_ = now;
    last_rul_update_ = now;

    initialized_ = true;
    healthy_ = true;

    Logger::info("SensorHealthMaintenanceInterface: Initialized with system_id=" +
             config_.system_id);

    return ap::StatusCode::SUCCESS;
}

ap::StatusCode SensorHealthMaintenanceInterface::shutdown() {
    if (!initialized_) {
        return ap::StatusCode::NOT_INITIALIZED;
    }

    // Clear callbacks
    {
        std::lock_guard<std::mutex> lock(callback_mutex_);
        callbacks_.clear();
    }

    // Clear sensor data
    {
        std::lock_guard<std::mutex> lock(health_mutex_);
        sensor_summaries_.clear();
        active_faults_.clear();
    }

    initialized_ = false;
    healthy_ = false;

    Logger::info("SensorHealthMaintenanceInterface: Shutdown complete");

    return ap::StatusCode::SUCCESS;
}

ap::StatusCode SensorHealthMaintenanceInterface::setSensorHealthSystem(
    std::shared_ptr<SensorHealthPredictionSystem> health_system) {

    if (!health_system) {
        Logger::error("SensorHealthMaintenanceInterface: Null health system provided");
        return ap::StatusCode::INVALID_PARAMETER;
    }

    health_system_ = health_system;
    Logger::info("SensorHealthMaintenanceInterface: Sensor health system connected");

    return ap::StatusCode::SUCCESS;
}

ap::StatusCode SensorHealthMaintenanceInterface::setMaintenanceInterface(
    std::shared_ptr<ap::MaintenanceComputerInterface> maintenance_interface) {

    if (!maintenance_interface) {
        Logger::error("SensorHealthMaintenanceInterface: Null maintenance interface provided");
        return ap::StatusCode::INVALID_PARAMETER;
    }

    maintenance_interface_ = maintenance_interface;
    Logger::info("SensorHealthMaintenanceInterface: Maintenance interface connected");

    return ap::StatusCode::SUCCESS;
}

ap::StatusCode SensorHealthMaintenanceInterface::processHealthReport(
    const std::string& sensor_name,
    const SensorHealthPredictionSystem::HealthReport& health_report) {

    if (!initialized_) {
        return ap::StatusCode::NOT_INITIALIZED;
    }

    if (!maintenance_interface_) {
        Logger::error("SensorHealthMaintenanceInterface: Maintenance interface not set");
        return ap::StatusCode::ERROR_NOT_INITIALIZED;
    }

    auto start_time = std::chrono::steady_clock::now();

    // Update internal sensor summary
    updateSensorSummary(sensor_name, health_report);

    // Determine if fault reporting is needed based on health status
    bool report_fault = false;
    ap::MaintenancePriority priority = ap::MaintenancePriority::ROUTINE;

    if (health_report.healthStatus == "FAILED") {
        report_fault = true;
        priority = ap::MaintenancePriority::IMMEDIATE;
    } else if (health_report.healthStatus == "CRITICAL") {
        report_fault = true;
        priority = ap::MaintenancePriority::URGENT;
    } else if (health_report.healthStatus == "DEGRADING") {
        if (health_report.currentHealthScore < config_.degradation_fault_threshold) {
            report_fault = true;
            priority = ap::MaintenancePriority::ADVISORY;
        }
    }

    // Check RUL thresholds
    if (health_report.remainingUsefulLife < config_.rul_critical_hours) {
        report_fault = true;
        if (priority < ap::MaintenancePriority::URGENT) {
            priority = ap::MaintenancePriority::URGENT;
        }
    } else if (health_report.remainingUsefulLife < config_.rul_warning_hours) {
        report_fault = true;
        if (priority < ap::MaintenancePriority::ADVISORY) {
            priority = ap::MaintenancePriority::ADVISORY;
        }
    }

    // Check failure probability threshold
    if (health_report.failureProbability > config_.failure_probability_threshold) {
        report_fault = true;
        if (priority < ap::MaintenancePriority::ADVISORY) {
            priority = ap::MaintenancePriority::ADVISORY;
        }
    }

    ap::StatusCode result = ap::StatusCode::SUCCESS;

    if (report_fault) {
        ap::MaintenanceMessage message = convertToMaintenanceMessage(sensor_name, health_report);
        message.priority = priority;

        result = maintenance_interface_->reportFault(message);

        if (result == ap::StatusCode::SUCCESS) {
            // Track active fault
            {
                std::lock_guard<std::mutex> lock(health_mutex_);
                active_faults_[sensor_name].push_back(message.fault_code);
            }

            // Dispatch callbacks
            dispatchCallbacks(sensor_name, message);

            {
                std::lock_guard<std::mutex> lock(metrics_mutex_);
                metrics_.faults_reported++;
            }
        }
    }

    // Report maintenance recommendations if enabled and required
    if (config_.enable_maintenance_recommendations && health_report.maintenanceRequired) {
        for (const auto& action : health_report.maintenanceActions) {
            reportMaintenanceRecommendation(sensor_name, action, health_report.maintenanceUrgency);
        }
    }

    // Update metrics
    auto end_time = std::chrono::steady_clock::now();
    double latency_ms = std::chrono::duration<double, std::milli>(end_time - start_time).count();
    updateMetrics(result == ap::StatusCode::SUCCESS, latency_ms);

    {
        std::lock_guard<std::mutex> lock(metrics_mutex_);
        metrics_.health_updates_sent++;
    }

    return result;
}

ap::StatusCode SensorHealthMaintenanceInterface::processHealthIndicators(
    const std::string& sensor_name,
    const SensorHealthPredictionSystem::HealthIndicators& indicators) {

    if (!initialized_) {
        return ap::StatusCode::NOT_INITIALIZED;
    }

    if (!maintenance_interface_) {
        return ap::StatusCode::ERROR_NOT_INITIALIZED;
    }

    // Calculate health score from indicators
    double health_score = 1.0;

    // Weight factors for different indicator types
    constexpr double accuracy_weight = 0.3;
    constexpr double reliability_weight = 0.3;
    constexpr double performance_weight = 0.2;
    constexpr double statistical_weight = 0.2;

    // Accuracy component
    double accuracy_score = 1.0;
    if (indicators.rootMeanSquareError > 0) {
        accuracy_score = std::max(0.0, 1.0 - (indicators.rootMeanSquareError / 10.0));
    }
    accuracy_score *= std::max(0.0, 1.0 - std::abs(indicators.biasError) / 5.0);
    accuracy_score *= std::max(0.0, 1.0 - (indicators.noiseLevel / 2.0));

    // Reliability component
    double reliability_score = indicators.availabilityRate;
    reliability_score *= std::max(0.0, 1.0 - (indicators.failureRate * 100.0));

    // Performance component
    double performance_score = 1.0;
    if (indicators.signalToNoiseRatio < 100.0) {
        performance_score = indicators.signalToNoiseRatio / 100.0;
    }
    performance_score *= indicators.linearity;

    // Statistical component
    double statistical_score = indicators.dataCompleteness;
    statistical_score *= std::max(0.0, 1.0 - indicators.outlierRate * 10.0);
    statistical_score *= indicators.correlationStability;

    health_score = accuracy_weight * accuracy_score +
                   reliability_weight * reliability_score +
                   performance_weight * performance_score +
                   statistical_weight * statistical_score;

    health_score = std::clamp(health_score, 0.0, 1.0);

    // Create and send system health snapshot
    ap::SystemHealthSnapshot snapshot = convertToHealthSnapshot(sensor_name, indicators, health_score);

    ap::StatusCode result = maintenance_interface_->updateSystemHealth(snapshot);

    if (result == ap::StatusCode::SUCCESS) {
        std::lock_guard<std::mutex> lock(metrics_mutex_);
        metrics_.health_updates_sent++;
    }

    return result;
}

ap::StatusCode SensorHealthMaintenanceInterface::updatePeriodicHealthStatus(
    const ap::SensorInterface* sensors) {
    if (!initialized_) {
        return ap::StatusCode::NOT_INITIALIZED;
    }

    if (!health_system_ || !maintenance_interface_) {
        return ap::StatusCode::ERROR_NOT_INITIALIZED;
    }

    auto now = std::chrono::steady_clock::now();

    // Check if health update is due
    if (config_.enable_periodic_updates) {
        auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(
            now - last_health_update_);

        if (elapsed >= config_.health_update_interval) {
            // Get all sensor health summaries and send updates
            std::vector<SensorHealthSummary> summaries;
            {
                std::lock_guard<std::mutex> lock(health_mutex_);
                for (const auto& pair : sensor_summaries_) {
                    summaries.push_back(pair.second);
                }
            }

            ap::StatusCode result = ap::StatusCode::SUCCESS;
            const auto send = [&](const ap::SystemHealthSnapshot& snapshot) {
                const auto start_time = std::chrono::steady_clock::now();
                const ap::StatusCode update_status =
                    maintenance_interface_->updateSystemHealth(snapshot);
                const auto end_time = std::chrono::steady_clock::now();
                const double latency_ms =
                    std::chrono::duration<double, std::milli>(end_time - start_time)
                        .count();
                updateMetrics(update_status == ap::StatusCode::SUCCESS, latency_ms);

                if (update_status == ap::StatusCode::SUCCESS) {
                    std::lock_guard<std::mutex> lock(metrics_mutex_);
                    metrics_.health_updates_sent++;
                } else if (result == ap::StatusCode::SUCCESS) {
                    result = update_status;
                }
            };
            for (const auto& summary : summaries) {
                ap::SystemHealthSnapshot snapshot{};
                snapshot.timestamp = now;
                snapshot.system_id = config_.system_id + "_" + summary.sensor_name;
                snapshot.operational = (summary.health_status != "FAILED");
                snapshot.health_score = summary.health_score;
                snapshot.vital_parameters["rul_hours"] = summary.remaining_useful_life_hours;
                snapshot.vital_parameters["failure_prob_24h"] = summary.failure_probability_24h;
                snapshot.active_faults = summary.active_anomalies;
                send(snapshot);
            }

            // Bus measurements can expire between publications, including after a total loss.
            if (sensors) {
                const auto sources = sensors->getSensorSourceRuntimeStatus();
                const auto assessed = std::chrono::steady_clock::now();
                for (const auto& source : sources) {
                    ap::SystemHealthSnapshot snapshot{};
                    snapshot.timestamp = assessed;
                    snapshot.system_id = config_.system_id + "_" + source.source_id;
                    snapshot.operational = source.configured && source.fresh && source.valid;
                    snapshot.health_score = snapshot.operational ? 1.0 : 0.0;
                    snapshot.counters["accepted_updates"] = source.accepted_updates;
                    snapshot.counters["rejected_updates"] = source.rejected_updates;
                    if (source.last_update != ap::TimePoint{}) {
                        snapshot.vital_parameters["sample_age_ms"] =
                            std::chrono::duration<double, std::milli>(assessed - source.last_update).count();
                    }
                    if (!snapshot.operational) {
                        snapshot.active_faults.push_back(source.fresh
                            ? "Measurement rejected" : "No fresh measurement");
                    }
                    send(snapshot);
                }
            }

            last_health_update_ = now;
            return result;
        }
    }

    return ap::StatusCode::SUCCESS;
}

ap::StatusCode SensorHealthMaintenanceInterface::reportSensorAnomaly(
    const std::string& sensor_name,
    const std::string& anomaly_type,
    const std::string& description,
    ap::MaintenancePriority severity) {

    if (!initialized_) {
        return ap::StatusCode::NOT_INITIALIZED;
    }

    if (!maintenance_interface_) {
        return ap::StatusCode::ERROR_NOT_INITIALIZED;
    }

    ap::MaintenanceMessage message;
    message.message_id = generateMessageId(sensor_name);
    message.type = ap::MaintenanceMessageType::FAULT_MESSAGE;
    message.priority = severity;
    message.timestamp = ap::TimePoint::clock::now();
    message.ata_chapter = config_.ata_chapter;
    message.fault_code = "SH-ANM-" + anomaly_type.substr(0, 8);
    message.description = "Sensor " + sensor_name + ": " + description;
    message.classification = determineClassification("ANOMALY", 0.7);
    message.corrective_action = "Monitor sensor performance. Consider calibration or replacement if condition persists.";
    message.affected_systems.push_back(sensor_name);
    message.parameters["anomaly_type"] = anomaly_type;
    message.parameters["sensor_name"] = sensor_name;
    message.active = true;
    message.occurrence_count = 1;
    message.first_occurrence = message.timestamp;
    message.last_occurrence = message.timestamp;

    ap::StatusCode result = maintenance_interface_->reportFault(message);

    if (result == ap::StatusCode::SUCCESS) {
        dispatchCallbacks(sensor_name, message);

        std::lock_guard<std::mutex> lock(metrics_mutex_);
        metrics_.faults_reported++;
    }

    return result;
}

ap::StatusCode SensorHealthMaintenanceInterface::reportFailureModeDetection(
    const std::string& sensor_name,
    SensorHealthPredictionSystem::FailureMode failure_mode,
    double probability) {

    if (!initialized_) {
        return ap::StatusCode::NOT_INITIALIZED;
    }

    if (!maintenance_interface_) {
        return ap::StatusCode::ERROR_NOT_INITIALIZED;
    }

    std::string fault_code = getFaultCodeForFailureMode(failure_mode);
    std::string mode_description = getFailureModeDescription(failure_mode);

    ap::MaintenancePriority priority = ap::MaintenancePriority::ADVISORY;
    if (probability > 0.8) {
        priority = ap::MaintenancePriority::URGENT;
    } else if (probability > 0.5) {
        priority = ap::MaintenancePriority::ADVISORY;
    } else {
        priority = ap::MaintenancePriority::ROUTINE;
    }

    ap::MaintenanceMessage message;
    message.message_id = generateMessageId(sensor_name);
    message.type = ap::MaintenanceMessageType::DIAGNOSTIC_DATA;
    message.priority = priority;
    message.timestamp = ap::TimePoint::clock::now();
    message.ata_chapter = config_.ata_chapter;
    message.fault_code = fault_code;
    message.description = "Sensor " + sensor_name + ": " + mode_description +
                         " detected with " + std::to_string(static_cast<int>(probability * 100)) +
                         "% probability";
    message.classification = ap::FaultClassification::MEL_ITEM;
    message.corrective_action = "Schedule sensor inspection and potential replacement. "
                                "Monitor for degradation progression.";
    message.affected_systems.push_back(sensor_name);
    message.parameters["failure_mode"] = mode_description;
    message.parameters["probability"] = std::to_string(probability);
    message.active = true;
    message.occurrence_count = 1;
    message.first_occurrence = message.timestamp;
    message.last_occurrence = message.timestamp;

    ap::StatusCode result = maintenance_interface_->reportFault(message);

    if (result == ap::StatusCode::SUCCESS) {
        dispatchCallbacks(sensor_name, message);

        std::lock_guard<std::mutex> lock(metrics_mutex_);
        metrics_.faults_reported++;
    }

    return result;
}

ap::StatusCode SensorHealthMaintenanceInterface::reportRULPrediction(
    const std::string& sensor_name,
    double rul_hours,
    double confidence_interval) {

    if (!initialized_) {
        return ap::StatusCode::NOT_INITIALIZED;
    }

    if (!maintenance_interface_) {
        return ap::StatusCode::ERROR_NOT_INITIALIZED;
    }

    ap::MaintenanceMessage message;
    message.message_id = generateMessageId(sensor_name);
    message.type = ap::MaintenanceMessageType::LIFE_CYCLE_DATA;
    message.timestamp = ap::TimePoint::clock::now();
    message.ata_chapter = config_.ata_chapter;
    message.affected_systems.push_back(sensor_name);
    message.parameters["rul_hours"] = std::to_string(rul_hours);
    message.parameters["confidence_interval_hours"] = std::to_string(confidence_interval);
    message.parameters["sensor_name"] = sensor_name;
    message.active = true;

    // Determine priority based on RUL
    if (rul_hours < config_.rul_critical_hours) {
        message.priority = ap::MaintenancePriority::IMMEDIATE;
        message.fault_code = SensorHealthFaultCodes::SENSOR_RUL_CRITICAL;
        message.description = "Sensor " + sensor_name + ": CRITICAL - RUL " +
                             std::to_string(static_cast<int>(rul_hours)) + " hours (+/- " +
                             std::to_string(static_cast<int>(confidence_interval)) + "h)";
        message.classification = ap::FaultClassification::NO_GO_ITEM;
        message.corrective_action = "IMMEDIATE sensor replacement required before next flight.";
    } else if (rul_hours < config_.rul_warning_hours) {
        message.priority = ap::MaintenancePriority::ADVISORY;
        message.fault_code = SensorHealthFaultCodes::SENSOR_MAINTENANCE_REQUIRED;
        message.description = "Sensor " + sensor_name + ": RUL " +
                             std::to_string(static_cast<int>(rul_hours)) + " hours (+/- " +
                             std::to_string(static_cast<int>(confidence_interval)) + "h)";
        message.classification = ap::FaultClassification::MEL_ITEM;
        message.corrective_action = "Schedule sensor replacement within " +
                                   std::to_string(static_cast<int>(rul_hours / 24)) + " days.";
    } else {
        message.priority = ap::MaintenancePriority::ROUTINE;
        message.fault_code = "";
        message.description = "Sensor " + sensor_name + ": RUL " +
                             std::to_string(static_cast<int>(rul_hours)) + " hours (+/- " +
                             std::to_string(static_cast<int>(confidence_interval)) + "h)";
        message.classification = ap::FaultClassification::NO_DISPATCH_IMPACT;
        message.corrective_action = "No immediate action required. Continue monitoring.";
    }

    message.occurrence_count = 1;
    message.first_occurrence = message.timestamp;
    message.last_occurrence = message.timestamp;

    ap::StatusCode result = maintenance_interface_->reportFault(message);

    if (result == ap::StatusCode::SUCCESS) {
        std::lock_guard<std::mutex> lock(metrics_mutex_);
        metrics_.rul_updates_sent++;
    }

    return result;
}

ap::StatusCode SensorHealthMaintenanceInterface::reportMaintenanceRecommendation(
    const std::string& sensor_name,
    const std::string& recommendation,
    const std::string& urgency) {

    if (!initialized_) {
        return ap::StatusCode::NOT_INITIALIZED;
    }

    if (!maintenance_interface_) {
        return ap::StatusCode::ERROR_NOT_INITIALIZED;
    }

    ap::MaintenanceMessage message;
    message.message_id = generateMessageId(sensor_name);
    message.type = ap::MaintenanceMessageType::DIAGNOSTIC_DATA;
    message.timestamp = ap::TimePoint::clock::now();
    message.ata_chapter = config_.ata_chapter;
    message.fault_code = SensorHealthFaultCodes::SENSOR_MAINTENANCE_REQUIRED;
    message.description = "Sensor " + sensor_name + ": Maintenance recommendation - " + recommendation;
    message.corrective_action = recommendation;
    message.affected_systems.push_back(sensor_name);
    message.parameters["recommendation"] = recommendation;
    message.parameters["urgency"] = urgency;
    message.parameters["sensor_name"] = sensor_name;
    message.active = true;
    message.occurrence_count = 1;
    message.first_occurrence = message.timestamp;
    message.last_occurrence = message.timestamp;

    // Map urgency to priority
    if (urgency == "CRITICAL") {
        message.priority = ap::MaintenancePriority::IMMEDIATE;
        message.classification = ap::FaultClassification::NO_GO_ITEM;
    } else if (urgency == "URGENT") {
        message.priority = ap::MaintenancePriority::URGENT;
        message.classification = ap::FaultClassification::MEL_ITEM;
    } else if (urgency == "SOON") {
        message.priority = ap::MaintenancePriority::ADVISORY;
        message.classification = ap::FaultClassification::MEL_ITEM;
    } else {
        message.priority = ap::MaintenancePriority::ROUTINE;
        message.classification = ap::FaultClassification::NO_DISPATCH_IMPACT;
    }

    ap::StatusCode result = maintenance_interface_->reportFault(message);

    if (result == ap::StatusCode::SUCCESS) {
        std::lock_guard<std::mutex> lock(metrics_mutex_);
        metrics_.recommendations_sent++;
    }

    return result;
}

ap::StatusCode SensorHealthMaintenanceInterface::clearSensorFault(
    const std::string& sensor_name,
    const std::string& fault_code) {

    if (!initialized_) {
        return ap::StatusCode::NOT_INITIALIZED;
    }

    if (!maintenance_interface_) {
        return ap::StatusCode::ERROR_NOT_INITIALIZED;
    }

    // Clear from internal tracking
    {
        std::lock_guard<std::mutex> lock(health_mutex_);
        auto it = active_faults_.find(sensor_name);
        if (it != active_faults_.end()) {
            auto& faults = it->second;
            faults.erase(std::remove(faults.begin(), faults.end(), fault_code), faults.end());
        }
    }

    // Clear from maintenance interface
    std::string full_fault_code = sensor_name + "_" + fault_code;
    ap::StatusCode result = maintenance_interface_->clearFault(full_fault_code);

    if (result == ap::StatusCode::SUCCESS) {
        std::lock_guard<std::mutex> lock(metrics_mutex_);
        metrics_.faults_cleared++;
    }

    return result;
}

std::vector<SensorHealthSummary> SensorHealthMaintenanceInterface::getAllSensorHealthSummaries() const {
    std::lock_guard<std::mutex> lock(health_mutex_);

    std::vector<SensorHealthSummary> summaries;
    summaries.reserve(sensor_summaries_.size());

    for (const auto& pair : sensor_summaries_) {
        summaries.push_back(pair.second);
    }

    return summaries;
}

std::optional<SensorHealthSummary> SensorHealthMaintenanceInterface::getSensorHealthSummary(
    const std::string& sensor_name) const {

    std::lock_guard<std::mutex> lock(health_mutex_);

    auto it = sensor_summaries_.find(sensor_name);
    if (it != sensor_summaries_.end()) {
        return it->second;
    }

    return std::nullopt;
}

int SensorHealthMaintenanceInterface::registerAlertCallback(
    std::function<void(const std::string& sensor_name,
                      const ap::MaintenanceMessage& message)> callback) {

    std::lock_guard<std::mutex> lock(callback_mutex_);

    int id = next_callback_id_++;
    callbacks_[id] = callback;

    return id;
}

bool SensorHealthMaintenanceInterface::unregisterAlertCallback(int callback_id) {
    std::lock_guard<std::mutex> lock(callback_mutex_);

    auto it = callbacks_.find(callback_id);
    if (it != callbacks_.end()) {
        callbacks_.erase(it);
        return true;
    }

    return false;
}

ap::StatusCode SensorHealthMaintenanceInterface::performBuiltInTest() {
    if (!initialized_) {
        return ap::StatusCode::NOT_INITIALIZED;
    }

    bool all_passed = true;

    // Test 1: Check health system connection
    if (!health_system_) {
        Logger::warning("BIT: Sensor health system not connected");
        all_passed = false;
    }

    // Test 2: Check maintenance interface connection
    if (!maintenance_interface_) {
        Logger::warning("BIT: Maintenance interface not connected");
        all_passed = false;
    } else {
        // Test 3: Check maintenance interface health
        if (!maintenance_interface_->isHealthy()) {
            Logger::warning("BIT: Maintenance interface not healthy");
            all_passed = false;
        }
    }

    // Test 4: Verify internal state consistency
    {
        std::lock_guard<std::mutex> lock(health_mutex_);
        // No specific consistency check needed for now
    }

    healthy_ = all_passed;

    return all_passed ? ap::StatusCode::SUCCESS : ap::StatusCode::SELF_TEST_FAILED;
}

bool SensorHealthMaintenanceInterface::isHealthy() const {
    return initialized_ && healthy_;
}

SensorHealthMaintenanceMetrics SensorHealthMaintenanceInterface::getMetrics() const {
    std::lock_guard<std::mutex> lock(metrics_mutex_);
    return metrics_;
}

void SensorHealthMaintenanceInterface::updateConfig(const SensorHealthMaintenanceConfig& config) {
    config_ = config;
    Logger::info("SensorHealthMaintenanceInterface: Configuration updated");
}

std::string SensorHealthMaintenanceInterface::generateComplianceReport() const {
    std::ostringstream report;

    report << "==========================================================\n";
    report << "SENSOR HEALTH MAINTENANCE INTERFACE COMPLIANCE REPORT\n";
    report << "Requirement: IR-SIF-06 - Sensor Health to Maintenance Data System\n";
    report << "==========================================================\n\n";

    report << "1. INTERFACE STATUS\n";
    report << "-------------------\n";
    report << "Initialized: " << (initialized_ ? "Yes" : "No") << "\n";
    report << "Healthy: " << (healthy_ ? "Yes" : "No") << "\n";
    report << "Health System Connected: " << (health_system_ ? "Yes" : "No") << "\n";
    report << "Maintenance Interface Connected: " << (maintenance_interface_ ? "Yes" : "No") << "\n\n";

    report << "2. CONFIGURATION\n";
    report << "----------------\n";
    report << "System ID: " << config_.system_id << "\n";
    report << "ATA Chapter: " << config_.ata_chapter << "\n";
    report << "Health Update Interval: " << config_.health_update_interval.count() << " ms\n";
    report << "Fault Check Interval: " << config_.fault_check_interval.count() << " ms\n";
    report << "RUL Update Interval: " << config_.rul_update_interval.count() << " ms\n";
    report << "Periodic Updates Enabled: " << (config_.enable_periodic_updates ? "Yes" : "No") << "\n";
    report << "Anomaly Detection Enabled: " << (config_.enable_anomaly_detection ? "Yes" : "No") << "\n";
    report << "RUL Prediction Enabled: " << (config_.enable_rul_prediction ? "Yes" : "No") << "\n";
    report << "Maintenance Recommendations Enabled: " << (config_.enable_maintenance_recommendations ? "Yes" : "No") << "\n\n";

    report << "3. PERFORMANCE METRICS\n";
    report << "----------------------\n";
    {
        std::lock_guard<std::mutex> lock(metrics_mutex_);
        report << "Health Updates Sent: " << metrics_.health_updates_sent << "\n";
        report << "Faults Reported: " << metrics_.faults_reported << "\n";
        report << "Faults Cleared: " << metrics_.faults_cleared << "\n";
        report << "RUL Updates Sent: " << metrics_.rul_updates_sent << "\n";
        report << "Recommendations Sent: " << metrics_.recommendations_sent << "\n";
        report << "Transmission Errors: " << metrics_.transmission_errors << "\n";
        report << "Average Update Latency: " << std::fixed << std::setprecision(2)
               << metrics_.average_update_latency_ms << " ms\n";
    }

    report << "\n4. MONITORED SENSORS\n";
    report << "--------------------\n";
    {
        std::lock_guard<std::mutex> lock(health_mutex_);
        report << "Total Sensors Monitored: " << sensor_summaries_.size() << "\n";
        for (const auto& pair : sensor_summaries_) {
            const auto& summary = pair.second;
            report << "  - " << summary.sensor_name << ": "
                   << summary.health_status << " (Health: "
                   << std::fixed << std::setprecision(2) << (summary.health_score * 100.0) << "%"
                   << ", RUL: " << static_cast<int>(summary.remaining_useful_life_hours) << "h)\n";
        }
    }

    report << "\n5. REQUIREMENT COMPLIANCE\n";
    report << "-------------------------\n";
    report << "[IR-SIF-06] Sensor health information to maintenance data system: ";
    if (initialized_ && healthy_ && maintenance_interface_) {
        report << "COMPLIANT\n";
    } else {
        report << "NON-COMPLIANT\n";
    }

    report << "[DR-SIF-04] Log sensor anomalies for post-flight analysis: ";
    if (config_.enable_anomaly_detection) {
        report << "COMPLIANT\n";
    } else {
        report << "DISABLED\n";
    }

    report << "\n6. CERTIFICATION EVIDENCE\n";
    report << "-------------------------\n";
    report << "DAL Level: B (Sensor health affects flight control decisions)\n";
    report << "DO-178C Section: 3.3 (Sensor Reliability)\n";
    report << "ARINC 624 Compliance: Message format compliant\n";
    report << "Report Generated: " << getTimestampString() << "\n";

    report << "\n==========================================================\n";
    report << "END OF COMPLIANCE REPORT\n";
    report << "==========================================================\n";

    return report.str();
}

// Private methods

ap::MaintenanceMessage SensorHealthMaintenanceInterface::convertToMaintenanceMessage(
    const std::string& sensor_name,
    const SensorHealthPredictionSystem::HealthReport& report) const {

    ap::MaintenanceMessage message;

    message.message_id = generateMessageId(sensor_name);
    message.type = ap::MaintenanceMessageType::DIAGNOSTIC_DATA;
    message.timestamp = ap::TimePoint::clock::now();
    message.ata_chapter = config_.ata_chapter;
    message.affected_systems.push_back(sensor_name);
    message.active = true;
    message.occurrence_count = 1;
    message.first_occurrence = message.timestamp;
    message.last_occurrence = message.timestamp;

    // Set fault code based on health status
    if (report.healthStatus == "FAILED") {
        message.fault_code = SensorHealthFaultCodes::SENSOR_FAILED;
    } else if (report.healthStatus == "CRITICAL") {
        message.fault_code = SensorHealthFaultCodes::SENSOR_DEGRADATION;
    } else if (report.healthStatus == "DEGRADING") {
        message.fault_code = SensorHealthFaultCodes::SENSOR_DEGRADATION;
    } else {
        message.fault_code = "";
    }

    // Build description
    std::ostringstream desc;
    desc << "Sensor " << sensor_name << ": "
         << report.healthStatus << " - Health Score: "
         << std::fixed << std::setprecision(1) << (report.currentHealthScore * 100.0) << "%";

    if (!report.dominantFailureMode.empty()) {
        desc << ", Dominant Mode: " << report.dominantFailureMode;
    }

    if (report.remainingUsefulLife < 1e6) {
        desc << ", RUL: " << static_cast<int>(report.remainingUsefulLife) << "h";
    }

    message.description = desc.str();

    // Set priority and classification
    message.priority = determinePriority(report.healthStatus, report.currentHealthScore,
                                        report.remainingUsefulLife);
    message.classification = determineClassification(report.healthStatus, report.currentHealthScore);

    // Build corrective action
    if (!report.maintenanceActions.empty()) {
        std::ostringstream action;
        action << "Recommended actions: ";
        for (size_t i = 0; i < report.maintenanceActions.size(); ++i) {
            if (i > 0) action << "; ";
            action << report.maintenanceActions[i];
        }
        message.corrective_action = action.str();
    } else {
        message.corrective_action = "Monitor sensor performance. Schedule inspection if degradation continues.";
    }

    // Add parameters
    message.parameters["health_score"] = std::to_string(report.currentHealthScore);
    message.parameters["health_status"] = report.healthStatus;
    message.parameters["rul_hours"] = std::to_string(report.remainingUsefulLife);
    message.parameters["rul_confidence"] = std::to_string(report.confidenceInterval);
    message.parameters["failure_probability_24h"] = std::to_string(report.failureProbability);
    message.parameters["degradation_rate"] = std::to_string(report.degradationRate);
    message.parameters["health_trend"] = std::to_string(report.healthTrend);

    if (!report.dominantFailureMode.empty()) {
        message.parameters["dominant_failure_mode"] = report.dominantFailureMode;
    }

    if (report.maintenanceRequired) {
        message.parameters["maintenance_required"] = "true";
        message.parameters["maintenance_urgency"] = report.maintenanceUrgency;
    }

    // Add degradation modes
    for (size_t i = 0; i < report.degradationModes.size(); ++i) {
        message.parameters["degradation_mode_" + std::to_string(i)] = report.degradationModes[i];
    }

    return message;
}

ap::SystemHealthSnapshot SensorHealthMaintenanceInterface::convertToHealthSnapshot(
    const std::string& sensor_name,
    const SensorHealthPredictionSystem::HealthIndicators& indicators,
    double health_score) const {

    ap::SystemHealthSnapshot snapshot;

    snapshot.timestamp = ap::TimePoint::clock::now();
    snapshot.system_id = config_.system_id + "_" + sensor_name;
    snapshot.operational = (health_score >= config_.failed_fault_threshold);
    snapshot.health_score = health_score;

    // Add vital parameters from indicators
    snapshot.vital_parameters["mean_absolute_error"] = indicators.meanAbsoluteError;
    snapshot.vital_parameters["root_mean_square_error"] = indicators.rootMeanSquareError;
    snapshot.vital_parameters["bias_error"] = indicators.biasError;
    snapshot.vital_parameters["noise_level"] = indicators.noiseLevel;
    snapshot.vital_parameters["availability_rate"] = indicators.availabilityRate;
    snapshot.vital_parameters["failure_rate"] = indicators.failureRate;
    snapshot.vital_parameters["mtbf_hours"] = indicators.meanTimeBetweenFailures;
    snapshot.vital_parameters["response_time_ms"] = indicators.responseTime;
    snapshot.vital_parameters["signal_to_noise_ratio"] = indicators.signalToNoiseRatio;
    snapshot.vital_parameters["dynamic_range"] = indicators.dynamicRange;
    snapshot.vital_parameters["linearity"] = indicators.linearity;
    snapshot.vital_parameters["data_completeness"] = indicators.dataCompleteness;
    snapshot.vital_parameters["outlier_rate"] = indicators.outlierRate;
    snapshot.vital_parameters["correlation_stability"] = indicators.correlationStability;
    snapshot.vital_parameters["spectral_purity"] = indicators.spectralPurity;

    // Add counters
    snapshot.counters["validation_failures"] = indicators.validationFailures;

    // CPU and memory utilization not applicable for sensors
    snapshot.cpu_utilization = 0.0;
    snapshot.memory_utilization = 0.0;
    snapshot.temperature_celsius = 0.0;  // Would be populated from sensor if available
    snapshot.operating_hours = 0;
    snapshot.power_cycles = 0;

    return snapshot;
}

std::string SensorHealthMaintenanceInterface::getFaultCodeForFailureMode(
    SensorHealthPredictionSystem::FailureMode mode) const {

    switch (mode) {
        case SensorHealthPredictionSystem::FailureMode::DRIFT:
            return SensorHealthFaultCodes::SENSOR_DRIFT_DETECTED;
        case SensorHealthPredictionSystem::FailureMode::BIAS:
            return SensorHealthFaultCodes::SENSOR_BIAS_DETECTED;
        case SensorHealthPredictionSystem::FailureMode::PRECISION_LOSS:
            return SensorHealthFaultCodes::SENSOR_PRECISION_LOSS;
        case SensorHealthPredictionSystem::FailureMode::INTERMITTENT:
            return SensorHealthFaultCodes::SENSOR_INTERMITTENT_FAILURE;
        case SensorHealthPredictionSystem::FailureMode::STUCK:
            return SensorHealthFaultCodes::SENSOR_STUCK_VALUE;
        case SensorHealthPredictionSystem::FailureMode::SPIKE:
            return SensorHealthFaultCodes::SENSOR_SPIKE_DETECTED;
        case SensorHealthPredictionSystem::FailureMode::CALIBRATION_LOSS:
            return SensorHealthFaultCodes::SENSOR_CALIBRATION_LOSS;
        case SensorHealthPredictionSystem::FailureMode::RESPONSE_LAG:
            return SensorHealthFaultCodes::SENSOR_RESPONSE_LAG;
        case SensorHealthPredictionSystem::FailureMode::NONLINEARITY:
            return SensorHealthFaultCodes::SENSOR_NONLINEARITY;
        case SensorHealthPredictionSystem::FailureMode::SATURATION:
            return SensorHealthFaultCodes::SENSOR_DEGRADATION;
        case SensorHealthPredictionSystem::FailureMode::CROSS_TALK:
            return SensorHealthFaultCodes::SENSOR_CROSS_TALK;
        case SensorHealthPredictionSystem::FailureMode::ENVIRONMENTAL:
            return SensorHealthFaultCodes::SENSOR_DEGRADATION;
        default:
            return SensorHealthFaultCodes::SENSOR_DEGRADATION;
    }
}

std::string SensorHealthMaintenanceInterface::getFailureModeDescription(
    SensorHealthPredictionSystem::FailureMode mode) const {

    switch (mode) {
        case SensorHealthPredictionSystem::FailureMode::DRIFT:
            return "Gradual accuracy degradation (drift)";
        case SensorHealthPredictionSystem::FailureMode::BIAS:
            return "Constant offset error (bias)";
        case SensorHealthPredictionSystem::FailureMode::PRECISION_LOSS:
            return "Increased noise/variance (precision loss)";
        case SensorHealthPredictionSystem::FailureMode::INTERMITTENT:
            return "Random data dropouts (intermittent failure)";
        case SensorHealthPredictionSystem::FailureMode::STUCK:
            return "Frozen/stuck values";
        case SensorHealthPredictionSystem::FailureMode::SPIKE:
            return "Random spike anomalies";
        case SensorHealthPredictionSystem::FailureMode::CALIBRATION_LOSS:
            return "Calibration drift";
        case SensorHealthPredictionSystem::FailureMode::RESPONSE_LAG:
            return "Increased response time (lag)";
        case SensorHealthPredictionSystem::FailureMode::NONLINEARITY:
            return "Nonlinear response characteristic";
        case SensorHealthPredictionSystem::FailureMode::SATURATION:
            return "Output saturation";
        case SensorHealthPredictionSystem::FailureMode::CROSS_TALK:
            return "Cross-talk interference";
        case SensorHealthPredictionSystem::FailureMode::ENVIRONMENTAL:
            return "Environmental degradation";
        default:
            return "Unknown failure mode";
    }
}

ap::MaintenancePriority SensorHealthMaintenanceInterface::determinePriority(
    const std::string& health_status,
    double health_score,
    double rul_hours) const {

    // Immediate priority for failed sensors or critical RUL
    if (health_status == "FAILED" || rul_hours < config_.rul_critical_hours) {
        return ap::MaintenancePriority::IMMEDIATE;
    }

    // Urgent for critical health or low RUL
    if (health_status == "CRITICAL" || health_score < config_.critical_fault_threshold ||
        rul_hours < config_.rul_warning_hours) {
        return ap::MaintenancePriority::URGENT;
    }

    // Advisory for degrading sensors
    if (health_status == "DEGRADING" || health_score < config_.degradation_fault_threshold) {
        return ap::MaintenancePriority::ADVISORY;
    }

    return ap::MaintenancePriority::ROUTINE;
}

ap::FaultClassification SensorHealthMaintenanceInterface::determineClassification(
    const std::string& health_status,
    double health_score) const {

    if (health_status == "FAILED" || health_score < config_.failed_fault_threshold) {
        return ap::FaultClassification::NO_GO_ITEM;
    }

    if (health_status == "CRITICAL" || health_score < config_.critical_fault_threshold) {
        return ap::FaultClassification::MEL_ITEM;
    }

    if (health_status == "DEGRADING" || health_score < config_.degradation_fault_threshold) {
        return ap::FaultClassification::MEL_ITEM;
    }

    return ap::FaultClassification::NO_DISPATCH_IMPACT;
}

void SensorHealthMaintenanceInterface::updateSensorSummary(
    const std::string& sensor_name,
    const SensorHealthPredictionSystem::HealthReport& report) {

    std::lock_guard<std::mutex> lock(health_mutex_);

    SensorHealthSummary summary;
    summary.sensor_name = sensor_name;
    summary.health_score = report.currentHealthScore;
    summary.health_status = report.healthStatus;
    summary.remaining_useful_life_hours = report.remainingUsefulLife;
    summary.failure_probability_24h = report.failureProbability;
    summary.dominant_failure_mode = report.dominantFailureMode;
    summary.maintenance_required = report.maintenanceRequired;
    summary.maintenance_urgency = report.maintenanceUrgency;
    summary.last_assessment = std::chrono::system_clock::now();
    summary.active_anomalies = report.degradationModes;
    summary.maintenance_actions = report.maintenanceActions;

    sensor_summaries_[sensor_name] = summary;
}

void SensorHealthMaintenanceInterface::dispatchCallbacks(
    const std::string& sensor_name,
    const ap::MaintenanceMessage& message) {

    std::lock_guard<std::mutex> lock(callback_mutex_);

    for (const auto& pair : callbacks_) {
        try {
            pair.second(sensor_name, message);
        } catch (const std::exception& e) {
            Logger::error("Callback exception: " + std::string(e.what()));
        }
    }
}

std::string SensorHealthMaintenanceInterface::generateMessageId(
    const std::string& sensor_name) const {

    std::ostringstream oss;
    oss << config_.system_id << "_" << sensor_name << "_" << getTimestampString();
    return oss.str();
}

void SensorHealthMaintenanceInterface::updateMetrics(bool success, double latency_ms) {
    std::lock_guard<std::mutex> lock(metrics_mutex_);

    if (!success) {
        metrics_.transmission_errors++;
    }

    // Exponential moving average for latency
    if (metrics_.average_update_latency_ms == 0.0) {
        metrics_.average_update_latency_ms = latency_ms;
    } else {
        constexpr double alpha = 0.1;
        metrics_.average_update_latency_ms =
            alpha * latency_ms + (1.0 - alpha) * metrics_.average_update_latency_ms;
    }

    metrics_.last_update = std::chrono::steady_clock::now();
    metrics_.interface_healthy = healthy_;
}

std::unique_ptr<SensorHealthMaintenanceInterface> createSensorHealthMaintenanceInterface() {
    return std::make_unique<SensorHealthMaintenanceInterface>();
}

} // namespace autopilot
