#include "../../include/sensors/frozen_pitot_fallback_integration.h"
#include "../../include/logger.h"
#include "../../include/subsystem_errors.h"
#include <algorithm>
#include <cmath>
#include <sstream>
#include <iomanip>

namespace autopilot {
namespace sensors {

FrozenPitotFallbackIntegration::FrozenPitotFallbackIntegration()
    : integration_initialized_(false)
    , fallback_active_(false)
    , consecutive_detection_count_(0)
    , last_detection_status_(FrozenPitotDetector::DetectionStatus::NORMAL)
    , consecutive_normal_count_(0)
    , total_activations_(0)
    , timing_violations_(0)
    , total_activation_time_ms_(0.0)
    , worst_case_activation_time_ms_(0.0) {
    AP_REQUIREMENT_TRACE("FR-SIF-06", "System shall flag invalid or spurious sensor data including frozen pitot tube conditions");
    AP_REQUIREMENT_TRACE("FR-SIF-07", "System shall trigger fallback data sources or pilot alerts when invalid sensor data is detected");
}

FrozenPitotFallbackIntegration::~FrozenPitotFallbackIntegration() = default;

ap::StatusCode FrozenPitotFallbackIntegration::initialize(
    std::shared_ptr<ap::SensorFallbackManager> fallback_manager,
    std::shared_ptr<FrozenPitotAlertHandler> alert_handler,
    std::shared_ptr<FormalDataSourceSwitching> formal_switching) {

    std::lock_guard<std::mutex> lock(state_mutex_);

    if (!fallback_manager) {
        AP_LOG_ERROR(ap::Subsystem::SENSOR_FUSION,
            "FrozenPitotFallbackIntegration: Fallback manager is required");
        return ap::StatusCode::ERROR_INVALID_PARAMETER;
    }

    if (!alert_handler) {
        AP_LOG_ERROR(ap::Subsystem::SENSOR_FUSION,
            "FrozenPitotFallbackIntegration: Alert handler is required");
        return ap::StatusCode::ERROR_INVALID_PARAMETER;
    }

    fallback_manager_ = fallback_manager;
    alert_handler_ = alert_handler;
    formal_switching_ = formal_switching;

    fallback_active_ = false;
    current_fallback_source_.clear();
    previous_source_.clear();
    consecutive_detection_count_ = 0;
    last_detection_status_ = FrozenPitotDetector::DetectionStatus::NORMAL;
    consecutive_normal_count_ = 0;

    activation_history_.clear();
    total_activations_ = 0;
    timing_violations_ = 0;
    total_activation_time_ms_ = 0.0;
    worst_case_activation_time_ms_ = 0.0;

    integration_initialized_ = true;

    AP_LOG_INFO(ap::Subsystem::SENSOR_FUSION,
        "FrozenPitotFallbackIntegration initialized successfully");

    return ap::StatusCode::OK;
}

void FrozenPitotFallbackIntegration::configureFallbackThresholds(
    const FallbackThresholds& thresholds) {
    std::lock_guard<std::mutex> lock(state_mutex_);
    thresholds_ = thresholds;

    AP_LOG_INFO(ap::Subsystem::SENSOR_FUSION,
        "Frozen pitot fallback thresholds configured: activation=" +
        std::to_string(static_cast<int>(thresholds.activation_threshold)) +
        ", confidence=" + std::to_string(thresholds.minimum_confidence_score));
}

void FrozenPitotFallbackIntegration::configureFallbackPriorities(
    const std::vector<FallbackSourcePriority>& priorities) {
    std::lock_guard<std::mutex> lock(state_mutex_);
    fallback_priorities_ = priorities;

    AP_LOG_INFO(ap::Subsystem::SENSOR_FUSION,
        "Frozen pitot fallback priorities configured: " +
        std::to_string(priorities.size()) + " sources");
}

bool FrozenPitotFallbackIntegration::processFrozenPitotDetection(
    const FrozenPitotDetector::DetectionResult& detection_result,
    const AirDataMeasurements& air_data,
    const ap::AircraftState& aircraft_state) {

    std::lock_guard<std::mutex> lock(state_mutex_);

    if (!integration_initialized_) {
        AP_LOG_WARNING(ap::Subsystem::SENSOR_FUSION,
            "FrozenPitotFallbackIntegration not initialized");
        return false;
    }

    auto processing_start = std::chrono::steady_clock::now();

    if (detection_result.status != last_detection_status_) {
        consecutive_detection_count_ = 1;
    } else {
        consecutive_detection_count_++;
    }
    last_detection_status_ = detection_result.status;

    if (detection_result.status == FrozenPitotDetector::DetectionStatus::NORMAL) {
        consecutive_normal_count_++;

        if (fallback_active_ && applyRecoveryHysteresis(detection_result)) {
            FallbackActivationRecord record;
            record.deactivation_time = std::chrono::steady_clock::now();
            record.deactivation_reason = "Frozen pitot status returned to NORMAL";

            fallback_active_ = false;
            current_fallback_source_.clear();
            consecutive_normal_count_ = 0;

            AP_LOG_INFO(ap::Subsystem::SENSOR_FUSION,
                "Frozen pitot fallback deactivated: status returned to normal");
        }
        return false;
    }

    consecutive_normal_count_ = 0;

    if (!shouldActivateFallback(detection_result)) {
        return false;
    }

    if (fallback_active_) {
        return false;
    }

    notifyPilot(detection_result, air_data);

    bool activation_success = executeFallbackActivation(detection_result, air_data);

    if (activation_success) {
        auto activation_time = std::chrono::steady_clock::now();

        FallbackActivationRecord record;
        record.detection_time = detection_result.detection_time;
        record.activation_time = activation_time;
        record.trigger_status = detection_result.status;
        record.detection_confidence = detection_result.indicators.confidence_score;
        record.affected_probe_id = detection_result.affected_probe_id;
        record.previous_source = previous_source_;
        record.activated_source = current_fallback_source_;

        auto detection_to_activation = std::chrono::duration<double, std::milli>(
            activation_time - detection_result.detection_time);
        record.detection_to_activation_ms = detection_to_activation.count();
        record.met_timing_requirement = checkTimingConstraint(
            detection_result.detection_time, activation_time);
        record.pilot_alerted = true;

        recordActivation(record);
        updateComplianceMetrics(record);
        notifyCallbacks(record);

        AP_LOG_WARNING(ap::Subsystem::SENSOR_FUSION,
            "Frozen pitot fallback ACTIVATED: source=" + current_fallback_source_ +
            ", time=" + std::to_string(record.detection_to_activation_ms) + "ms" +
            ", met_timing=" + (record.met_timing_requirement ? "YES" : "NO"));
    }

    return activation_success;
}

bool FrozenPitotFallbackIntegration::processSystemFrozenPitotDetection(
    const SystemFrozenPitotDetector::SystemDetectionResult& system_result,
    const AirDataMeasurements& air_data,
    const ap::AircraftState& aircraft_state) {

    if (!system_result.system_wide_frozen && system_result.num_affected_probes == 0) {
        FrozenPitotDetector::DetectionResult normal_result;
        normal_result.status = FrozenPitotDetector::DetectionStatus::NORMAL;
        normal_result.detection_time = std::chrono::steady_clock::now();
        return processFrozenPitotDetection(normal_result, air_data, aircraft_state);
    }

    FrozenPitotDetector::DetectionResult worst_result;
    worst_result.status = FrozenPitotDetector::DetectionStatus::NORMAL;
    worst_result.detection_time = std::chrono::steady_clock::now();

    for (const auto& probe_result : system_result.probe_results) {
        if (static_cast<int>(probe_result.status) > static_cast<int>(worst_result.status)) {
            worst_result = probe_result;
        }
    }

    if (system_result.system_wide_frozen) {
        worst_result.status = FrozenPitotDetector::DetectionStatus::CRITICAL;
        worst_result.indicators.confidence_score = system_result.system_confidence;
    }

    return processFrozenPitotDetection(worst_result, air_data, aircraft_state);
}

bool FrozenPitotFallbackIntegration::shouldActivateFallback(
    const FrozenPitotDetector::DetectionResult& detection_result) {

    if (static_cast<int>(detection_result.status) <
        static_cast<int>(thresholds_.activation_threshold)) {
        return false;
    }

    if (detection_result.indicators.confidence_score < thresholds_.minimum_confidence_score) {
        AP_LOG_DEBUG(ap::Subsystem::SENSOR_FUSION,
            "Frozen pitot confidence below threshold: " +
            std::to_string(detection_result.indicators.confidence_score) + " < " +
            std::to_string(thresholds_.minimum_confidence_score));
        return false;
    }

    if (consecutive_detection_count_ < thresholds_.consecutive_detections_required) {
        AP_LOG_DEBUG(ap::Subsystem::SENSOR_FUSION,
            "Frozen pitot consecutive count below threshold: " +
            std::to_string(consecutive_detection_count_) + " < " +
            std::to_string(thresholds_.consecutive_detections_required));
        return false;
    }

    if (detection_result.status == FrozenPitotDetector::DetectionStatus::CRITICAL) {
        return true;
    }

    return true;
}

bool FrozenPitotFallbackIntegration::executeFallbackActivation(
    const FrozenPitotDetector::DetectionResult& detection_result,
    const AirDataMeasurements& air_data) {

    if (!fallback_manager_) {
        AP_LOG_ERROR(ap::Subsystem::SENSOR_FUSION,
            "Cannot activate fallback: fallback manager not connected");
        return false;
    }

    auto current_status = fallback_manager_->getFallbackStatus("airspeed");
    previous_source_ = current_status.active_sensor_id;

    fallback_manager_->reportSensorFailure(
        "pitot_primary",
        ap::SensorFallbackManager::FailureMode::FROZEN_VALUE,
        std::chrono::steady_clock::now());

    std::string selected_source = selectFallbackSource(air_data);

    if (selected_source.empty()) {
        AP_LOG_ERROR(ap::Subsystem::SENSOR_FUSION,
            "No available fallback source for frozen pitot");
        return false;
    }

    if (formal_switching_) {
        FormalDataSourceSwitching::SourceHealthMetrics degraded_metrics;
        degraded_metrics.source_id = "pitot_primary";
        degraded_metrics.is_available = false;
        degraded_metrics.is_valid = false;
        degraded_metrics.accuracy_metric = 0.0;
        degraded_metrics.reliability_metric = 0.0;
        degraded_metrics.active_failures.push_back(
            ap::SensorFallbackManager::FailureMode::FROZEN_VALUE);

        formal_switching_->updateSourceHealth("pitot_primary", degraded_metrics);
    }

    fallback_active_ = true;
    current_fallback_source_ = selected_source;
    fallback_activation_time_ = std::chrono::steady_clock::now();

    return true;
}

std::string FrozenPitotFallbackIntegration::selectFallbackSource(
    const AirDataMeasurements& air_data) {

    for (const auto& priority : fallback_priorities_) {
        if (priority.available && priority.quality_factor >= 0.5) {
            AP_LOG_INFO(ap::Subsystem::SENSOR_FUSION,
                "Selected fallback source: " + priority.source_id +
                " (" + priority.description + ")");
            return priority.source_id;
        }
    }

    if (!fallback_priorities_.empty()) {
        for (const auto& priority : fallback_priorities_) {
            if (priority.available) {
                return priority.source_id;
            }
        }
    }

    return "analytical_model";
}

void FrozenPitotFallbackIntegration::notifyPilot(
    const FrozenPitotDetector::DetectionResult& detection_result,
    const AirDataMeasurements& air_data) {

    if (!alert_handler_) {
        return;
    }

    auto alert = alert_handler_->processDetectionResult(detection_result, air_data);

    if (alert.has_value()) {
        AP_LOG_WARNING(ap::Subsystem::SENSOR_FUSION,
            "Frozen pitot pilot alert generated: " + alert->message);
    }
}

bool FrozenPitotFallbackIntegration::isFallbackActive() const {
    std::lock_guard<std::mutex> lock(state_mutex_);
    return fallback_active_;
}

std::string FrozenPitotFallbackIntegration::getActiveFallbackSource() const {
    std::lock_guard<std::mutex> lock(state_mutex_);
    return current_fallback_source_;
}

bool FrozenPitotFallbackIntegration::attemptRecoveryFromFallback(
    const FrozenPitotDetector::DetectionResult& detection_result) {

    std::lock_guard<std::mutex> lock(state_mutex_);

    if (!fallback_active_) {
        return false;
    }

    if (detection_result.status != FrozenPitotDetector::DetectionStatus::NORMAL) {
        return false;
    }

    if (!applyRecoveryHysteresis(detection_result)) {
        return false;
    }

    auto fallback_duration = std::chrono::steady_clock::now() - fallback_activation_time_;
    if (fallback_duration < thresholds_.minimum_fallback_duration) {
        AP_LOG_DEBUG(ap::Subsystem::SENSOR_FUSION,
            "Recovery blocked: minimum fallback duration not met");
        return false;
    }

    fallback_active_ = false;
    current_fallback_source_.clear();
    consecutive_normal_count_ = 0;

    if (fallback_manager_) {
        fallback_manager_->clearSensorFailureHistory("pitot_primary");
    }

    AP_LOG_INFO(ap::Subsystem::SENSOR_FUSION,
        "Recovered from frozen pitot fallback to primary source");

    return true;
}

bool FrozenPitotFallbackIntegration::forceRecoveryFromFallback(
    const std::string& override_reason) {

    std::lock_guard<std::mutex> lock(state_mutex_);

    if (!fallback_active_) {
        return false;
    }

    AP_LOG_WARNING(ap::Subsystem::SENSOR_FUSION,
        "Forced recovery from frozen pitot fallback: " + override_reason);

    fallback_active_ = false;
    current_fallback_source_.clear();
    consecutive_normal_count_ = 0;

    if (fallback_manager_) {
        fallback_manager_->clearSensorFailureHistory("pitot_primary");
    }

    FallbackActivationRecord recovery_record;
    recovery_record.deactivation_time = std::chrono::steady_clock::now();
    recovery_record.deactivation_reason = "Forced recovery: " + override_reason;

    return true;
}

bool FrozenPitotFallbackIntegration::applyRecoveryHysteresis(
    const FrozenPitotDetector::DetectionResult& detection_result) {

    if (consecutive_normal_count_ == 1) {
        first_normal_after_fallback_ = std::chrono::steady_clock::now();
    }

    if (consecutive_normal_count_ < RECOVERY_NORMAL_COUNT_THRESHOLD) {
        return false;
    }

    auto time_since_first_normal = std::chrono::steady_clock::now() - first_normal_after_fallback_;
    if (time_since_first_normal < RECOVERY_HYSTERESIS_TIME) {
        return false;
    }

    return true;
}

void FrozenPitotFallbackIntegration::registerFallbackActivationCallback(
    FallbackActivationCallback callback) {
    std::lock_guard<std::mutex> lock(state_mutex_);
    callbacks_.push_back(std::move(callback));
}

std::vector<FrozenPitotFallbackIntegration::FallbackActivationRecord>
FrozenPitotFallbackIntegration::getActivationHistory(size_t max_entries) const {
    std::lock_guard<std::mutex> lock(state_mutex_);

    size_t count = std::min(max_entries, activation_history_.size());
    return std::vector<FallbackActivationRecord>(
        activation_history_.end() - count,
        activation_history_.end());
}

void FrozenPitotFallbackIntegration::recordActivation(
    const FallbackActivationRecord& record) {

    activation_history_.push_back(record);

    if (activation_history_.size() > MAX_ACTIVATION_HISTORY) {
        activation_history_.pop_front();
    }
}

void FrozenPitotFallbackIntegration::updateComplianceMetrics(
    const FallbackActivationRecord& record) {

    total_activations_++;

    if (!record.met_timing_requirement) {
        timing_violations_++;
    }

    total_activation_time_ms_ += record.detection_to_activation_ms;

    if (record.detection_to_activation_ms > worst_case_activation_time_ms_) {
        worst_case_activation_time_ms_ = record.detection_to_activation_ms;
    }
}

bool FrozenPitotFallbackIntegration::checkTimingConstraint(
    std::chrono::steady_clock::time_point detection_time,
    std::chrono::steady_clock::time_point activation_time) {

    auto elapsed = std::chrono::duration<double, std::milli>(
        activation_time - detection_time);

    return elapsed.count() <= thresholds_.max_detection_to_fallback_time.count();
}

void FrozenPitotFallbackIntegration::notifyCallbacks(
    const FallbackActivationRecord& record) {

    for (const auto& callback : callbacks_) {
        if (callback) {
            callback(record);
        }
    }
}

FrozenPitotFallbackIntegration::ComplianceStatus
FrozenPitotFallbackIntegration::getComplianceStatus() const {
    std::lock_guard<std::mutex> lock(state_mutex_);

    ComplianceStatus status;
    status.integration_active = integration_initialized_;
    status.fallback_manager_connected = (fallback_manager_ != nullptr);
    status.alert_handler_connected = (alert_handler_ != nullptr);
    status.formal_switching_connected = (formal_switching_ != nullptr);
    status.total_activations = total_activations_;
    status.timing_violations = timing_violations_;

    if (total_activations_ > 0) {
        status.average_activation_time_ms = total_activation_time_ms_ / total_activations_;
        status.compliance_rate = 1.0 - (static_cast<double>(timing_violations_) / total_activations_);
    } else {
        status.average_activation_time_ms = 0.0;
        status.compliance_rate = 1.0;
    }

    status.worst_case_activation_time_ms = worst_case_activation_time_ms_;
    status.last_evaluation_time = std::chrono::steady_clock::now();

    if (!status.fallback_manager_connected) {
        status.compliance_issues.push_back("Fallback manager not connected");
    }
    if (!status.alert_handler_connected) {
        status.compliance_issues.push_back("Alert handler not connected");
    }
    if (timing_violations_ > 0) {
        status.compliance_issues.push_back(
            "Timing violations detected: " + std::to_string(timing_violations_));
    }
    if (worst_case_activation_time_ms_ > 200.0) {
        status.compliance_issues.push_back(
            "Worst case activation time exceeds 200ms requirement");
    }

    return status;
}

std::string FrozenPitotFallbackIntegration::generateComplianceReport() const {
    auto status = getComplianceStatus();

    std::ostringstream report;
    report << std::fixed << std::setprecision(2);

    report << "=== FR-SIF-06/FR-SIF-07 Compliance Report ===\n\n";

    report << "Integration Status:\n";
    report << "  Active: " << (status.integration_active ? "YES" : "NO") << "\n";
    report << "  Fallback Manager: " << (status.fallback_manager_connected ? "Connected" : "NOT CONNECTED") << "\n";
    report << "  Alert Handler: " << (status.alert_handler_connected ? "Connected" : "NOT CONNECTED") << "\n";
    report << "  Formal Switching: " << (status.formal_switching_connected ? "Connected" : "Optional, not connected") << "\n\n";

    report << "Activation Statistics:\n";
    report << "  Total Activations: " << status.total_activations << "\n";
    report << "  Timing Violations: " << status.timing_violations << "\n";
    report << "  Compliance Rate: " << (status.compliance_rate * 100.0) << "%\n";
    report << "  Average Activation Time: " << status.average_activation_time_ms << " ms\n";
    report << "  Worst Case Activation Time: " << status.worst_case_activation_time_ms << " ms\n";
    report << "  Timing Requirement: 200 ms\n\n";

    report << "Compliance Assessment:\n";
    if (status.compliance_issues.empty()) {
        report << "  Status: COMPLIANT\n";
    } else {
        report << "  Status: NON-COMPLIANT\n";
        report << "  Issues:\n";
        for (const auto& issue : status.compliance_issues) {
            report << "    - " << issue << "\n";
        }
    }

    return report.str();
}

void FrozenPitotFallbackIntegration::reset() {
    std::lock_guard<std::mutex> lock(state_mutex_);

    fallback_active_ = false;
    current_fallback_source_.clear();
    previous_source_.clear();
    consecutive_detection_count_ = 0;
    last_detection_status_ = FrozenPitotDetector::DetectionStatus::NORMAL;
    consecutive_normal_count_ = 0;

    activation_history_.clear();
    total_activations_ = 0;
    timing_violations_ = 0;
    total_activation_time_ms_ = 0.0;
    worst_case_activation_time_ms_ = 0.0;

    AP_LOG_INFO(ap::Subsystem::SENSOR_FUSION,
        "FrozenPitotFallbackIntegration reset");
}

std::unique_ptr<FrozenPitotFallbackIntegration>
FrozenPitotFallbackIntegrationFactory::createDALA() {
    auto integration = std::make_unique<FrozenPitotFallbackIntegration>();

    FrozenPitotFallbackIntegration::FallbackThresholds thresholds;
    thresholds.activation_threshold = FrozenPitotDetector::DetectionStatus::CONFIRMED;
    thresholds.minimum_confidence_score = 0.8f;
    thresholds.consecutive_detections_required = 2;
    thresholds.max_detection_to_fallback_time = std::chrono::milliseconds(150);
    thresholds.minimum_fallback_duration = std::chrono::milliseconds(10000);
    thresholds.require_cross_sensor_validation = true;

    integration->configureFallbackThresholds(thresholds);
    integration->configureFallbackPriorities(getDefaultFallbackPriorities());

    return integration;
}

std::unique_ptr<FrozenPitotFallbackIntegration>
FrozenPitotFallbackIntegrationFactory::createDALB() {
    auto integration = std::make_unique<FrozenPitotFallbackIntegration>();

    FrozenPitotFallbackIntegration::FallbackThresholds thresholds;
    thresholds.activation_threshold = FrozenPitotDetector::DetectionStatus::CONFIRMED;
    thresholds.minimum_confidence_score = 0.75f;
    thresholds.consecutive_detections_required = 3;
    thresholds.max_detection_to_fallback_time = std::chrono::milliseconds(200);
    thresholds.minimum_fallback_duration = std::chrono::milliseconds(5000);
    thresholds.require_cross_sensor_validation = false;

    integration->configureFallbackThresholds(thresholds);
    integration->configureFallbackPriorities(getDefaultFallbackPriorities());

    return integration;
}

std::unique_ptr<FrozenPitotFallbackIntegration>
FrozenPitotFallbackIntegrationFactory::createCustom(
    const FrozenPitotFallbackIntegration::FallbackThresholds& thresholds) {
    auto integration = std::make_unique<FrozenPitotFallbackIntegration>();
    integration->configureFallbackThresholds(thresholds);
    integration->configureFallbackPriorities(getDefaultFallbackPriorities());
    return integration;
}

std::vector<FrozenPitotFallbackIntegration::FallbackSourcePriority>
FrozenPitotFallbackIntegrationFactory::getDefaultFallbackPriorities() {
    std::vector<FrozenPitotFallbackIntegration::FallbackSourcePriority> priorities;

    priorities.push_back({
        "pitot_secondary",
        FormalDataSourceSwitching::SourcePriority::SECONDARY,
        0.95,
        true,
        "Secondary pitot probe"
    });

    priorities.push_back({
        "pitot_tertiary",
        FormalDataSourceSwitching::SourcePriority::TERTIARY,
        0.90,
        true,
        "Tertiary pitot probe"
    });

    priorities.push_back({
        "gps_derived_airspeed",
        FormalDataSourceSwitching::SourcePriority::ANALYTICAL,
        0.75,
        true,
        "GPS groundspeed with wind model"
    });

    priorities.push_back({
        "ins_derived_airspeed",
        FormalDataSourceSwitching::SourcePriority::ANALYTICAL,
        0.70,
        true,
        "INS velocity with wind model"
    });

    priorities.push_back({
        "analytical_model",
        FormalDataSourceSwitching::SourcePriority::ANALYTICAL,
        0.60,
        true,
        "Analytical airspeed estimation from flight dynamics"
    });

    priorities.push_back({
        "last_known_good",
        FormalDataSourceSwitching::SourcePriority::EMERGENCY,
        0.40,
        true,
        "Last known good airspeed value"
    });

    return priorities;
}

} // namespace sensors
} // namespace autopilot
