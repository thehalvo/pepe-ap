#include "../../include/sensor_frozen_pitot_alert_handler.h"
#include <sstream>
#include <algorithm>

namespace autopilot {
namespace sensors {

// Static member initialization
FrozenPitotAlertHandler SensorInterfaceFrozenPitotExtension::alertHandler_;

FrozenPitotAlertHandler::FrozenPitotAlertHandler() {
    lastAlertTime_ = std::chrono::steady_clock::now() - MIN_ALERT_INTERVAL;
}

std::optional<FrozenPitotAlert> FrozenPitotAlertHandler::processDetectionResult(
    const FrozenPitotDetector::DetectionResult& detection,
    const AirDataMeasurements& airData) {

    // Check if we should generate a new alert
    bool shouldAlert = false;
    auto now = std::chrono::steady_clock::now();

    // State transition logic
    if (detection.status != lastDetectionStatus_) {
        // Status changed
        if (detection.status == FrozenPitotDetector::DetectionStatus::CONFIRMED ||
            detection.status == FrozenPitotDetector::DetectionStatus::CRITICAL) {
            shouldAlert = true;
        } else if (detection.status == FrozenPitotDetector::DetectionStatus::SUSPECTED &&
                   lastDetectionStatus_ == FrozenPitotDetector::DetectionStatus::NORMAL) {
            shouldAlert = true;
        }
    } else if (detection.status == FrozenPitotDetector::DetectionStatus::CRITICAL) {
        // Repeat critical alerts periodically
        if (now - lastAlertTime_ > MIN_ALERT_INTERVAL) {
            shouldAlert = true;
        }
    }

    lastDetectionStatus_ = detection.status;

    if (!shouldAlert) {
        return std::nullopt;
    }

    // Create alert
    FrozenPitotAlert alert;
    alert.timestamp = now;
    alert.severity = determineSeverity(detection);
    alert.affected_probe_id = detection.affected_probe_id;
    alert.confidence_score = detection.indicators.confidence_score;
    alert.time_to_detect_ms = detection.time_to_detect_ms;
    alert.failure_mode = PitotStaticFailureMode::PITOT_BLOCKAGE;

    // Generate message based on severity
    switch (alert.severity) {
        case FrozenPitotAlertSeverity::INFO:
            alert.message = "Pitot system monitoring active";
            break;
        case FrozenPitotAlertSeverity::CAUTION:
            alert.message = "CAUTION: Suspicious pitot behavior detected";
            break;
        case FrozenPitotAlertSeverity::WARNING:
            alert.message = "WARNING: Frozen pitot tube suspected";
            break;
        case FrozenPitotAlertSeverity::CRITICAL:
            alert.message = "CRITICAL: Frozen pitot tube confirmed - Unreliable airspeed";
            break;
    }

    // Add diagnostic information
    if (!detection.diagnostic_info.empty()) {
        alert.message += " - " + detection.diagnostic_info;
    }

    // Generate recommended actions
    alert.recommended_actions = generateRecommendedActions(alert.severity, airData);

    // Add to active alerts
    activeAlerts_.push_back(alert);
    alertHistory_.push_back(alert);

    // Maintain history size
    if (alertHistory_.size() > MAX_ALERT_HISTORY) {
        alertHistory_.pop_front();
    }

    // Notify callbacks
    notifyCallbacks(alert);

    lastAlertTime_ = now;

    return alert;
}

void FrozenPitotAlertHandler::registerAlertCallback(AlertCallback callback) {
    callbacks_.push_back(callback);
}

std::vector<FrozenPitotAlert> FrozenPitotAlertHandler::getActiveAlerts() const {
    return std::vector<FrozenPitotAlert>(activeAlerts_.begin(), activeAlerts_.end());
}

void FrozenPitotAlertHandler::acknowledgeAlert(size_t alertId, const std::string& acknowledgedBy) {
    if (alertId < activeAlerts_.size()) {
        activeAlerts_[alertId].acknowledged = true;
        activeAlerts_[alertId].acknowledged_time = std::chrono::steady_clock::now();
        activeAlerts_[alertId].acknowledged_by = acknowledgedBy;
    }
}

void FrozenPitotAlertHandler::clearResolvedAlerts() {
    activeAlerts_.erase(
        std::remove_if(activeAlerts_.begin(), activeAlerts_.end(),
            [](const FrozenPitotAlert& alert) {
                return alert.acknowledged && alert.severity < FrozenPitotAlertSeverity::WARNING;
            }),
        activeAlerts_.end()
    );
}

std::vector<FrozenPitotAlert> FrozenPitotAlertHandler::getAlertHistory() const {
    return std::vector<FrozenPitotAlert>(alertHistory_.begin(), alertHistory_.end());
}

std::string FrozenPitotAlertHandler::generateCrewAlertMessage(const FrozenPitotAlert& alert) const {
    std::stringstream ss;

    // Priority prefix
    switch (alert.severity) {
        case FrozenPitotAlertSeverity::CRITICAL:
            ss << "*** CRITICAL *** ";
            break;
        case FrozenPitotAlertSeverity::WARNING:
            ss << "** WARNING ** ";
            break;
        case FrozenPitotAlertSeverity::CAUTION:
            ss << "* CAUTION * ";
            break;
        default:
            break;
    }

    ss << alert.message << "\n";

    // Add recommended actions
    if (!alert.recommended_actions.empty()) {
        ss << "Actions:\n";
        for (const auto& action : alert.recommended_actions) {
            ss << "- " << action << "\n";
        }
    }

    return ss.str();
}

FrozenPitotAlertSeverity FrozenPitotAlertHandler::determineSeverity(
    const FrozenPitotDetector::DetectionResult& detection) const {

    switch (detection.status) {
        case FrozenPitotDetector::DetectionStatus::CRITICAL:
            return FrozenPitotAlertSeverity::CRITICAL;
        case FrozenPitotDetector::DetectionStatus::CONFIRMED:
            return FrozenPitotAlertSeverity::WARNING;
        case FrozenPitotDetector::DetectionStatus::SUSPECTED:
            return FrozenPitotAlertSeverity::CAUTION;
        default:
            return FrozenPitotAlertSeverity::INFO;
    }
}

std::vector<std::string> FrozenPitotAlertHandler::generateRecommendedActions(
    FrozenPitotAlertSeverity severity,
    const AirDataMeasurements& airData) const {

    std::vector<std::string> actions;

    switch (severity) {
        case FrozenPitotAlertSeverity::CRITICAL:
            actions.push_back("Maintain current attitude and power setting");
            actions.push_back("Use pitch attitude and power for speed control");
            actions.push_back("Cross-check with GPS ground speed");
            actions.push_back("Consider using alternate air data source");
            actions.push_back("Refer to Unreliable Airspeed checklist");
            if (airData.static_air_temperature_c < 10.0f) {
                actions.push_back("Activate all pitot heat systems");
            }
            break;

        case FrozenPitotAlertSeverity::WARNING:
            actions.push_back("Monitor airspeed indicators closely");
            actions.push_back("Cross-check all air data sources");
            actions.push_back("Verify pitot heat is ON");
            actions.push_back("Prepare for Unreliable Airspeed procedure");
            break;

        case FrozenPitotAlertSeverity::CAUTION:
            actions.push_back("Monitor airspeed trend");
            actions.push_back("Verify pitot heat operation");
            actions.push_back("Note current pitch and power settings");
            break;

        default:
            break;
    }

    return actions;
}

void FrozenPitotAlertHandler::notifyCallbacks(const FrozenPitotAlert& alert) {
    for (const auto& callback : callbacks_) {
        callback(alert);
    }
}

// SensorInterfaceFrozenPitotExtension implementation

void SensorInterfaceFrozenPitotExtension::integrateWithSensorInterface(
    ap::SensorInterface& sensorInterface,
    PitotStaticSystem& pitotDriver) {

    // Register callback to process frozen pitot detection
    alertHandler_.registerAlertCallback(
        [&sensorInterface](const FrozenPitotAlert& alert) {
            // Update fault flags
            updateFaultFlags(sensorInterface, alert);

            // Log critical alerts for frozen pitot
            if (alert.severity >= FrozenPitotAlertSeverity::WARNING) {
                // Alert handling would integrate with the sensor validation result system
            }
        }
    );

    // Integration would be completed here with actual sensor interface methods
}

void SensorInterfaceFrozenPitotExtension::updateFaultFlags(
    ap::SensorInterface& sensorInterface,
    const FrozenPitotAlert& alert) {

    if (alert.severity >= FrozenPitotAlertSeverity::WARNING) {
        uint32_t currentFlags = sensorInterface.getSensorFaultStatus();
        currentFlags |= FAULT_FROZEN_PITOT;
        // Would need a setter method in SensorInterface
        // sensorInterface.setSensorFaultStatus(currentFlags);
    }
}

std::unique_ptr<ap::SensorInterface>
SensorInterfaceFrozenPitotExtension::createEnhancedSensorInterface() {
    auto sensorInterface = std::make_unique<ap::SensorInterface>();

    // Register frozen pitot detection in the enhanced fault detection
    sensorInterface->enableEnhancedFaultDetection(true);

    return sensorInterface;
}

// FrozenPitotCrewAlerting implementation

FrozenPitotCrewAlerting::CrewAlert FrozenPitotCrewAlerting::generateCrewAlert(
    const FrozenPitotAlert& alert) {

    CrewAlert crewAlert;

    switch (alert.severity) {
        case FrozenPitotAlertSeverity::CRITICAL:
            crewAlert.level = AlertLevel::LEVEL_1_WARNING;
            crewAlert.masterWarning = "AIRSPEED";
            crewAlert.eicasMessage = "AIRSPEED UNRELIABLE";
            crewAlert.auralWarning = "AIRSPEED AIRSPEED";
            crewAlert.inhibitDuringTakeoff = false; // Never inhibit
            crewAlert.inhibitDuringLanding = false;  // Never inhibit
            crewAlert.displayDuration = std::chrono::seconds(0); // Continuous
            break;

        case FrozenPitotAlertSeverity::WARNING:
            crewAlert.level = AlertLevel::LEVEL_2_CAUTION;
            crewAlert.masterWarning = "CAUTION";
            crewAlert.eicasMessage = "PITOT FROZEN";
            crewAlert.auralWarning = "";  // No aural for caution
            crewAlert.inhibitDuringTakeoff = true;
            crewAlert.inhibitDuringLanding = true;
            crewAlert.displayDuration = std::chrono::seconds(0); // Continuous
            break;

        case FrozenPitotAlertSeverity::CAUTION:
            crewAlert.level = AlertLevel::LEVEL_3_ADVISORY;
            crewAlert.masterWarning = "";
            crewAlert.eicasMessage = "PITOT MONITOR";
            crewAlert.auralWarning = "";
            crewAlert.inhibitDuringTakeoff = true;
            crewAlert.inhibitDuringLanding = true;
            crewAlert.displayDuration = std::chrono::seconds(10);
            break;

        default:
            crewAlert.level = AlertLevel::LEVEL_3_ADVISORY;
            crewAlert.eicasMessage = "";
            break;
    }

    return crewAlert;
}

std::string FrozenPitotCrewAlerting::formatEICASMessage(
    const FrozenPitotAlert& alert,
    const AirDataMeasurements& airData) {

    std::stringstream ss;

    // Primary message
    auto crewAlert = generateCrewAlert(alert);
    ss << crewAlert.eicasMessage;

    // Add probe information if specific probe affected
    if (alert.affected_probe_id != 0xFF) {
        ss << " P" << static_cast<int>(alert.affected_probe_id + 1);
    }

    // Add airspeed if unreliable
    if (alert.severity >= FrozenPitotAlertSeverity::WARNING) {
        ss << "\n" << "IAS " << static_cast<int>(airData.indicated_airspeed_kts) << " KT";
    }

    return ss.str();
}

bool FrozenPitotCrewAlerting::shouldInhibitAlert(
    const FrozenPitotAlert& alert,
    ap::FlightPhase phase,
    float radioAltitude) {

    // Never inhibit critical alerts
    if (alert.severity == FrozenPitotAlertSeverity::CRITICAL) {
        return false;
    }

    // Inhibit non-critical alerts during critical flight phases
    switch (phase) {
        case ap::FlightPhase::TAKEOFF_ROLL:
        case ap::FlightPhase::INITIAL_CLIMB:
            return radioAltitude < 400.0f && alert.severity < FrozenPitotAlertSeverity::WARNING;

        case ap::FlightPhase::LANDING:
        case ap::FlightPhase::APPROACH:
            return radioAltitude < 200.0f && alert.severity < FrozenPitotAlertSeverity::WARNING;

        default:
            return false;
    }
}

// FrozenPitotMaintenanceAlert implementation

FrozenPitotMaintenanceAlert::MaintenanceMessage
FrozenPitotMaintenanceAlert::generateMaintenanceMessage(
    const FrozenPitotAlert& alert,
    const std::vector<PitotProbeStatus>& probeStatus) {

    MaintenanceMessage msg;

    // Generate maintenance code
    if (alert.affected_probe_id != 0xFF) {
        msg.messageCode = "34-11-" + std::to_string(alert.affected_probe_id + 1);
    } else {
        msg.messageCode = "34-11-00";
    }

    // Description
    msg.description = "Frozen pitot tube detected - ";
    switch (alert.failure_mode) {
        case PitotStaticFailureMode::PITOT_BLOCKAGE:
            msg.description += "Pitot blockage due to ice accumulation";
            break;
        case PitotStaticFailureMode::ICING_CONDITIONS:
            msg.description += "Icing conditions with possible probe contamination";
            break;
        default:
            msg.description += "Pitot system anomaly";
    }

    // Troubleshooting
    msg.troubleshooting = "1. Inspect pitot probe(s) for ice/contamination\n";
    msg.troubleshooting += "2. Check pitot heat system operation\n";
    msg.troubleshooting += "3. Verify probe heater current draw\n";
    msg.troubleshooting += "4. Perform pitot-static system leak check\n";

    // Check probe status for specific issues
    for (const auto& probe : probeStatus) {
        if (probe.heater_fault) {
            msg.troubleshooting += "5. Probe " + std::to_string(probe.probe_id + 1) +
                                  " heater fault detected - check wiring and heating element\n";
            msg.spareParts.push_back("Pitot probe heater element P/N XXX-XXX");
        }
    }

    // Spare parts
    msg.spareParts.push_back("Pitot probe assembly P/N XXX-XXX");
    msg.spareParts.push_back("Pitot heat control unit P/N XXX-XXX");

    // MEL reference
    msg.deferrable = alert.severity < FrozenPitotAlertSeverity::CRITICAL;
    if (msg.deferrable) {
        msg.melReference = "MEL 34-11 - Pitot Static System";
    }

    return msg;
}

void FrozenPitotMaintenanceAlert::logMaintenanceEvent(
    const FrozenPitotAlert& alert,
    const MaintenanceMessage& message) {

    // In production, this would log to aircraft maintenance system
    // For now, just create a log entry structure

    std::stringstream logEntry;
    logEntry << "MAINTENANCE LOG ENTRY\n";
    logEntry << "Date: " << std::chrono::system_clock::now().time_since_epoch().count() << "\n";
    logEntry << "Code: " << message.messageCode << "\n";
    logEntry << "Description: " << message.description << "\n";
    logEntry << "Severity: " << static_cast<int>(alert.severity) << "\n";
    logEntry << "Detection confidence: " << alert.confidence_score << "\n";
    logEntry << "Time to detect: " << alert.time_to_detect_ms << " ms\n";

    // Would write to maintenance log file/database
}

} // namespace sensors
} // namespace autopilot