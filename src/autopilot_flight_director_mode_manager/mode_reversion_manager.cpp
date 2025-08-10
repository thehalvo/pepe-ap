#include "mode_reversion_manager.h"
#include <algorithm>
#include <iostream>
#include <sstream>

namespace ap {

ModeReversionManager::ModeReversionManager() {
    // Constructor
}

ModeReversionManager::~ModeReversionManager() {
    // Destructor
}

StatusCode ModeReversionManager::initialize() {
    loadDefaultReversionRules();
    return StatusCode::OK;
}

void ModeReversionManager::loadDefaultReversionRules() {
    // FMS Failure Reversions
    registerReversionRule({
        .from_mode = AutopilotMode::LNAV,
        .to_mode = AutopilotMode::HEADING_HOLD,
        .failure_type = SystemFailureType::FMS_FAILURE,
        .min_severity = FailureSeverity::MAJOR,
        .condition_check = [](const AircraftState&) { return true; },
        .reversion_reason = "FMS failure - reverting to basic heading hold",
        .requires_pilot_notification = true,
        .max_reversion_time = std::chrono::milliseconds(500)
    });

    registerReversionRule({
        .from_mode = AutopilotMode::VNAV,
        .to_mode = AutopilotMode::ALTITUDE_HOLD,
        .failure_type = SystemFailureType::FMS_FAILURE,
        .min_severity = FailureSeverity::MAJOR,
        .condition_check = [](const AircraftState&) { return true; },
        .reversion_reason = "FMS failure - reverting to altitude hold",
        .requires_pilot_notification = true,
        .max_reversion_time = std::chrono::milliseconds(500)
    });

    registerReversionRule({
        .from_mode = AutopilotMode::LNAV_VNAV,
        .to_mode = AutopilotMode::ALTITUDE_HOLD,
        .failure_type = SystemFailureType::FMS_FAILURE,
        .min_severity = FailureSeverity::MAJOR,
        .condition_check = [](const AircraftState&) { return true; },
        .reversion_reason = "FMS failure - reverting to basic modes",
        .requires_pilot_notification = true,
        .max_reversion_time = std::chrono::milliseconds(500)
    });

    // Sensor Failure Reversions
    registerReversionRule({
        .from_mode = AutopilotMode::APPROACH,
        .to_mode = AutopilotMode::GO_AROUND,
        .failure_type = SystemFailureType::SENSOR_FAILURE,
        .min_severity = FailureSeverity::HAZARDOUS,
        .condition_check = [](const AircraftState& state) {
            return state.altitude < 1000.0; // Only if low altitude
        },
        .reversion_reason = "Critical sensor failure during approach - initiating go-around",
        .requires_pilot_notification = true,
        .max_reversion_time = std::chrono::milliseconds(200)
    });

    registerReversionRule({
        .from_mode = AutopilotMode::APPROACH_LNAV,
        .to_mode = AutopilotMode::GO_AROUND,
        .failure_type = SystemFailureType::SENSOR_FAILURE,
        .min_severity = FailureSeverity::HAZARDOUS,
        .condition_check = [](const AircraftState& state) {
            return state.altitude < 1000.0;
        },
        .reversion_reason = "Navigation sensor failure during LNAV approach - go-around",
        .requires_pilot_notification = true,
        .max_reversion_time = std::chrono::milliseconds(200)
    });

    registerReversionRule({
        .from_mode = AutopilotMode::APPROACH_VNAV,
        .to_mode = AutopilotMode::GO_AROUND,
        .failure_type = SystemFailureType::SENSOR_FAILURE,
        .min_severity = FailureSeverity::HAZARDOUS,
        .condition_check = [](const AircraftState& state) {
            return state.altitude < 1000.0;
        },
        .reversion_reason = "Altitude sensor failure during VNAV approach - go-around",
        .requires_pilot_notification = true,
        .max_reversion_time = std::chrono::milliseconds(200)
    });

    // Control Surface Failure Reversions
    registerReversionRule({
        .from_mode = AutopilotMode::HEADING_HOLD,
        .to_mode = AutopilotMode::NONE,
        .failure_type = SystemFailureType::CONTROL_SURFACE_FAILURE,
        .min_severity = FailureSeverity::HAZARDOUS,
        .condition_check = [](const AircraftState&) { return true; },
        .reversion_reason = "Control surface failure - autopilot disconnect",
        .requires_pilot_notification = true,
        .max_reversion_time = std::chrono::milliseconds(100)
    });

    registerReversionRule({
        .from_mode = AutopilotMode::ALTITUDE_HOLD,
        .to_mode = AutopilotMode::NONE,
        .failure_type = SystemFailureType::CONTROL_SURFACE_FAILURE,
        .min_severity = FailureSeverity::HAZARDOUS,
        .condition_check = [](const AircraftState&) { return true; },
        .reversion_reason = "Control surface failure - autopilot disconnect",
        .requires_pilot_notification = true,
        .max_reversion_time = std::chrono::milliseconds(100)
    });

    // Envelope Violation Reversions
    registerReversionRule({
        .from_mode = AutopilotMode::CLIMB,
        .to_mode = AutopilotMode::ALTITUDE_HOLD,
        .failure_type = SystemFailureType::ENVELOPE_VIOLATION,
        .min_severity = FailureSeverity::MAJOR,
        .condition_check = [](const AircraftState& state) {
            return state.attitude.pitch > 25.0; // Excessive pitch
        },
        .reversion_reason = "Envelope protection activated - excessive pitch",
        .requires_pilot_notification = true,
        .max_reversion_time = std::chrono::milliseconds(300)
    });

    registerReversionRule({
        .from_mode = AutopilotMode::DESCENT,
        .to_mode = AutopilotMode::ALTITUDE_HOLD,
        .failure_type = SystemFailureType::ENVELOPE_VIOLATION,
        .min_severity = FailureSeverity::MAJOR,
        .condition_check = [](const AircraftState& state) {
            return state.airspeed > state.vmo - 10.0; // Near overspeed
        },
        .reversion_reason = "Approaching overspeed - leveling off",
        .requires_pilot_notification = true,
        .max_reversion_time = std::chrono::milliseconds(300)
    });

    // Electrical Failure Reversions
    registerReversionRule({
        .from_mode = AutopilotMode::LNAV_VNAV,
        .to_mode = AutopilotMode::HEADING_HOLD,
        .failure_type = SystemFailureType::ELECTRICAL_FAILURE,
        .min_severity = FailureSeverity::MAJOR,
        .condition_check = [](const AircraftState&) { return true; },
        .reversion_reason = "Electrical failure - reverting to basic mode",
        .requires_pilot_notification = true,
        .max_reversion_time = std::chrono::milliseconds(400)
    });

    // Computational Failure Reversions
    registerReversionRule({
        .from_mode = AutopilotMode::LNAV_VNAV,
        .to_mode = AutopilotMode::ALTITUDE_HOLD,
        .failure_type = SystemFailureType::COMPUTATIONAL_FAILURE,
        .min_severity = FailureSeverity::MAJOR,
        .condition_check = [](const AircraftState&) { return true; },
        .reversion_reason = "Computational overload - simplifying autopilot mode",
        .requires_pilot_notification = true,
        .max_reversion_time = std::chrono::milliseconds(300)
    });
}

StatusCode ModeReversionManager::registerReversionRule(const ModeReversionRule& rule) {
    reversion_rules_[rule.failure_type].push_back(rule);
    return StatusCode::OK;
}

AutopilotMode ModeReversionManager::checkForReversion(
    AutopilotMode current_mode,
    const AircraftState& state,
    const std::map<SystemFailureType, FailureSeverity>& active_failures) {
    
    // Check each active failure against reversion rules
    for (const auto& [failure_type, severity] : active_failures) {
        auto it = reversion_rules_.find(failure_type);
        if (it == reversion_rules_.end()) {
            continue; // No rules for this failure type
        }

        // Check all rules for this failure type
        for (const auto& rule : it->second) {
            // Check if rule applies to current mode and severity
            if (rule.from_mode == current_mode && 
                severity <= rule.min_severity &&
                rule.condition_check(state)) {
                
                // Execute reversion
                auto status = executeReversion(
                    current_mode, 
                    rule.to_mode, 
                    failure_type, 
                    severity);
                
                if (status == StatusCode::OK) {
                    return rule.to_mode;
                }
            }
        }
    }
    
    return current_mode; // No reversion needed
}

StatusCode ModeReversionManager::executeReversion(
    AutopilotMode from_mode,
    AutopilotMode to_mode,
    SystemFailureType failure_type,
    FailureSeverity severity) {
    
    auto start_time = std::chrono::steady_clock::now();
    
    // Create reversion event
    ReversionEvent event;
    event.timestamp = start_time;
    event.from_mode = from_mode;
    event.to_mode = to_mode;
    event.failure_type = failure_type;
    event.severity = severity;
    event.successful = false;
    
    // Find the matching rule
    std::string reason = "Unknown reversion reason";
    bool requires_notification = true;
    
    auto it = reversion_rules_.find(failure_type);
    if (it != reversion_rules_.end()) {
        for (const auto& rule : it->second) {
            if (rule.from_mode == from_mode && rule.to_mode == to_mode) {
                reason = rule.reversion_reason;
                requires_notification = rule.requires_pilot_notification;
                break;
            }
        }
    }
    
    event.reason = reason;
    
    // Notify pilot if required
    if (requires_notification && pilot_notification_callback_) {
        std::stringstream ss;
        ss << "AUTOPILOT MODE REVERSION: " << reason;
        pilot_notification_callback_(ss.str());
    }
    
    // Calculate reversion duration
    auto end_time = std::chrono::steady_clock::now();
    event.reversion_duration = std::chrono::duration_cast<std::chrono::milliseconds>(
        end_time - start_time);
    
    event.successful = true;
    total_reversions_++;
    successful_reversions_++;
    last_reversion_time_ = end_time;
    
    // Log the event
    logReversionEvent(event);
    
    return StatusCode::OK;
}

bool ModeReversionManager::validateReversionSafety(
    AutopilotMode from_mode,
    AutopilotMode to_mode,
    const AircraftState& state) const {
    
    // Basic safety checks
    if (state.airspeed < 60.0) {
        return false; // Too slow for any autopilot mode
    }
    
    // Check attitude limits
    if (std::abs(state.attitude.roll) > 45.0 || 
        std::abs(state.attitude.pitch) > 30.0) {
        return to_mode == AutopilotMode::NONE; // Only allow disconnect in extreme attitudes
    }
    
    // Altitude checks for approach modes
    if (to_mode == AutopilotMode::APPROACH || 
        to_mode == AutopilotMode::APPROACH_LNAV || 
        to_mode == AutopilotMode::APPROACH_VNAV) {
        if (state.altitude > 5000.0) {
            return false; // Too high for approach modes
        }
    }
    
    return true;
}

void ModeReversionManager::logReversionEvent(const ReversionEvent& event) {
    std::lock_guard<std::mutex> lock(history_mutex_);
    reversion_history_.push_back(event);
    
    // Keep history size manageable
    if (reversion_history_.size() > 1000) {
        reversion_history_.erase(reversion_history_.begin());
    }
}

std::vector<ReversionEvent> ModeReversionManager::getReversionHistory(size_t max_events) const {
    std::lock_guard<std::mutex> lock(history_mutex_);
    
    size_t count = std::min(max_events, reversion_history_.size());
    return std::vector<ReversionEvent>(
        reversion_history_.end() - count,
        reversion_history_.end());
}

void ModeReversionManager::clearReversionHistory() {
    std::lock_guard<std::mutex> lock(history_mutex_);
    reversion_history_.clear();
}

std::map<std::string, double> ModeReversionManager::getCertificationMetrics() const {
    std::map<std::string, double> metrics;
    
    metrics["total_reversions"] = static_cast<double>(total_reversions_.load());
    metrics["successful_reversions"] = static_cast<double>(successful_reversions_.load());
    metrics["failed_reversions"] = static_cast<double>(failed_reversions_.load());
    
    if (total_reversions_ > 0) {
        metrics["success_rate"] = static_cast<double>(successful_reversions_) / 
                                 static_cast<double>(total_reversions_);
    } else {
        metrics["success_rate"] = 1.0;
    }
    
    // Calculate average reversion time
    double avg_time = 0.0;
    {
        std::lock_guard<std::mutex> lock(history_mutex_);
        if (!reversion_history_.empty()) {
            for (const auto& event : reversion_history_) {
                avg_time += event.reversion_duration.count();
            }
            avg_time /= reversion_history_.size();
        }
    }
    metrics["average_reversion_time_ms"] = avg_time;
    
    return metrics;
}

bool ModeReversionManager::isReversionAllowed(
    AutopilotMode from_mode,
    AutopilotMode to_mode,
    SystemFailureType failure_type) const {
    
    auto it = reversion_rules_.find(failure_type);
    if (it == reversion_rules_.end()) {
        return false;
    }
    
    for (const auto& rule : it->second) {
        if (rule.from_mode == from_mode && rule.to_mode == to_mode) {
            return true;
        }
    }
    
    return false;
}

void ModeReversionManager::setPilotNotificationCallback(
    std::function<void(const std::string&)> callback) {
    pilot_notification_callback_ = callback;
}

} // namespace ap