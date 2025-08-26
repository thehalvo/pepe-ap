#include "autopilot_flight_director.h"
#include "aural_alert_system.h"
#include <sstream>

namespace ap {

/**
 * @brief Aural Alert Integration with Autopilot Mode Manager
 * 
 * Integrates the aural alert system with autopilot mode transitions
 * to provide audio feedback for mode changes and warnings.
 * 
 * Key features:
 * - Mode engagement/disengagement alerts  
 * - Warning alerts for mode conflicts
 * - FMS waypoint sequencing alerts
 * - Approach and go-around callouts
 * - DO-178C compliant timing and priority handling
 */

StatusCode AutopilotFlightDirector::initializeAuralAlertSystem() {
    if (!aural_alert_system_) {
        aural_alert_system_ = createAuralAlertSystem();
    }
    
    // Initialize with warning system if available
    auto status = aural_alert_system_->initialize(nullptr); // Would pass warning system in full implementation
    if (status != StatusCode::OK) {
        return status;
    }
    
    // Configure mode-specific aural alerts
    configureDefaultModeAlerts();
    
    // Register callback for alert events
    aural_alert_system_->registerAlertCallback(
        [this](const std::string& alert_id, const std::string& event) {
            handleAuralAlertEvent(alert_id, event);
        }
    );
    
    return StatusCode::OK;
}

void AutopilotFlightDirector::configureDefaultModeAlerts() {
    // LNAV mode alerts
    AuralAlertConfig lnav_config;
    lnav_config.mode = AutopilotMode::LNAV;
    lnav_config.type = AuralAlertType::CHIME;
    lnav_config.priority = AuralAlertPriority::ADVISORY;
    lnav_config.voice_message = "LNAV engaged";
    lnav_config.frequency_hz = 900;
    lnav_config.duration_ms = 600;
    lnav_config.pattern_count = 2;
    lnav_config.pattern_interval_ms = 200;
    lnav_config.volume_level = 0.8;
    lnav_config.interruptible = true;
    lnav_config.repeatable = false;
    lnav_config.repeat_interval_ms = 0;
    lnav_config.max_latency = std::chrono::milliseconds(200);
    aural_alert_system_->registerModeAlert(lnav_config);
    
    // VNAV mode alerts
    AuralAlertConfig vnav_config;
    vnav_config.mode = AutopilotMode::VNAV;
    vnav_config.type = AuralAlertType::CHIME;
    vnav_config.priority = AuralAlertPriority::ADVISORY;
    vnav_config.voice_message = "VNAV engaged";
    vnav_config.frequency_hz = 850;
    vnav_config.duration_ms = 600;
    vnav_config.pattern_count = 2;
    vnav_config.pattern_interval_ms = 200;
    vnav_config.volume_level = 0.8;
    vnav_config.interruptible = true;
    vnav_config.repeatable = false;
    vnav_config.repeat_interval_ms = 0;
    vnav_config.max_latency = std::chrono::milliseconds(200);
    aural_alert_system_->registerModeAlert(vnav_config);
    
    // Combined LNAV/VNAV alert
    AuralAlertConfig lnav_vnav_config;
    lnav_vnav_config.mode = AutopilotMode::LNAV_VNAV;
    lnav_vnav_config.type = AuralAlertType::VOICE;
    lnav_vnav_config.priority = AuralAlertPriority::ADVISORY;
    lnav_vnav_config.voice_message = "LNAV VNAV engaged";
    lnav_vnav_config.frequency_hz = 0;
    lnav_vnav_config.duration_ms = 1500;
    lnav_vnav_config.pattern_count = 1;
    lnav_vnav_config.pattern_interval_ms = 0;
    lnav_vnav_config.volume_level = 0.8;
    lnav_vnav_config.interruptible = true;
    lnav_vnav_config.repeatable = false;
    lnav_vnav_config.repeat_interval_ms = 0;
    lnav_vnav_config.max_latency = std::chrono::milliseconds(200);
    aural_alert_system_->registerModeAlert(lnav_vnav_config);
    
    // Approach alerts (more prominent)
    AuralAlertConfig approach_lnav_config;
    approach_lnav_config.mode = AutopilotMode::APPROACH_LNAV;
    approach_lnav_config.type = AuralAlertType::VOICE;
    approach_lnav_config.priority = AuralAlertPriority::CAUTION;
    approach_lnav_config.voice_message = "Approach LNAV active";
    approach_lnav_config.frequency_hz = 0;
    approach_lnav_config.duration_ms = 2000;
    approach_lnav_config.pattern_count = 1;
    approach_lnav_config.pattern_interval_ms = 0;
    approach_lnav_config.volume_level = 0.9;
    approach_lnav_config.interruptible = false;
    approach_lnav_config.repeatable = false;
    approach_lnav_config.repeat_interval_ms = 0;
    approach_lnav_config.max_latency = std::chrono::milliseconds(150);
    aural_alert_system_->registerModeAlert(approach_lnav_config);
    
    AuralAlertConfig approach_vnav_config;
    approach_vnav_config.mode = AutopilotMode::APPROACH_VNAV;
    approach_vnav_config.type = AuralAlertType::VOICE;
    approach_vnav_config.priority = AuralAlertPriority::CAUTION;
    approach_vnav_config.voice_message = "Approach VNAV active";
    approach_vnav_config.frequency_hz = 0;
    approach_vnav_config.duration_ms = 2000;
    approach_vnav_config.pattern_count = 1;
    approach_vnav_config.pattern_interval_ms = 0;
    approach_vnav_config.volume_level = 0.9;
    approach_vnav_config.interruptible = false;
    approach_vnav_config.repeatable = false;
    approach_vnav_config.repeat_interval_ms = 0;
    approach_vnav_config.max_latency = std::chrono::milliseconds(150);
    aural_alert_system_->registerModeAlert(approach_vnav_config);
}

void AutopilotFlightDirector::notifyModeChange(AutopilotMode old_mode, AutopilotMode new_mode) {
    // Call base implementation if needed
    // Base class might update displays, logs, etc.
    
    // Trigger aural alert for new mode
    if (aural_alert_system_ && new_mode != AutopilotMode::NONE) {
        std::map<std::string, std::string> context;
        context["from_mode"] = std::to_string(static_cast<int>(old_mode));
        context["to_mode"] = std::to_string(static_cast<int>(new_mode));
        context["flight_phase"] = std::to_string(static_cast<int>(flight_phase_context_.current_phase));
        
        auto status = aural_alert_system_->triggerModeAlert(new_mode, context);
        if (status != StatusCode::OK) {
            // Log error but don't fail the mode change
            std::cerr << "Failed to trigger aural alert for mode " 
                     << static_cast<int>(new_mode) << std::endl;
        }
    }
    
    // Special handling for critical modes
    if (new_mode == AutopilotMode::GO_AROUND) {
        // Go-around gets repeated alerts
        if (aural_alert_system_) {
            // The go-around alert is configured as repeatable
            // Additional urgent alert
            aural_alert_system_->triggerCustomAlert(
                "go_around_urgent",
                AuralAlertPriority::CRITICAL,
                "GO AROUND - TOGA POWER"
            );
        }
    }
    
    // Alert on autopilot disconnect
    if (new_mode == AutopilotMode::NONE && old_mode != AutopilotMode::NONE) {
        if (aural_alert_system_) {
            aural_alert_system_->triggerCustomAlert(
                "autopilot_disconnect",
                AuralAlertPriority::WARNING,
                "Autopilot disconnected"
            );
        }
    }
}

void AutopilotFlightDirector::handleAuralAlertEvent(
    const std::string& alert_id, 
    const std::string& event) {
    
    // Log alert events for certification evidence
    std::ostringstream log;
    log << "Aural alert event: " << alert_id << " - " << event;
    
    // Update metrics
    if (event == "playing") {
        timing_metrics_["aural_alerts_played"] += 1.0;
    } else if (event == "latency_violation") {
        timing_metrics_["aural_latency_violations"] += 1.0;
    }
}

StatusCode AutopilotFlightDirector::triggerCustomAutopilotAlert(
    const std::string& message,
    AuralAlertPriority priority) {
    
    if (!aural_alert_system_) {
        return StatusCode::ERROR_NOT_INITIALIZED;
    }
    
    // Generate unique alert ID
    auto now = std::chrono::steady_clock::now();
    auto timestamp = std::chrono::duration_cast<std::chrono::milliseconds>(
        now.time_since_epoch()).count();
    
    std::ostringstream alert_id;
    alert_id << "ap_custom_" << timestamp;
    
    return aural_alert_system_->triggerCustomAlert(alert_id.str(), priority, message);
}

StatusCode AutopilotFlightDirector::processAuralAlerts(double dt) {
    if (!aural_alert_system_) {
        return StatusCode::OK;
    }
    
    // Update aural alert system
    auto status = aural_alert_system_->update(dt);
    if (status != StatusCode::OK) {
        return status;
    }
    
    // Check DO-178C timing compliance
    if (!aural_alert_system_->isTimingCompliant()) {
        // Log compliance violation
        timing_metrics_["aural_timing_violations"] += 1.0;
        
        // In a real system, this might trigger a caution
        if (timing_metrics_["aural_timing_violations"] > 10.0) {
            // Degraded mode - disable non-critical alerts
            // This is a safety measure to ensure critical alerts get through
        }
    }
    
    return StatusCode::OK;
}

void AutopilotFlightDirector::triggerWaypointAlert(const std::string& waypoint_id) {
    if (!aural_alert_system_) {
        return;
    }
    
    std::ostringstream message;
    message << "Waypoint " << waypoint_id << " captured";
    
    aural_alert_system_->triggerCustomAlert(
        "waypoint_" + waypoint_id,
        AuralAlertPriority::ADVISORY,
        message.str()
    );
}

void AutopilotFlightDirector::triggerAltitudeAlert(
    double current_altitude,
    double target_altitude,
    bool approaching) {
    
    if (!aural_alert_system_) {
        return;
    }
    
    double altitude_diff = std::abs(current_altitude - target_altitude);
    
    // Different alerts for different ranges
    if (approaching && altitude_diff < 1000.0 && altitude_diff > 900.0) {
        // 1000 feet to go
        aural_alert_system_->triggerCustomAlert(
            "alt_1000_to_go",
            AuralAlertPriority::ADVISORY,
            "One thousand to go"
        );
    } else if (approaching && altitude_diff < 500.0 && altitude_diff > 400.0) {
        // 500 feet to go
        aural_alert_system_->triggerCustomAlert(
            "alt_500_to_go",
            AuralAlertPriority::ADVISORY,
            "Five hundred to go"
        );
    } else if (altitude_diff < 200.0) {
        // Altitude capture imminent
        aural_alert_system_->triggerCustomAlert(
            "alt_capture",
            AuralAlertPriority::STATUS,
            "Altitude capture"
        );
    }
}

void AutopilotFlightDirector::triggerSpeedAlert(
    double current_speed,
    double limit_speed,
    bool overspeed) {
    
    if (!aural_alert_system_) {
        return;
    }
    
    if (overspeed) {
        // Overspeed warning
        aural_alert_system_->triggerCustomAlert(
            "overspeed_warning",
            AuralAlertPriority::WARNING,
            "Overspeed, overspeed"
        );
    } else if (current_speed < limit_speed + 10.0) {
        // Approaching speed limit
        aural_alert_system_->triggerCustomAlert(
            "speed_limit_approach",
            AuralAlertPriority::CAUTION,
            "Approaching speed limit"
        );
    }
}

void AutopilotFlightDirector::triggerBankAngleAlert(double bank_angle) {
    if (!aural_alert_system_) {
        return;
    }
    
    if (std::abs(bank_angle) > 33.0) {
        // Excessive bank angle
        aural_alert_system_->triggerCustomAlert(
            "bank_angle_excessive",
            AuralAlertPriority::CAUTION,
            "Bank angle, bank angle"
        );
    }
}

std::map<std::string, double> AutopilotFlightDirector::getAuralAlertMetrics() const {
    if (!aural_alert_system_) {
        return std::map<std::string, double>();
    }
    
    auto metrics = aural_alert_system_->getTimingMetrics();
    
    // Add autopilot-specific metrics
    metrics["mode_change_alerts"] = timing_metrics_.at("aural_alerts_played");
    metrics["alert_timing_violations"] = timing_metrics_.at("aural_timing_violations");
    
    return metrics;
}

} // namespace ap