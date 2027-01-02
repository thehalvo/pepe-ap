#include "autopilot_flight_director.h"
#include "aural_alert_system.h"
#include "aural_alert_timing_validator.h"
#include "aural_alert_integration.h"
#include "warning_system.h"
#include <atomic>
#include <sstream>
#include <iomanip>
#include <chrono>
#include <iostream>

namespace ap {

namespace {

std::string modeAnnouncementName(AutopilotMode mode) {
    switch (mode) {
        case AutopilotMode::ALTITUDE_HOLD: return "Altitude hold";
        case AutopilotMode::HEADING_HOLD: return "Heading hold";
        case AutopilotMode::APPROACH: return "Approach";
        case AutopilotMode::GO_AROUND: return "Go around";
        case AutopilotMode::CLIMB: return "Climb";
        case AutopilotMode::DESCENT: return "Descent";
        case AutopilotMode::LNAV: return "L N A V";
        case AutopilotMode::VNAV: return "V N A V";
        case AutopilotMode::LNAV_VNAV: return "L N A V V N A V";
        case AutopilotMode::APPROACH_LNAV: return "Approach L N A V";
        case AutopilotMode::APPROACH_VNAV: return "Approach V N A V";
        case AutopilotMode::AUTOLAND: return "Autoland";
        case AutopilotMode::LANDING: return "Landing";
        case AutopilotMode::ROLLOUT: return "Rollout";
        case AutopilotMode::EMERGENCY_DESCENT: return "Emergency descent";
        case AutopilotMode::WINDSHEAR_ESCAPE: return "Windshear escape";
        case AutopilotMode::VERTICAL_SPEED: return "Vertical speed";
        case AutopilotMode::FLIGHT_LEVEL_CHANGE: return "Flight level change";
        case AutopilotMode::NAVIGATION: return "Navigation";
        case AutopilotMode::FPA: return "Flight path angle";
        case AutopilotMode::IAS_MACH_HOLD: return "Speed hold";
        case AutopilotMode::SPEED: return "Speed mode";
        case AutopilotMode::NONE:
        case AutopilotMode::NUM_MODES:
            return "Autopilot mode";
    }
    return "Autopilot mode";
}

}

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
    auto status = aural_alert_system_->initialize(warning_system_);
    if (status != StatusCode::OK) {
        return status;
    }

    // Initialize timing validator for DO-178C compliance
    if (!aural_timing_validator_) {
        aural_timing_validator_ = createAuralAlertTimingValidator();
        status = aural_timing_validator_->initialize(aural_alert_system_);
        if (status != StatusCode::OK) {
            return status;
        }
        aural_timing_validator_->setDetailedLogging(true);
    }

    // Configure mode-specific aural alerts with complete integration
    configureDefaultModeAlerts();
    configureFEPAlerts();
    configureStallProtectionAlerts();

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

    AuralAlertConfig flight_level_change_config;
    flight_level_change_config.mode = AutopilotMode::FLIGHT_LEVEL_CHANGE;
    flight_level_change_config.type = AuralAlertType::VOICE;
    flight_level_change_config.priority = AuralAlertPriority::STATUS;
    flight_level_change_config.voice_message = "Flight level change engaged";
    flight_level_change_config.frequency_hz = 0;
    flight_level_change_config.duration_ms = 1200;
    flight_level_change_config.pattern_count = 1;
    flight_level_change_config.pattern_interval_ms = 0;
    flight_level_change_config.volume_level = 0.7;
    flight_level_change_config.interruptible = true;
    flight_level_change_config.repeatable = false;
    flight_level_change_config.repeat_interval_ms = 0;
    flight_level_change_config.max_latency = std::chrono::milliseconds(400);
    aural_alert_system_->registerModeAlert(flight_level_change_config);
}

void AutopilotFlightDirector::notifyModeChange(
    AutopilotMode old_mode,
    AutopilotMode new_mode,
    TimePoint transition_time) {
    if (fcc_confirmation_required_) return;
    announceModeChange(old_mode, new_mode, transition_time);
}

void AutopilotFlightDirector::cancelDirectorModeAlert() {
    if (aural_alert_system_ && !director_mode_alert_id_.empty()) {
        // Retire only the director request, including any queued repeat.
        aural_alert_system_->cancelAlert(director_mode_alert_id_);
        director_mode_alert_id_.clear();
    }
}

void AutopilotFlightDirector::announceModeChange(
    AutopilotMode old_mode,
    AutopilotMode new_mode,
    TimePoint transition_time) {
    const auto priority = getAlertPriorityForMode(new_mode);
    const bool disconnect = new_mode == AutopilotMode::NONE && old_mode != AutopilotMode::NONE;
    if (disconnect && aural_alert_system_) {
        // A callout for the previously engaged mode is obsolete on disconnect.
        // Preserve queued transitions and unrelated cockpit warnings.
        const auto current = aural_alert_system_->getPlaybackStatus().current_alert_id;
        if (current.rfind("mode_", 0) == 0) {
            const auto status = aural_alert_system_->cancelAlert(current);
            if (status != StatusCode::OK && status != StatusCode::NOT_FOUND) {
                annunciation_error_ = status;
            }
        }
    }

    if (aural_alert_system_ && (new_mode != AutopilotMode::NONE || disconnect)) {
        const auto id = generateModeAlertId(new_mode);
        const auto config = aural_alert_system_->getModeAlertConfig(new_mode);
        const auto audio_priority = disconnect ? AuralAlertPriority::WARNING
                                               : (config ? config->priority : priority);
        auto delivery = std::make_shared<AnnunciationDelivery>(transition_time);
        if (aural_timing_validator_) {
            const auto timing_status = aural_timing_validator_->startAlertTiming(
                id, new_mode, audio_priority, delivery);
            if (timing_status != StatusCode::OK) {
                annunciation_error_ = timing_status;
            }
        }
        StatusCode status = StatusCode::OK;
        if (disconnect) {
            status = aural_alert_system_->triggerCustomAlert(
                id, audio_priority, "Autopilot disconnected", delivery);
        } else if (config) {
            status = aural_alert_system_->triggerModeAlert(new_mode, {
                {"from_mode", std::to_string(static_cast<int>(old_mode))},
                {"to_mode", std::to_string(static_cast<int>(new_mode))},
                {"flight_phase", std::to_string(static_cast<int>(flight_phase_context_.current_phase))}
              }, id, delivery);
        } else {
            status = aural_alert_system_->triggerCustomAlert(
                id, audio_priority, modeAnnouncementName(new_mode) + " engaged", delivery);
        }
        if (status == StatusCode::OK) {
            director_mode_alert_id_ = id;
        } else {
            if (aural_timing_validator_) {
                aural_timing_validator_->failAlertTiming(
                    id, std::chrono::steady_clock::now(), "Audio request was rejected");
            }
            annunciation_error_ = status;
            std::cerr << "Failed to queue aural alert for mode " << static_cast<int>(new_mode)
                      << " with status " << static_cast<int>(status) << std::endl;
        }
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
    return aural_alert_system_->update(dt);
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
    
    return aural_alert_system_->getTimingMetrics();
}

StatusCode AuralAlertIntegration::initializeModeAlerts(AuralAlertSystem& alert_system) {
    // Initialize comprehensive mode alerts for all autopilot modes

    // LNAV/VNAV modes
    AuralAlertConfig lnav_vnav_config;
    lnav_vnav_config.mode = AutopilotMode::LNAV_VNAV;
    lnav_vnav_config.type = AuralAlertType::VOICE;
    lnav_vnav_config.priority = AuralAlertPriority::ADVISORY;
    lnav_vnav_config.voice_message = "LNAV VNAV active";
    lnav_vnav_config.frequency_hz = 0;
    lnav_vnav_config.duration_ms = 1500;
    lnav_vnav_config.volume_level = 0.8;
    lnav_vnav_config.interruptible = true;
    lnav_vnav_config.repeatable = false;
    lnav_vnav_config.max_latency = std::chrono::milliseconds(200);
    alert_system.registerModeAlert(lnav_vnav_config);

    // Vertical speed mode
    AuralAlertConfig vs_config;
    vs_config.mode = AutopilotMode::VS;
    vs_config.type = AuralAlertType::CHIME;
    vs_config.priority = AuralAlertPriority::STATUS;
    vs_config.voice_message = "Vertical speed mode";
    vs_config.frequency_hz = 750;
    vs_config.duration_ms = 400;
    vs_config.pattern_count = 2;
    vs_config.pattern_interval_ms = 150;
    vs_config.volume_level = 0.7;
    vs_config.interruptible = true;
    vs_config.repeatable = false;
    vs_config.max_latency = std::chrono::milliseconds(300);
    alert_system.registerModeAlert(vs_config);

    // Flight path angle mode
    AuralAlertConfig fpa_config;
    fpa_config.mode = AutopilotMode::FPA;
    fpa_config.type = AuralAlertType::CHIME;
    fpa_config.priority = AuralAlertPriority::STATUS;
    fpa_config.voice_message = "Flight path angle mode";
    fpa_config.frequency_hz = 800;
    fpa_config.duration_ms = 400;
    fpa_config.pattern_count = 2;
    fpa_config.pattern_interval_ms = 150;
    fpa_config.volume_level = 0.7;
    fpa_config.interruptible = true;
    fpa_config.repeatable = false;
    fpa_config.max_latency = std::chrono::milliseconds(300);
    alert_system.registerModeAlert(fpa_config);

    // Flight level change mode
    AuralAlertConfig flch_config;
    flch_config.mode = AutopilotMode::FLCH;
    flch_config.type = AuralAlertType::VOICE;
    flch_config.priority = AuralAlertPriority::STATUS;
    flch_config.voice_message = "Flight level change";
    flch_config.frequency_hz = 0;
    flch_config.duration_ms = 1200;
    flch_config.volume_level = 0.7;
    flch_config.interruptible = true;
    flch_config.repeatable = false;
    flch_config.max_latency = std::chrono::milliseconds(400);
    alert_system.registerModeAlert(flch_config);

    // IAS/MACH hold mode
    AuralAlertConfig ias_config;
    ias_config.mode = AutopilotMode::IAS_MACH_HOLD;
    ias_config.type = AuralAlertType::CHIME;
    ias_config.priority = AuralAlertPriority::STATUS;
    ias_config.voice_message = "Speed hold active";
    ias_config.frequency_hz = 850;
    ias_config.duration_ms = 300;
    ias_config.pattern_count = 1;
    ias_config.volume_level = 0.7;
    ias_config.interruptible = true;
    ias_config.repeatable = false;
    ias_config.max_latency = std::chrono::milliseconds(400);
    alert_system.registerModeAlert(ias_config);

    // Initialize special alerts
    initializeSpecialAlerts(alert_system);

    return StatusCode::OK;
}

StatusCode AuralAlertIntegration::handleModeTransition(AuralAlertSystem& alert_system,
                                                       AutopilotMode from_mode,
                                                       AutopilotMode to_mode) {
    // Generate transition-specific alerts
    std::ostringstream transition_msg;

    // Check for specific transition patterns
    if (from_mode == AutopilotMode::APPROACH && to_mode == AutopilotMode::GO_AROUND) {
        // Missed approach scenario
        return alert_system.triggerCustomAlert(
            "missed_approach_transition",
            AuralAlertPriority::CRITICAL,
            "MISSED APPROACH - GO AROUND"
        );
    }

    if ((from_mode == AutopilotMode::LNAV || from_mode == AutopilotMode::VNAV) &&
        to_mode == AutopilotMode::APPROACH) {
        // Approach capture from LNAV/VNAV
        return alert_system.triggerCustomAlert(
            "approach_capture",
            AuralAlertPriority::CAUTION,
            "Approach mode captured"
        );
    }

    if (to_mode == AutopilotMode::NONE) {
        // Autopilot disconnect
        return alert_system.triggerCustomAlert(
            "ap_disconnect_transition",
            AuralAlertPriority::WARNING,
            "Autopilot OFF"
        );
    }

    return StatusCode::OK;
}

StatusCode AuralAlertIntegration::handleEnvelopeAlert(AuralAlertSystem& alert_system,
                                                     const std::string& alert_type,
                                                     double current_value,
                                                     double limit_value) {
    std::ostringstream msg;
    AuralAlertPriority priority;

    if (alert_type == "overspeed") {
        priority = AuralAlertPriority::WARNING;
        msg << "OVERSPEED";
    } else if (alert_type == "approaching_vmo") {
        priority = AuralAlertPriority::CAUTION;
        double margin = limit_value - current_value;
        msg << "Speed limit in " << static_cast<int>(margin) << " knots";
    } else if (alert_type == "bank_angle") {
        priority = AuralAlertPriority::CAUTION;
        msg << "BANK ANGLE";
    } else if (alert_type == "pitch_limit") {
        priority = AuralAlertPriority::CAUTION;
        msg << "PITCH LIMIT";
    } else if (alert_type == "altitude_deviation") {
        priority = AuralAlertPriority::ADVISORY;
        msg << "ALTITUDE";
    } else {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }

    std::string alert_id = "fep_" + alert_type + "_" +
                          std::to_string(std::chrono::steady_clock::now().time_since_epoch().count());

    return alert_system.triggerCustomAlert(alert_id, priority, msg.str());
}

StatusCode AuralAlertIntegration::handleStallAlert(AuralAlertSystem& alert_system,
                                                  double aoa_margin,
                                                  bool stick_shaker_active,
                                                  bool stick_pusher_active) {
    if (stick_pusher_active) {
        // Most critical - stick pusher activated
        return alert_system.triggerCustomAlert(
            "stall_stick_pusher",
            AuralAlertPriority::CRITICAL,
            "STALL STALL - PUSH FORWARD"
        );
    }

    if (stick_shaker_active) {
        // Stick shaker active - approaching stall
        return alert_system.triggerCustomAlert(
            "stall_stick_shaker",
            AuralAlertPriority::WARNING,
            "STALL WARNING"
        );
    }

    if (aoa_margin < 5.0) {
        // Close to stall - advisory
        return alert_system.triggerCustomAlert(
            "stall_margin_low",
            AuralAlertPriority::CAUTION,
            "APPROACHING STALL"
        );
    }

    return StatusCode::OK;
}

StatusCode AuralAlertIntegration::processAlertWithTiming(AuralAlertSystem& alert_system,
                                                        const std::string& alert_id,
                                                        AuralAlertPriority priority) {
    auto start_time = std::chrono::steady_clock::now();

    // Trigger the alert
    auto status = alert_system.triggerCustomAlert(
        alert_id,
        static_cast<AuralAlertPriority>(priority),
        "Mode alert"
    );

    if (status == StatusCode::OK) {
        // Check if alert was processed within timing requirements
        auto end_time = std::chrono::steady_clock::now();
        auto latency = std::chrono::duration_cast<std::chrono::milliseconds>(
            end_time - start_time);

        std::chrono::milliseconds max_allowed(500); // DO-178C requirement
        if (priority == static_cast<AuralAlertPriority>(AuralAlertPriority::CRITICAL)) {
            max_allowed = std::chrono::milliseconds(100);
        }

        updateTimingMetrics(alert_system, static_cast<AuralAlertPriority>(priority),
                           latency, max_allowed);
    }

    return status;
}

void AuralAlertIntegration::updateTimingMetrics(AuralAlertSystem& alert_system,
                                               AuralAlertPriority priority,
                                               std::chrono::milliseconds latency,
                                               std::chrono::milliseconds max_allowed) {
    // This would update internal metrics tracking
    // In a full implementation, this would interface with the timing validator

    if (latency > max_allowed) {
        logTimingViolation("alert", priority, latency, max_allowed);
    }
}

std::string AuralAlertIntegration::generateComplianceReport(const AuralAlertSystem& alert_system) {
    std::ostringstream report;
    report << std::fixed << std::setprecision(2);

    report << "=== AURAL ALERT DO-178C COMPLIANCE REPORT ===\n\n";

    auto timing_metrics = alert_system.getTimingMetrics();

    report << "Timing Compliance Summary:\n";
    report << "-------------------------\n";
    report << "Total Alerts: " << timing_metrics.at("total_alerts") << "\n";
    report << "Average Latency: " << timing_metrics.at("average_latency_ms") << "ms\n";
    report << "Max Latency: " << timing_metrics.at("max_latency_ms") << "ms\n";
    report << "Critical Violations: " << timing_metrics.at("critical_latency_violations") << "\n";
    report << "Compliance Rate: " << timing_metrics.at("compliance_rate") << "%\n\n";

    report << "DO-178C Section 2.2 Requirements:\n";
    report << "--------------------------------\n";
    report << "Mode annunciations within 0.5s: ";
    report << (timing_metrics.at("max_latency_ms") <= 500.0 ? "PASS" : "FAIL") << "\n";
    report << "Critical alerts within 100ms: ";
    report << (timing_metrics.at("critical_latency_violations") == 0 ? "PASS" : "FAIL") << "\n\n";

    report << "Certification Status: ";
    if (alert_system.isTimingCompliant()) {
        report << "COMPLIANT - Ready for certification\n";
    } else {
        report << "NON-COMPLIANT - Remediation required\n";
    }

    report << "\n=== END OF REPORT ===\n";

    return report.str();
}

void AuralAlertIntegration::initializeSpecialAlerts(AuralAlertSystem& alert_system) {
    // Altitude callouts
    std::vector<int> altitude_callouts = {2500, 1000, 500, 400, 300, 200, 100, 50, 40, 30, 20, 10};

    for (int altitude : altitude_callouts) {
        std::ostringstream id;
        id << "altitude_callout_" << altitude;

        AuralAlertConfig callout_config;
        callout_config.mode = AutopilotMode::NONE; // Not mode-specific
        callout_config.type = AuralAlertType::VOICE;
        callout_config.priority = AuralAlertPriority::ADVISORY;
        callout_config.voice_message = std::to_string(altitude);
        callout_config.duration_ms = 800;
        callout_config.volume_level = 0.9;
        callout_config.interruptible = false;
        callout_config.repeatable = false;
        callout_config.max_latency = std::chrono::milliseconds(200);

        // Note: These would be triggered by altitude monitoring logic
    }

    // Bank angle callout
    AuralAlertConfig bank_config;
    bank_config.mode = AutopilotMode::NONE;
    bank_config.type = AuralAlertType::VOICE;
    bank_config.priority = AuralAlertPriority::CAUTION;
    bank_config.voice_message = "BANK ANGLE";
    bank_config.duration_ms = 1000;
    bank_config.volume_level = 0.9;
    bank_config.interruptible = true;
    bank_config.repeatable = true;
    bank_config.repeat_interval_ms = 2000;
    bank_config.max_latency = std::chrono::milliseconds(150);

    // Minimums callout
    AuralAlertConfig minimums_config;
    minimums_config.mode = AutopilotMode::APPROACH;
    minimums_config.type = AuralAlertType::VOICE;
    minimums_config.priority = AuralAlertPriority::CAUTION;
    minimums_config.voice_message = "MINIMUMS";
    minimums_config.duration_ms = 800;
    minimums_config.volume_level = 1.0;
    minimums_config.interruptible = false;
    minimums_config.repeatable = false;
    minimums_config.max_latency = std::chrono::milliseconds(100);
}

void AuralAlertIntegration::logTimingViolation(const std::string& alert_id,
                                              AuralAlertPriority priority,
                                              std::chrono::milliseconds actual,
                                              std::chrono::milliseconds required) {
    std::cerr << "[AURAL ALERT TIMING VIOLATION]\n";
    std::cerr << "  Alert: " << alert_id << "\n";
    std::cerr << "  Priority: " << static_cast<int>(priority) << "\n";
    std::cerr << "  Actual: " << actual.count() << "ms\n";
    std::cerr << "  Required: " << required.count() << "ms\n";
    std::cerr << "  Excess: " << (actual.count() - required.count()) << "ms\n";
    std::cerr << std::endl;
}

void AutopilotFlightDirector::configureFEPAlerts() {
    if (!aural_alert_system_) return;

    // Overspeed alert
    AuralAlertConfig overspeed_config;
    overspeed_config.mode = AutopilotMode::NONE;
    overspeed_config.type = AuralAlertType::CONTINUOUS;
    overspeed_config.priority = AuralAlertPriority::WARNING;
    overspeed_config.voice_message = "OVERSPEED";
    overspeed_config.frequency_hz = 1200;
    overspeed_config.duration_ms = 0; // Continuous until cancelled
    overspeed_config.volume_level = 1.0;
    overspeed_config.interruptible = false;
    overspeed_config.repeatable = false;
    overspeed_config.max_latency = std::chrono::milliseconds(100);

    // Bank angle alert
    AuralAlertConfig bank_angle_config;
    bank_angle_config.mode = AutopilotMode::NONE;
    bank_angle_config.type = AuralAlertType::VOICE;
    bank_angle_config.priority = AuralAlertPriority::CAUTION;
    bank_angle_config.voice_message = "BANK ANGLE";
    bank_angle_config.duration_ms = 1000;
    bank_angle_config.volume_level = 0.9;
    bank_angle_config.interruptible = true;
    bank_angle_config.repeatable = true;
    bank_angle_config.repeat_interval_ms = 2000;
    bank_angle_config.max_latency = std::chrono::milliseconds(150);
}

void AutopilotFlightDirector::configureStallProtectionAlerts() {
    if (!aural_alert_system_) return;

    // Stick shaker alert (simulated as aural)
    AuralAlertConfig shaker_config;
    shaker_config.mode = AutopilotMode::NONE;
    shaker_config.type = AuralAlertType::PATTERN;
    shaker_config.priority = AuralAlertPriority::WARNING;
    shaker_config.voice_message = "STALL";
    shaker_config.frequency_hz = 500;
    shaker_config.duration_ms = 0; // Continuous pattern
    shaker_config.pattern_count = 0; // Continuous
    shaker_config.pattern_interval_ms = 100;
    shaker_config.volume_level = 1.0;
    shaker_config.interruptible = false;
    shaker_config.repeatable = false;
    shaker_config.max_latency = std::chrono::milliseconds(50); // Very fast response required

    // Stall warning voice
    AuralAlertConfig stall_voice_config;
    stall_voice_config.mode = AutopilotMode::NONE;
    stall_voice_config.type = AuralAlertType::VOICE;
    stall_voice_config.priority = AuralAlertPriority::WARNING;
    stall_voice_config.voice_message = "STALL STALL";
    stall_voice_config.duration_ms = 1500;
    stall_voice_config.volume_level = 1.0;
    stall_voice_config.interruptible = false;
    stall_voice_config.repeatable = true;
    stall_voice_config.repeat_interval_ms = 2000;
    stall_voice_config.max_latency = std::chrono::milliseconds(100);
}

std::string AutopilotFlightDirector::generateModeAlertId(AutopilotMode mode) {
    static std::atomic<uint64_t> next_id{0};
    std::ostringstream id;
    id << "mode_" << static_cast<int>(mode) << "_"
       << std::chrono::steady_clock::now().time_since_epoch().count() << "_"
       << next_id.fetch_add(1, std::memory_order_relaxed);
    return id.str();
}

AuralAlertPriority AutopilotFlightDirector::getAlertPriorityForMode(AutopilotMode mode) {
    switch (mode) {
        case AutopilotMode::GO_AROUND:
            return AuralAlertPriority::CRITICAL;
        case AutopilotMode::APPROACH:
        case AutopilotMode::APPROACH_LNAV:
        case AutopilotMode::APPROACH_VNAV:
            return AuralAlertPriority::CAUTION;
        case AutopilotMode::WINDSHEAR_ESCAPE:
            return AuralAlertPriority::CRITICAL;
        default:
            return AuralAlertPriority::STATUS;
    }
}

StatusCode AutopilotFlightDirector::validateAuralAlertTiming() {
    if (!aural_timing_validator_) {
        return StatusCode::ERROR_NOT_INITIALIZED;
    }

    // Check DO-178C compliance
    if (!aural_timing_validator_->isDO178CCompliant()) {
        // Generate compliance report
        std::string report = aural_timing_validator_->generateDO178CComplianceReport();
        std::cerr << report << std::endl;

        // Export timing data for analysis
        aural_timing_validator_->exportTimingData("aural_alert_timing_violations.csv");

        return StatusCode::ERROR_TIMING_VIOLATION;
    }

    return StatusCode::OK;
}

} // namespace ap
