#include "autopilot_flight_director.h"
#include "mode_annunciation_timing_validator.h"
#include <algorithm>
#include <iostream>
#include <sstream>
#include <iomanip>
#include <utility>

namespace ap {

ModeAnnunciationManager::ModeAnnunciationManager()
    : sequence_counter_(0) {

    // Create explicit timing validator for DO-178C Section 2.2 compliance
    TimingValidationConfig timing_config;
    timing_config.enable_real_time_monitoring = true;
    timing_config.generate_certification_reports = true;
    timing_config.enforce_strict_0_5s_limit = true;
    timing_config.timing_tolerance_ms = 10.0;  // 10ms measurement tolerance
    timing_config.event_history_size = 10000;
    timing_config.enable_callbacks = true;
    timing_config.enable_detailed_logging = false;  // Enable for debugging

    timing_validator_ = std::make_unique<ModeAnnunciationTimingValidator>(timing_config);

    // Initialize timing metrics
    timing_metrics_["average_annunciation_time_ms"] = 0.0;
    timing_metrics_["max_annunciation_time_ms"] = 0.0;
    timing_metrics_["min_annunciation_time_ms"] = 0.0;
    timing_metrics_["total_annunciations"] = 0.0;
    timing_metrics_["timing_violations_count"] = 0.0;
    timing_metrics_["critical_timing_violations"] = 0.0;
    timing_metrics_["comprehensive_0_5s_compliance_percentage"] = 100.0;
    timing_metrics_["visual_display_timing_violations"] = 0.0;
    timing_metrics_["aural_alert_timing_violations"] = 0.0;
    timing_metrics_["status_light_timing_violations"] = 0.0;
    timing_metrics_["text_message_timing_violations"] = 0.0;
    timing_metrics_["priority_timing_violations_critical"] = 0.0;
    timing_metrics_["priority_timing_violations_warning"] = 0.0;
    timing_metrics_["priority_timing_violations_caution"] = 0.0;
    timing_metrics_["priority_timing_violations_advisory"] = 0.0;
    timing_metrics_["priority_timing_violations_status"] = 0.0;
}

StatusCode ModeAnnunciationManager::initialize() {
    std::lock_guard<std::mutex> lock(mutex_);

    // Initialize timing validator
    if (timing_validator_) {
        StatusCode validator_status = timing_validator_->initialize();
        if (validator_status != StatusCode::OK) {
            std::cerr << "Failed to initialize mode annunciation timing validator" << std::endl;
            return validator_status;
        }

        // Register timing violation callback for real-time monitoring
        timing_validator_->registerViolationCallback(
            [this](const AnnunciationTimingEvent& event) {
                std::cerr << "[TIMING VALIDATOR] DO-178C 0.5s VIOLATION - "
                          << "Mode: " << static_cast<int>(event.mode)
                          << ", Display: " << event.display_identifier
                          << ", Elapsed: " << event.elapsed_ms << "ms (limit: 500ms)"
                          << ", Reason: " << event.violation_reason << std::endl;
            });
    }

    // Initialize default configurations for all autopilot modes
    initializeDefaultConfigurations();
    
    // Initialize annunciation state for each mode
    for (const auto& config_pair : mode_configs_) {
        AutopilotMode mode = config_pair.first;
        const ModeAnnunciationConfig& config = config_pair.second;
        
        ModeAnnunciation annunciation;
        annunciation.mode = mode;
        annunciation.previous_mode = AutopilotMode::NONE;
        annunciation.active = false;
        annunciation.armed = false;
        annunciation.type = config.type;
        annunciation.priority = config.priority;
        annunciation.activation_time = std::chrono::steady_clock::time_point();
        annunciation.deactivation_time = std::chrono::steady_clock::time_point();
        annunciation.annunciation_request_time = std::chrono::steady_clock::time_point();
        annunciation.annunciation_display_time = std::chrono::steady_clock::time_point();
        annunciation.last_update_time = std::chrono::steady_clock::time_point();
        annunciation.annunciation_pending = false;
        annunciation.timing_compliant = true;
        annunciation.actual_display_time_ms = 0.0;
        annunciation.pilot_acknowledged = false;
        annunciation.update_sequence_number = 0;
        annunciation.timing_event_id = 0;

        mode_annunciations_[mode] = annunciation;
    }
    
    // Clear any previous timing violations
    timing_violations_.clear();
    sequence_counter_ = 0;
    last_mode_event_ = AutopilotMode::NONE;
    
    return StatusCode::OK;
}

StatusCode ModeAnnunciationManager::processAnnunciationTiming() {
    std::lock_guard<std::mutex> lock(mutex_);
    
    return processPendingUpdates();
}

StatusCode ModeAnnunciationManager::requestModeAnnunciation(AutopilotMode mode, bool active, bool armed, 
                                                           AnnunciationPriority priority) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (fcc_confirmation_required_) {
        return StatusCode::ERROR_ACCESS_DENIED;
    }
    return requestModeAnnunciationUnlocked(mode, active, armed, priority,
                                           std::chrono::steady_clock::now());
}

void ModeAnnunciationManager::synchronizeFCCModes(const AutopilotState& state) {
    std::lock_guard<std::mutex> lock(mutex_);
    // The panel, partition adapter and director can all request annunciations.
    // Once bound, only a complete FCC observation can change these indications.
    fcc_confirmation_required_ = true;
    const auto observed_at = state.mode_status_timestamp != TimePoint{}
        ? state.mode_status_timestamp : std::chrono::steady_clock::now();
    for (const auto& entry : mode_configs_) {
        const auto mode = entry.first;
        const bool available = state.mode_status_valid && mode != AutopilotMode::NONE;
        const bool active = available &&
            (state.lateral_mode == mode || state.vertical_mode == mode);
        const bool armed = available && !active &&
            (state.armed_lateral_mode == mode || state.armed_vertical_mode == mode);
        requestModeAnnunciationUnlocked(mode, active, armed, entry.second.priority, observed_at);
    }
}

StatusCode ModeAnnunciationManager::requestModeAnnunciationUnlocked(
    AutopilotMode mode, bool active, bool armed, AnnunciationPriority priority,
    TimePoint current_time) {
    auto it = mode_annunciations_.find(mode);
    if (it == mode_annunciations_.end()) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }
    
    ModeAnnunciation& annunciation = it->second;
    // Check if this is a state change that requires annunciation update
    const bool was_active = annunciation.active;
    const bool was_armed = annunciation.armed;
    const bool state_changed = (was_active != active) || (was_armed != armed);
    
    if (state_changed) {
        // Update state
        annunciation.previous_mode = last_mode_event_;
        annunciation.active = active;
        annunciation.armed = armed;
        annunciation.priority = priority;
        annunciation.annunciation_request_time = current_time;
        annunciation.last_update_time = current_time;
        annunciation.annunciation_pending = true;
        annunciation.timing_compliant = false;  // Will be set to true when display is updated
        annunciation.pilot_acknowledged = false;
        annunciation.update_sequence_number = ++sequence_counter_;

        // Record timing event in explicit validator for DO-178C compliance
        if (timing_validator_) {
            // Determine display identifier based on annunciation type
            std::string display_id;
            switch (annunciation.type) {
                case AnnunciationType::VISUAL_DISPLAY:
                    display_id = "PFD_MODE_ANNUNCIATOR";
                    break;
                case AnnunciationType::AURAL_ALERT:
                    display_id = "AURAL_ALERT_SYSTEM";
                    break;
                case AnnunciationType::STATUS_LIGHT:
                    display_id = "MODE_STATUS_LIGHT";
                    break;
                case AnnunciationType::TEXT_MESSAGE:
                    display_id = "CAS_MESSAGE_DISPLAY";
                    break;
                default:
                    display_id = "UNKNOWN_DISPLAY";
            }

            // Store event ID for later validation
            uint64_t event_id = timing_validator_->recordAnnunciationRequest(
                mode, annunciation.type, priority, display_id);
            annunciation.timing_event_id = event_id;
        }
        
        // Set activation or deactivation time
        if (active && !was_active) {
            annunciation.activation_time = current_time;
        } else if (!active && was_active) {
            annunciation.deactivation_time = current_time;
        }
        
        // Update timing metrics
        timing_metrics_["total_annunciations"] += 1.0;
        last_mode_event_ = mode;
    }
    
    return StatusCode::OK;
}

int ModeAnnunciationManager::registerDisplayUpdateCallback(
    DisplayUpdateCallback callback) {
    if (!callback) {
        return 0;
    }

    std::lock_guard<std::mutex> lock(mutex_);
    const int callback_id = next_display_update_callback_id_++;
    display_update_callbacks_[callback_id] = std::move(callback);
    return callback_id;
}

bool ModeAnnunciationManager::unregisterDisplayUpdateCallback(int callback_id) {
    std::lock_guard<std::mutex> lock(mutex_);
    return display_update_callbacks_.erase(callback_id) > 0;
}

ModeAnnunciation ModeAnnunciationManager::getModeAnnunciation(AutopilotMode mode) const {
    std::lock_guard<std::mutex> lock(mutex_);
    
    auto it = mode_annunciations_.find(mode);
    if (it != mode_annunciations_.end()) {
        return it->second;
    }
    
    // Return empty annunciation if mode not found
    return ModeAnnunciation{};
}

std::vector<ModeAnnunciation> ModeAnnunciationManager::getActiveAnnunciations() const {
    std::lock_guard<std::mutex> lock(mutex_);
    
    std::vector<ModeAnnunciation> active_annunciations;
    
    for (const auto& pair : mode_annunciations_) {
        if (pair.first != AutopilotMode::NONE &&
            (pair.second.active || pair.second.armed)) {
            active_annunciations.push_back(pair.second);
        }
    }
    
    // Sort by priority (critical first)
    std::sort(active_annunciations.begin(), active_annunciations.end(),
              [](const ModeAnnunciation& a, const ModeAnnunciation& b) {
                  return static_cast<int>(a.priority) < static_cast<int>(b.priority);
              });
    
    return active_annunciations;
}

StatusCode ModeAnnunciationManager::acknowledgeModeAnnunciation(AutopilotMode mode, uint32_t sequence_number) {
    std::lock_guard<std::mutex> lock(mutex_);
    
    auto it = mode_annunciations_.find(mode);
    if (it == mode_annunciations_.end()) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }
    
    ModeAnnunciation& annunciation = it->second;
    
    // Validate sequence number for security
    if (annunciation.update_sequence_number != sequence_number) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }
    
    // Check if this mode requires pilot acknowledgment
    auto config_it = mode_configs_.find(mode);
    if (config_it != mode_configs_.end() && config_it->second.requires_pilot_acknowledgment) {
        annunciation.pilot_acknowledged = true;
        
        // Log acknowledgment for certification
        std::cout << "PILOT ACKNOWLEDGED: Mode " << static_cast<int>(mode) 
                  << " sequence " << sequence_number << std::endl;
    }
    
    return StatusCode::OK;
}

std::map<std::string, double> ModeAnnunciationManager::getTimingMetrics() const {
    std::lock_guard<std::mutex> lock(mutex_);

    auto current_metrics = timing_metrics_;

    // Add explicit timing validator metrics if available
    if (timing_validator_) {
        auto validator_metrics = timing_validator_->getComprehensiveMetrics();

        // Add DO-178C specific metrics from validator
        current_metrics["validator_total_events"] = validator_metrics.total_events;
        current_metrics["validator_compliant_events"] = validator_metrics.compliant_events;
        current_metrics["validator_violation_events"] = validator_metrics.violation_events;
        current_metrics["validator_0_5s_compliance_percentage"] = validator_metrics.comprehensive_0_5s_compliance_percentage;
        current_metrics["validator_min_timing_ms"] = validator_metrics.min_timing_ms;
        current_metrics["validator_max_timing_ms"] = validator_metrics.max_timing_ms;
        current_metrics["validator_avg_timing_ms"] = validator_metrics.avg_timing_ms;
        current_metrics["validator_percentile_95_ms"] = validator_metrics.percentile_95_ms;
        current_metrics["validator_percentile_99_ms"] = validator_metrics.percentile_99_ms;
        current_metrics["validator_meets_do178c_requirements"] = validator_metrics.meets_do178c_requirements ? 1.0 : 0.0;
    }
    
    // Calculate real-time metrics
    double total_annunciations = timing_metrics_.at("total_annunciations");
    if (total_annunciations > 0) {
        // Calculate timing compliance percentage
        double violations = timing_metrics_.at("timing_violations_count");
        current_metrics["timing_compliance_percentage"] = ((total_annunciations - violations) / total_annunciations) * 100.0;
        
        // Calculate comprehensive 0.5s compliance percentage (DO-178C Section 2.2)
        // Count all annunciations that violated the comprehensive 0.5s requirement
        double comprehensive_violations = 0.0;
        for (const auto& pair : mode_annunciations_) {
            if (!pair.second.timing_compliant && pair.second.actual_display_time_ms > 500.0) {
                comprehensive_violations += 1.0;
            }
        }
        current_metrics["comprehensive_0_5s_compliance_percentage"] = 
            ((total_annunciations - comprehensive_violations) / total_annunciations) * 100.0;
        
        // Add detailed compliance metrics by type and priority
        current_metrics["visual_display_compliance_rate"] = 
            calculateTypeComplianceRate(AnnunciationType::VISUAL_DISPLAY);
        current_metrics["aural_alert_compliance_rate"] = 
            calculateTypeComplianceRate(AnnunciationType::AURAL_ALERT);
        current_metrics["status_light_compliance_rate"] = 
            calculateTypeComplianceRate(AnnunciationType::STATUS_LIGHT);
        current_metrics["text_message_compliance_rate"] = 
            calculateTypeComplianceRate(AnnunciationType::TEXT_MESSAGE);
        
        current_metrics["critical_priority_compliance_rate"] = 
            calculatePriorityComplianceRate(AnnunciationPriority::CRITICAL);
        current_metrics["warning_priority_compliance_rate"] = 
            calculatePriorityComplianceRate(AnnunciationPriority::WARNING);
        current_metrics["caution_priority_compliance_rate"] = 
            calculatePriorityComplianceRate(AnnunciationPriority::CAUTION);
        current_metrics["advisory_priority_compliance_rate"] = 
            calculatePriorityComplianceRate(AnnunciationPriority::ADVISORY);
        current_metrics["status_priority_compliance_rate"] = 
            calculatePriorityComplianceRate(AnnunciationPriority::STATUS);
        
        // Add current pending annunciations count
        size_t pending_count = 0;
        for (const auto& pair : mode_annunciations_) {
            if (pair.second.annunciation_pending) {
                pending_count++;
            }
        }
        current_metrics["pending_annunciations"] = static_cast<double>(pending_count);
    } else {
        current_metrics["timing_compliance_percentage"] = 100.0;
        current_metrics["comprehensive_0_5s_compliance_percentage"] = 100.0;
        current_metrics["pending_annunciations"] = 0.0;
        
        // Set all compliance rates to 100% when no annunciations have been processed
        current_metrics["visual_display_compliance_rate"] = 100.0;
        current_metrics["aural_alert_compliance_rate"] = 100.0;
        current_metrics["status_light_compliance_rate"] = 100.0;
        current_metrics["text_message_compliance_rate"] = 100.0;
        current_metrics["critical_priority_compliance_rate"] = 100.0;
        current_metrics["warning_priority_compliance_rate"] = 100.0;
        current_metrics["caution_priority_compliance_rate"] = 100.0;
        current_metrics["advisory_priority_compliance_rate"] = 100.0;
        current_metrics["status_priority_compliance_rate"] = 100.0;
    }
    
    return current_metrics;
}

StatusCode ModeAnnunciationManager::configureModeAnnunciations(const std::vector<ModeAnnunciationConfig>& config) {
    std::lock_guard<std::mutex> lock(mutex_);
    
    // Update configurations
    for (const auto& config_item : config) {
        mode_configs_[config_item.mode] = config_item;
        
        // Update existing annunciation if it exists
        auto it = mode_annunciations_.find(config_item.mode);
        if (it != mode_annunciations_.end()) {
            it->second.type = config_item.type;
            it->second.priority = config_item.priority;
        }
    }
    
    return StatusCode::OK;
}

bool ModeAnnunciationManager::hasTimingViolations() const {
    std::lock_guard<std::mutex> lock(mutex_);
    
    return !timing_violations_.empty() || timing_metrics_.at("timing_violations_count") > 0;
}

std::vector<std::string> ModeAnnunciationManager::getTimingViolationReport() const {
    std::lock_guard<std::mutex> lock(mutex_);
    
    return timing_violations_;
}

void ModeAnnunciationManager::initializeDefaultConfigurations() {
    // Note: No mutex lock here as this is called from methods that already have the lock

    mode_configs_[AutopilotMode::NONE] = {
        AutopilotMode::NONE,
        AnnunciationType::VISUAL_DISPLAY,
        AnnunciationPriority::STATUS,
        std::chrono::milliseconds(500),
        false,
        "AUTOPILOT OFF",
        "Autopilot Disconnected"
    };
    
    // Configure ALTITUDE_HOLD mode annunciation
    mode_configs_[AutopilotMode::ALTITUDE_HOLD] = {
        AutopilotMode::ALTITUDE_HOLD,
        AnnunciationType::VISUAL_DISPLAY,
        AnnunciationPriority::STATUS,
        std::chrono::milliseconds(300),  // 300ms for status annunciations
        false,
        "ALT HOLD",
        "Altitude Hold Engaged"
    };
    
    // Configure HEADING_HOLD mode annunciation
    mode_configs_[AutopilotMode::HEADING_HOLD] = {
        AutopilotMode::HEADING_HOLD,
        AnnunciationType::VISUAL_DISPLAY,
        AnnunciationPriority::STATUS,
        std::chrono::milliseconds(300),
        false,
        "HDG HOLD",
        "Heading Hold Engaged"
    };

    mode_configs_[AutopilotMode::LNAV] = {
        AutopilotMode::LNAV,
        AnnunciationType::VISUAL_DISPLAY,
        AnnunciationPriority::STATUS,
        std::chrono::milliseconds(300),
        false,
        "LNAV",
        "LNAV Engaged"
    };

    mode_configs_[AutopilotMode::VNAV] = {
        AutopilotMode::VNAV,
        AnnunciationType::VISUAL_DISPLAY,
        AnnunciationPriority::STATUS,
        std::chrono::milliseconds(300),
        false,
        "VNAV",
        "VNAV Engaged"
    };

    mode_configs_[AutopilotMode::LNAV_VNAV] = {
        AutopilotMode::LNAV_VNAV,
        AnnunciationType::VISUAL_DISPLAY,
        AnnunciationPriority::STATUS,
        std::chrono::milliseconds(300),
        false,
        "LNAV VNAV",
        "LNAV VNAV Engaged"
    };
    
    // Configure APPROACH mode annunciation (higher priority)
    mode_configs_[AutopilotMode::APPROACH] = {
        AutopilotMode::APPROACH,
        AnnunciationType::VISUAL_DISPLAY,
        AnnunciationPriority::CAUTION,
        std::chrono::milliseconds(200),  // 200ms for caution level
        true,   // Requires pilot acknowledgment
        "APPROACH",
        "Approach Mode Active"
    };

    mode_configs_[AutopilotMode::APPROACH_LNAV] = {
        AutopilotMode::APPROACH_LNAV,
        AnnunciationType::VISUAL_DISPLAY,
        AnnunciationPriority::CAUTION,
        std::chrono::milliseconds(200),
        true,
        "APP LNAV",
        "Approach LNAV Active"
    };

    mode_configs_[AutopilotMode::APPROACH_VNAV] = {
        AutopilotMode::APPROACH_VNAV,
        AnnunciationType::VISUAL_DISPLAY,
        AnnunciationPriority::CAUTION,
        std::chrono::milliseconds(200),
        true,
        "APP VNAV",
        "Approach VNAV Active"
    };

    mode_configs_[AutopilotMode::AUTOLAND] = {
        AutopilotMode::AUTOLAND,
        AnnunciationType::VISUAL_DISPLAY,
        AnnunciationPriority::CAUTION,
        std::chrono::milliseconds(200),
        true,
        "AUTOLAND",
        "Autoland Active"
    };

    mode_configs_[AutopilotMode::LANDING] = {
        AutopilotMode::LANDING,
        AnnunciationType::VISUAL_DISPLAY,
        AnnunciationPriority::CAUTION,
        std::chrono::milliseconds(200),
        true,
        "LANDING",
        "Landing Active"
    };

    mode_configs_[AutopilotMode::ROLLOUT] = {
        AutopilotMode::ROLLOUT,
        AnnunciationType::VISUAL_DISPLAY,
        AnnunciationPriority::STATUS,
        std::chrono::milliseconds(300),
        false,
        "ROLLOUT",
        "Rollout Active"
    };

    mode_configs_[AutopilotMode::EMERGENCY_DESCENT] = {
        AutopilotMode::EMERGENCY_DESCENT,
        AnnunciationType::AURAL_ALERT,
        AnnunciationPriority::CRITICAL,
        std::chrono::milliseconds(100),
        true,
        "EMERGENCY DESCENT",
        "Emergency Descent Active"
    };
    
    // Configure GO_AROUND mode annunciation (critical priority)
    mode_configs_[AutopilotMode::GO_AROUND] = {
        AutopilotMode::GO_AROUND,
        AnnunciationType::AURAL_ALERT,
        AnnunciationPriority::CRITICAL,
        std::chrono::milliseconds(100),  // 100ms for critical alerts
        true,   // Requires pilot acknowledgment
        "GO AROUND",
        "Go Around Initiated"
    };
    
    // Configure CLIMB mode annunciation
    mode_configs_[AutopilotMode::CLIMB] = {
        AutopilotMode::CLIMB,
        AnnunciationType::VISUAL_DISPLAY,
        AnnunciationPriority::STATUS,
        std::chrono::milliseconds(300),
        false,
        "CLIMB",
        "Climb Mode Active"
    };
    
    // Configure DESCENT mode annunciation
    mode_configs_[AutopilotMode::DESCENT] = {
        AutopilotMode::DESCENT,
        AnnunciationType::VISUAL_DISPLAY,
        AnnunciationPriority::STATUS,
        std::chrono::milliseconds(300),
        false,
        "DESCENT",
        "Descent Mode Active"
    };

    mode_configs_[AutopilotMode::WINDSHEAR_ESCAPE] = {
        AutopilotMode::WINDSHEAR_ESCAPE,
        AnnunciationType::VISUAL_DISPLAY,
        AnnunciationPriority::CRITICAL,
        std::chrono::milliseconds(100),
        true,
        "WINDSHEAR ESC",
        "Windshear Escape Active"
    };

    mode_configs_[AutopilotMode::VERTICAL_SPEED] = {
        AutopilotMode::VERTICAL_SPEED,
        AnnunciationType::VISUAL_DISPLAY,
        AnnunciationPriority::STATUS,
        std::chrono::milliseconds(300),
        false,
        "V S",
        "Vertical Speed Engaged"
    };

    mode_configs_[AutopilotMode::FLIGHT_LEVEL_CHANGE] = {
        AutopilotMode::FLIGHT_LEVEL_CHANGE,
        AnnunciationType::VISUAL_DISPLAY,
        AnnunciationPriority::STATUS,
        std::chrono::milliseconds(300),
        false,
        "F L C",
        "Flight Level Change Engaged"
    };

    mode_configs_[AutopilotMode::NAVIGATION] = {
        AutopilotMode::NAVIGATION,
        AnnunciationType::VISUAL_DISPLAY,
        AnnunciationPriority::STATUS,
        std::chrono::milliseconds(300),
        false,
        "NAV",
        "Navigation Engaged"
    };

    mode_configs_[AutopilotMode::FPA] = {
        AutopilotMode::FPA,
        AnnunciationType::VISUAL_DISPLAY,
        AnnunciationPriority::STATUS,
        std::chrono::milliseconds(300),
        false,
        "FPA",
        "Flight Path Angle Engaged"
    };

    mode_configs_[AutopilotMode::IAS_MACH_HOLD] = {
        AutopilotMode::IAS_MACH_HOLD,
        AnnunciationType::VISUAL_DISPLAY,
        AnnunciationPriority::STATUS,
        std::chrono::milliseconds(300),
        false,
        "IAS MACH",
        "Indicated Airspeed Mach Hold Engaged"
    };

    mode_configs_[AutopilotMode::SPEED] = {
        AutopilotMode::SPEED,
        AnnunciationType::VISUAL_DISPLAY,
        AnnunciationPriority::STATUS,
        std::chrono::milliseconds(300),
        false,
        "SPEED",
        "Speed Hold Engaged"
    };
}

StatusCode ModeAnnunciationManager::processPendingUpdates() {
    // Note: No mutex lock here as this is called from methods that already have the lock
    
    StatusCode result = StatusCode::OK;
    
    for (auto& pair : mode_annunciations_) {
        ModeAnnunciation& annunciation = pair.second;
        
        if (annunciation.annunciation_pending) {
            // Get the maximum allowed time for this annunciation priority
            auto max_time = getPriorityTimeout(annunciation.priority);
            
            // Update the display on the first processing cycle. The elapsed time
            // is measured from the request and validated against the deadline.
            StatusCode display_result = updateDisplay(annunciation);
                
                if (display_result == StatusCode::OK) {
                    // Include the actual delivery callbacks in the elapsed time.
                    const auto current_time = std::chrono::steady_clock::now();
                    const auto time_since_request = current_time - annunciation.annunciation_request_time;
                    const double time_ms = std::chrono::duration<double, std::milli>(time_since_request).count();
                    annunciation.annunciation_display_time = current_time;
                    annunciation.actual_display_time_ms = time_ms;
                    annunciation.annunciation_pending = false;
                    
                    // Check timing compliance
                    if (time_since_request <= max_time) {
                        annunciation.timing_compliant = true;
                        
                        // Update timing metrics
                        double current_min = timing_metrics_["min_annunciation_time_ms"];
                        double current_max = timing_metrics_["max_annunciation_time_ms"];
                        double current_avg = timing_metrics_["average_annunciation_time_ms"];
                        double total = timing_metrics_["total_annunciations"];
                        
                        // Update min/max
                        if (current_min == 0.0 || time_ms < current_min) {
                            timing_metrics_["min_annunciation_time_ms"] = time_ms;
                        }
                        if (time_ms > current_max) {
                            timing_metrics_["max_annunciation_time_ms"] = time_ms;
                        }
                        
                        // Update average
                        if (total > 0) {
                            timing_metrics_["average_annunciation_time_ms"] = 
                                ((current_avg * (total - 1)) + time_ms) / total;
                        } else {
                            timing_metrics_["average_annunciation_time_ms"] = time_ms;
                        }
                        
                    } else {
                        // Timing violation
                        annunciation.timing_compliant = false;
                        timing_metrics_["timing_violations_count"] += 1.0;
                        
                        // Track timing violations by annunciation type for comprehensive analysis
                        switch (annunciation.type) {
                            case AnnunciationType::VISUAL_DISPLAY:
                                timing_metrics_["visual_display_timing_violations"] += 1.0;
                                break;
                            case AnnunciationType::AURAL_ALERT:
                                timing_metrics_["aural_alert_timing_violations"] += 1.0;
                                break;
                            case AnnunciationType::STATUS_LIGHT:
                                timing_metrics_["status_light_timing_violations"] += 1.0;
                                break;
                            case AnnunciationType::TEXT_MESSAGE:
                                timing_metrics_["text_message_timing_violations"] += 1.0;
                                break;
                        }
                        
                        // Track timing violations by priority for comprehensive analysis
                        switch (annunciation.priority) {
                            case AnnunciationPriority::CRITICAL:
                                timing_metrics_["priority_timing_violations_critical"] += 1.0;
                                timing_metrics_["critical_timing_violations"] += 1.0;
                                break;
                            case AnnunciationPriority::WARNING:
                                timing_metrics_["priority_timing_violations_warning"] += 1.0;
                                break;
                            case AnnunciationPriority::CAUTION:
                                timing_metrics_["priority_timing_violations_caution"] += 1.0;
                                break;
                            case AnnunciationPriority::ADVISORY:
                                timing_metrics_["priority_timing_violations_advisory"] += 1.0;
                                break;
                            case AnnunciationPriority::STATUS:
                                timing_metrics_["priority_timing_violations_status"] += 1.0;
                                break;
                        }
                        
                        // Check comprehensive 0.5s compliance (DO-178C Section 2.2)
                        const double COMPREHENSIVE_0_5S_LIMIT = 500.0;
                        if (time_ms > COMPREHENSIVE_0_5S_LIMIT) {
                            // This is a comprehensive 0.5s validation failure
                            std::cerr << "COMPREHENSIVE 0.5S VALIDATION FAILURE: " 
                                      << time_ms << "ms exceeds 500ms DO-178C requirement" << std::endl;
                        }
                        
                        // Generate violation report
                        std::string violation_report = generateViolationReport(annunciation);
                        timing_violations_.push_back(violation_report);
                        
                        // Log violation for immediate attention
                        std::cerr << "TIMING VIOLATION: " << violation_report << std::endl;
                        
                        result = StatusCode::ERROR_TIMING_VIOLATION;
                    }
                } else {
                    // Display update failed
                    result = display_result;
                }
        }
    }
    
    return result;
}

StatusCode ModeAnnunciationManager::updateDisplay(ModeAnnunciation& annunciation) {
    // Note: No mutex lock here as this is called from methods that already have the lock

    // Simulate display update based on annunciation type
    // In a real system, this would interface with actual display hardware/software

    auto config_it = mode_configs_.find(annunciation.mode);
    if (config_it == mode_configs_.end()) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }

    const ModeAnnunciationConfig& config = config_it->second;

    // Perform actual display update
    StatusCode display_result = StatusCode::OK;
    switch (annunciation.type) {
        case AnnunciationType::VISUAL_DISPLAY:
            // Update visual display
            std::cout << "DISPLAY: " << config.display_text;
            if (annunciation.active) {
                std::cout << " ACTIVE";
            }
            if (annunciation.armed) {
                std::cout << " ARMED";
            }
            std::cout << std::endl;
            break;
            
        case AnnunciationType::AURAL_ALERT:
            if (annunciation.active) {
                std::cout << "AUDIO ALERT: " << config.audio_message << std::endl;
            }
            break;
            
        case AnnunciationType::STATUS_LIGHT:
            // Update status light
            std::cout << "STATUS LIGHT: Mode " << static_cast<int>(annunciation.mode) 
                      << (annunciation.active ? " ON" : " OFF") << std::endl;
            break;
            
        case AnnunciationType::TEXT_MESSAGE:
            // Display text message
            std::cout << "MESSAGE: " << config.display_text 
                      << " (Seq: " << annunciation.update_sequence_number << ")" << std::endl;
            break;
            
        default:
            display_result = StatusCode::ERROR_NOT_SUPPORTED;
    }

    if (display_result == StatusCode::OK) {
        for (const auto& callback_entry : display_update_callbacks_) {
            const StatusCode callback_result = callback_entry.second(
                annunciation, config);
            if (callback_result != StatusCode::OK) {
                display_result = callback_result;
            }
        }
    }

    // Record display completion in timing validator for explicit 0.5s validation
    if (timing_validator_ && annunciation.timing_event_id > 0 && display_result == StatusCode::OK) {
        bool compliant = timing_validator_->recordAnnunciationDisplay(annunciation.timing_event_id);

        // Update comprehensive timing metrics
        if (compliant) {
            std::cout << "[TIMING VALIDATOR] Mode annunciation displayed within 0.5s requirement" << std::endl;
        }
    }

    return display_result;
}

bool ModeAnnunciationManager::validateAnnunciationTiming(const ModeAnnunciation& annunciation) const {
    // Note: No mutex lock here as this is called from methods that already have the lock
    
    if (annunciation.annunciation_request_time == std::chrono::steady_clock::time_point() ||
        annunciation.annunciation_display_time == std::chrono::steady_clock::time_point()) {
        return false;  // Invalid timestamps
    }
    
    auto actual_time = annunciation.annunciation_display_time - annunciation.annunciation_request_time;
    auto max_allowed_time = getPriorityTimeout(annunciation.priority);
    
    return actual_time <= max_allowed_time;
}

std::chrono::milliseconds ModeAnnunciationManager::getPriorityTimeout(AnnunciationPriority priority) const {
    // Note: No mutex lock here as this is called from methods that already have the lock
    
    switch (priority) {
        case AnnunciationPriority::CRITICAL:
            return std::chrono::milliseconds(100);   // Critical: 100ms max
        case AnnunciationPriority::WARNING:
            return std::chrono::milliseconds(200);   // Warning: 200ms max
        case AnnunciationPriority::CAUTION:
            return std::chrono::milliseconds(300);   // Caution: 300ms max
        case AnnunciationPriority::ADVISORY:
            return std::chrono::milliseconds(400);   // Advisory: 400ms max
        case AnnunciationPriority::STATUS:
            return std::chrono::milliseconds(500);   // Status: 500ms max (DO-178C requirement)
        default:
            return std::chrono::milliseconds(500);   // Default to DO-178C requirement
    }
}

std::string ModeAnnunciationManager::generateViolationReport(const ModeAnnunciation& annunciation) const {
    // Note: No mutex lock here as this is called from methods that already have the lock
    
    std::ostringstream oss;
    oss << std::fixed << std::setprecision(2);
    
    oss << "Mode: " << static_cast<int>(annunciation.mode)
        << ", Priority: " << static_cast<int>(annunciation.priority)
        << ", Actual: " << annunciation.actual_display_time_ms << "ms"
        << ", Max Allowed: " << getPriorityTimeout(annunciation.priority).count() << "ms"
        << ", Sequence: " << annunciation.update_sequence_number;
    
    return oss.str();
}

double ModeAnnunciationManager::calculateTypeComplianceRate(AnnunciationType type) const {
    // Note: No mutex lock here as this is called from methods that already have the lock
    
    size_t total_count = 0;
    size_t compliant_count = 0;
    
    for (const auto& pair : mode_annunciations_) {
        // Check if this annunciation has been processed and is of the specified type
        if (pair.second.actual_display_time_ms > 0.0 && 
            pair.second.type == type) {
            total_count++;
            
            // Check if it meets the comprehensive 0.5s requirement
            if (pair.second.timing_compliant && pair.second.actual_display_time_ms <= 500.0) {
                compliant_count++;
            }
        }
    }
    
    if (total_count == 0) {
        return 100.0;  // Perfect compliance when no annunciations of this type
    }
    
    return (static_cast<double>(compliant_count) / static_cast<double>(total_count)) * 100.0;
}

double ModeAnnunciationManager::calculatePriorityComplianceRate(AnnunciationPriority priority) const {
    // Note: No mutex lock here as this is called from methods that already have the lock
    
    size_t total_count = 0;
    size_t compliant_count = 0;
    
    for (const auto& pair : mode_annunciations_) {
        // Check if this annunciation has been processed and is of the specified priority
        if (pair.second.actual_display_time_ms > 0.0 && 
            pair.second.priority == priority) {
            total_count++;
            
            // Check compliance against priority-specific timeout AND comprehensive 0.5s requirement
            auto priority_timeout = getPriorityTimeout(priority);
            bool meets_priority_timeout = pair.second.actual_display_time_ms <= static_cast<double>(priority_timeout.count());
            bool meets_comprehensive_requirement = pair.second.actual_display_time_ms <= 500.0;
            
            if (pair.second.timing_compliant && meets_priority_timeout && meets_comprehensive_requirement) {
                compliant_count++;
            }
        }
    }
    
    if (total_count == 0) {
        return 100.0;  // Perfect compliance when no annunciations of this priority
    }
    
    return (static_cast<double>(compliant_count) / static_cast<double>(total_count)) * 100.0;
}

std::string ModeAnnunciationManager::generateDO178CCertificationReport() const {
    std::lock_guard<std::mutex> lock(mutex_);

    std::ostringstream report;
    report << std::fixed << std::setprecision(2);

    report << "============================================\n";
    report << "MODE ANNUNCIATION TIMING CERTIFICATION REPORT\n";
    report << "DO-178C Section 2.2 Compliance Analysis\n";
    report << "============================================\n\n";

    // Check if timing validator is available
    if (!timing_validator_) {
        report << "ERROR: Timing validator not initialized\n";
        report << "Unable to generate certification report\n";
        return report.str();
    }

    // Get comprehensive report from timing validator
    std::string validator_report = timing_validator_->generateCertificationReport();
    report << validator_report << "\n\n";

    // Add internal metrics
    report << "INTERNAL ANNUNCIATION MANAGER METRICS\n";
    report << "-------------------------------------\n";
    report << "Total Annunciations Processed: " << timing_metrics_.at("total_annunciations") << "\n";
    report << "Timing Violations Detected: " << timing_metrics_.at("timing_violations_count") << "\n";
    report << "Critical Timing Violations: " << timing_metrics_.at("critical_timing_violations") << "\n";

    // Add timing violation details
    if (!timing_violations_.empty()) {
        report << "\nTIMING VIOLATION DETAILS\n";
        report << "------------------------\n";
        size_t count = std::min(size_t(10), timing_violations_.size());
        for (size_t i = 0; i < count; ++i) {
            report << i + 1 << ". " << timing_violations_[i] << "\n";
        }
        if (timing_violations_.size() > 10) {
            report << "... and " << (timing_violations_.size() - 10) << " more violations\n";
        }
    }

    // Add compliance summary
    report << "\nCOMPLIANCE SUMMARY\n";
    report << "------------------\n";
    bool meets_requirements = meetsDoTimingRequirementsUnlocked();
    report << "DO-178C Section 2.2 Compliance: " << (meets_requirements ? "PASS" : "FAIL") << "\n";

    if (!meets_requirements) {
        report << "\nFAILURE REASONS:\n";
        auto validator_metrics = timing_validator_->getComprehensiveMetrics();
        for (const auto& issue : validator_metrics.certification_issues) {
            report << "- " << issue << "\n";
        }
    }

    // Add timestamp
    auto now = std::chrono::system_clock::now();
    auto time_t = std::chrono::system_clock::to_time_t(now);
    report << "\nReport generated: " << std::ctime(&time_t);
    report << "============================================\n";

    return report.str();
}

bool ModeAnnunciationManager::meetsDoTimingRequirements() const {
    std::lock_guard<std::mutex> lock(mutex_);

    return meetsDoTimingRequirementsUnlocked();
}

bool ModeAnnunciationManager::meetsDoTimingRequirementsUnlocked() const {

    if (!timing_validator_) {
        return false;  // Cannot meet requirements without validator
    }

    // Check comprehensive 0.5s compliance from validator
    bool validator_compliant = timing_validator_->meetsDoRequirements();

    // Check internal metrics
    bool internal_compliant = true;
    if (timing_metrics_.at("timing_violations_count") > 0) {
        internal_compliant = false;
    }
    if (timing_metrics_.at("comprehensive_0_5s_compliance_percentage") < 99.9) {
        internal_compliant = false;
    }

    return validator_compliant && internal_compliant;
}

} // namespace ap
