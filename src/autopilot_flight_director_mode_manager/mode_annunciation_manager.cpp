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
    pending_annunciation_events_.reserve(MAX_PENDING_ANNUNCIATIONS);

    // Create explicit timing validator for DO-178C Section 2.2 compliance
    TimingValidationConfig timing_config;
    timing_config.enable_real_time_monitoring = true;
    timing_config.generate_certification_reports = true;
    timing_config.enforce_strict_0_5s_limit = true;
    timing_config.timing_tolerance_ms = 0.0;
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
    timing_metrics_["priority_compliant_annunciations"] = 0.0;
    timing_metrics_["deadline_compliant_annunciations"] = 0.0;
    timing_metrics_["completed_annunciations"] = 0.0;
    timing_metrics_["timed_out_annunciations"] = 0.0;
    timing_metrics_["annunciation_queue_overflow_count"] = 0.0;
    timing_metrics_["deadline_violations_count"] = 0.0;
}

StatusCode ModeAnnunciationManager::initialize() {
    std::lock_guard<std::mutex> lock(mutex_);

    if (dispatch_in_progress_) return StatusCode::ERROR_TOO_FREQUENT;
    pending_annunciation_events_.clear();
    mode_annunciations_.clear();
    mode_configs_.clear();
    type_counts_ = {};
    priority_counts_ = {};
    timing_metrics_.erase("last_display_time_ms");
    for (auto& entry : timing_metrics_) entry.second = 0.0;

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
        annunciation.timing_compliant = false;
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
    return processPendingUpdates();
}

StatusCode ModeAnnunciationManager::requestModeAnnunciation(
    AutopilotMode mode, bool active, bool armed, AnnunciationPriority priority,
    TimePoint transition_time) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (fcc_confirmation_required_) {
        return StatusCode::ERROR_ACCESS_DENIED;
    }
    return requestModeAnnunciationUnlocked(mode, active, armed, priority, transition_time);
}

StatusCode ModeAnnunciationManager::synchronizeFCCModes(const AutopilotState& state) {
    std::lock_guard<std::mutex> lock(mutex_);
    fcc_confirmation_required_ = true;
    const auto observed_at = state.mode_status_timestamp != TimePoint{}
        ? state.mode_status_timestamp : std::chrono::steady_clock::now();
    StatusCode result = StatusCode::OK;
    for (const auto& entry : mode_configs_) {
        const auto mode = entry.first;
        const bool available = state.mode_status_valid && mode != AutopilotMode::NONE;
        const bool active = available &&
            (state.lateral_mode == mode || state.vertical_mode == mode);
        const bool armed = available && !active &&
            (state.armed_lateral_mode == mode || state.armed_vertical_mode == mode);
        const StatusCode request_status = requestModeAnnunciationUnlocked(
            mode, active, armed, entry.second.priority, observed_at);
        if (request_status != StatusCode::OK && result == StatusCode::OK) {
            result = request_status;
        }
    }
    return result;
}

StatusCode ModeAnnunciationManager::requestModeAnnunciationUnlocked(
    AutopilotMode mode, bool active, bool armed, AnnunciationPriority priority,
    TimePoint current_time) {
    auto it = mode_annunciations_.find(mode);
    if (it == mode_annunciations_.end()) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }
    if (current_time <= TimePoint{} || current_time > std::chrono::steady_clock::now()) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }

    ModeAnnunciation& current = it->second;
    if (static_cast<size_t>(current.type) >= type_counts_.size() ||
        static_cast<size_t>(priority) >= priority_counts_.size()) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }
    const bool was_active = current.active;
    const bool was_armed = current.armed;
    const bool state_changed = (was_active != active) || (was_armed != armed);
    if (!state_changed) {
        return StatusCode::OK;
    }
    if (pending_annunciation_events_.size() >= MAX_PENDING_ANNUNCIATIONS) {
        timing_metrics_["annunciation_queue_overflow_count"] += 1.0;
        appendViolationLocked("Mode annunciation queue capacity exceeded");
        return StatusCode::ERROR_QUEUE_FULL;
    }

    std::string display_id;
    switch (current.type) {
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
            break;
    }

    ModeAnnunciation next = current;
    next.previous_mode = last_mode_event_;
    next.previous_active = was_active;
    next.previous_armed = was_armed;
    next.active = active;
    next.armed = armed;
    next.priority = priority;
    next.annunciation_request_time = current_time;
    next.annunciation_display_time = TimePoint{};
    next.last_update_time = current_time;
    next.annunciation_pending = true;
    next.timing_compliant = false;
    next.actual_display_time_ms = 0.0;
    next.pilot_acknowledged = false;
    next.update_sequence_number = sequence_counter_ + 1U;
    if (next.update_sequence_number == 0) {
        next.update_sequence_number = 1U;
    }
    next.timing_event_id = 0;
    next.delivery = std::make_shared<AnnunciationDelivery>(current_time);

    if (active && !was_active) {
        next.activation_time = current_time;
    } else if (!active && was_active) {
        next.deactivation_time = current_time;
    }

    auto config = mode_configs_.at(mode);
    uint64_t event_id = 0;
    if (timing_validator_) {
        event_id = timing_validator_->recordAnnunciationRequest(
            mode, current.type, priority, display_id, current_time);
        if (event_id == 0) {
            return StatusCode::ERROR_INVALID_PARAMETER;
        }
    }
    next.timing_event_id = event_id;
    pending_annunciation_events_.push_back({next, std::move(config)});
    ++type_counts_[static_cast<size_t>(next.type)].requested;
    ++priority_counts_[static_cast<size_t>(next.priority)].requested;
    sequence_counter_ = next.update_sequence_number;
    // Only the output callback receives authority to confirm presentation.
    next.delivery.reset();
    current = std::move(next);
    timing_metrics_["total_annunciations"] += 1.0;
    last_mode_event_ = mode;
    return StatusCode::OK;
}

int ModeAnnunciationManager::registerDisplayUpdateCallback(
    DisplayUpdateCallback callback) {
    if (!callback) {
        return 0;
    }

    std::lock_guard<std::mutex> lock(mutex_);
    int callback_id = next_display_update_callback_id_;
    const int first_candidate = callback_id;
    while (callback_id <= 0 || display_update_callbacks_.find(callback_id) != display_update_callbacks_.end()) {
        callback_id = callback_id == std::numeric_limits<int>::max() ? 1 : callback_id + 1;
        if (callback_id == first_candidate) {
            return 0;
        }
    }
    next_display_update_callback_id_ =
        callback_id == std::numeric_limits<int>::max() ? 1 : callback_id + 1;
    try {
        display_update_callbacks_.emplace(
            callback_id, std::make_shared<DisplayCallbackRegistration>(std::move(callback)));
    } catch (...) {
        return 0;
    }
    return callback_id;
}

bool ModeAnnunciationManager::unregisterDisplayUpdateCallback(int callback_id) {
    std::shared_ptr<DisplayCallbackRegistration> registration;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        const auto it = display_update_callbacks_.find(callback_id);
        if (it == display_update_callbacks_.end()) {
            return false;
        }
        registration = it->second;
        display_update_callbacks_.erase(it);
    }

    std::unique_lock<std::mutex> lock(registration->mutex);
    registration->connected = false;
    if (registration->active && registration->active_thread != std::this_thread::get_id()) {
        registration->condition.wait(lock, [&registration] {
            return !registration->active;
        });
    }
    return true;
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

StatusCode ModeAnnunciationManager::acknowledgeModeAnnunciation(
    AutopilotMode mode, uint32_t sequence_number) {
    std::lock_guard<std::mutex> lock(mutex_);

    auto it = mode_annunciations_.find(mode);
    if (it == mode_annunciations_.end()) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }

    ModeAnnunciation& annunciation = it->second;
    if (annunciation.update_sequence_number != sequence_number) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }
    if (annunciation.annunciation_display_time == TimePoint{}) {
        return StatusCode::ERROR_INVALID_STATE;
    }

    const auto config_it = mode_configs_.find(mode);
    if (config_it != mode_configs_.end() && config_it->second.requires_pilot_acknowledgment) {
        annunciation.pilot_acknowledged = true;
    }
    return StatusCode::OK;
}

std::map<std::string, double> ModeAnnunciationManager::getTimingMetrics() const {
    std::lock_guard<std::mutex> lock(mutex_);

    auto current_metrics = timing_metrics_;
    current_metrics["pending_annunciation_events"] =
        static_cast<double>(pending_annunciation_events_.size());

    if (timing_validator_) {
        const auto validator_metrics = timing_validator_->getComprehensiveMetrics();
        current_metrics["validator_total_events"] = validator_metrics.total_events;
        current_metrics["validator_compliant_events"] = validator_metrics.compliant_events;
        current_metrics["validator_violation_events"] = validator_metrics.violation_events;
        current_metrics["validator_0_5s_compliance_percentage"] =
            validator_metrics.comprehensive_0_5s_compliance_percentage;
        current_metrics["validator_min_timing_ms"] = validator_metrics.min_timing_ms;
        current_metrics["validator_max_timing_ms"] = validator_metrics.max_timing_ms;
        current_metrics["validator_avg_timing_ms"] = validator_metrics.avg_timing_ms;
        current_metrics["validator_percentile_95_ms"] = validator_metrics.percentile_95_ms;
        current_metrics["validator_percentile_99_ms"] = validator_metrics.percentile_99_ms;
        current_metrics["validator_meets_do178c_requirements"] =
            validator_metrics.meets_do178c_requirements ? 1.0 : 0.0;
    }

    const double total_annunciations = timing_metrics_.at("total_annunciations");
    if (total_annunciations > 0.0) {
        const double priority_compliant = std::clamp(
            timing_metrics_.at("priority_compliant_annunciations"), 0.0, total_annunciations);
        const double deadline_compliant = std::clamp(
            timing_metrics_.at("deadline_compliant_annunciations"), 0.0, total_annunciations);
        current_metrics["timing_compliance_percentage"] =
            (priority_compliant / total_annunciations) * 100.0;
        current_metrics["comprehensive_0_5s_compliance_percentage"] =
            (deadline_compliant / total_annunciations) * 100.0;
        current_metrics["visual_display_compliance_rate"] =
            type_counts_[static_cast<size_t>(AnnunciationType::VISUAL_DISPLAY)].percentage();
        current_metrics["aural_alert_compliance_rate"] =
            type_counts_[static_cast<size_t>(AnnunciationType::AURAL_ALERT)].percentage();
        current_metrics["status_light_compliance_rate"] =
            type_counts_[static_cast<size_t>(AnnunciationType::STATUS_LIGHT)].percentage();
        current_metrics["text_message_compliance_rate"] =
            type_counts_[static_cast<size_t>(AnnunciationType::TEXT_MESSAGE)].percentage();
        current_metrics["critical_priority_compliance_rate"] =
            priority_counts_[static_cast<size_t>(AnnunciationPriority::CRITICAL)].percentage();
        current_metrics["warning_priority_compliance_rate"] =
            priority_counts_[static_cast<size_t>(AnnunciationPriority::WARNING)].percentage();
        current_metrics["caution_priority_compliance_rate"] =
            priority_counts_[static_cast<size_t>(AnnunciationPriority::CAUTION)].percentage();
        current_metrics["advisory_priority_compliance_rate"] =
            priority_counts_[static_cast<size_t>(AnnunciationPriority::ADVISORY)].percentage();
        current_metrics["status_priority_compliance_rate"] =
            priority_counts_[static_cast<size_t>(AnnunciationPriority::STATUS)].percentage();
    } else {
        current_metrics["timing_compliance_percentage"] = 0.0;
        current_metrics["comprehensive_0_5s_compliance_percentage"] = 0.0;
        current_metrics["visual_display_compliance_rate"] = 0.0;
        current_metrics["aural_alert_compliance_rate"] = 0.0;
        current_metrics["status_light_compliance_rate"] = 0.0;
        current_metrics["text_message_compliance_rate"] = 0.0;
        current_metrics["critical_priority_compliance_rate"] = 0.0;
        current_metrics["warning_priority_compliance_rate"] = 0.0;
        current_metrics["caution_priority_compliance_rate"] = 0.0;
        current_metrics["advisory_priority_compliance_rate"] = 0.0;
        current_metrics["status_priority_compliance_rate"] = 0.0;
    }

    size_t pending_modes = 0;
    for (const auto& pair : mode_annunciations_) {
        if (pair.second.annunciation_pending) {
            ++pending_modes;
        }
    }
    current_metrics["pending_annunciations"] = static_cast<double>(pending_modes);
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
    
    return {timing_violations_.begin(), timing_violations_.end()};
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

void ModeAnnunciationManager::appendViolationLocked(std::string message) {
    if (timing_violations_.size() == MAX_PENDING_ANNUNCIATIONS) {
        timing_violations_.pop_front();
    }
    timing_violations_.push_back(std::move(message));
}

void ModeAnnunciationManager::recordViolationLocked(
    const ModeAnnunciation& annunciation, const char* reason, bool deadline_violation) {
    timing_metrics_["timing_violations_count"] += 1.0;
    if (deadline_violation) {
        timing_metrics_["deadline_violations_count"] += 1.0;
    }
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
        default:
            break;
    }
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
    std::ostringstream report;
    report << generateViolationReport(annunciation) << ", Reason: " << reason;
    appendViolationLocked(report.str());
}

std::optional<StatusCode> ModeAnnunciationManager::dispatchToDisplays(
    const PendingAnnunciationEvent& event, const DisplayCallbacks& callbacks) {
    std::optional<StatusCode> result;
    for (const auto& registration : callbacks) {
        if (event.snapshot.delivery->expired(std::chrono::steady_clock::now())) break;
        {
            std::lock_guard<std::mutex> lock(registration->mutex);
            if (!registration->connected) continue;
            registration->active = true;
            registration->active_thread = std::this_thread::get_id();
        }
        StatusCode status;
        try {
            status = registration->callback(event.snapshot, event.config);
        } catch (...) {
            status = StatusCode::ERROR_GENERAL;
        }
        {
            std::lock_guard<std::mutex> lock(registration->mutex);
            registration->active = false;
            registration->active_thread = {};
            registration->condition.notify_all();
        }
        // A disconnected output has not accepted the frame. Keep it eligible
        // for dispatch if the display starts before the original deadline.
        if (status != StatusCode::NOT_FOUND && (!result || status == StatusCode::OK)) {
            result = status;
        }
        if (event.snapshot.delivery->outputTime()) break;
    }
    return result;
}

bool ModeAnnunciationManager::finishAnnunciationLocked(
    const ModeAnnunciation& snapshot, const std::optional<TimePoint>& output) {
    const auto elapsed = output ? *output - snapshot.annunciation_request_time
                                : TimePoint::duration::zero();
    const auto ms = std::chrono::duration<double, std::milli>(elapsed).count();
    const bool within_deadline = output && elapsed <= AnnunciationDelivery::deadline;
    const bool compliant = within_deadline && elapsed <= getPriorityTimeout(snapshot.priority);

    auto& latest = mode_annunciations_.at(snapshot.mode);
    if (latest.update_sequence_number == snapshot.update_sequence_number) {
        latest.annunciation_display_time = output.value_or(TimePoint{});
        latest.actual_display_time_ms = ms;
        latest.annunciation_pending = false;
        latest.timing_compliant = compliant;
    }

    if (!output) {
        ++timing_metrics_["timed_out_annunciations"];
        recordViolationLocked(snapshot, "No physical presentation confirmed within 500 ms", true);
        return false;
    }

    const double completed = ++timing_metrics_["completed_annunciations"];
    timing_metrics_["last_display_time_ms"] = ms;
    auto& minimum = timing_metrics_["min_annunciation_time_ms"];
    auto& maximum = timing_metrics_["max_annunciation_time_ms"];
    auto& average = timing_metrics_["average_annunciation_time_ms"];
    minimum = completed == 1.0 ? ms : std::min(minimum, ms);
    maximum = std::max(maximum, ms);
    average += (ms - average) / completed;

    if (within_deadline) {
        ++timing_metrics_["deadline_compliant_annunciations"];
        ++type_counts_[static_cast<size_t>(snapshot.type)].confirmed_on_time;
    } else {
        ++timing_metrics_["late_annunciations"];
    }
    if (compliant) {
        ++timing_metrics_["priority_compliant_annunciations"];
        ++priority_counts_[static_cast<size_t>(snapshot.priority)].confirmed_on_time;
    } else {
        auto measured = snapshot;
        measured.annunciation_display_time = *output;
        measured.actual_display_time_ms = ms;
        recordViolationLocked(measured,
            within_deadline ? "Exceeded priority timing limit"
                            : "Physical presentation arrived after 500 ms",
            !within_deadline);
    }
    return compliant;
}

StatusCode ModeAnnunciationManager::processPendingUpdates() {
    std::unique_lock<std::mutex> lock(mutex_);
    if (dispatch_in_progress_) return StatusCode::ERROR_TOO_FREQUENT;
    if (pending_annunciation_events_.empty()) return StatusCode::OK;

    // The vector reserves its full capacity at construction. During callbacks
    // new requests can only append, and are dispatched on the next cycle.
    const auto count = pending_annunciation_events_.size();
    dispatch_in_progress_ = true;
    StatusCode result = StatusCode::OK;
    try {
        DisplayCallbacks callbacks;
        callbacks.reserve(display_update_callbacks_.size());
        for (const auto& entry : display_update_callbacks_) callbacks.push_back(entry.second);

        bool retry_pending = false;
        for (size_t index = 0; index < count; ++index) {
            auto& event = pending_annunciation_events_[index];
            const auto& snapshot = event.snapshot;
            auto now = std::chrono::steady_clock::now();
            auto output = snapshot.delivery->outputTime();
            if (!output && !snapshot.delivery->expired(now) && !event.awaiting_receipt &&
                !retry_pending && !callbacks.empty()) {
                // Do not let a retry present an older state after a newer one.
                if (now < event.retry_not_before) {
                    retry_pending = true;
                } else {
                    lock.unlock();
                    const auto status = dispatchToDisplays(event, callbacks);
                    lock.lock();
                    now = std::chrono::steady_clock::now();
                    output = snapshot.delivery->outputTime();
                    if (status && *status == StatusCode::OK) {
                        event.awaiting_receipt = true;
                    } else if (status && !output && !snapshot.delivery->expired(now)) {
                        retry_pending = true;
                        event.retry_not_before = now + std::chrono::milliseconds(10);
                        if (result == StatusCode::OK) result = *status;
                    }
                }
            }
            if (!output) {
                if (!snapshot.delivery->expired(now)) continue;
                snapshot.delivery->retire();
                output = snapshot.delivery->outputTime();
            }

            if (!finishAnnunciationLocked(snapshot, output)) {
                result = StatusCode::ERROR_TIMING_VIOLATION;
            }
            event.finished = true;
            lock.unlock();
            if (output) {
                timing_validator_->recordAnnunciationDisplay(snapshot.timing_event_id, *output);
            } else {
                timing_validator_->recordAnnunciationTimeout(snapshot.timing_event_id, now);
            }
            lock.lock();
        }
    } catch (...) {
        if (!lock.owns_lock()) lock.lock();
        result = StatusCode::ERROR_GENERAL;
    }

    auto& events = pending_annunciation_events_;
    events.erase(std::remove_if(events.begin(), events.end(),
        [](const auto& event) { return event.finished; }), events.end());
    dispatch_in_progress_ = false;
    return result;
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
        << ", Actual: ";
    if (annunciation.annunciation_display_time == TimePoint{}) {
        oss << "unconfirmed";
    } else {
        oss << annunciation.actual_display_time_ms << "ms";
    }
    oss << ", Max Allowed: " << getPriorityTimeout(annunciation.priority).count() << "ms"
        << ", Sequence: " << annunciation.update_sequence_number;
    
    return oss.str();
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
    const double requested = timing_metrics_.at("total_annunciations");
    return requested > 0.0 && pending_annunciation_events_.empty() &&
           timing_metrics_.at("timing_violations_count") == 0.0 &&
           timing_metrics_.at("annunciation_queue_overflow_count") == 0.0 &&
           timing_metrics_.at("deadline_compliant_annunciations") == requested &&
           timing_metrics_.at("priority_compliant_annunciations") == requested &&
           timing_validator_ && timing_validator_->meetsDoRequirements();
}

} // namespace ap
