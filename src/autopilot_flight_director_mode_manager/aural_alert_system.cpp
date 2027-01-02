#include "aural_alert_system.h"
#include "aural_alert_audio_interface.h"
#include <algorithm>
#include <sstream>
#include <iomanip>
#include <iostream>

namespace ap {

AuralAlertSystem::AuralAlertSystem()
    : initialized_(false),
      system_active_(true),
      master_volume_(0.8),
      test_mode_(false),
      voice_type_("female"),
      speech_rate_(1.0),
      next_callback_id_(0) {
    
    // Initialize timing metrics
    timing_metrics_["total_alerts"] = 0.0;
    timing_metrics_["alerts_played"] = 0.0;
    timing_metrics_["confirmed_output_violations"] = 0.0;
    timing_metrics_["mode_change_alerts"] = 0.0;
    timing_metrics_["alert_timing_violations"] = 0.0;
    timing_metrics_["playback_failures"] = 0.0;
    timing_metrics_["average_latency_ms"] = 0.0;
    timing_metrics_["max_latency_ms"] = 0.0;
    timing_metrics_["critical_alerts"] = 0.0;
    timing_metrics_["critical_latency_violations"] = 0.0;
    timing_metrics_["warning_latency_violations"] = 0.0;
    timing_metrics_["compliance_rate"] = 100.0;
}

AuralAlertSystem::~AuralAlertSystem() {
    // Cleanup any active alerts
    reset();
    {
        std::lock_guard<std::mutex> lock(mutex_);
        unregisterWarningSystemCallback();
        warning_system_.reset();
    }
    if (audio_initialized_) {
        shutdownAuralAlertAudio();
        audio_initialized_ = false;
    }
}

StatusCode AuralAlertSystem::initialize(std::shared_ptr<WarningSystem> warning_system) {
    std::lock_guard<std::mutex> lock(mutex_);
    
    if (initialized_) {
        if (warning_system_ != warning_system) {
            unregisterWarningSystemCallback();
            warning_system_ = std::move(warning_system);
            registerWarningSystemCallback();
        }
        return StatusCode::OK;
    }

    StatusCode audio_status = initializeAuralAlertAudio();
    if (audio_status != StatusCode::OK) {
        return audio_status;
    }
    audio_initialized_ = true;
    
    warning_system_ = std::move(warning_system);
    
    // Initialize default alert configurations
    initializeDefaultAlerts();
    
    registerWarningSystemCallback();
    
    initialized_ = true;
    return StatusCode::OK;
}

StatusCode AuralAlertSystem::setWarningSystem(
    std::shared_ptr<WarningSystem> warning_system) {
    std::lock_guard<std::mutex> lock(mutex_);

    if (warning_system_ == warning_system) {
        if (initialized_) {
            registerWarningSystemCallback();
        }
        return StatusCode::OK;
    }

    unregisterWarningSystemCallback();
    warning_system_ = std::move(warning_system);
    if (initialized_) {
        registerWarningSystemCallback();
    }
    return StatusCode::OK;
}

void AuralAlertSystem::registerWarningSystemCallback() {
    if (!warning_system_ || warning_callback_id_ >= 0) {
        return;
    }

    warning_callback_id_ = warning_system_->registerWarningCallback(
        [this](const ActiveWarning& warning) {
            if (warning.config.type != WarningType::AURAL &&
                warning.config.type != WarningType::COMBINED) {
                return;
            }

            if (warning.state != WarningState::ACTIVE) {
                cancelAlert(warning.config.id);
                return;
            }

            AuralAlertPriority priority = AuralAlertPriority::ADVISORY;
            switch (warning.config.priority) {
                case WarningPriority::EMERGENCY:
                    priority = AuralAlertPriority::CRITICAL;
                    break;
                case WarningPriority::HIGH:
                    priority = AuralAlertPriority::WARNING;
                    break;
                case WarningPriority::MEDIUM:
                    priority = AuralAlertPriority::CAUTION;
                    break;
                default:
                    break;
            }

            triggerCustomAlert(warning.config.id, priority, warning.config.message);
        },
        WarningPriority::MEDIUM);
}

void AuralAlertSystem::unregisterWarningSystemCallback() {
    if (!warning_system_ || warning_callback_id_ < 0) {
        return;
    }

    warning_system_->unregisterWarningCallback(warning_callback_id_);
    warning_callback_id_ = -1;
}

StatusCode AuralAlertSystem::registerModeAlert(const AuralAlertConfig& config) {
    std::lock_guard<std::mutex> lock(mutex_);

    return registerModeAlertUnlocked(config);
}

StatusCode AuralAlertSystem::registerModeAlertUnlocked(const AuralAlertConfig& config) {
    mode_alert_configs_[config.mode] = config;

    return StatusCode::OK;
}

StatusCode AuralAlertSystem::triggerModeAlert(AutopilotMode mode,
                                             const std::map<std::string, std::string>& context) {
    return triggerModeAlert(mode, context, {});
}

StatusCode AuralAlertSystem::triggerModeAlert(AutopilotMode mode,
                                             const std::map<std::string, std::string>& context,
                                             const std::string& request_id) {
    return triggerModeAlert(mode, context, request_id, {});
}

StatusCode AuralAlertSystem::triggerModeAlert(
    AutopilotMode mode,
    const std::map<std::string, std::string>& context,
    const std::string& request_id,
    std::shared_ptr<AnnunciationDelivery> delivery) {
    std::lock_guard<std::mutex> lock(mutex_);
    
    if (!initialized_ || !system_active_) {
        return StatusCode::ERROR_NOT_INITIALIZED;
    }
    
    // Check if alert is configured for this mode
    auto config_it = mode_alert_configs_.find(mode);
    if (config_it == mode_alert_configs_.end()) {
        return StatusCode::NOT_FOUND;
    }
    
    const AuralAlertConfig& config = config_it->second;
    
    // Generate unique alert ID
    const auto now = std::chrono::steady_clock::now();
    if (!delivery) {
        delivery = std::make_shared<AnnunciationDelivery>(now);
    }
    const auto request_time = delivery->transitionTime();
    const std::string alert_id = request_id.empty() ? generateAlertId(mode, now) : request_id;
    if (active_alerts_.count(alert_id) != 0) {
        return StatusCode::ERROR_ALREADY_EXISTS;
    }
    const auto pending_receipts = std::count_if(
        active_alerts_.begin(), active_alerts_.end(),
        [&config](const auto& pair) {
            const auto& alert = pair.second;
            return alert.delivery && !alert.delivery_reported && !alert.delivery_failed &&
                   alert.config.priority == config.priority;
        });
    if (static_cast<std::size_t>(pending_receipts) >= MAX_PENDING_DELIVERY_RECEIPTS_PER_PRIORITY) {
        return StatusCode::ERROR_QUEUE_FULL;
    }
    
    // Create queue entry
    AuralAlertQueueEntry entry;
    entry.alert_id = alert_id;
    entry.mode = mode;
    entry.priority = config.priority;
    entry.request_time = request_time;
    entry.context = context;
    entry.sequence = next_queue_sequence_++;
    entry.delivery = delivery;
    
    // Add to queue
    alert_queue_.push(entry);
    
    // Create active alert entry
    ActiveAuralAlert active_alert;
    active_alert.alert_id = alert_id;
    active_alert.config = config;
    active_alert.activation_time = request_time;
    active_alert.last_play_time = std::chrono::steady_clock::time_point();
    active_alert.play_count = 0;
    active_alert.is_playing = false;
    active_alert.is_muted = false;
    active_alert.actual_latency = std::chrono::milliseconds(0);
    active_alert.latency_compliant = !delivery;
    active_alert.delivery = std::move(delivery);
    
    active_alerts_[alert_id] = active_alert;
    
    // Update metrics
    timing_metrics_["total_alerts"] += 1.0;
    if (config.priority == AuralAlertPriority::CRITICAL) {
        timing_metrics_["critical_alerts"] += 1.0;
    }

    if (static_cast<int>(config.priority) <=
            static_cast<int>(AuralAlertPriority::WARNING) &&
        !current_alert_id_.empty() && current_alert_id_ != alert_id) {
        preemptAlertForPriorityUnlocked(config.priority);
    }
    
    // Notify callbacks
    notifyCallbacks(alert_id, "triggered");
    
    return StatusCode::OK;
}

StatusCode AuralAlertSystem::triggerCustomAlert(const std::string& alert_id,
                                               AuralAlertPriority priority,
                                               const std::string& message,
                                               std::shared_ptr<AnnunciationDelivery> delivery) {
    std::lock_guard<std::mutex> lock(mutex_);
    
    if (!initialized_ || !system_active_) {
        return StatusCode::ERROR_NOT_INITIALIZED;
    }
    if (alert_id.empty()) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }
    if (active_alerts_.count(alert_id) != 0) {
        return StatusCode::ERROR_ALREADY_EXISTS;
    }
    
    // Create custom alert config
    AuralAlertConfig config;
    config.mode = AutopilotMode::NONE;
    config.type = AuralAlertType::VOICE;
    config.priority = priority;
    config.voice_message = message;
    config.frequency_hz = 0;
    config.duration_ms = 3000; // 3 seconds for voice
    config.pattern_count = 1;
    config.pattern_interval_ms = 0;
    config.volume_level = 1.0;
    config.interruptible = (priority != AuralAlertPriority::CRITICAL);
    config.repeatable = false;
    config.repeat_interval_ms = 0;
    
    // Set max latency based on priority
    switch (priority) {
        case AuralAlertPriority::CRITICAL:
            config.max_latency = std::chrono::milliseconds(100);
            break;
        case AuralAlertPriority::WARNING:
            config.max_latency = std::chrono::milliseconds(200);
            break;
        default:
            config.max_latency = std::chrono::milliseconds(500);
            break;
    }
    
    const auto now = std::chrono::steady_clock::now();
    if (delivery) {
        const auto pending_receipts = std::count_if(
            active_alerts_.begin(), active_alerts_.end(),
            [priority](const auto& pair) {
                const auto& alert = pair.second;
                return alert.delivery && !alert.delivery_reported &&
                       !alert.delivery_failed && alert.config.priority == priority;
            });
        if (static_cast<std::size_t>(pending_receipts) >= MAX_PENDING_DELIVERY_RECEIPTS_PER_PRIORITY) {
            return StatusCode::ERROR_QUEUE_FULL;
        }
    }
    const auto request_time = delivery ? delivery->transitionTime() : now;
    
    // Create queue entry
    AuralAlertQueueEntry entry;
    entry.alert_id = alert_id;
    entry.mode = AutopilotMode::NONE;
    entry.priority = priority;
    entry.request_time = request_time;
    entry.sequence = next_queue_sequence_++;
    entry.delivery = delivery;
    
    // Add to queue
    alert_queue_.push(entry);
    
    // Create active alert entry
    ActiveAuralAlert active_alert;
    active_alert.alert_id = alert_id;
    active_alert.config = config;
    active_alert.activation_time = request_time;
    active_alert.last_play_time = std::chrono::steady_clock::time_point();
    active_alert.play_count = 0;
    active_alert.is_playing = false;
    active_alert.is_muted = false;
    active_alert.actual_latency = std::chrono::milliseconds(0);
    active_alert.latency_compliant = !delivery;
    active_alert.delivery = std::move(delivery);
    
    active_alerts_[alert_id] = active_alert;
    
    // Update metrics
    timing_metrics_["total_alerts"] += 1.0;
    if (priority == AuralAlertPriority::CRITICAL) {
        timing_metrics_["critical_alerts"] += 1.0;
    }

    if (static_cast<int>(priority) <= static_cast<int>(AuralAlertPriority::WARNING) &&
        !current_alert_id_.empty() && current_alert_id_ != alert_id) {
        preemptAlertForPriorityUnlocked(priority);
    }
    
    // Notify callbacks
    notifyCallbacks(alert_id, "triggered");
    
    return StatusCode::OK;
}

StatusCode AuralAlertSystem::cancelAlert(const std::string& alert_id) {
    std::lock_guard<std::mutex> lock(mutex_);

    auto active_it = active_alerts_.find(alert_id);
    if (active_it != active_alerts_.end() && active_it->second.delivery) {
        checkDeliveryDeadlinesUnlocked(std::chrono::steady_clock::now());
        active_it = active_alerts_.find(alert_id);
        if (active_it != active_alerts_.end() &&
            !active_it->second.delivery_reported &&
            !active_it->second.delivery_failed) {
            active_it->second.delivery->retire();
            active_it->second.delivery_failed = true;
            active_it->second.latency_compliant = false;
            timing_metrics_["playback_failures"] += 1.0;
            timing_metrics_["alert_timing_violations"] += 1.0;
            unreported_delivery_timing_violation_ = true;
            notifyCallbacks(alert_id, "retired");
        }
    }

    bool removed_from_queue = false;
    std::priority_queue<AuralAlertQueueEntry> retained_entries;
    while (!alert_queue_.empty()) {
        AuralAlertQueueEntry entry = alert_queue_.top();
        alert_queue_.pop();
        if (entry.alert_id == alert_id) {
            removed_from_queue = true;
        } else {
            retained_entries.push(std::move(entry));
        }
    }
    alert_queue_.swap(retained_entries);
    
    // Remove from active alerts
    auto it = active_alerts_.find(alert_id);
    if (it != active_alerts_.end()) {
        if (it->second.is_playing && current_alert_id_ == alert_id) {
            stopCurrentAlert();
        }
        active_alerts_.erase(it);
        
        // Notify callbacks
        notifyCallbacks(alert_id, "cancelled");
        
        return StatusCode::OK;
    }
    
    return removed_from_queue ? StatusCode::OK : StatusCode::NOT_FOUND;
}

void AuralAlertSystem::preemptAlertForPriorityUnlocked(AuralAlertPriority incoming_priority) {
    const auto alert_id = current_alert_id_;
    auto alert_it = active_alerts_.find(alert_id);
    if (alert_it == active_alerts_.end() ||
        incoming_priority >= alert_it->second.config.priority ||
        (!alert_it->second.config.interruptible && !alert_it->second.delivery)) {
        return;
    }

    checkDeliveryDeadlinesUnlocked(std::chrono::steady_clock::now());
    alert_it = active_alerts_.find(alert_id);
    if (alert_it == active_alerts_.end()) return;

    if (alert_it->second.delivery && !alert_it->second.delivery_reported &&
        !alert_it->second.delivery_failed) {
        alert_it->second.delivery->retire();
        alert_it->second.delivery_failed = true;
        alert_it->second.latency_compliant = false;
        timing_metrics_["alert_timing_violations"] += 1.0;
        timing_metrics_["playback_failures"] += 1.0;
        unreported_delivery_timing_violation_ = true;
        notifyCallbacks(alert_id, "preempted");
    }

    if (stopCurrentAlert() != StatusCode::OK) {
        ++timing_metrics_["playback_failures"];
        unreported_delivery_timing_violation_ = true;
    }
    active_alerts_.erase(alert_it);
}

StatusCode AuralAlertSystem::muteAlert(const std::string& alert_id, bool mute) {
    std::lock_guard<std::mutex> lock(mutex_);
    
    auto it = active_alerts_.find(alert_id);
    if (it != active_alerts_.end()) {
        it->second.is_muted = mute;
        
        // If currently playing and being muted, stop it
        if (mute && it->second.is_playing && current_alert_id_ == alert_id) {
            stopCurrentAlert();
        }
        
        // Notify callbacks
        notifyCallbacks(alert_id, mute ? "muted" : "unmuted");
        
        return StatusCode::OK;
    }
    
    return StatusCode::NOT_FOUND;
}

StatusCode AuralAlertSystem::update(double dt) {
    std::lock_guard<std::mutex> lock(mutex_);

    static_cast<void>(dt);
    
    if (!initialized_ || !system_active_) {
        return StatusCode::ERROR_NOT_INITIALIZED;
    }
    
    auto now = std::chrono::steady_clock::now();
    StatusCode result = checkDeliveryDeadlinesUnlocked(now);
    if (unreported_delivery_timing_violation_) {
        result = StatusCode::ERROR_TIMING_VIOLATION;
    }
    
    // Check if current alert has finished playing
    if (!current_alert_id_.empty()) {
        auto alert_it = active_alerts_.find(current_alert_id_);
        if (alert_it != active_alerts_.end()) {
            auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(
                now - current_alert_start_time_).count();
            
            const bool duration_complete =
                alert_it->second.config.duration_ms > 0 &&
                elapsed >= alert_it->second.config.duration_ms;
            const bool hardware_complete = !isAuralAlertAudioPlaying();
            // An interruptible mode chime can outlast the entire budget of
            // the next request. Advance only after confirmed audible onset.
            const auto& current = alert_it->second;
            const bool next_mode_due = current.delivery_reported &&
                current.config.interruptible && !current.config.repeatable &&
                current.config.mode != AutopilotMode::NONE &&
                current.config.type != AuralAlertType::VOICE &&
                !alert_queue_.empty() && alert_queue_.top().delivery &&
                alert_queue_.top().priority <= current.config.priority &&
                alert_queue_.top().request_time <= now;

            if (duration_complete || hardware_complete || next_mode_due) {
                if (!hardware_complete) {
                    stopAuralAlertAudio();
                }

                // Alert finished playing
                alert_it->second.is_playing = false;
                current_alert_id_.clear();
                
                // Check if it should repeat
                if (alert_it->second.config.repeatable && 
                    alert_it->second.config.repeat_interval_ms > 0) {
                    // Re-queue for repeat
                    auto repeat_time = now + std::chrono::milliseconds(
                        alert_it->second.config.repeat_interval_ms);
                    
                    AuralAlertQueueEntry entry;
                    entry.alert_id = alert_it->first;
                    entry.mode = alert_it->second.config.mode;
                    entry.priority = alert_it->second.config.priority;
                    entry.request_time = repeat_time;
                    entry.sequence = next_queue_sequence_++;
                    entry.delivery = alert_it->second.delivery;
                    
                    alert_queue_.push(entry);
                }
            }
        }
    }
    
    // Process next alert if nothing is playing
    if (current_alert_id_.empty()) {
        const auto playback_status = processNextAlert();
        if (playback_status != StatusCode::OK) {
            result = playback_status;
        }
    }
    
    // Clean up completed non-repeating alerts
    std::vector<std::string> to_remove;
    for (const auto& pair : active_alerts_) {
        if (!pair.second.is_playing && 
            !pair.second.config.repeatable &&
            pair.second.play_count > 0 &&
            (!pair.second.delivery || pair.second.delivery_reported ||
             pair.second.delivery_failed)) {
            to_remove.push_back(pair.first);
        }
    }
    
    for (const auto& id : to_remove) {
        active_alerts_.erase(id);
    }
    
    return result;
}

StatusCode AuralAlertSystem::checkDeliveryDeadlines(TimePoint now) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!initialized_) {
        return StatusCode::ERROR_NOT_INITIALIZED;
    }
    const auto status = checkDeliveryDeadlinesUnlocked(now);
    if (unreported_delivery_timing_violation_) {
        unreported_delivery_timing_violation_ = false;
        return StatusCode::ERROR_TIMING_VIOLATION;
    }
    return status;
}

StatusCode AuralAlertSystem::checkDeliveryDeadlinesUnlocked(TimePoint now) {
    bool timing_violation = false;
    std::vector<std::string> timed_out_ids;

    for (auto& pair : active_alerts_) {
        ActiveAuralAlert& alert = pair.second;
        if (!alert.delivery || alert.delivery_reported || alert.delivery_failed) {
            continue;
        }

        if (alert.delivery->expired(now)) alert.delivery->retire();
        const auto output_time = alert.delivery->outputTime();
        if (output_time) {
            const auto transition_time = alert.delivery->transitionTime();
            const bool delivery_within_deadline =
                *output_time >= transition_time &&
                *output_time - transition_time <= AnnunciationDelivery::deadline;
            if (!delivery_within_deadline) {
                timed_out_ids.push_back(pair.first);
                timing_violation = true;
                continue;
            }

            alert.delivery_reported = true;
            alert.last_play_time = *output_time;
            alert.actual_latency = std::chrono::duration_cast<std::chrono::milliseconds>(
                *output_time - transition_time);
            alert.latency_compliant = checkLatencyCompliance(alert);
            updateTimingMetrics(alert);
            if (alert.config.mode != AutopilotMode::NONE && alert.play_count == 1) {
                timing_metrics_["mode_change_alerts"] += 1.0;
            }
            if (!alert.latency_compliant) {
                timing_metrics_["alert_timing_violations"] += 1.0;
                timing_violation = true;
                unreported_delivery_timing_violation_ = true;
            }
            notifyCallbacks(pair.first, "audible");
        } else if (alert.delivery->expired(now)) {
            timed_out_ids.push_back(pair.first);
            timing_violation = true;
        }
    }

    if (!timed_out_ids.empty()) {
        std::priority_queue<AuralAlertQueueEntry> retained_entries;
        while (!alert_queue_.empty()) {
            auto entry = alert_queue_.top();
            alert_queue_.pop();
            if (std::find(timed_out_ids.begin(), timed_out_ids.end(), entry.alert_id) ==
                timed_out_ids.end()) {
                retained_entries.push(std::move(entry));
            }
        }
        alert_queue_.swap(retained_entries);
    }

    for (const auto& alert_id : timed_out_ids) {
        auto alert_it = active_alerts_.find(alert_id);
        if (alert_it == active_alerts_.end()) {
            continue;
        }
        const auto transition_time = alert_it->second.delivery
            ? alert_it->second.delivery->transitionTime()
            : now;
        alert_it->second.actual_latency = transition_time <= now
            ? std::chrono::duration_cast<std::chrono::milliseconds>(now - transition_time)
            : std::chrono::milliseconds(0);
        alert_it->second.latency_compliant = false;
        alert_it->second.delivery_failed = true;
        timing_metrics_["playback_failures"] += 1.0;
        timing_metrics_["alert_timing_violations"] += 1.0;
        unreported_delivery_timing_violation_ = true;
        notifyCallbacks(alert_id, "timing_failed", now);
        if (current_alert_id_ != alert_id || !alert_it->second.is_playing) {
            active_alerts_.erase(alert_it);
        }
    }

    return timing_violation ? StatusCode::ERROR_TIMING_VIOLATION : StatusCode::OK;
}

AuralPlaybackStatus AuralAlertSystem::getPlaybackStatus() const {
    std::lock_guard<std::mutex> lock(mutex_);
    
    AuralPlaybackStatus status;
    status.system_active = system_active_;
    status.currently_playing = !current_alert_id_.empty();
    status.current_alert_id = current_alert_id_;
    status.queue_size = alert_queue_.size();
    status.master_volume = master_volume_;
    status.test_mode = test_mode_;
    
    return status;
}

std::map<std::string, ActiveAuralAlert> AuralAlertSystem::getActiveAlerts() const {
    std::lock_guard<std::mutex> lock(mutex_);
    auto snapshot = active_alerts_;
    // Diagnostic readers can observe output but cannot confirm it.
    for (auto& entry : snapshot) entry.second.delivery.reset();
    return snapshot;
}

StatusCode AuralAlertSystem::setMasterVolume(double volume) {
    std::lock_guard<std::mutex> lock(mutex_);
    
    master_volume_ = std::max(0.0, std::min(1.0, volume));
    
    return StatusCode::OK;
}

StatusCode AuralAlertSystem::performSystemTest(const std::string& test_type) {
    std::lock_guard<std::mutex> lock(mutex_);
    
    test_mode_ = true;
    
    if (test_type == "full" || test_type == "tone") {
        // Test tone generation
        AuralAlertConfig tone_config;
        tone_config.mode = AutopilotMode::NONE;
        tone_config.type = AuralAlertType::TONE;
        tone_config.priority = AuralAlertPriority::STATUS;
        tone_config.frequency_hz = 1000;
        tone_config.duration_ms = 500;
        tone_config.volume_level = 0.5;
        
        ActiveAuralAlert test_alert;
        test_alert.alert_id = "TEST_TONE";
        test_alert.config = tone_config;
        test_alert.activation_time = std::chrono::steady_clock::now();
        
        playAlert(test_alert);
    }
    
    if (test_type == "full" || test_type == "voice") {
        // Test voice synthesis
        synthesizeVoice("Aural alert system test", {{"rate", speech_rate_}});
    }
    
    if (test_type == "full" || test_type == "pattern") {
        // Test pattern playback
        playTonePattern(800, {200, 100, 200, 100, 200});
    }
    
    test_mode_ = false;
    
    return StatusCode::OK;
}

bool AuralAlertSystem::isTimingCompliant() const {
    const auto metrics = getTimingMetrics();
    return metrics.at("critical_latency_violations") == 0.0 &&
           metrics.at("playback_failures") == 0.0 &&
           metrics.at("alert_timing_violations") == 0.0 &&
           metrics.at("pending_delivery_receipts") == 0.0 &&
           metrics.at("alert_timing_violations") == 0.0;
}

std::map<std::string, double> AuralAlertSystem::getTimingMetrics() const {
    std::lock_guard<std::mutex> lock(mutex_);
    
    auto metrics = timing_metrics_;
    double pending_delivery_receipts = 0.0;
    for (const auto& pair : active_alerts_) {
        const auto& alert = pair.second;
        if (alert.delivery && !alert.delivery_reported && !alert.delivery_failed) {
            pending_delivery_receipts += 1.0;
        }
    }
    metrics["pending_delivery_receipts"] = pending_delivery_receipts;

    const double attempts = metrics.at("alerts_played") +
                            metrics.at("playback_failures") +
                            pending_delivery_receipts;
    if (attempts > 0.0) {
        const double on_time = std::max(
            0.0, metrics.at("alerts_played") -
                     metrics.at("confirmed_output_violations"));
        metrics["compliance_rate"] = 100.0 * on_time / attempts;
    }
    
    return metrics;
}

StatusCode AuralAlertSystem::configureVoiceSynthesis(const std::string& voice_type, 
                                                    double speech_rate) {
    std::lock_guard<std::mutex> lock(mutex_);
    
    voice_type_ = voice_type;
    speech_rate_ = std::max(0.5, std::min(2.0, speech_rate));
    
    return StatusCode::OK;
}

int AuralAlertSystem::registerAlertCallback(
    std::function<void(const std::string&, const std::string&)> callback) {
    
    std::lock_guard<std::mutex> lock(mutex_);
    
    int id = next_callback_id_++;
    callbacks_[id] = callback;
    
    return id;
}

int AuralAlertSystem::registerAlertCallback(
    std::function<void(const std::string&, const std::string&, TimePoint)> callback) {
    std::lock_guard<std::mutex> lock(mutex_);

    const int id = next_callback_id_++;
    timed_callbacks_[id] = std::move(callback);
    return id;
}

bool AuralAlertSystem::unregisterAlertCallback(int callback_id) {
    std::lock_guard<std::mutex> lock(mutex_);
    
    const bool removed_regular = callbacks_.erase(callback_id) != 0;
    const bool removed_timed = timed_callbacks_.erase(callback_id) != 0;
    return removed_regular || removed_timed;
}

std::optional<AuralAlertConfig> AuralAlertSystem::getModeAlertConfig(AutopilotMode mode) const {
    std::lock_guard<std::mutex> lock(mutex_);
    
    auto it = mode_alert_configs_.find(mode);
    if (it != mode_alert_configs_.end()) {
        return it->second;
    }
    
    return std::nullopt;
}

void AuralAlertSystem::reset() {
    std::lock_guard<std::mutex> lock(mutex_);

    checkDeliveryDeadlinesUnlocked(std::chrono::steady_clock::now());
    for (auto& pair : active_alerts_) {
        auto& alert = pair.second;
        if (alert.delivery && !alert.delivery_reported && !alert.delivery_failed) {
            alert.delivery_failed = true;
            alert.latency_compliant = false;
            timing_metrics_["playback_failures"] += 1.0;
            timing_metrics_["alert_timing_violations"] += 1.0;
            unreported_delivery_timing_violation_ = true;
            notifyCallbacks(pair.first, "retired");
        }
    }
    
    // Stop current alert
    if (!current_alert_id_.empty()) {
        stopCurrentAlert();
    }
    
    // Clear all alerts
    active_alerts_.clear();
    
    // Clear queue
    while (!alert_queue_.empty()) {
        alert_queue_.pop();
    }
    
    // Reset state
    current_alert_id_.clear();
    test_mode_ = false;
}

void AuralAlertSystem::initializeDefaultAlerts() {
    // Note: No lock here as this is called from initialize() which already holds the lock
    
    // Altitude Hold
    AuralAlertConfig alt_hold_config;
    alt_hold_config.mode = AutopilotMode::ALTITUDE_HOLD;
    alt_hold_config.type = AuralAlertType::CHIME;
    alt_hold_config.priority = AuralAlertPriority::STATUS;
    alt_hold_config.voice_message = "Altitude hold engaged";
    alt_hold_config.frequency_hz = 800;
    alt_hold_config.duration_ms = 300;
    alt_hold_config.pattern_count = 2;
    alt_hold_config.pattern_interval_ms = 100;
    alt_hold_config.volume_level = 0.7;
    alt_hold_config.interruptible = true;
    alt_hold_config.repeatable = false;
    alt_hold_config.max_latency = std::chrono::milliseconds(500);
    registerModeAlertUnlocked(alt_hold_config);
    
    // Heading Hold
    AuralAlertConfig hdg_hold_config;
    hdg_hold_config.mode = AutopilotMode::HEADING_HOLD;
    hdg_hold_config.type = AuralAlertType::CHIME;
    hdg_hold_config.priority = AuralAlertPriority::STATUS;
    hdg_hold_config.voice_message = "Heading hold engaged";
    hdg_hold_config.frequency_hz = 900;
    hdg_hold_config.duration_ms = 300;
    hdg_hold_config.pattern_count = 2;
    hdg_hold_config.pattern_interval_ms = 100;
    hdg_hold_config.volume_level = 0.7;
    hdg_hold_config.interruptible = true;
    hdg_hold_config.repeatable = false;
    hdg_hold_config.max_latency = std::chrono::milliseconds(500);
    registerModeAlertUnlocked(hdg_hold_config);
    
    // Approach Mode
    AuralAlertConfig approach_config;
    approach_config.mode = AutopilotMode::APPROACH;
    approach_config.type = AuralAlertType::VOICE;
    approach_config.priority = AuralAlertPriority::CAUTION;
    approach_config.voice_message = "Approach mode active";
    approach_config.frequency_hz = 0;
    approach_config.duration_ms = 2000;
    approach_config.pattern_count = 1;
    approach_config.pattern_interval_ms = 0;
    approach_config.volume_level = 1.0;
    approach_config.interruptible = true;
    approach_config.repeatable = false;
    approach_config.max_latency = std::chrono::milliseconds(300);
    registerModeAlertUnlocked(approach_config);
    
    // Go-Around Mode (Critical)
    AuralAlertConfig go_around_config;
    go_around_config.mode = AutopilotMode::GO_AROUND;
    go_around_config.type = AuralAlertType::VOICE;
    go_around_config.priority = AuralAlertPriority::CRITICAL;
    go_around_config.voice_message = "GO AROUND! TOGA POWER!";
    go_around_config.frequency_hz = 0;
    go_around_config.duration_ms = 2500;
    go_around_config.pattern_count = 1;
    go_around_config.pattern_interval_ms = 0;
    go_around_config.volume_level = 1.0;
    go_around_config.interruptible = false;
    go_around_config.repeatable = true;
    go_around_config.repeat_interval_ms = 3000;
    go_around_config.max_latency = std::chrono::milliseconds(100); // DO-178C critical: 100ms
    registerModeAlertUnlocked(go_around_config);
    
    // Climb Mode
    AuralAlertConfig climb_config;
    climb_config.mode = AutopilotMode::CLIMB;
    climb_config.type = AuralAlertType::PATTERN;
    climb_config.priority = AuralAlertPriority::STATUS;
    climb_config.voice_message = "Climb mode";
    climb_config.frequency_hz = 1000;
    climb_config.duration_ms = 600;
    climb_config.pattern_count = 3;
    climb_config.pattern_interval_ms = 100;
    climb_config.volume_level = 0.6;
    climb_config.interruptible = true;
    climb_config.repeatable = false;
    climb_config.max_latency = std::chrono::milliseconds(500);
    registerModeAlertUnlocked(climb_config);
    
    // Descent Mode
    AuralAlertConfig descent_config;
    descent_config.mode = AutopilotMode::DESCENT;
    descent_config.type = AuralAlertType::PATTERN;
    descent_config.priority = AuralAlertPriority::STATUS;
    descent_config.voice_message = "Descent mode";
    descent_config.frequency_hz = 600;
    descent_config.duration_ms = 600;
    descent_config.pattern_count = 3;
    descent_config.pattern_interval_ms = 100;
    descent_config.volume_level = 0.6;
    descent_config.interruptible = true;
    descent_config.repeatable = false;
    descent_config.max_latency = std::chrono::milliseconds(500);
    registerModeAlertUnlocked(descent_config);
}

StatusCode AuralAlertSystem::processNextAlert() {
    // Note: No lock here as this is called from update() which already holds the lock
    
    if (alert_queue_.empty()) {
        return StatusCode::OK;
    }

    const auto now = std::chrono::steady_clock::now();
    if (alert_queue_.top().request_time > now) {
        return StatusCode::OK;
    }
    
    // Get highest priority alert
    AuralAlertQueueEntry entry = alert_queue_.top();
    alert_queue_.pop();
    
    // Check if alert is still active
    auto alert_it = active_alerts_.find(entry.alert_id);
    if (alert_it == active_alerts_.end()) {
        return StatusCode::OK;
    }
    
    ActiveAuralAlert& alert = alert_it->second;
    
    // Check if muted
    if (alert.is_muted) {
        return StatusCode::OK;
    }
    
    // Play the alert
    current_alert_id_ = entry.alert_id;
    current_alert_start_time_ = std::chrono::steady_clock::now();
    alert.is_playing = true;
    alert.play_count++;
    const StatusCode playback_status = playAlert(alert);
    if (playback_status != StatusCode::OK) {
        if (alert.delivery) alert.delivery->retire();
        timing_metrics_["playback_failures"] += 1.0;
        notifyCallbacks(entry.alert_id, "failed");
        active_alerts_.erase(alert_it);
        return playback_status;
    }
    if (!alert.delivery) {
        alert.last_play_time = std::chrono::steady_clock::now();
        alert.actual_latency = std::chrono::duration_cast<std::chrono::milliseconds>(
            alert.last_play_time - entry.request_time);
        alert.latency_compliant = checkLatencyCompliance(alert);
        updateTimingMetrics(alert);
        if (alert.config.mode != AutopilotMode::NONE && alert.play_count == 1) {
            timing_metrics_["mode_change_alerts"] += 1.0;
        }
        if (!alert.latency_compliant) {
            timing_metrics_["alert_timing_violations"] += 1.0;
        }
    }
    
    // Notify callbacks
    notifyCallbacks(entry.alert_id, "playing");
    
    return StatusCode::OK;
}

StatusCode AuralAlertSystem::playAlert(ActiveAuralAlert& alert) {
    // Note: No lock here as this is called from methods that already hold the lock

    const StatusCode result = playAuralAlertWithHardware(
        alert.config,
        alert.config.priority,
        master_volume_,
        voice_type_,
        speech_rate_,
        alert.delivery);
    if (result != StatusCode::OK) {
        alert.is_playing = false;
        current_alert_id_.clear();
    }
    return result;
}

StatusCode AuralAlertSystem::stopCurrentAlert() {
    // Note: No lock here as this is called from methods that already hold the lock
    
    if (current_alert_id_.empty()) {
        return StatusCode::OK;
    }
    
    stopAuralAlertAudio();
    
    // Notify callbacks
    notifyCallbacks(current_alert_id_, "stopped");
    
    current_alert_id_.clear();
    
    return StatusCode::OK;
}

StatusCode AuralAlertSystem::synthesizeVoice(const std::string& message, 
                                            const std::map<std::string, double>& voice_params) {
    // Note: No lock here as this is called from methods that already hold the lock

    AuralAlertConfig config;
    config.mode = AutopilotMode::NONE;
    config.type = AuralAlertType::VOICE;
    config.priority = AuralAlertPriority::STATUS;
    config.voice_message = message;
    config.volume_level = master_volume_;
    config.max_latency = std::chrono::milliseconds(500);
    const auto rate_it = voice_params.find("rate");
    const double rate = rate_it == voice_params.end() ? speech_rate_ : rate_it->second;
    return playAuralAlertWithHardware(
        config,
        config.priority,
        master_volume_,
        voice_type_,
        rate);
}

StatusCode AuralAlertSystem::playTonePattern(int frequency, 
                                            const std::vector<int>& pattern) {
    // Note: No lock here as this is called from methods that already hold the lock

    AuralAlertConfig config;
    config.mode = AutopilotMode::NONE;
    config.type = AuralAlertType::PATTERN;
    config.priority = AuralAlertPriority::STATUS;
    config.frequency_hz = frequency;
    config.duration_ms = pattern.empty() ? 0 : pattern.front();
    config.pattern_count = static_cast<int>((pattern.size() + 1) / 2);
    config.pattern_interval_ms = pattern.size() > 1 ? pattern[1] : 0;
    config.volume_level = master_volume_;
    config.max_latency = std::chrono::milliseconds(500);
    return playAuralAlertWithHardware(
        config,
        config.priority,
        master_volume_,
        voice_type_,
        speech_rate_);
}

bool AuralAlertSystem::checkLatencyCompliance(ActiveAuralAlert& alert) {
    // Note: No lock here as this is called from methods that already hold the lock
    
    bool compliant = alert.actual_latency <= alert.config.max_latency;
    
    if (!compliant) {
        std::cerr << "[LATENCY VIOLATION] Alert " << alert.alert_id 
                 << " exceeded max latency: " << alert.actual_latency.count() 
                 << "ms > " << alert.config.max_latency.count() << "ms" << std::endl;
        
        // Update violation metrics
        if (alert.config.priority == AuralAlertPriority::CRITICAL) {
            timing_metrics_["critical_latency_violations"] += 1.0;
        } else if (alert.config.priority == AuralAlertPriority::WARNING) {
            timing_metrics_["warning_latency_violations"] += 1.0;
        }
    }
    
    return compliant;
}

std::string AuralAlertSystem::generateAlertId(AutopilotMode mode, 
                                             const std::chrono::steady_clock::time_point& timestamp) const {
    // Note: No lock here as this is called from methods that already hold the lock
    
    const auto ticks = timestamp.time_since_epoch().count();
    
    std::ostringstream id;
    id << "ALERT_MODE_" << static_cast<int>(mode) << "_" << ticks;
    
    return id.str();
}

void AuralAlertSystem::notifyCallbacks(const std::string& alert_id,
                                      const std::string& event,
                                      TimePoint event_time) {
    // Note: No lock here as this is called from methods that already hold the lock
    
    for (const auto& pair : callbacks_) {
        try {
            pair.second(alert_id, event);
        } catch (const std::exception& e) {
            std::cerr << "[CALLBACK ERROR] " << e.what() << std::endl;
        }
    }
    for (const auto& pair : timed_callbacks_) {
        try {
            pair.second(alert_id, event, event_time);
        } catch (const std::exception& e) {
            std::cerr << "[CALLBACK ERROR] " << e.what() << std::endl;
        }
    }
}

void AuralAlertSystem::updateTimingMetrics(const ActiveAuralAlert& alert) {
    // Note: No lock here as this is called from methods that already hold the lock
    
    double latency_ms = alert.actual_latency.count();
    if (alert.delivery && !alert.latency_compliant) {
        timing_metrics_["confirmed_output_violations"] += 1.0;
    }
    
    // Update max latency
    timing_metrics_["max_latency_ms"] = std::max(timing_metrics_["max_latency_ms"], latency_ms);
    
    // Update average latency
    const double total = ++timing_metrics_["alerts_played"];
    double current_avg = timing_metrics_["average_latency_ms"];
    timing_metrics_["average_latency_ms"] = ((current_avg * (total - 1)) + latency_ms) / total;
}

std::shared_ptr<AuralAlertSystem> createAuralAlertSystem() {
    return std::make_shared<AuralAlertSystem>();
}

} // namespace ap
