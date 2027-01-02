#ifndef AURAL_ALERT_SYSTEM_H
#define AURAL_ALERT_SYSTEM_H

#include "ap_types.h"
#include "annunciation_delivery.h"
#include "warning_system.h"
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <mutex>
#include <queue>
#include <map>
#include <functional>
#include <string>

namespace ap {

/**
 * @brief Aural alert types for autopilot modes
 */
enum class AuralAlertType {
    TONE,           // Simple tone/beep
    CHIME,          // Musical chime
    VOICE,          // Synthetic voice announcement
    CONTINUOUS,     // Continuous warning tone
    PATTERN         // Patterned beeps/tones
};

/**
 * @brief Aural alert priority (matches DO-178C requirements)
 */
enum class AuralAlertPriority {
    CRITICAL = 0,   // Immediate action required (e.g., go-around)
    WARNING = 1,    // Hazardous condition
    CAUTION = 2,    // Abnormal condition requiring attention
    ADVISORY = 3,   // Information requiring awareness
    STATUS = 4      // Routine status information
};

/**
 * @brief Aural alert configuration for autopilot modes
 */
struct AuralAlertConfig {
    AutopilotMode mode;
    AuralAlertType type;
    AuralAlertPriority priority;
    std::string voice_message;      // For voice alerts
    int frequency_hz;               // For tone alerts
    int duration_ms;                // Alert duration
    int pattern_count;              // Number of beeps/tones in pattern
    int pattern_interval_ms;        // Interval between pattern elements
    double volume_level;            // 0.0 to 1.0
    bool interruptible;             // Can be interrupted by higher priority
    bool repeatable;                // Can repeat if condition persists
    int repeat_interval_ms;         // Interval between repeats
    std::chrono::milliseconds max_latency; // Maximum latency for DO-178C
};

/**
 * @brief Active aural alert instance
 */
struct ActiveAuralAlert {
    std::string alert_id;
    AuralAlertConfig config;
    std::chrono::steady_clock::time_point activation_time;
    std::chrono::steady_clock::time_point last_play_time;
    int play_count;
    bool is_playing;
    bool is_muted;
    std::chrono::milliseconds actual_latency;
    bool latency_compliant = false;
    std::shared_ptr<AnnunciationDelivery> delivery;
    bool delivery_reported = false;
    bool delivery_failed = false;
};

/**
 * @brief Aural alert queue entry
 */
struct AuralAlertQueueEntry {
    std::string alert_id;
    AutopilotMode mode;
    AuralAlertPriority priority;
    std::chrono::steady_clock::time_point request_time;
    std::map<std::string, std::string> context;
    uint64_t sequence = 0;
    std::shared_ptr<AnnunciationDelivery> delivery;
    
    // Priority queue comparison
    bool operator<(const AuralAlertQueueEntry& other) const {
        if (priority != other.priority) {
            return priority > other.priority;
        }
        return sequence > other.sequence;
    }
};

/**
 * @brief Aural alert playback status
 */
struct AuralPlaybackStatus {
    bool system_active;
    bool currently_playing;
    std::string current_alert_id;
    int queue_size;
    double master_volume;
    bool test_mode;
};

/**
 * @brief Aural Alert System for Autopilot Modes
 * 
 * Provides aural (audio) alerts for autopilot mode changes and warnings.
 * Integrates with the warning system and ensures DO-178C timing compliance.
 * 
 * Key features:
 * - Priority-based alert queuing
 * - Latency monitoring for DO-178C compliance
 * - Voice synthesis for mode announcements
 * - Pattern-based alerts for different conditions
 * - Integration with master warning system
 * 
 * DAL: B (hazardous failure condition)
 */
class AuralAlertSystem {
public:
    /**
     * @brief Constructor
     */
    AuralAlertSystem();
    
    ~AuralAlertSystem();
    
    /**
     * @brief Initialize the aural alert system
     * @param warning_system Pointer to warning system for integration
     * @return Status code indicating success or failure
     */
    StatusCode initialize(std::shared_ptr<WarningSystem> warning_system);

    StatusCode setWarningSystem(std::shared_ptr<WarningSystem> warning_system);
    
    /**
     * @brief Register aural alert configuration for autopilot mode
     * @param config Alert configuration
     * @return Status code indicating success or failure
     */
    StatusCode registerModeAlert(const AuralAlertConfig& config);
    
    /**
     * @brief Trigger aural alert for mode change
     * @param mode Autopilot mode that triggered the alert
     * @param context Additional context for the alert
     * @return Status code indicating success or failure
     */
    StatusCode triggerModeAlert(AutopilotMode mode,
                               const std::map<std::string, std::string>& context = {});
    StatusCode triggerModeAlert(AutopilotMode mode,
                               const std::map<std::string, std::string>& context,
                               const std::string& request_id);
    StatusCode triggerModeAlert(AutopilotMode mode,
                               const std::map<std::string, std::string>& context,
                               const std::string& request_id,
                               std::shared_ptr<AnnunciationDelivery> delivery);
    
    /**
     * @brief Trigger custom aural alert
     * @param alert_id Unique alert identifier
     * @param priority Alert priority
     * @param message Voice message or description
     * @return Status code indicating success or failure
     */
    StatusCode triggerCustomAlert(const std::string& alert_id,
                                 AuralAlertPriority priority,
                                 const std::string& message,
                                 std::shared_ptr<AnnunciationDelivery> delivery = {});
    
    /**
     * @brief Cancel active or queued alert
     * @param alert_id Alert to cancel
     * @return Status code indicating success or failure
     */
    StatusCode cancelAlert(const std::string& alert_id);

    /**
     * @brief Checks delivered output receipts without starting queued playback.
     */
    StatusCode checkDeliveryDeadlines(TimePoint now);
    
    /**
     * @brief Mute/unmute specific alert
     * @param alert_id Alert to mute/unmute
     * @param mute True to mute, false to unmute
     * @return Status code indicating success or failure
     */
    StatusCode muteAlert(const std::string& alert_id, bool mute);
    
    /**
     * @brief Process alert queue and play alerts
     * @param dt Time step in seconds
     * @return Status code indicating success or failure
     */
    StatusCode update(double dt);
    
    /**
     * @brief Get current playback status
     * @return Current playback status
     */
    AuralPlaybackStatus getPlaybackStatus() const;
    
    /**
     * @brief Get active alerts
     * @return Map of active alerts by ID
     */
    std::map<std::string, ActiveAuralAlert> getActiveAlerts() const;
    
    /**
     * @brief Set master volume
     * @param volume Volume level (0.0 to 1.0)
     * @return Status code indicating success or failure
     */
    StatusCode setMasterVolume(double volume);
    
    /**
     * @brief Test aural alert system
     * @param test_type Type of test to perform
     * @return Status code indicating success or failure
     */
    StatusCode performSystemTest(const std::string& test_type = "full");
    
    /**
     * @brief Check if system meets DO-178C timing requirements
     * @return True if all timing requirements are met
     */
    bool isTimingCompliant() const;
    
    /**
     * @brief Get timing metrics for certification
     * @return Map of timing metrics
     */
    std::map<std::string, double> getTimingMetrics() const;
    
    /**
     * @brief Configure voice synthesis parameters
     * @param voice_type Voice type (male/female/robotic)
     * @param speech_rate Speech rate multiplier
     * @return Status code indicating success or failure
     */
    StatusCode configureVoiceSynthesis(const std::string& voice_type, double speech_rate);
    
    /**
     * @brief Register callback for alert events
     * @param callback Function to call on alert events
     * @return Callback ID for later removal
     */
    int registerAlertCallback(std::function<void(const std::string&, const std::string&)> callback);
    int registerAlertCallback(
        std::function<void(const std::string&, const std::string&, TimePoint)> callback);
    
    /**
     * @brief Unregister alert callback
     * @param callback_id ID returned from registerAlertCallback
     * @return True if callback was removed
     */
    bool unregisterAlertCallback(int callback_id);
    
    /**
     * @brief Get alert configuration for mode
     * @param mode Autopilot mode
     * @return Alert configuration if registered
     */
    std::optional<AuralAlertConfig> getModeAlertConfig(AutopilotMode mode) const;
    
    /**
     * @brief Clear all alerts and reset system
     */
    void reset();

private:
    static constexpr std::size_t MAX_PENDING_DELIVERY_RECEIPTS_PER_PRIORITY = 256;

    StatusCode registerModeAlertUnlocked(const AuralAlertConfig& config);

    /**
     * @brief Initialize default mode alert configurations
     */
    void initializeDefaultAlerts();
    
    /**
     * @brief Process next alert in queue
     * @return Processing status for the next alert
     */
    StatusCode processNextAlert();
    StatusCode checkDeliveryDeadlinesUnlocked(TimePoint now);
    void preemptAlertForPriorityUnlocked(AuralAlertPriority incoming_priority);
    
    /**
     * @brief Play aural alert
     * @param alert Alert to play
     * @return Status code indicating success or failure
     */
    StatusCode playAlert(ActiveAuralAlert& alert);
    
    /**
     * @brief Stop currently playing alert
     * @return Status code indicating success or failure
     */
    StatusCode stopCurrentAlert();
    
    /**
     * @brief Synthesize voice message
     * @param message Message to synthesize
     * @param voice_params Voice parameters
     * @return Status code indicating success or failure
     */
    StatusCode synthesizeVoice(const std::string& message, 
                              const std::map<std::string, double>& voice_params);
    
    /**
     * @brief Play tone pattern
     * @param frequency Tone frequency in Hz
     * @param pattern Pattern specification
     * @return Status code indicating success or failure
     */
    StatusCode playTonePattern(int frequency, 
                              const std::vector<int>& pattern);
    
    /**
     * @brief Check and update latency compliance
     * @param alert Alert to check
     * @return True if latency is compliant
     */
    bool checkLatencyCompliance(ActiveAuralAlert& alert);
    
    /**
     * @brief Generate unique alert ID
     * @param mode Autopilot mode
     * @param timestamp Timestamp
     * @return Unique alert ID
     */
    std::string generateAlertId(AutopilotMode mode, 
                               const std::chrono::steady_clock::time_point& timestamp) const;
    
    /**
     * @brief Notify callbacks of alert event
     * @param alert_id Alert ID
     * @param event Event description
     */
    void notifyCallbacks(const std::string& alert_id,
                         const std::string& event,
                         TimePoint event_time = std::chrono::steady_clock::now());
    
    /**
     * @brief Update timing metrics
     * @param alert Alert that was processed
     */
    void updateTimingMetrics(const ActiveAuralAlert& alert);
    
    // Alert configurations
    std::map<AutopilotMode, AuralAlertConfig> mode_alert_configs_;
    
    // Active alerts
    std::map<std::string, ActiveAuralAlert> active_alerts_;
    
    // Alert queue (priority queue)
    std::priority_queue<AuralAlertQueueEntry> alert_queue_;
    
    // Currently playing alert
    std::string current_alert_id_;
    std::chrono::steady_clock::time_point current_alert_start_time_;
    
    // System state
    bool initialized_;
    bool audio_initialized_{false};
    bool system_active_;
    double master_volume_;
    bool test_mode_;
    
    // Voice synthesis parameters
    std::string voice_type_;
    double speech_rate_;
    
    // Warning system integration
    std::shared_ptr<WarningSystem> warning_system_;
    int warning_callback_id_{-1};

    void registerWarningSystemCallback();
    void unregisterWarningSystemCallback();
    
    // Timing metrics for DO-178C
    mutable std::map<std::string, double> timing_metrics_;
    
    // Callbacks
    std::map<int, std::function<void(const std::string&, const std::string&)>> callbacks_;
    std::map<int, std::function<void(const std::string&, const std::string&, TimePoint)>>
        timed_callbacks_;
    int next_callback_id_;
    uint64_t next_queue_sequence_{0};
    bool unreported_delivery_timing_violation_{false};
    
    // Thread safety
    mutable std::mutex mutex_;
};

/**
 * @brief Factory function to create aural alert system
 * @return Shared pointer to aural alert system
 */
std::shared_ptr<AuralAlertSystem> createAuralAlertSystem();

} // namespace ap

#endif // AURAL_ALERT_SYSTEM_H
