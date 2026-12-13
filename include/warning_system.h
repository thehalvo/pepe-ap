#ifndef WARNING_SYSTEM_H
#define WARNING_SYSTEM_H

#include "ap_types.h"
#include "error_management.h"
#include <atomic>
#include <chrono>
#include <memory>
#include <string>
#include <unordered_map>
#include <vector>
#include <mutex>
#include <condition_variable>
#include <functional>

namespace ap {

class VisualizationManager;

/**
 * @brief Warning priority levels
 */
enum class WarningPriority {
    LOW,        // Low priority, informational
    MEDIUM,     // Medium priority, requires attention
    HIGH,       // High priority, requires immediate attention
    EMERGENCY   // Emergency, requires immediate action
};

/**
 * @brief Warning type
 */
enum class WarningType {
    VISUAL,     // Visual warning (display, light)
    AURAL,      // Aural warning (tone, voice)
    TACTILE,    // Tactile warning (stick shaker, etc.)
    COMBINED    // Combination of warning types
};

/**
 * @brief Warning state
 */
enum class WarningState {
    INACTIVE,   // Warning is not active
    ACTIVE,     // Warning is active
    SILENCED,   // Warning has been acknowledged/silenced
    FAILED      // Warning system has failed
};

/**
 * @brief Warning coordination type for DO-178C compliance
 */
enum class WarningCoordination {
    INDEPENDENT,    // Warning operates independently
    COORDINATED,    // Warning coordinates with other systems
    MASTER,         // Warning takes precedence over others
    SLAVE          // Warning defers to master warnings
};

/**
 * @brief Warning configuration
 */
struct WarningConfig {
    std::string id;                // Unique warning identifier
    std::string message;           // Warning message text
    WarningPriority priority;      // Warning priority
    WarningType type;              // Warning type
    bool repeatable = false;       // Whether the warning can repeat after silencing
    bool auto_reset = false;       // Whether the warning automatically resets
    std::chrono::milliseconds duration{0}; // Duration of the warning (0 = persistent)
    std::chrono::milliseconds repeat_interval{0}; // Repeat interval (0 = no repeat)
    std::chrono::milliseconds display_delay{0}; // Maximum display delay (DO-178C: ≤500ms)
    std::chrono::milliseconds aural_delay{0};   // Maximum aural delay (DO-178C: ≤200ms for critical)
    double visual_intensity = 1.0; // Visual intensity (0.0 to 1.0)
    double aural_intensity = 1.0;  // Aural intensity (0.0 to 1.0)
    std::string visual_color;      // Visual color (e.g., "red", "amber", "green")
    int aural_frequency_hz = 0;    // Aural frequency in Hz (0 = voice/custom)
    std::string aural_file;        // Aural file path (if applicable)
    Subsystem source;              // Source subsystem
    WarningCoordination coordination = WarningCoordination::INDEPENDENT; // Coordination behavior
    std::vector<std::string> conflicts_with; // IDs of conflicting warnings
    std::vector<std::string> coordinates_with; // IDs of coordinated warnings
    bool dal_b_required = false;   // Whether this warning requires DAL B compliance
};

/**
 * @brief Warning timing metrics for DO-178C compliance
 */
struct WarningTimingMetrics {
    TimePoint requested_time;      // When warning was requested
    TimePoint visual_display_time; // When visual was displayed
    TimePoint aural_play_time;     // When aural was played
    std::chrono::milliseconds visual_latency{0}; // Visual display latency
    std::chrono::milliseconds aural_latency{0};  // Aural play latency
    bool timing_compliant = true;  // Whether timing requirements are met
    TimePoint aural_requested_time{}; // Due time of the current aural announcement
};

/**
 * @brief Active warning instance
 */
struct ActiveWarning {
    WarningConfig config;          // Warning configuration
    WarningState state;            // Current state
    TimePoint activation_time;     // Time the warning was activated
    TimePoint last_repeat_time;    // Time the warning was last repeated
    int repeat_count;              // Number of times the warning has repeated
    WarningTimingMetrics timing;   // Timing metrics for DO-178C compliance
    std::vector<std::string> coordinated_warnings; // Currently coordinated warnings
    bool suppressed_by_master = false; // Whether suppressed by master warning
};

/**
 * @brief Warning callback function signature
 */
using WarningCallback = std::function<void(const ActiveWarning&)>;

/**
 * @brief Warning system interface
 * 
 * Defines the interface for the warning system, which manages visual and aural
 * warnings for the autopilot system.
 * 
 * DAL: B (hazardous failure condition)
 */
class WarningSystem {
public:
    virtual ~WarningSystem() = default;
    
    /**
     * @brief Initialize the warning system
     * @return Status code indicating success or failure
     */
    virtual StatusCode initialize() = 0;
    
    /**
     * @brief Register a warning configuration
     * @param config Warning configuration
     * @return Status code indicating success or failure
     */
    virtual StatusCode registerWarning(const WarningConfig& config) = 0;
    
    /**
     * @brief Activate a warning
     * @param warning_id Warning identifier
     * @param context Optional context information for the warning
     * @return Status code indicating success or failure
     */
    virtual StatusCode activateWarning(const std::string& warning_id, 
                                    const std::unordered_map<std::string, std::string>& context = {}) = 0;
    
    /**
     * @brief Deactivate a warning
     * @param warning_id Warning identifier
     * @return Status code indicating success or failure
     */
    virtual StatusCode deactivateWarning(const std::string& warning_id) = 0;
    
    /**
     * @brief Silence a warning
     * @param warning_id Warning identifier
     * @return Status code indicating success or failure
     */
    virtual StatusCode silenceWarning(const std::string& warning_id) = 0;
    
    /**
     * @brief Check if a warning is active
     * @param warning_id Warning identifier
     * @return true if the warning is active, false otherwise
     */
    virtual bool isWarningActive(const std::string& warning_id) const = 0;
    
    /**
     * @brief Get all active warnings
     * @return Vector of active warnings
     */
    virtual std::vector<ActiveWarning> getActiveWarnings() const = 0;
    
    /**
     * @brief Update the warning system
     * @param dt Time step in seconds
     * @return Status code indicating success or failure
     */
    virtual StatusCode update(double dt) = 0;
    
    /**
     * @brief Register a callback to be notified when warnings change state
     * @param callback Function to call when a warning changes state
     * @param min_priority Minimum priority level that will trigger the callback
     * @return Unique ID for the registered callback
     */
    virtual int registerWarningCallback(WarningCallback callback, 
                                     WarningPriority min_priority = WarningPriority::MEDIUM) = 0;
    
    /**
     * @brief Unregister a previously registered callback
     * @param callback_id ID returned from registerWarningCallback
     * @return true if the callback was found and removed, false otherwise
     */
    virtual bool unregisterWarningCallback(int callback_id) = 0;
    
    /**
     * @brief Self-test the warning system
     * @return Status code indicating success or failure
     */
    virtual StatusCode selfTest() = 0;
    
    /**
     * @brief Get timing compliance status for DO-178C
     * @return true if all timing requirements are met, false otherwise
     */
    virtual bool isTimingCompliant() const = 0;
    
    /**
     * @brief Get detailed timing metrics for all active warnings
     * @return Vector of timing metrics
     */
    virtual std::vector<WarningTimingMetrics> getTimingMetrics() const = 0;
    
    /**
     * @brief Force coordination update between warning systems
     * @return Status code indicating success or failure
     */
    virtual StatusCode updateCoordination() = 0;
    
    /**
     * @brief Register for coordination with another warning system
     * @param system_id Identifier of the coordinating system
     * @param callback Function to call for coordination events
     * @return Status code indicating success or failure
     */
    virtual StatusCode registerCoordinationSystem(const std::string& system_id,
                                                 std::function<void(const std::string&, bool)> callback) = 0;
};

/**
 * @brief Standard warning system implementation
 * 
 * Implements the warning system interface with support for visual and aural warnings.
 * 
 * DAL: B (hazardous failure condition)
 */
class StandardWarningSystem : public WarningSystem {
public:
    StandardWarningSystem();
    ~StandardWarningSystem() override;
    
    /**
     * @brief Initialize the warning system
     * @return Status code indicating success or failure
     */
    StatusCode initialize() override;
    
    /**
     * @brief Register a warning configuration
     * @param config Warning configuration
     * @return Status code indicating success or failure
     */
    StatusCode registerWarning(const WarningConfig& config) override;
    
    /**
     * @brief Activate a warning
     * @param warning_id Warning identifier
     * @param context Optional context information for the warning
     * @return Status code indicating success or failure
     */
    StatusCode activateWarning(const std::string& warning_id, 
                            const std::unordered_map<std::string, std::string>& context = {}) override;
    
    /**
     * @brief Deactivate a warning
     * @param warning_id Warning identifier
     * @return Status code indicating success or failure
     */
    StatusCode deactivateWarning(const std::string& warning_id) override;
    
    /**
     * @brief Silence a warning
     * @param warning_id Warning identifier
     * @return Status code indicating success or failure
     */
    StatusCode silenceWarning(const std::string& warning_id) override;
    
    /**
     * @brief Check if a warning is active
     * @param warning_id Warning identifier
     * @return true if the warning is active, false otherwise
     */
    bool isWarningActive(const std::string& warning_id) const override;
    
    /**
     * @brief Get all active warnings
     * @return Vector of active warnings
     */
    std::vector<ActiveWarning> getActiveWarnings() const override;
    
    /**
     * @brief Update the warning system
     * @param dt Time step in seconds
     * @return Status code indicating success or failure
     */
    StatusCode update(double dt) override;
    
    /**
     * @brief Register a callback to be notified when warnings change state
     * @param callback Function to call when a warning changes state
     * @param min_priority Minimum priority level that will trigger the callback
     * @return Unique ID for the registered callback
     */
    int registerWarningCallback(WarningCallback callback, 
                             WarningPriority min_priority = WarningPriority::MEDIUM) override;
    
    /**
     * @brief Unregister a previously registered callback
     * @param callback_id ID returned from registerWarningCallback
     * @return true if the callback was found and removed, false otherwise
     */
    bool unregisterWarningCallback(int callback_id) override;
    
    /**
     * @brief Self-test the warning system
     * @return Status code indicating success or failure
     */
    StatusCode selfTest() override;
    
    /**
     * @brief Get timing compliance status for DO-178C
     * @return true if all timing requirements are met, false otherwise
     */
    bool isTimingCompliant() const override;
    
    /**
     * @brief Get detailed timing metrics for all active warnings
     * @return Vector of timing metrics
     */
    std::vector<WarningTimingMetrics> getTimingMetrics() const override;
    
    /**
     * @brief Force coordination update between warning systems
     * @return Status code indicating success or failure
     */
    StatusCode updateCoordination() override;
    
    /**
     * @brief Register for coordination with another warning system
     * @param system_id Identifier of the coordinating system
     * @param callback Function to call for coordination events
     * @return Status code indicating success or failure
     */
    StatusCode registerCoordinationSystem(const std::string& system_id,
                                        std::function<void(const std::string&, bool)> callback) override;
    
    /**
     * @brief Set the visualization manager for visual warnings
     * @param viz_manager Pointer to the visualization manager
     */
    void setVisualizationManager(VisualizationManager* viz_manager);

private:
    bool beginErrorCallback();
    void endErrorCallback();
    StatusCode deactivateWarningLocked(const std::string& warning_id);

    /**
     * @brief Play an aural warning
     * @param warning Active warning to play
     * @return Status code indicating success or failure
     */
    StatusCode playAuralWarning(ActiveWarning& warning);
    
    /**
     * @brief Display a visual warning
     * @param warning Active warning to display
     * @return Status code indicating success or failure
     */
    StatusCode displayVisualWarning(ActiveWarning& warning);
    
    /**
     * @brief Stop an aural warning
     * @param warning Active warning to stop
     * @return Status code indicating success or failure
     */
    StatusCode stopAuralWarning(const ActiveWarning& warning);
    
    /**
     * @brief Clear a visual warning
     * @param warning Active warning to clear
     * @return Status code indicating success or failure
     */
    StatusCode clearVisualWarning(const ActiveWarning& warning);
    
    /**
     * @brief Notify all registered callbacks about a warning state change
     * @param warning Active warning that changed state
     */
    void notifyCallbacks(const ActiveWarning& warning);
    
    /**
     * @brief Check and enforce timing requirements for DO-178C compliance
     * @param warning Active warning to check
     * @return true if timing is compliant, false otherwise
     */
    bool checkTimingCompliance(ActiveWarning& warning);
    
    /**
     * @brief Update coordination status for a warning
     * @param warning_id Warning to update coordination for
     * @return Status code indicating success or failure
     */
    StatusCode updateWarningCoordination(const std::string& warning_id);
    
    /**
     * @brief Check if a warning should be suppressed due to coordination
     * @param warning_id Warning to check
     * @return true if warning should be suppressed, false otherwise
     */
    bool shouldSuppressWarning(const std::string& warning_id) const;

    std::unordered_map<std::string, WarningConfig> warning_configs_;
    std::unordered_map<std::string, ActiveWarning> active_warnings_;
    std::unordered_map<int, std::pair<WarningCallback, WarningPriority>> callbacks_;
    std::unordered_map<std::string, std::function<void(const std::string&, bool)>> coordination_systems_;
    int next_callback_id_;
    int error_callback_id_;
    VisualizationManager* viz_manager_;
    bool initialized_;
    bool timing_validation_enabled_;
    std::atomic<bool> manages_fcc_control_{false};
    bool error_callback_shutting_down_;
    size_t active_error_callbacks_;
    mutable std::mutex mutex_;
    mutable std::mutex error_callback_mutex_;
    std::condition_variable error_callback_condition_;
};

/**
 * @brief Factory function to create a warning system
 * @return Unique pointer to a warning system instance
 */
std::unique_ptr<WarningSystem> createWarningSystem();

std::string warningPriorityToString(WarningPriority priority);
std::string warningTypeToString(WarningType type);

} // namespace ap

#endif // WARNING_SYSTEM_H
