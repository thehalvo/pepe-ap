#ifndef WARNING_SYSTEM_H
#define WARNING_SYSTEM_H

#include "ap_types.h"
#include "error_management.h"
#include "visualization.h"
#include <chrono>
#include <memory>
#include <string>
#include <unordered_map>
#include <vector>
#include <mutex>
#include <functional>

namespace ap {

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
 * @brief Warning configuration
 */
struct WarningConfig {
    std::string id;                // Unique warning identifier
    std::string message;           // Warning message text
    WarningPriority priority;      // Warning priority
    WarningType type;              // Warning type
    bool repeatable;               // Whether the warning can repeat after silencing
    bool auto_reset;               // Whether the warning automatically resets
    std::chrono::milliseconds duration{0}; // Duration of the warning (0 = persistent)
    std::chrono::milliseconds repeat_interval{0}; // Repeat interval (0 = no repeat)
    double visual_intensity = 1.0; // Visual intensity (0.0 to 1.0)
    double aural_intensity = 1.0;  // Aural intensity (0.0 to 1.0)
    std::string visual_color;      // Visual color (e.g., "red", "amber", "green")
    int aural_frequency_hz = 0;    // Aural frequency in Hz (0 = voice/custom)
    std::string aural_file;        // Aural file path (if applicable)
    Subsystem source;              // Source subsystem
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
    ~StandardWarningSystem() override = default;
    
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
     * @brief Set the visualization manager for visual warnings
     * @param viz_manager Pointer to the visualization manager
     */
    void setVisualizationManager(VisualizationManager* viz_manager);

private:
    /**
     * @brief Play an aural warning
     * @param warning Active warning to play
     * @return Status code indicating success or failure
     */
    StatusCode playAuralWarning(const ActiveWarning& warning);
    
    /**
     * @brief Display a visual warning
     * @param warning Active warning to display
     * @return Status code indicating success or failure
     */
    StatusCode displayVisualWarning(const ActiveWarning& warning);
    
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
    
    std::unordered_map<std::string, WarningConfig> warning_configs_;
    std::unordered_map<std::string, ActiveWarning> active_warnings_;
    std::unordered_map<int, std::pair<WarningCallback, WarningPriority>> callbacks_;
    int next_callback_id_;
    VisualizationManager* viz_manager_;
    bool initialized_;
    mutable std::mutex mutex_;
};

/**
 * @brief Factory function to create a warning system
 * @return Unique pointer to a warning system instance
 */
std::unique_ptr<WarningSystem> createWarningSystem();

} // namespace ap

#endif // WARNING_SYSTEM_H