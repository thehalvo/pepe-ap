#include "warning_system.h"
#include "fcc_control_warning.h"
#include "logger.h"
#include "error_management.h"
#include "subsystem_errors.h"
#include "visualization.h"
#include <algorithm>
#include <iostream>
#include <sstream>

namespace ap {

// Helper function to convert WarningPriority to string
std::string warningPriorityToString(WarningPriority priority) {
    switch (priority) {
        case WarningPriority::LOW:
            return "LOW";
        case WarningPriority::MEDIUM:
            return "MEDIUM";
        case WarningPriority::HIGH:
            return "HIGH";
        case WarningPriority::EMERGENCY:
            return "EMERGENCY";
        default:
            return "UNKNOWN";
    }
}

// Helper function to convert WarningType to string
std::string warningTypeToString(WarningType type) {
    switch (type) {
        case WarningType::VISUAL:
            return "VISUAL";
        case WarningType::AURAL:
            return "AURAL";
        case WarningType::TACTILE:
            return "TACTILE";
        case WarningType::COMBINED:
            return "COMBINED";
        default:
            return "UNKNOWN";
    }
}

// Helper function to convert WarningState to string
std::string warningStateToString(WarningState state) {
    switch (state) {
        case WarningState::INACTIVE:
            return "INACTIVE";
        case WarningState::ACTIVE:
            return "ACTIVE";
        case WarningState::SILENCED:
            return "SILENCED";
        case WarningState::FAILED:
            return "FAILED";
        default:
            return "UNKNOWN";
    }
}

StandardWarningSystem::StandardWarningSystem() 
    : next_callback_id_(0), 
      error_callback_id_(-1),
      viz_manager_(nullptr),
      initialized_(false),
      timing_validation_enabled_(true),
      error_callback_shutting_down_(false),
      active_error_callbacks_(0) {
}

StandardWarningSystem::~StandardWarningSystem() {
    int callback_id = -1;
    {
        std::lock_guard<std::mutex> lock(error_callback_mutex_);
        error_callback_shutting_down_ = true;
        callback_id = error_callback_id_;
        error_callback_id_ = -1;
    }

    if (callback_id >= 0) {
        ErrorManager::getInstance().unregisterErrorCallback(callback_id);
    }

    std::unique_lock<std::mutex> lock(error_callback_mutex_);
    error_callback_condition_.wait(lock, [this]() {
        return active_error_callbacks_ == 0;
    });
}

bool StandardWarningSystem::beginErrorCallback() {
    std::lock_guard<std::mutex> lock(error_callback_mutex_);
    if (error_callback_shutting_down_) {
        return false;
    }
    ++active_error_callbacks_;
    return true;
}

void StandardWarningSystem::endErrorCallback() {
    std::lock_guard<std::mutex> lock(error_callback_mutex_);
    if (active_error_callbacks_ > 0) {
        --active_error_callbacks_;
    }
    if (active_error_callbacks_ == 0) {
        error_callback_condition_.notify_all();
    }
}

StatusCode StandardWarningSystem::initialize() {
    std::lock_guard<std::mutex> lock(mutex_);
    
    if (initialized_) {
        AP_LOG_WARNING(Subsystem::GENERAL, "Warning system already initialized");
        return StatusCode::OK;
    }
    
    // Try to get the visualization manager if not already set
    if (!viz_manager_) {
        viz_manager_ = &VisualizationManager::getInstance();
    }
    
    // Register with error manager to receive error notifications
    const int callback_id = ErrorManager::getInstance().registerErrorCallback(
        [this](const ErrorInfo& error) {
            if (!beginErrorCallback()) {
                return;
            }

            // The application observes delivery through recovery. Retain the
            // critical error in history without starting a second alert.
            if (error.source == Subsystem::FLIGHT_CONTROL &&
                error.code == FCCErrors::SAFE_STATE_ENTRY_TRIGGERED &&
                manages_fcc_control_.load(std::memory_order_acquire)) {
                endErrorCallback();
                return;
            }

            try {
            // Create a warning context with error information
            std::unordered_map<std::string, std::string> context;
            context["error_code"] = std::to_string(static_cast<int>(error.code));
            context["error_message"] = error.message;
            context["error_source"] = subsystemToString(error.source);
            
            // Determine warning priority based on error severity
            WarningPriority priority;
            switch (error.severity) {
                case ErrorSeverity::EMERGENCY:
                case ErrorSeverity::ALERT:
                    priority = WarningPriority::EMERGENCY;
                    break;
                    
                case ErrorSeverity::CRITICAL:
                    priority = WarningPriority::HIGH;
                    break;
                    
                case ErrorSeverity::ERROR:
                    priority = WarningPriority::MEDIUM;
                    break;
                    
                case ErrorSeverity::WARNING:
                case ErrorSeverity::NOTICE:
                case ErrorSeverity::INFO:
                case ErrorSeverity::DEBUG:
                default:
                    priority = WarningPriority::LOW;
                    break;
            }
            
            // Generate a warning ID based on the error
            std::string warning_id = "ERROR_" + std::to_string(static_cast<int>(error.code));
            
            // Only activate warnings for errors above a certain severity
            if (error.severity >= ErrorSeverity::WARNING) {
                // Check if we already have a config for this warning
                bool registered;
                {
                    std::lock_guard<std::mutex> guard(mutex_);
                    registered = warning_configs_.count(warning_id) != 0;
                }
                if (!registered) {
                    // Create a dynamic warning configuration
                    WarningConfig config;
                    config.id = warning_id;
                    config.message = error.message;
                    config.priority = priority;
                    config.type = WarningType::VISUAL;  // Default to visual
                    if (error.severity >= ErrorSeverity::CRITICAL) {
                        config.type = WarningType::COMBINED;  // Critical errors get combined warnings
                    }
                    config.repeatable = true;
                    config.auto_reset = false;
                    config.duration = std::chrono::milliseconds(5000);  // 5 second duration
                    config.repeat_interval = std::chrono::milliseconds(10000);  // 10 second repeat
                    config.visual_intensity = 1.0;
                    config.aural_intensity = 1.0;
                    config.visual_color = "red";
                    config.source = error.source;
                    
                    // Register the warning
                    registerWarning(config);
                }
                
                // Activate the warning
                activateWarning(warning_id, context);
            }
            } catch (...) {
                endErrorCallback();
                throw;
            }
            endErrorCallback();
        },
        ErrorSeverity::WARNING  // Listen for warnings and above
    );

    {
        std::lock_guard<std::mutex> callback_lock(error_callback_mutex_);
        error_callback_id_ = callback_id;
        error_callback_shutting_down_ = false;
    }
    
    AP_LOG_INFO(Subsystem::GENERAL, "Warning system initialized");
    initialized_ = true;
    return StatusCode::OK;
}

StatusCode StandardWarningSystem::registerWarning(const WarningConfig& config) {
    std::lock_guard<std::mutex> lock(mutex_);
    
    // Validate warning configuration
    if (config.id.empty()) {
        AP_LOG_ERROR(Subsystem::GENERAL, "Cannot register warning with empty ID");
        return StatusCode::ERROR_INVALID_PARAMETER;
    }
    
    // Check if warning already exists
    if (warning_configs_.find(config.id) != warning_configs_.end()) {
        AP_LOG_WARNING(Subsystem::GENERAL, "Warning with ID " + config.id + " already registered");
        return StatusCode::ALREADY_EXISTS;
    }
    
    // Add the warning configuration
    warning_configs_[config.id] = config;
    if (config.id == FCCControlWarning::id && config.source == Subsystem::FLIGHT_CONTROL &&
        config.priority == WarningPriority::EMERGENCY && config.type == WarningType::COMBINED &&
        !config.auto_reset && !config.repeatable) {
        manages_fcc_control_.store(true, std::memory_order_release);
    }
    
    AP_LOG_INFO(Subsystem::GENERAL, "Registered warning: " + config.id + 
               " (" + warningPriorityToString(config.priority) + ", " + 
               warningTypeToString(config.type) + ")");
    
    return StatusCode::OK;
}

StatusCode StandardWarningSystem::activateWarning(
    const std::string& warning_id,
    const std::unordered_map<std::string, std::string>& context) {
    const auto requested = std::chrono::steady_clock::now();
    std::lock_guard<std::mutex> lock(mutex_);
    
    // Check if the warning system is initialized
    if (!initialized_) {
        AP_LOG_ERROR(Subsystem::GENERAL, "Warning system not initialized");
        return StatusCode::ERROR_NOT_INITIALIZED;
    }
    
    // Check if the warning exists
    auto config_it = warning_configs_.find(warning_id);
    if (config_it == warning_configs_.end()) {
        AP_LOG_ERROR(Subsystem::GENERAL, "Unknown warning ID: " + warning_id);
        return StatusCode::NOT_FOUND;
    }
    
    // Check if the warning is already active
    auto active_it = active_warnings_.find(warning_id);
    if (active_it != active_warnings_.end()) {
        // Warning is already active
        if (active_it->second.state == WarningState::SILENCED) {
            // If silenced and repeatable, update for repeat
            if (config_it->second.repeatable) {
                active_it->second.state = WarningState::ACTIVE;
                active_it->second.last_repeat_time = std::chrono::steady_clock::now();
                active_it->second.timing.requested_time = requested;
                active_it->second.timing.aural_requested_time = requested;
                active_it->second.repeat_count++;
                
                // Notify about the warning state change
                notifyCallbacks(active_it->second);
                
                // Log the warning activation
                AP_LOG_WARNING(config_it->second.source, 
                              "Warning repeated (" + std::to_string(active_it->second.repeat_count) + 
                              "): " + config_it->second.message);
                
                // Play aural warning if needed
                if (config_it->second.type == WarningType::AURAL || 
                    config_it->second.type == WarningType::COMBINED) {
                    playAuralWarning(active_it->second);
                }
                
                // Display visual warning if needed
                if (config_it->second.type == WarningType::VISUAL || 
                    config_it->second.type == WarningType::COMBINED) {
                    displayVisualWarning(active_it->second);
                }
            }
            return StatusCode::OK;
        }
        
        // Already active and not silenced, nothing to do
        return StatusCode::OK;
    }
    
    // Create a new active warning
    auto& active_warning = active_warnings_[warning_id];
    active_warning.config = config_it->second;
    active_warning.state = WarningState::ACTIVE;
    active_warning.activation_time = std::chrono::steady_clock::now();
    active_warning.last_repeat_time = active_warning.activation_time;
    active_warning.repeat_count = 0;
    active_warning.suppressed_by_master = false;
    
    // Initialize timing metrics for DO-178C compliance
    active_warning.timing.requested_time = requested;
    active_warning.timing.aural_requested_time = requested;
    active_warning.timing.visual_display_time = TimePoint{};
    active_warning.timing.aural_play_time = TimePoint{};
    active_warning.timing.visual_latency = std::chrono::milliseconds(0);
    active_warning.timing.aural_latency = std::chrono::milliseconds(0);
    active_warning.timing.timing_compliant = true;
    
    // Notify about the warning activation
    notifyCallbacks(active_warning);
    
    // Log the warning activation
    AP_LOG_WARNING(config_it->second.source, "Warning activated: " + config_it->second.message);
    
    // Check coordination before activating
    if (!shouldSuppressWarning(warning_id)) {
        // Play aural warning if needed
        if (config_it->second.type == WarningType::AURAL || 
            config_it->second.type == WarningType::COMBINED) {
            playAuralWarning(active_warning);
        }
        
        // Display visual warning if needed
        if (config_it->second.type == WarningType::VISUAL || 
            config_it->second.type == WarningType::COMBINED) {
            displayVisualWarning(active_warning);
        }
        
        // Validate timing compliance for DO-178C
        if (timing_validation_enabled_) {
            checkTimingCompliance(active_warning);
        }
        
        // Update coordination with other systems
        updateWarningCoordination(warning_id);
    } else {
        active_warning.suppressed_by_master = true;
        AP_LOG_INFO(config_it->second.source, "Warning suppressed by coordination: " + warning_id);
    }
    
    return StatusCode::OK;
}

StatusCode StandardWarningSystem::deactivateWarning(const std::string& warning_id) {
    std::lock_guard<std::mutex> lock(mutex_);
    return deactivateWarningLocked(warning_id);
}

StatusCode StandardWarningSystem::deactivateWarningLocked(const std::string& warning_id) {
    
    // Check if the warning system is initialized
    if (!initialized_) {
        AP_LOG_ERROR(Subsystem::GENERAL, "Warning system not initialized");
        return StatusCode::ERROR_NOT_INITIALIZED;
    }
    
    // Check if the warning is active
    auto it = active_warnings_.find(warning_id);
    if (it == active_warnings_.end()) {
        AP_LOG_DEBUG(Subsystem::GENERAL, "Warning not active: " + warning_id);
        return StatusCode::OK;  // Not an error, already inactive
    }
    
    // Get warning config
    const WarningConfig& config = it->second.config;
    
    // Stop aural warning if needed
    if (config.type == WarningType::AURAL || config.type == WarningType::COMBINED) {
        stopAuralWarning(it->second);
    }
    
    // Clear visual warning if needed
    if (config.type == WarningType::VISUAL || config.type == WarningType::COMBINED) {
        clearVisualWarning(it->second);
    }

    ActiveWarning deactivated_warning = it->second;
    deactivated_warning.state = WarningState::INACTIVE;
    notifyCallbacks(deactivated_warning);
    
    // Log the warning deactivation
    AP_LOG_INFO(config.source, "Warning deactivated: " + config.message);
    
    // Remove from active warnings
    active_warnings_.erase(it);
    
    return StatusCode::OK;
}

StatusCode StandardWarningSystem::silenceWarning(const std::string& warning_id) {
    std::lock_guard<std::mutex> lock(mutex_);
    
    // Check if the warning system is initialized
    if (!initialized_) {
        AP_LOG_ERROR(Subsystem::GENERAL, "Warning system not initialized");
        return StatusCode::ERROR_NOT_INITIALIZED;
    }
    
    // Check if the warning is active
    auto it = active_warnings_.find(warning_id);
    if (it == active_warnings_.end()) {
        AP_LOG_DEBUG(Subsystem::GENERAL, "Warning not active: " + warning_id);
        return StatusCode::OK;  // Not an error, already inactive
    }
    
    // Silence the warning
    it->second.state = WarningState::SILENCED;
    
    // Get warning config
    const WarningConfig& config = it->second.config;
    
    // Stop aural warning if needed
    if (config.type == WarningType::AURAL || config.type == WarningType::COMBINED) {
        stopAuralWarning(it->second);
    }
    
    // Log the warning silencing
    AP_LOG_INFO(config.source, "Warning silenced: " + config.message);
    
    // Notify about the warning state change
    notifyCallbacks(it->second);
    
    return StatusCode::OK;
}

bool StandardWarningSystem::isWarningActive(const std::string& warning_id) const {
    std::lock_guard<std::mutex> lock(mutex_);
    
    auto it = active_warnings_.find(warning_id);
    return (it != active_warnings_.end() && it->second.state == WarningState::ACTIVE);
}

std::vector<ActiveWarning> StandardWarningSystem::getActiveWarnings() const {
    std::lock_guard<std::mutex> lock(mutex_);
    
    std::vector<ActiveWarning> warnings;
    for (const auto& pair : active_warnings_) {
        warnings.push_back(pair.second);
    }
    
    return warnings;
}

StatusCode StandardWarningSystem::update(double dt) {
    std::lock_guard<std::mutex> lock(mutex_);
    
    // Check if the warning system is initialized
    if (!initialized_) {
        return StatusCode::ERROR_NOT_INITIALIZED;
    }
    
    auto now = std::chrono::steady_clock::now();
    std::vector<std::string> warnings_to_deactivate;
    
    // Update all active warnings
    for (auto& pair : active_warnings_) {
        const std::string& warning_id = pair.first;
        ActiveWarning& warning = pair.second;
        
        // Skip silenced warnings
        if (warning.state == WarningState::SILENCED) {
            continue;
        }
        
        // Check if the warning should be auto-reset
        if (warning.config.auto_reset && warning.config.duration.count() > 0) {
            auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(
                now - warning.activation_time);
            
            if (elapsed >= warning.config.duration) {
                warnings_to_deactivate.push_back(warning_id);
                continue;
            }
        }
        
        // Check if the warning should be repeated
        if (warning.config.repeatable && warning.config.repeat_interval.count() > 0) {
            auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(
                now - warning.last_repeat_time);
            
            if (elapsed >= warning.config.repeat_interval) {
                // Count scheduling delay after the due time, including slow
                // callbacks. The quiet interval is intentional.
                warning.timing.aural_requested_time =
                    warning.last_repeat_time + warning.config.repeat_interval;
                warning.last_repeat_time = now;
                warning.repeat_count++;
                
                // Log the warning repeat
                AP_LOG_WARNING(warning.config.source, 
                              "Warning repeated (" + std::to_string(warning.repeat_count) + 
                              "): " + warning.config.message);
                
                // Play aural warning if needed
                if (warning.config.type == WarningType::AURAL || 
                    warning.config.type == WarningType::COMBINED) {
                    notifyCallbacks(warning);
                    playAuralWarning(warning);
                }
            }
        }
    }
    
    // Deactivate warnings that should be auto-reset
    for (const auto& warning_id : warnings_to_deactivate) {
        deactivateWarningLocked(warning_id);
    }
    
    return StatusCode::OK;
}

int StandardWarningSystem::registerWarningCallback(
    WarningCallback callback, WarningPriority min_priority) {
    
    std::lock_guard<std::mutex> lock(mutex_);
    
    int id = next_callback_id_++;
    callbacks_[id] = std::make_pair(callback, min_priority);
    
    return id;
}

bool StandardWarningSystem::unregisterWarningCallback(int callback_id) {
    std::lock_guard<std::mutex> lock(mutex_);
    
    auto it = callbacks_.find(callback_id);
    if (it == callbacks_.end()) {
        return false;
    }
    
    callbacks_.erase(it);
    return true;
}

StatusCode StandardWarningSystem::selfTest() {
    std::lock_guard<std::mutex> lock(mutex_);
    
    // Check if the warning system is initialized
    if (!initialized_) {
        AP_LOG_ERROR(Subsystem::GENERAL, "Warning system not initialized");
        return StatusCode::ERROR_NOT_INITIALIZED;
    }
    
    // Test visual system
    if (viz_manager_) {
        // Create a test data point
        VisualizationDataPoint data_point;
        data_point.timestamp = std::chrono::steady_clock::now();
        data_point.name = "WARNING_SYSTEM_TEST";
        data_point.value = 1.0;
        data_point.unit = "N/A";
        data_point.type = VisualizationType::ERRORS_WARNINGS;
        
        // Send test data point
        viz_manager_->addDataPoint(data_point);
    } else {
        AP_LOG_WARNING(Subsystem::GENERAL, "Visualization manager not available for self-test");
    }
    
    // Test aural system
    // In a real implementation, this would test the aural system hardware
    // For now, just log a message
    AP_LOG_INFO(Subsystem::GENERAL, "Warning system self-test: Aural system test");
    
    AP_LOG_INFO(Subsystem::GENERAL, "Warning system self-test completed");
    return StatusCode::OK;
}

void StandardWarningSystem::setVisualizationManager(VisualizationManager* viz_manager) {
    std::lock_guard<std::mutex> lock(mutex_);
    viz_manager_ = viz_manager;
}

StatusCode StandardWarningSystem::playAuralWarning(ActiveWarning& warning) {
    // In a real implementation, this would play the aural warning
    // through the aircraft's audio system
    
    // Simulate aural warning playback with timing validation
    std::stringstream ss;
    ss << "AURAL WARNING: " << warning.config.message;
    if (warning.config.aural_frequency_hz > 0) {
        ss << " (Frequency: " << warning.config.aural_frequency_hz << " Hz, "
           << "Intensity: " << warning.config.aural_intensity << ")";
    } else if (!warning.config.aural_file.empty()) {
        ss << " (File: " << warning.config.aural_file << ")";
    }
    
    auto aural_end = std::chrono::steady_clock::now();
    
    // Update timing metrics for DO-178C compliance
    const auto latency = aural_end - warning.timing.aural_requested_time;
    warning.timing.aural_play_time = aural_end;
    warning.timing.aural_latency = std::chrono::duration_cast<std::chrono::milliseconds>(latency);
    
    // Check aural timing requirement (≤200ms for critical warnings per DO-178C)
    auto max_aural_delay = (warning.config.priority >= WarningPriority::HIGH) ? 
                          std::chrono::milliseconds(200) : std::chrono::milliseconds(500);
    
    if (warning.config.aural_delay.count() > 0) {
        max_aural_delay = std::min(max_aural_delay, warning.config.aural_delay);
    }
    if (latency > max_aural_delay) {
        warning.timing.timing_compliant = false;
        AP_LOG_ERROR(warning.config.source, 
                    "Aural warning exceeded timing requirement (" + 
                    std::to_string(max_aural_delay.count()) + "ms): " + 
                    std::to_string(warning.timing.aural_latency.count()) + "ms");
    }
    
    ss << " (Latency: " << warning.timing.aural_latency.count() << "ms)";
    
    std::cout << ss.str() << std::endl;
    AP_LOG_WARNING(warning.config.source, ss.str());
    
    return StatusCode::OK;
}

StatusCode StandardWarningSystem::displayVisualWarning(ActiveWarning& warning) {
    // Check if visualization manager is available
    if (!viz_manager_) {
        AP_LOG_WARNING(Subsystem::GENERAL, 
                      "Visualization manager not available for visual warning: " + 
                      warning.config.message);
        return StatusCode::ERROR_GENERAL;
    }
    
    // Create a visualization data point for the warning
    VisualizationDataPoint data_point;
    data_point.timestamp = std::chrono::steady_clock::now();
    data_point.name = "WARNING_" + warning.config.id;
    data_point.value = static_cast<double>(warning.config.priority);  // Priority as value
    data_point.unit = warning.config.visual_color;  // Color as unit
    data_point.type = VisualizationType::ERRORS_WARNINGS;
    
    // Send the data point to the visualization manager
    viz_manager_->addDataPoint(data_point);
    
    auto display_end = std::chrono::steady_clock::now();
    
    // Update timing metrics for DO-178C compliance
    const auto latency = display_end - warning.timing.requested_time;
    warning.timing.visual_display_time = display_end;
    warning.timing.visual_latency = std::chrono::duration_cast<std::chrono::milliseconds>(latency);
    
    // Check visual display timing requirement (≤500ms per DO-178C)
    auto limit = std::chrono::milliseconds(500);
    if (warning.config.display_delay.count() > 0) {
        limit = std::min(limit, warning.config.display_delay);
    }
    if (latency > limit) {
        warning.timing.timing_compliant = false;
        AP_LOG_ERROR(warning.config.source, 
                    "Visual warning display exceeded " + std::to_string(limit.count()) +
                    "ms timing requirement " + std::to_string(warning.timing.visual_latency.count()) + "ms");
    }
    
    // Log the visual warning
    AP_LOG_WARNING(warning.config.source, 
                  "VISUAL WARNING: " + warning.config.message + 
                  " (Color: " + warning.config.visual_color + 
                  ", Intensity: " + std::to_string(warning.config.visual_intensity) + 
                  ", Latency: " + std::to_string(warning.timing.visual_latency.count()) + "ms)");
    
    return StatusCode::OK;
}

StatusCode StandardWarningSystem::stopAuralWarning(const ActiveWarning& warning) {
    // In a real implementation, this would stop the aural warning
    // through the aircraft's audio system
    
    // For now, just log the aural warning stop
    AP_LOG_INFO(warning.config.source, "Stopped aural warning: " + warning.config.message);
    
    return StatusCode::OK;
}

StatusCode StandardWarningSystem::clearVisualWarning(const ActiveWarning& warning) {
    // Check if visualization manager is available
    if (!viz_manager_) {
        AP_LOG_WARNING(Subsystem::GENERAL, 
                      "Visualization manager not available for clearing visual warning: " + 
                      warning.config.message);
        return StatusCode::ERROR_GENERAL;
    }
    
    // Create a visualization data point to clear the warning
    VisualizationDataPoint data_point;
    data_point.timestamp = std::chrono::steady_clock::now();
    data_point.name = "WARNING_" + warning.config.id;
    data_point.value = 0.0;  // Zero value to indicate inactive
    data_point.unit = "CLEAR";
    data_point.type = VisualizationType::ERRORS_WARNINGS;
    
    // Send the data point to the visualization manager
    viz_manager_->addDataPoint(data_point);
    
    // Log the visual warning clearing
    AP_LOG_INFO(warning.config.source, "Cleared visual warning: " + warning.config.message);
    
    return StatusCode::OK;
}

void StandardWarningSystem::notifyCallbacks(const ActiveWarning& warning) {
    for (const auto& pair : callbacks_) {
        const auto& callback = pair.second.first;
        const auto& min_priority = pair.second.second;
        
        // Only call if warning priority is at or above the minimum
        if (warning.config.priority >= min_priority) {
            callback(warning);
        }
    }
}

bool StandardWarningSystem::isTimingCompliant() const {
    std::lock_guard<std::mutex> lock(mutex_);
    
    for (const auto& pair : active_warnings_) {
        if (!pair.second.timing.timing_compliant) {
            return false;
        }
    }
    return true;
}

std::vector<WarningTimingMetrics> StandardWarningSystem::getTimingMetrics() const {
    std::lock_guard<std::mutex> lock(mutex_);
    
    std::vector<WarningTimingMetrics> metrics;
    for (const auto& pair : active_warnings_) {
        metrics.push_back(pair.second.timing);
    }
    return metrics;
}

StatusCode StandardWarningSystem::updateCoordination() {
    std::lock_guard<std::mutex> lock(mutex_);
    
    for (const auto& pair : active_warnings_) {
        updateWarningCoordination(pair.first);
    }
    return StatusCode::OK;
}

StatusCode StandardWarningSystem::registerCoordinationSystem(
    const std::string& system_id,
    std::function<void(const std::string&, bool)> callback) {
    
    std::lock_guard<std::mutex> lock(mutex_);
    coordination_systems_[system_id] = callback;
    
    AP_LOG_INFO(Subsystem::GENERAL, "Registered coordination system: " + system_id);
    return StatusCode::OK;
}

bool StandardWarningSystem::checkTimingCompliance(ActiveWarning& warning) {
    if (!timing_validation_enabled_) {
        return true;
    }
    
    auto now = std::chrono::steady_clock::now();
    auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(
        now - warning.timing.requested_time);
    
    // Check display delay requirement (500ms for visual, 200ms for critical aural)
    bool visual_ok = true;
    bool aural_ok = true;
    
    if (warning.config.type == WarningType::VISUAL || warning.config.type == WarningType::COMBINED) {
        if (warning.config.display_delay.count() > 0) {
            visual_ok = elapsed <= warning.config.display_delay;
        } else {
            visual_ok = elapsed <= std::chrono::milliseconds(500); // Default 500ms
        }
    }
    
    if (warning.config.type == WarningType::AURAL || warning.config.type == WarningType::COMBINED) {
        auto max_aural_delay = (warning.config.priority >= WarningPriority::HIGH) ? 
                              std::chrono::milliseconds(200) : std::chrono::milliseconds(500);
        
        if (warning.config.aural_delay.count() > 0) {
            aural_ok = elapsed <= warning.config.aural_delay;
        } else {
            aural_ok = elapsed <= max_aural_delay;
        }
    }
    
    warning.timing.timing_compliant = warning.timing.timing_compliant && visual_ok && aural_ok;
    
    if (!warning.timing.timing_compliant) {
        AP_LOG_ERROR(warning.config.source, 
                    "Warning timing compliance violation: " + warning.config.id + 
                    " (Elapsed: " + std::to_string(elapsed.count()) + "ms)");
    }
    
    return warning.timing.timing_compliant;
}

StatusCode StandardWarningSystem::updateWarningCoordination(const std::string& warning_id) {
    auto warning_it = active_warnings_.find(warning_id);
    if (warning_it == active_warnings_.end()) {
        return StatusCode::NOT_FOUND;
    }
    
    const WarningConfig& config = warning_it->second.config;
    
    // Notify coordination systems about this warning's state
    for (const auto& coord_pair : coordination_systems_) {
        try {
            coord_pair.second(warning_id, warning_it->second.state == WarningState::ACTIVE);
        } catch (const std::exception& e) {
            AP_LOG_ERROR(Subsystem::GENERAL, 
                        "Error in coordination callback for " + coord_pair.first + ": " + e.what());
        }
    }
    
    // Handle coordination logic based on warning type
    if (config.coordination == WarningCoordination::MASTER) {
        // Master warnings can suppress coordinated warnings
        for (const auto& coord_id : config.coordinates_with) {
            auto coord_it = active_warnings_.find(coord_id);
            if (coord_it != active_warnings_.end()) {
                coord_it->second.suppressed_by_master = (warning_it->second.state == WarningState::ACTIVE);
                if (coord_it->second.suppressed_by_master) {
                    // Temporarily silence the coordinated warning
                    stopAuralWarning(coord_it->second);
                    AP_LOG_INFO(config.source, 
                               "Master warning " + warning_id + " suppressing " + coord_id);
                }
            }
        }
    }
    
    return StatusCode::OK;
}

bool StandardWarningSystem::shouldSuppressWarning(const std::string& warning_id) const {
    auto warning_it = warning_configs_.find(warning_id);
    if (warning_it == warning_configs_.end()) {
        return false;
    }
    
    const WarningConfig& config = warning_it->second;
    
    // Check if any master warnings that coordinate with this warning are active
    for (const auto& active_pair : active_warnings_) {
        const ActiveWarning& active_warning = active_pair.second;
        
        // Skip if not active
        if (active_warning.state != WarningState::ACTIVE) {
            continue;
        }
        
        // Check if this is a master warning that coordinates with our warning
        if (active_warning.config.coordination == WarningCoordination::MASTER) {
            auto coord_it = std::find(active_warning.config.coordinates_with.begin(),
                                    active_warning.config.coordinates_with.end(),
                                    warning_id);
            if (coord_it != active_warning.config.coordinates_with.end()) {
                return true; // Suppress this warning
            }
        }
        
        // Check for conflicts
        auto conflict_it = std::find(active_warning.config.conflicts_with.begin(),
                                   active_warning.config.conflicts_with.end(),
                                   warning_id);
        if (conflict_it != active_warning.config.conflicts_with.end()) {
            // Conflict resolution: higher priority wins, or first activated wins if same priority
            if (active_warning.config.priority > config.priority) {
                return true; // Suppress lower priority warning
            }
        }
    }
    
    return false;
}

std::unique_ptr<WarningSystem> createWarningSystem() {
    return std::make_unique<StandardWarningSystem>();
}

} // namespace ap
