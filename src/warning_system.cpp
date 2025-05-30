#include "warning_system.h"
#include "logger.h"
#include "error_management.h"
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
      viz_manager_(nullptr),
      initialized_(false) {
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
    ErrorManager::getInstance().registerErrorCallback(
        [this](const ErrorInfo& error) {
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
                if (warning_configs_.find(warning_id) == warning_configs_.end()) {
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
        },
        ErrorSeverity::WARNING  // Listen for warnings and above
    );
    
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
    
    AP_LOG_INFO(Subsystem::GENERAL, "Registered warning: " + config.id + 
               " (" + warningPriorityToString(config.priority) + ", " + 
               warningTypeToString(config.type) + ")");
    
    return StatusCode::OK;
}

StatusCode StandardWarningSystem::activateWarning(
    const std::string& warning_id,
    const std::unordered_map<std::string, std::string>& context) {
    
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
    ActiveWarning active_warning;
    active_warning.config = config_it->second;
    active_warning.state = WarningState::ACTIVE;
    active_warning.activation_time = std::chrono::steady_clock::now();
    active_warning.last_repeat_time = active_warning.activation_time;
    active_warning.repeat_count = 0;
    
    // Add to active warnings
    active_warnings_[warning_id] = active_warning;
    
    // Notify about the warning activation
    notifyCallbacks(active_warning);
    
    // Log the warning activation
    AP_LOG_WARNING(config_it->second.source, "Warning activated: " + config_it->second.message);
    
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
    
    return StatusCode::OK;
}

StatusCode StandardWarningSystem::deactivateWarning(const std::string& warning_id) {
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
                // Time to repeat the warning
                warning.last_repeat_time = now;
                warning.repeat_count++;
                
                // Log the warning repeat
                AP_LOG_WARNING(warning.config.source, 
                              "Warning repeated (" + std::to_string(warning.repeat_count) + 
                              "): " + warning.config.message);
                
                // Play aural warning if needed
                if (warning.config.type == WarningType::AURAL || 
                    warning.config.type == WarningType::COMBINED) {
                    playAuralWarning(warning);
                }
            }
        }
    }
    
    // Deactivate warnings that should be auto-reset
    for (const auto& warning_id : warnings_to_deactivate) {
        deactivateWarning(warning_id);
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

StatusCode StandardWarningSystem::playAuralWarning(const ActiveWarning& warning) {
    // In a real implementation, this would play the aural warning
    // through the aircraft's audio system
    
    // For now, just log the aural warning
    std::stringstream ss;
    ss << "AURAL WARNING: " << warning.config.message;
    if (warning.config.aural_frequency_hz > 0) {
        ss << " (Frequency: " << warning.config.aural_frequency_hz << " Hz, "
           << "Intensity: " << warning.config.aural_intensity << ")";
    } else if (!warning.config.aural_file.empty()) {
        ss << " (File: " << warning.config.aural_file << ")";
    }
    
    std::cout << ss.str() << std::endl;
    AP_LOG_WARNING(warning.config.source, ss.str());
    
    return StatusCode::OK;
}

StatusCode StandardWarningSystem::displayVisualWarning(const ActiveWarning& warning) {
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
    
    // Log the visual warning
    AP_LOG_WARNING(warning.config.source, 
                  "VISUAL WARNING: " + warning.config.message + 
                  " (Color: " + warning.config.visual_color + 
                  ", Intensity: " + std::to_string(warning.config.visual_intensity) + ")");
    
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

std::unique_ptr<WarningSystem> createWarningSystem() {
    return std::make_unique<StandardWarningSystem>();
}

} // namespace ap