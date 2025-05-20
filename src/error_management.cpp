#include "error_management.h"
#include <algorithm>
#include <iostream>
#include <chrono>

namespace ap {

// Function to map ErrorCode to StatusCode for backward compatibility
StatusCode mapToStatusCode(ErrorCode error_code) {
    switch (error_code) {
        case ErrorCode::NONE:
            return StatusCode::OK;
            
        case ErrorCode::UNKNOWN_ERROR:
        case ErrorCode::NOT_IMPLEMENTED:
        case ErrorCode::INVALID_STATE:
            return StatusCode::ERROR_GENERAL;
            
        case ErrorCode::INIT_FAILED:
        case ErrorCode::COMPONENT_INIT_FAILED:
        case ErrorCode::CONFIG_LOAD_FAILED:
            return StatusCode::ERROR_NOT_INITIALIZED;
            
        case ErrorCode::HARDWARE_FAILURE:
        case ErrorCode::HARDWARE_TIMEOUT:
        case ErrorCode::HARDWARE_COMMUNICATION_ERROR:
            return StatusCode::ERROR_HARDWARE_FAILURE;
            
        case ErrorCode::SENSOR_FAILURE:
        case ErrorCode::SENSOR_TIMEOUT:
        case ErrorCode::SENSOR_DATA_INVALID:
        case ErrorCode::SENSOR_RANGE_EXCEEDED:
        case ErrorCode::SENSOR_DISAGREEMENT:
            return StatusCode::ERROR_SENSOR_FAILURE;
            
        case ErrorCode::DEADLINE_MISSED:
        case ErrorCode::CYCLE_TIME_EXCEEDED:
        case ErrorCode::TIMING_CONSTRAINT_VIOLATED:
            return StatusCode::ERROR_TIMEOUT;
            
        case ErrorCode::CONFIGURATION_INVALID:
        case ErrorCode::PARAMETER_OUT_OF_RANGE:
        case ErrorCode::INCONSISTENT_CONFIGURATION:
            return StatusCode::ERROR_INVALID_PARAMETER;
            
        case ErrorCode::COMMUNICATION_TIMEOUT:
            return StatusCode::ERROR_TIMEOUT;
            
        case ErrorCode::COMMUNICATION_PROTOCOL_ERROR:
        case ErrorCode::MESSAGE_VALIDATION_FAILED:
            return StatusCode::ERROR_GENERAL;
            
        default:
            return StatusCode::ERROR_GENERAL;
    }
}

// ErrorManager singleton instance access
ErrorManager& ErrorManager::getInstance() {
    static ErrorManager instance;
    return instance;
}

// ErrorManager constructor
ErrorManager::ErrorManager() : next_callback_id_(0) {
    // Initialize with default values
}

// Initialize the error manager
StatusCode ErrorManager::initialize() {
    std::lock_guard<std::mutex> lock(mutex_);
    
    // Clear any existing errors on initialization
    error_history_.clear();
    
    // Add an initialization entry
    ErrorInfo info;
    info.code = ErrorCode::NONE;
    info.severity = ErrorSeverity::INFO;
    info.source = Subsystem::GENERAL;
    info.category = ErrorCategory::INITIALIZATION;
    info.message = "Error management system initialized";
    info.timestamp = std::chrono::steady_clock::now();
    
    error_history_.push_back(info);
    
    return StatusCode::OK;
}

// Report an error
ErrorInfo ErrorManager::reportError(
    ErrorCode code,
    ErrorSeverity severity,
    Subsystem source,
    ErrorCategory category,
    const std::string& message,
    const std::string& file,
    int line,
    const std::string& function
) {
    // Create error info
    ErrorInfo info;
    info.code = code;
    info.severity = severity;
    info.source = source;
    info.category = category;
    info.message = message;
    info.file = file;
    info.line = line;
    info.function = function;
    info.timestamp = std::chrono::steady_clock::now();
    
    // Store error in history
    {
        std::lock_guard<std::mutex> lock(mutex_);
        
        // Limit error history size (circular buffer behavior)
        constexpr size_t MAX_ERROR_HISTORY = 1000;
        if (error_history_.size() >= MAX_ERROR_HISTORY) {
            error_history_.erase(error_history_.begin());
        }
        
        error_history_.push_back(info);
    }
    
    // Notify registered callbacks
    notifyCallbacks(info);
    
    // Optionally log to stderr for critical errors
    if (severity >= ErrorSeverity::CRITICAL) {
        std::cerr << "[CRITICAL ERROR] " << message << " in " << function 
                 << " (" << file << ":" << line << ")" << std::endl;
    }
    
    return info;
}

// Get most recent errors
std::vector<ErrorInfo> ErrorManager::getRecentErrors(size_t max_count) const {
    std::lock_guard<std::mutex> lock(mutex_);
    
    if (error_history_.empty()) {
        return {};
    }
    
    // Determine how many errors to return
    size_t count = std::min(max_count, error_history_.size());
    auto start_pos = error_history_.end() - count;
    
    return std::vector<ErrorInfo>(start_pos, error_history_.end());
}

// Check if any errors of a certain severity or higher have been reported
bool ErrorManager::hasErrors(ErrorSeverity min_severity) const {
    std::lock_guard<std::mutex> lock(mutex_);
    
    return std::any_of(error_history_.begin(), error_history_.end(),
                      [min_severity](const ErrorInfo& error) {
                          return error.severity >= min_severity;
                      });
}

// Get errors filtered by severity, source, or category
std::vector<ErrorInfo> ErrorManager::getFilteredErrors(
    ErrorSeverity severity,
    Subsystem source,
    ErrorCategory category
) const {
    std::lock_guard<std::mutex> lock(mutex_);
    
    std::vector<ErrorInfo> filtered_errors;
    
    for (const auto& error : error_history_) {
        if ((severity == ErrorSeverity::DEBUG || error.severity == severity) &&
            (source == Subsystem::GENERAL || error.source == source) &&
            (category == ErrorCategory::GENERAL || error.category == category)) {
            filtered_errors.push_back(error);
        }
    }
    
    return filtered_errors;
}

// Register a callback to be notified when errors are reported
int ErrorManager::registerErrorCallback(ErrorCallback callback, ErrorSeverity min_severity) {
    if (!callback) {
        return -1;  // Invalid callback
    }
    
    std::lock_guard<std::mutex> lock(mutex_);
    
    int id = next_callback_id_++;
    callbacks_[id] = std::make_pair(callback, min_severity);
    
    return id;
}

// Unregister a previously registered callback
bool ErrorManager::unregisterErrorCallback(int callback_id) {
    std::lock_guard<std::mutex> lock(mutex_);
    
    auto it = callbacks_.find(callback_id);
    if (it != callbacks_.end()) {
        callbacks_.erase(it);
        return true;
    }
    
    return false;
}

// Clear all error history
void ErrorManager::clearErrors() {
    std::lock_guard<std::mutex> lock(mutex_);
    error_history_.clear();
}

// Notify all registered callbacks about a new error
void ErrorManager::notifyCallbacks(const ErrorInfo& error_info) {
    // Make a copy of callbacks to avoid holding the lock during callbacks
    std::unordered_map<int, std::pair<ErrorCallback, ErrorSeverity>> callbacks_copy;
    
    {
        std::lock_guard<std::mutex> lock(mutex_);
        callbacks_copy = callbacks_;
    }
    
    // Invoke each callback if error severity meets minimum threshold
    for (const auto& callback_entry : callbacks_copy) {
        const auto& callback = callback_entry.second.first;
        const auto& min_severity = callback_entry.second.second;
        
        if (error_info.severity >= min_severity) {
            try {
                callback(error_info);
            } catch (const std::exception& e) {
                // Log callback failure but continue with other callbacks
                std::cerr << "Error in callback: " << e.what() << std::endl;
            }
        }
    }
}

// Convenience function to report an error and return a status code in one call
StatusCode reportErrorWithStatus(
    ErrorCode code,
    ErrorSeverity severity,
    Subsystem source,
    ErrorCategory category,
    const std::string& message,
    const std::string& file,
    int line,
    const std::string& function
) {
    ErrorManager::getInstance().reportError(
        code, severity, source, category, message, file, line, function);
    return mapToStatusCode(code);
}

} // namespace ap