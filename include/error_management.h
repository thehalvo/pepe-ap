#ifndef ERROR_MANAGEMENT_H
#define ERROR_MANAGEMENT_H

#include "ap_types.h"
#include <atomic>
#include <chrono>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <unordered_map>
#include <vector>

namespace ap {

/**
 * @brief Error severity levels for the autopilot system
 * 
 * These levels align with DO-178C/B DAL levels for traceability
 */
enum class ErrorSeverity {
    DEBUG,      // Detailed debugging information, not relevant for certification
    INFO,       // Informational messages, normal operation
    NOTICE,     // Normal but significant events, worth noting
    WARNING,    // Warning condition, potential issue (DAL E)
    ERROR,      // Error condition, operational degradation (DAL D/C)
    CRITICAL,   // Critical error, major impact on operation (DAL B)
    ALERT,      // Alert condition, hazardous situation (DAL B)
    EMERGENCY   // System failure condition, catastrophic risk (DAL A)
};

/**
 * @brief Subsystem identifiers for error source tracking
 */
enum class Subsystem {
    GENERAL,                // General errors not specific to a subsystem
    SENSOR_INTERFACE,       // Sensor interface errors
    DATA_FUSION,            // Data fusion errors
    SENSOR_FUSION = DATA_FUSION,  // Alias for DATA_FUSION
    FLIGHT_CONTROL,         // Flight control computer errors
    AUTOPILOT_DIRECTOR,     // Autopilot/Flight Director errors
    ENVELOPE_PROTECTION,    // Flight envelope protection errors
    STALL_PROTECTION,       // Stall protection system errors
    REDUNDANCY_MANAGEMENT,  // Redundancy management errors
    FAULT_DETECTION,        // Fault detection errors
    HARDWARE_INTERFACE,     // Hardware interface errors
    RTOS,                   // Real Time Operating System scheduling and timing
    CERTIFICATION,          // Certification and verification tools
    MONITORING              // Performance monitoring and dashboard
};

/**
 * @brief Error code categories
 */
enum class ErrorCategory {
    GENERAL,        // General errors
    INITIALIZATION, // Initialization errors
    CONFIGURATION,  // Configuration errors
    COMMUNICATION,  // Communication errors
    COMPUTATION,    // Computational errors
    TIMING,         // Timing/performance errors
    HARDWARE,       // Hardware-related errors
    SENSOR,         // Sensor-related errors
    MEMORY,         // Memory-related errors
    STATE_MACHINE   // State machine/logic errors
};

/**
 * @brief Detailed error code
 * 
 * This provides a more granular error code than StatusCode while maintaining
 * backward compatibility with existing systems.
 */
enum class ErrorCode {
    // General codes (0-99)
    NONE = 0,
    GENERAL = 1,
    UNKNOWN_ERROR = 2,
    NOT_IMPLEMENTED = 3,
    INVALID_STATE = 4,
    
    // Initialization codes (100-199)
    INIT_FAILED = 100,
    COMPONENT_INIT_FAILED = 101,
    CONFIG_LOAD_FAILED = 102,
    
    // Hardware codes (200-299)
    HARDWARE_FAILURE = 200,
    HARDWARE_TIMEOUT = 201,
    HARDWARE_COMMUNICATION_ERROR = 202,
    
    // Sensor codes (300-399)
    SENSOR_FAILURE = 300,
    SENSOR_TIMEOUT = 301,
    SENSOR_DATA_INVALID = 302,
    SENSOR_RANGE_EXCEEDED = 303,
    SENSOR_DISAGREEMENT = 304,
    
    // Timing codes (400-499)
    DEADLINE_MISSED = 400,
    CYCLE_TIME_EXCEEDED = 401,
    TIMING_CONSTRAINT_VIOLATED = 402,
    
    // Memory codes (500-599)
    MEMORY_ALLOCATION_FAILED = 500,
    MEMORY_ACCESS_VIOLATION = 501,
    
    // Communication codes (600-699)
    COMMUNICATION_TIMEOUT = 600,
    COMMUNICATION_PROTOCOL_ERROR = 601,
    MESSAGE_VALIDATION_FAILED = 602,
    NETWORK_ERROR = 603,
    
    // State machine codes (700-799)
    INVALID_MODE_TRANSITION = 700,
    MODE_ACTIVATION_FAILED = 701,
    
    // Configuration codes (800-899)
    CONFIGURATION_INVALID = 800,
    PARAMETER_OUT_OF_RANGE = 801,
    INCONSISTENT_CONFIGURATION = 802,
    
    // Computation codes (900-999)
    COMPUTATION_ERROR = 900,
    NUMERICAL_INSTABILITY = 901,
    DIVISION_BY_ZERO = 902,
    OVERFLOW_UNDERFLOW = 903
};

/**
 * @brief Detailed error information structure
 */
struct ErrorInfo {
    ErrorCode code;                 // Specific error code
    ErrorSeverity severity;         // Error severity
    Subsystem source;               // Source subsystem
    ErrorCategory category;         // Error category
    std::string message;            // Detailed error message
    std::string file;               // Source file where error occurred
    int line;                       // Line number where error occurred
    std::string function;           // Function where error occurred
    TimePoint timestamp;            // Time when error occurred
    
    // Optional contextual data
    std::unordered_map<std::string, std::string> context;
};

/**
 * @brief Error callback function signature
 */
using ErrorCallback = std::function<void(const ErrorInfo&)>;

/**
 * @brief Maps ErrorCode to traditional StatusCode for backward compatibility
 * 
 * @param error_code The detailed error code
 * @return Corresponding StatusCode
 */
StatusCode mapToStatusCode(ErrorCode error_code);

/**
 * @brief Central error management system for the autopilot
 * 
 * DAL: A (catastrophic failure condition)
 */
class ErrorManager {
public:
    /**
     * @brief Get the singleton instance of the error manager
     * @return Reference to the global error manager
     */
    static ErrorManager& getInstance();
    
    /**
     * @brief Initialize the error manager
     * @return Status code indicating success or failure
     */
    StatusCode initialize();
    
    /**
     * @brief Report an error
     * 
     * @param code Error code
     * @param severity Error severity
     * @param source Source subsystem
     * @param category Error category
     * @param message Detailed error message
     * @param file Source file (use __FILE__)
     * @param line Line number (use __LINE__)
     * @param function Function name (use __func__)
     * @return ErrorInfo object representing the recorded error
     */
    ErrorInfo reportError(
        ErrorCode code,
        ErrorSeverity severity,
        Subsystem source,
        ErrorCategory category,
        const std::string& message,
        const std::string& file = "",
        int line = 0,
        const std::string& function = ""
    );
    
    /**
     * @brief Get most recent errors
     * 
     * @param max_count Maximum number of errors to retrieve
     * @return Vector of error information
     */
    std::vector<ErrorInfo> getRecentErrors(size_t max_count = 10) const;
    
    /**
     * @brief Check if any errors of a certain severity or higher have been reported
     * 
     * @param min_severity Minimum severity level to check for
     * @return true if any errors at or above the specified severity exist
     */
    bool hasErrors(ErrorSeverity min_severity = ErrorSeverity::ERROR) const;
    
    /**
     * @brief Get errors filtered by severity, source, or category
     * 
     * @param severity Error severity to filter by (optional)
     * @param source Source subsystem to filter by (optional)
     * @param category Error category to filter by (optional)
     * @return Vector of matching error information
     */
    std::vector<ErrorInfo> getFilteredErrors(
        ErrorSeverity severity = ErrorSeverity::DEBUG,
        Subsystem source = Subsystem::GENERAL,
        ErrorCategory category = ErrorCategory::GENERAL
    ) const;
    
    /**
     * @brief Register a callback to be notified when errors are reported
     * 
     * @param callback Function to call when an error is reported
     * @param min_severity Minimum severity level that will trigger the callback
     * @return Unique ID for the registered callback
     */
    int registerErrorCallback(ErrorCallback callback, ErrorSeverity min_severity = ErrorSeverity::ERROR);
    
    /**
     * @brief Unregister a previously registered callback
     * 
     * @param callback_id ID returned from registerErrorCallback
     * @return true if the callback was found and removed
     */
    bool unregisterErrorCallback(int callback_id);
    
    /**
     * @brief Clear all error history
     */
    void clearErrors();
    
private:
    // Private constructor for singleton
    ErrorManager();
    ~ErrorManager() = default;
    ErrorManager(const ErrorManager&) = delete;
    ErrorManager& operator=(const ErrorManager&) = delete;
    
    /**
     * @brief Notify all registered callbacks about a new error
     * @param error_info Error information to pass to callbacks
     */
    void notifyCallbacks(const ErrorInfo& error_info);
    
    std::vector<ErrorInfo> error_history_;
    mutable std::mutex mutex_;
    std::atomic<int> next_callback_id_;
    std::unordered_map<int, std::pair<ErrorCallback, ErrorSeverity>> callbacks_;
};

/**
 * @brief Convenience function to report an error and return a status code in one call
 * 
 * @param code Error code
 * @param severity Error severity
 * @param source Source subsystem
 * @param category Error category
 * @param message Detailed error message
 * @param file Source file (use __FILE__)
 * @param line Line number (use __LINE__)
 * @param function Function name (use __func__)
 * @return Status code corresponding to the error code
 */
StatusCode reportErrorWithStatus(
    ErrorCode code,
    ErrorSeverity severity,
    Subsystem source,
    ErrorCategory category,
    const std::string& message,
    const std::string& file = "",
    int line = 0, 
    const std::string& function = ""
);

} // namespace ap

// Convenience macros for error reporting
#define AP_REPORT_ERROR(code, severity, source, category, message) \
    ap::ErrorManager::getInstance().reportError( \
        code, severity, source, category, message, __FILE__, __LINE__, __func__)

#define AP_REPORT_ERROR_STATUS(code, severity, source, category, message) \
    ap::reportErrorWithStatus( \
        code, severity, source, category, message, __FILE__, __LINE__, __func__)

// Severity-specific macros
#define AP_DEBUG(source, category, message) \
    AP_REPORT_ERROR(ap::ErrorCode::NONE, ap::ErrorSeverity::DEBUG, source, category, message)

#define AP_INFO(source, category, message) \
    AP_REPORT_ERROR(ap::ErrorCode::NONE, ap::ErrorSeverity::INFO, source, category, message)

#define AP_WARNING(code, source, category, message) \
    AP_REPORT_ERROR(code, ap::ErrorSeverity::WARNING, source, category, message)

#define AP_ERROR(code, source, category, message) \
    AP_REPORT_ERROR(code, ap::ErrorSeverity::ERROR, source, category, message)

#define AP_CRITICAL(code, source, category, message) \
    AP_REPORT_ERROR(code, ap::ErrorSeverity::CRITICAL, source, category, message)

#define AP_ALERT(code, source, category, message) \
    AP_REPORT_ERROR(code, ap::ErrorSeverity::ALERT, source, category, message)

#define AP_EMERGENCY(code, source, category, message) \
    AP_REPORT_ERROR(code, ap::ErrorSeverity::EMERGENCY, source, category, message)

// Status code reporting macros
#define AP_ERROR_RETURN(code, source, category, message) \
    return AP_REPORT_ERROR_STATUS(code, ap::ErrorSeverity::ERROR, source, category, message)

#define AP_CRITICAL_RETURN(code, source, category, message) \
    return AP_REPORT_ERROR_STATUS(code, ap::ErrorSeverity::CRITICAL, source, category, message)

// Conditional error reporting macros
#define AP_ASSERT(condition, code, severity, source, category, message) \
    if (!(condition)) { \
        AP_REPORT_ERROR(code, severity, source, category, message); \
    }

#define AP_ASSERT_RETURN(condition, code, severity, source, category, message) \
    if (!(condition)) { \
        return AP_REPORT_ERROR_STATUS(code, severity, source, category, message); \
    }

#endif // ERROR_MANAGEMENT_H