#ifndef LOGGER_H
#define LOGGER_H

#include "ap_types.h"
#include "error_management.h"
#include <atomic>
#include <chrono>
#include <cstdio>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <unordered_map>
#include <vector>
#include <fstream>
#include <sstream>
#include <iostream>

namespace ap {

/**
 * @brief Log verbosity levels
 */
enum class LogLevel {
    TRACE,     // Most detailed information for deep debugging
    DEBUG,     // Detailed information, typically of interest for debugging
    INFO,      // Informational messages highlighting progress
    NOTICE,    // Normal but significant events
    WARNING,   // Warning conditions
    ERROR,     // Error conditions
    CRITICAL,  // Critical conditions
    ALERT,     // Action must be taken immediately
    EMERGENCY  // System is unusable
};

/**
 * @brief Maps error severity to log level
 * 
 * @param severity Error severity
 * @return Corresponding log level
 */
LogLevel errorSeverityToLogLevel(ErrorSeverity severity);

/**
 * @brief Log destination type
 */
enum class LogDestination {
    CONSOLE,  // Log to standard output/error
    FILE,     // Log to a file
    SYSLOG,   // Log to system log (in embedded systems)
    CUSTOM    // Custom log destination
};

/**
 * @brief Log message structure
 */
struct LogMessage {
    LogLevel level;                  // Log level
    Subsystem source;                // Source subsystem
    std::string message;             // Message text
    TimePoint timestamp;             // Time when log occurred
    std::string file;                // Source file
    int line;                        // Line number
    std::string function;            // Function name
    std::unordered_map<std::string, std::string> context; // Additional context
};

/**
 * @brief Log handler function signature
 */
using LogHandler = std::function<void(const LogMessage&)>;

/**
 * @brief Centralized logging system for the autopilot
 * 
 * DAL: B (hazardous failure condition) - Logging should not cause hazardous conditions
 */
class Logger {
public:
    /**
     * @brief Get the singleton instance of the logger
     * @return Reference to the global logger
     */
    static Logger& getInstance();
    
    /**
     * @brief Initialize the logger
     * 
     * @param console_level Minimum level for console logging
     * @param file_level Minimum level for file logging
     * @param log_file_path Path to log file (empty to disable file logging)
     * @return Status code indicating success or failure
     */
    StatusCode initialize(
        LogLevel console_level = LogLevel::INFO,
        LogLevel file_level = LogLevel::DEBUG,
        const std::string& log_file_path = ""
    );
    
    /**
     * @brief Log a message
     * 
     * @param level Log level
     * @param source Source subsystem
     * @param message Message text
     * @param file Source file (use __FILE__)
     * @param line Line number (use __LINE__)
     * @param function Function name (use __func__)
     */
    void log(
        LogLevel level,
        Subsystem source,
        const std::string& message,
        const std::string& file = "",
        int line = 0,
        const std::string& function = ""
    );
    
    /**
     * @brief Log an error message from ErrorInfo
     * 
     * This provides seamless integration between error handling and logging
     * 
     * @param error Error information
     */
    void logError(const ErrorInfo& error);
    
    /**
     * @brief Set the minimum log level for a specific destination
     * 
     * @param destination Log destination
     * @param level Minimum log level
     */
    void setMinLogLevel(LogDestination destination, LogLevel level);
    
    /**
     * @brief Get the minimum log level for a specific destination
     * 
     * @param destination Log destination
     * @return Minimum log level
     */
    LogLevel getMinLogLevel(LogDestination destination) const;
    
    /**
     * @brief Add a custom log handler
     * 
     * @param handler Log handler function
     * @param min_level Minimum level that will trigger the handler
     * @return Unique ID for the registered handler
     */
    int addLogHandler(LogHandler handler, LogLevel min_level = LogLevel::INFO);
    
    /**
     * @brief Remove a custom log handler
     * 
     * @param handler_id ID returned from addLogHandler
     * @return true if the handler was found and removed
     */
    bool removeLogHandler(int handler_id);
    
    /**
     * @brief Set the log file path
     * 
     * @param file_path Path to log file
     * @return Status code indicating success or failure
     */
    StatusCode setLogFile(const std::string& file_path);
    
    /**
     * @brief Enable or disable console logging
     * 
     * @param enabled true to enable, false to disable
     */
    void setConsoleLogging(bool enabled);
    
    /**
     * @brief Enable or disable file logging
     * 
     * @param enabled true to enable, false to disable
     */
    void setFileLogging(bool enabled);
    
    /**
     * @brief Get recent log messages
     * 
     * @param max_count Maximum number of messages to retrieve
     * @return Vector of log messages
     */
    std::vector<LogMessage> getRecentLogs(size_t max_count = 100) const;
    
    /**
     * @brief Flush log buffers
     *
     * Ensures all pending log messages are written to their destinations
     */
    void flush();

    static void trace(const std::string& message) {
        getInstance().log(LogLevel::TRACE, Subsystem::GENERAL, message);
    }

    static void debug(const std::string& message) {
        getInstance().log(LogLevel::DEBUG, Subsystem::GENERAL, message);
    }

    static void info(const std::string& message) {
        getInstance().log(LogLevel::INFO, Subsystem::GENERAL, message);
    }

    static void warning(const std::string& message) {
        getInstance().log(LogLevel::WARNING, Subsystem::GENERAL, message);
    }

    static void error(const std::string& message) {
        getInstance().log(LogLevel::ERROR, Subsystem::GENERAL, message);
    }

    static void critical(const std::string& message) {
        getInstance().log(LogLevel::CRITICAL, Subsystem::GENERAL, message);
    }

private:
    // Private constructor for singleton
    Logger();
    ~Logger();
    Logger(const Logger&) = delete;
    Logger& operator=(const Logger&) = delete;
    
    /**
     * @brief Format a log message for output
     * 
     * @param message Log message to format
     * @return Formatted string
     */
    std::string formatLogMessage(const LogMessage& message) const;
    
    /**
     * @brief Write a log message to the console
     * 
     * @param message Log message to write
     */
    void writeToConsole(const LogMessage& message);
    
    /**
     * @brief Write a log message to the log file
     * 
     * @param message Log message to write
     */
    void writeToFile(const LogMessage& message);
    
    /**
     * @brief Notify all handlers about a new log message
     * 
     * @param message Log message to pass to handlers
     */
    void notifyHandlers(const LogMessage& message);
    
    std::atomic<LogLevel> console_min_level_;
    std::atomic<LogLevel> file_min_level_;
    std::atomic<bool> console_enabled_;
    std::atomic<bool> file_enabled_;
    
    std::string log_file_path_;
    std::ofstream log_file_;
    
    static constexpr size_t HISTORY_CAPACITY = 1000;
    std::vector<LogMessage> recent_logs_;
    size_t oldest_log_ = 0;
    
    std::atomic<int> next_handler_id_;
    std::unordered_map<int, std::pair<LogHandler, LogLevel>> handlers_;
    
    mutable std::mutex mutex_;
};

/**
 * @brief Convert a log level to a string
 * 
 * @param level Log level
 * @return String representation
 */
std::string logLevelToString(LogLevel level);

/**
 * @brief Convert a subsystem to a string
 * 
 * @param subsystem Subsystem
 * @return String representation
 */
std::string subsystemToString(Subsystem subsystem);

// Helper class for contextual logging
class LogContext {
public:
    LogContext(const std::string& key, const std::string& value);
    ~LogContext();
    
    void addContext(const std::string& key, const std::string& value);
    
private:
    std::unordered_map<std::string, std::string> context_;
};

// Thread-local context for logging
extern thread_local std::unordered_map<std::string, std::string> g_log_context;

} // namespace ap

// Convenience macros for logging
#define AP_LOG(level, source, message) \
    ap::Logger::getInstance().log(level, source, message, __FILE__, __LINE__, __func__)

// Level-specific logging macros
#define AP_LOG_TRACE(source, message) \
    AP_LOG(ap::LogLevel::TRACE, source, message)

#define AP_LOG_DEBUG(source, message) \
    AP_LOG(ap::LogLevel::DEBUG, source, message)

#define AP_LOG_INFO(source, message) \
    AP_LOG(ap::LogLevel::INFO, source, message)

#define AP_LOG_NOTICE(source, message) \
    AP_LOG(ap::LogLevel::NOTICE, source, message)

#define AP_LOG_WARNING(source, message) \
    AP_LOG(ap::LogLevel::WARNING, source, message)

#define AP_LOG_ERROR(source, message) \
    AP_LOG(ap::LogLevel::ERROR, source, message)

#define AP_LOG_CRITICAL(source, message) \
    AP_LOG(ap::LogLevel::CRITICAL, source, message)

#define AP_LOG_ALERT(source, message) \
    AP_LOG(ap::LogLevel::ALERT, source, message)

#define AP_LOG_EMERGENCY(source, message) \
    AP_LOG(ap::LogLevel::EMERGENCY, source, message)

// Formatted logging macros (printf style)
#define AP_LOG_FMT(level, source, fmt, ...) \
    do { \
        char _ap_log_buf[1024]; \
        std::snprintf(_ap_log_buf, sizeof(_ap_log_buf), fmt, ##__VA_ARGS__); \
        ap::Logger::getInstance().log(level, source, _ap_log_buf, __FILE__, __LINE__, __func__); \
    } while(0)

#define AP_LOG_CRITICAL_FMT(source, fmt, ...) \
    AP_LOG_FMT(ap::LogLevel::CRITICAL, source, fmt, ##__VA_ARGS__)

#define AP_LOG_ERROR_FMT(source, fmt, ...) \
    AP_LOG_FMT(ap::LogLevel::ERROR, source, fmt, ##__VA_ARGS__)

#define AP_LOG_WARNING_FMT(source, fmt, ...) \
    AP_LOG_FMT(ap::LogLevel::WARNING, source, fmt, ##__VA_ARGS__)

#define AP_LOG_INFO_FMT(source, fmt, ...) \
    AP_LOG_FMT(ap::LogLevel::INFO, source, fmt, ##__VA_ARGS__)

// Context handling macros
#define AP_LOG_WITH_CONTEXT(key, value) \
    ap::LogContext _log_context_##__LINE__(key, value)

#define AP_ADD_LOG_CONTEXT(key, value) \
    ap::g_log_context[key] = value

#endif // LOGGER_H
