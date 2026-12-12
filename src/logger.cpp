#include "logger.h"
#include <algorithm>
#include <ctime>
#include <iomanip>
#include <iostream>
#include <utility>

namespace ap {

// Thread-local context for logging
thread_local std::unordered_map<std::string, std::string> g_log_context;

// Map error severity to log level
LogLevel errorSeverityToLogLevel(ErrorSeverity severity) {
    switch (severity) {
        case ErrorSeverity::DEBUG:
            return LogLevel::DEBUG;
        case ErrorSeverity::INFO:
            return LogLevel::INFO;
        case ErrorSeverity::NOTICE:
            return LogLevel::NOTICE;
        case ErrorSeverity::WARNING:
            return LogLevel::WARNING;
        case ErrorSeverity::ERROR:
            return LogLevel::ERROR;
        case ErrorSeverity::CRITICAL:
            return LogLevel::CRITICAL;
        case ErrorSeverity::ALERT:
            return LogLevel::ALERT;
        case ErrorSeverity::EMERGENCY:
            return LogLevel::EMERGENCY;
        default:
            return LogLevel::INFO;
    }
}

// Convert log level to string
std::string logLevelToString(LogLevel level) {
    switch (level) {
        case LogLevel::TRACE:
            return "TRACE";
        case LogLevel::DEBUG:
            return "DEBUG";
        case LogLevel::INFO:
            return "INFO";
        case LogLevel::NOTICE:
            return "NOTICE";
        case LogLevel::WARNING:
            return "WARNING";
        case LogLevel::ERROR:
            return "ERROR";
        case LogLevel::CRITICAL:
            return "CRITICAL";
        case LogLevel::ALERT:
            return "ALERT";
        case LogLevel::EMERGENCY:
            return "EMERGENCY";
        default:
            return "UNKNOWN";
    }
}

// Convert subsystem to string
std::string subsystemToString(Subsystem subsystem) {
    switch (subsystem) {
        case Subsystem::GENERAL:
            return "GENERAL";
        case Subsystem::SENSOR_INTERFACE:
            return "SENSOR_INTERFACE";
        case Subsystem::DATA_FUSION:
            return "DATA_FUSION";
        case Subsystem::FLIGHT_CONTROL:
            return "FLIGHT_CONTROL";
        case Subsystem::AUTOPILOT_DIRECTOR:
            return "AUTOPILOT_DIRECTOR";
        case Subsystem::ENVELOPE_PROTECTION:
            return "ENVELOPE_PROTECTION";
        case Subsystem::STALL_PROTECTION:
            return "STALL_PROTECTION";
        case Subsystem::REDUNDANCY_MANAGEMENT:
            return "REDUNDANCY_MANAGEMENT";
        case Subsystem::FAULT_DETECTION:
            return "FAULT_DETECTION";
        case Subsystem::HARDWARE_INTERFACE:
            return "HARDWARE_INTERFACE";
        default:
            return "UNKNOWN";
    }
}

// LogContext implementation
LogContext::LogContext(const std::string& key, const std::string& value) {
    addContext(key, value);
}

LogContext::~LogContext() {
    // Remove all contexts added in this scope
    for (const auto& item : context_) {
        g_log_context.erase(item.first);
    }
}

void LogContext::addContext(const std::string& key, const std::string& value) {
    // Store the key so we can remove it when this context goes out of scope
    context_[key] = value;
    
    // Add to the global thread-local context
    g_log_context[key] = value;
}

// Logger singleton instance access
Logger& Logger::getInstance() {
    static Logger instance;
    return instance;
}

// Logger constructor
Logger::Logger() 
    : console_min_level_(LogLevel::INFO),
      file_min_level_(LogLevel::DEBUG),
      console_enabled_(true),
      file_enabled_(false),
      next_handler_id_(0) {
    recent_logs_.reserve(HISTORY_CAPACITY);
}

// Logger destructor
Logger::~Logger() {
    // Close log file if open
    if (log_file_.is_open()) {
        log_file_.close();
    }
}

// Initialize the logger
StatusCode Logger::initialize(
    LogLevel console_level,
    LogLevel file_level,
    const std::string& log_file_path
) {
    console_min_level_ = console_level;
    file_min_level_ = file_level;
    
    // Clear any existing logs
    {
        std::lock_guard<std::mutex> lock(mutex_);
        recent_logs_.clear();
        oldest_log_ = 0;
    }
    
    // Setup file logging if path is provided
    if (!log_file_path.empty()) {
        if (setLogFile(log_file_path) != StatusCode::OK) {
            return StatusCode::ERROR_GENERAL;
        }
        file_enabled_ = true;
    } else {
        file_enabled_ = false;
    }
    
    // Log initialization message
    log(LogLevel::INFO, Subsystem::GENERAL, "Logging system initialized");
    
    return StatusCode::OK;
}

// Log a message
void Logger::log(
    LogLevel level,
    Subsystem source,
    const std::string& message,
    const std::string& file,
    int line,
    const std::string& function
) {
    // Create log message
    LogMessage log_msg;
    log_msg.level = level;
    log_msg.source = source;
    log_msg.message = message;
    log_msg.timestamp = std::chrono::steady_clock::now();
    log_msg.file = file;
    log_msg.line = line;
    log_msg.function = function;
    
    // Add thread-local context
    log_msg.context = g_log_context;
    
    // Keep the original event intact for handlers. Release the evicted entry
    // outside the lock without shifting the entire history on every FCC cycle.
    LogMessage saved = log_msg;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (recent_logs_.size() < HISTORY_CAPACITY) {
            recent_logs_.push_back(std::move(saved));
        } else {
            std::swap(recent_logs_[oldest_log_], saved);
            oldest_log_ = (oldest_log_ + 1) % HISTORY_CAPACITY;
        }
    }
    
    // Write to console if level is high enough
    if (console_enabled_ && level >= console_min_level_) {
        writeToConsole(log_msg);
    }
    
    // Write to file if level is high enough and file is enabled
    if (file_enabled_ && level >= file_min_level_ && log_file_.is_open()) {
        writeToFile(log_msg);
    }
    
    // Notify handlers
    notifyHandlers(log_msg);
}

// Log an error message from ErrorInfo
void Logger::logError(const ErrorInfo& error) {
    LogLevel level = errorSeverityToLogLevel(error.severity);
    
    std::string context_str;
    for (const auto& ctx : error.context) {
        context_str += " [" + ctx.first + "=" + ctx.second + "]";
    }
    
    std::string msg = "Error " + std::to_string(static_cast<int>(error.code)) 
                    + ": " + error.message + context_str;
    
    log(level, error.source, msg, error.file, error.line, error.function);
}

// Set the minimum log level for a specific destination
void Logger::setMinLogLevel(LogDestination destination, LogLevel level) {
    switch (destination) {
        case LogDestination::CONSOLE:
            console_min_level_ = level;
            break;
        case LogDestination::FILE:
            file_min_level_ = level;
            break;
        case LogDestination::SYSLOG:
        case LogDestination::CUSTOM:
            // Not implemented
            break;
    }
}

// Get the minimum log level for a specific destination
LogLevel Logger::getMinLogLevel(LogDestination destination) const {
    switch (destination) {
        case LogDestination::CONSOLE:
            return console_min_level_;
        case LogDestination::FILE:
            return file_min_level_;
        case LogDestination::SYSLOG:
        case LogDestination::CUSTOM:
        default:
            return LogLevel::INFO;  // Default
    }
}

// Add a custom log handler
int Logger::addLogHandler(LogHandler handler, LogLevel min_level) {
    if (!handler) {
        return -1;  // Invalid handler
    }
    
    std::lock_guard<std::mutex> lock(mutex_);
    
    int id = next_handler_id_++;
    handlers_[id] = std::make_pair(handler, min_level);
    
    return id;
}

// Remove a custom log handler
bool Logger::removeLogHandler(int handler_id) {
    std::lock_guard<std::mutex> lock(mutex_);
    
    auto it = handlers_.find(handler_id);
    if (it != handlers_.end()) {
        handlers_.erase(it);
        return true;
    }
    
    return false;
}

// Set the log file path
StatusCode Logger::setLogFile(const std::string& file_path) {
    // Close current file if open
    if (log_file_.is_open()) {
        log_file_.close();
    }
    
    log_file_path_ = file_path;
    
    // Open new file if path is not empty
    if (!file_path.empty()) {
        log_file_.open(file_path, std::ios::out | std::ios::app);
        
        if (!log_file_.is_open()) {
            return StatusCode::ERROR_GENERAL;
        }
    }
    
    return StatusCode::OK;
}

// Enable or disable console logging
void Logger::setConsoleLogging(bool enabled) {
    console_enabled_ = enabled;
}

// Enable or disable file logging
void Logger::setFileLogging(bool enabled) {
    file_enabled_ = enabled;
}

// Get recent log messages
std::vector<LogMessage> Logger::getRecentLogs(size_t max_count) const {
    std::lock_guard<std::mutex> lock(mutex_);
    
    if (recent_logs_.empty()) {
        return {};
    }
    
    const size_t size = recent_logs_.size();
    const size_t count = std::min(max_count, size);
    std::vector<LogMessage> result;
    result.reserve(count);
    for (size_t i = size - count; i < size; ++i) {
        result.push_back(recent_logs_[(oldest_log_ + i) % size]);
    }
    return result;
}

// Flush log buffers
void Logger::flush() {
    if (log_file_.is_open()) {
        log_file_.flush();
    }
}

// Format a log message for output
std::string Logger::formatLogMessage(const LogMessage& message) const {
    std::ostringstream oss;
    
    // Add timestamp
    auto now = std::chrono::system_clock::now();
    auto now_time_t = std::chrono::system_clock::to_time_t(now);
    auto now_tm = std::localtime(&now_time_t);
    
    oss << std::setfill('0') 
        << std::setw(4) << (now_tm->tm_year + 1900) << "-"
        << std::setw(2) << (now_tm->tm_mon + 1) << "-"
        << std::setw(2) << now_tm->tm_mday << " "
        << std::setw(2) << now_tm->tm_hour << ":"
        << std::setw(2) << now_tm->tm_min << ":"
        << std::setw(2) << now_tm->tm_sec << " ";
    
    // Add level and subsystem
    oss << "[" << logLevelToString(message.level) << "] "
        << "[" << subsystemToString(message.source) << "] ";
    
    // Add message
    oss << message.message;
    
    // Add file/line information for higher severity logs
    if (message.level >= LogLevel::WARNING && !message.file.empty()) {
        oss << " (" << message.file;
        if (message.line > 0) {
            oss << ":" << message.line;
        }
        oss << ")";
    }
    
    // Add context if available
    if (!message.context.empty()) {
        for (const auto& ctx : message.context) {
            oss << " [" << ctx.first << "=" << ctx.second << "]";
        }
    }
    
    return oss.str();
}

// Write a log message to the console
void Logger::writeToConsole(const LogMessage& message) {
    std::string formatted = formatLogMessage(message);
    
    // Use appropriate output stream based on level
    if (message.level >= LogLevel::WARNING) {
        std::cerr << formatted << std::endl;
    } else {
        std::cout << formatted << std::endl;
    }
}

// Write a log message to the log file
void Logger::writeToFile(const LogMessage& message) {
    if (!log_file_.is_open()) {
        return;
    }
    
    std::string formatted = formatLogMessage(message);
    log_file_ << formatted << std::endl;
}

// Notify all handlers about a new log message
void Logger::notifyHandlers(const LogMessage& message) {
    // Make a copy of handlers to avoid holding the lock during callbacks
    std::unordered_map<int, std::pair<LogHandler, LogLevel>> handlers_copy;
    
    {
        std::lock_guard<std::mutex> lock(mutex_);
        handlers_copy = handlers_;
    }
    
    // Invoke each handler if log level meets minimum threshold
    for (const auto& handler_entry : handlers_copy) {
        const auto& handler = handler_entry.second.first;
        const auto& min_level = handler_entry.second.second;
        
        if (message.level >= min_level) {
            try {
                handler(message);
            } catch (const std::exception& e) {
                // Log callback failure but continue with other handlers
                std::cerr << "Error in log handler: " << e.what() << std::endl;
            }
        }
    }
}

} // namespace ap
