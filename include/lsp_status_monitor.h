#ifndef LSP_STATUS_MONITOR_H
#define LSP_STATUS_MONITOR_H

#include "loadable_software_parts_manager.h"
#include "lsp_safe_loader.h"
#include <chrono>
#include <vector>
#include <map>
#include <memory>
#include <functional>

namespace autopilot {

enum class LSPHealthStatus {
    HEALTHY,           // All systems nominal
    DEGRADED,          // Some non-critical issues
    WARNING,           // Issues requiring attention
    CRITICAL,          // Critical issues detected
    FAILED,            // System failure
    UNKNOWN            // Status cannot be determined
};

enum class LSPEventType {
    LOAD_STARTED,
    LOAD_COMPLETED,
    LOAD_FAILED,
    VERIFICATION_PASSED,
    VERIFICATION_FAILED,
    ROLLBACK_INITIATED,
    ROLLBACK_COMPLETED,
    WATCHDOG_TRIGGERED,
    SIGNATURE_VERIFIED,
    SIGNATURE_INVALID,
    VERSION_CONFLICT,
    DEPENDENCY_MISSING,
    MEMORY_ALLOCATED,
    MEMORY_RELEASED,
    BACKUP_CREATED,
    BACKUP_RESTORED
};

struct LSPEvent {
    LSPEventType type;
    std::chrono::system_clock::time_point timestamp;
    std::string part_number;
    std::string description;
    std::map<std::string, std::string> metadata;
    LSPLoadStatus load_status{LSPLoadStatus::NOT_STARTED};
    LSPErrorCode error_code{LSPErrorCode::NONE};
};

struct LSPHealthMetrics {
    uint32_t total_loads_attempted{0};
    uint32_t successful_loads{0};
    uint32_t failed_loads{0};
    uint32_t rollbacks_performed{0};
    uint32_t verification_failures{0};
    uint32_t signature_failures{0};
    std::chrono::milliseconds average_load_time{0};
    std::chrono::milliseconds longest_load_time{0};
    std::chrono::system_clock::time_point last_successful_load;
    std::chrono::system_clock::time_point last_failed_load;
};

struct LSPSystemReport {
    LSPHealthStatus overall_health{LSPHealthStatus::UNKNOWN};
    std::map<std::string, LSPHealthStatus> component_health;
    LSPHealthMetrics metrics;
    std::vector<LSPEvent> recent_events;
    std::vector<std::string> active_warnings;
    std::vector<std::string> recommendations;
    std::chrono::system_clock::time_point report_generated;
};

class LSPStatusMonitor {
public:
    using EventCallback = std::function<void(const LSPEvent&)>;
    using HealthChangeCallback = std::function<void(LSPHealthStatus old_status, 
                                                    LSPHealthStatus new_status)>;
    
    LSPStatusMonitor();
    ~LSPStatusMonitor();
    
    // Event recording
    void recordEvent(const LSPEvent& event);
    void recordLoadStart(const std::string& part_number);
    void recordLoadComplete(const std::string& part_number, 
                          const LSPLoadResult& result);
    void recordVerificationResult(const std::string& part_number, bool passed);
    void recordRollback(const std::string& part_number, bool success);
    
    // Health monitoring
    LSPHealthStatus getOverallHealth() const;
    LSPHealthStatus getComponentHealth(const std::string& component) const;
    LSPHealthMetrics getHealthMetrics() const;
    
    // Reporting
    LSPSystemReport generateSystemReport() const;
    bool exportReport(const std::string& output_path, 
                     const std::string& format = "json") const;
    
    // Real-time monitoring
    void startMonitoring();
    void stopMonitoring();
    bool isMonitoring() const;
    
    // Thresholds and alerts
    struct AlertThresholds {
        uint32_t max_consecutive_failures{3};
        uint32_t max_rollbacks_per_hour{2};
        uint32_t max_verification_failures{5};
        std::chrono::milliseconds max_load_duration{300000}; // 5 minutes
        float failure_rate_threshold{0.1f}; // 10% failure rate
    };
    
    void setAlertThresholds(const AlertThresholds& thresholds);
    AlertThresholds getAlertThresholds() const;
    
    // Callbacks
    void setEventCallback(EventCallback callback);
    void setHealthChangeCallback(HealthChangeCallback callback);
    
    // Event history
    std::vector<LSPEvent> getEventHistory(
        std::chrono::system_clock::time_point since = {}) const;
    std::vector<LSPEvent> getEventsByType(LSPEventType type) const;
    std::vector<LSPEvent> getEventsByPartNumber(const std::string& part_number) const;
    
    // Diagnostics
    struct DiagnosticInfo {
        std::map<std::string, std::string> system_info;
        std::map<std::string, uint64_t> memory_usage;
        std::map<std::string, std::chrono::milliseconds> timing_info;
        std::vector<std::string> active_processes;
        std::vector<std::string> error_logs;
    };
    
    DiagnosticInfo runDiagnostics() const;
    bool exportDiagnostics(const std::string& output_path) const;
    
    // Integration with other systems
    void registerWithMaintenanceComputer();
    void registerWithFlightDataRecorder();
    
    // Predictive analysis
    struct PredictiveAnalysis {
        float failure_probability{0.0f};
        std::vector<std::string> risk_factors;
        std::chrono::system_clock::time_point next_maintenance_due;
        std::map<std::string, float> component_reliability;
    };
    
    PredictiveAnalysis analyzeTrends() const;
    
private:
    class Impl;
    std::unique_ptr<Impl> pImpl;
};

// Real-time dashboard for monitoring LSP operations
class LSPDashboard {
public:
    struct DashboardData {
        LSPHealthStatus current_health;
        LoadPhase current_load_phase;
        LoadProgress current_load_progress;
        std::vector<LSPEvent> recent_events;
        LSPHealthMetrics metrics;
        std::map<std::string, std::string> system_status;
    };
    
    LSPDashboard();
    ~LSPDashboard();
    
    // Dashboard operations
    void start();
    void stop();
    void refresh();
    
    // Data access
    DashboardData getCurrentData() const;
    
    // Configuration
    void setRefreshInterval(std::chrono::milliseconds interval);
    void enableAutoRefresh(bool enable);
    
    // Export
    bool exportSnapshot(const std::string& output_path) const;
    
private:
    class Impl;
    std::unique_ptr<Impl> pImpl;
};

// Alert manager for LSP system
class LSPAlertManager {
public:
    enum class AlertSeverity {
        INFO,
        WARNING,
        ERROR,
        CRITICAL
    };
    
    struct Alert {
        std::string id;
        AlertSeverity severity;
        std::string title;
        std::string description;
        std::chrono::system_clock::time_point created;
        bool acknowledged{false};
        std::map<std::string, std::string> context;
    };
    
    using AlertCallback = std::function<void(const Alert&)>;
    
    LSPAlertManager();
    ~LSPAlertManager();
    
    // Alert management
    void raiseAlert(const Alert& alert);
    void acknowledgeAlert(const std::string& alert_id);
    void clearAlert(const std::string& alert_id);
    
    // Alert queries
    std::vector<Alert> getActiveAlerts() const;
    std::vector<Alert> getAlertsBySeverity(AlertSeverity severity) const;
    
    // Callbacks
    void setAlertCallback(AlertCallback callback);
    
    // Configuration
    void enableAlertType(LSPEventType event_type, AlertSeverity severity);
    void disableAlertType(LSPEventType event_type);
    
private:
    class Impl;
    std::unique_ptr<Impl> pImpl;
};

// Factory for creating monitoring systems
class MonitoringFactory {
public:
    static std::unique_ptr<LSPStatusMonitor> createStandardMonitor();
    static std::unique_ptr<LSPStatusMonitor> createEnhancedMonitor();
    static std::unique_ptr<LSPDashboard> createDashboard();
    static std::unique_ptr<LSPAlertManager> createAlertManager();
};

}  // namespace autopilot

#endif  // LSP_STATUS_MONITOR_H