#include "lsp_status_monitor.h"
#include "maintenance_computer_interface.h"
#include "flight_data_recorder_interface.h"
#include <algorithm>
#include <numeric>
#include <fstream>
#include <json/json.h>
#include <thread>

namespace autopilot {

class LSPStatusMonitor::Impl {
public:
    Impl() : monitoring_active_(false) {
        initializeThresholds();
    }
    
    ~Impl() {
        if (monitoring_active_) {
            stopMonitoring();
        }
    }
    
    void recordEvent(const LSPEvent& event) {
        std::lock_guard<std::mutex> lock(mutex_);
        
        // Add to event history
        event_history_.push_back(event);
        
        // Limit history size
        if (event_history_.size() > max_event_history_) {
            event_history_.erase(event_history_.begin());
        }
        
        // Update metrics based on event type
        updateMetrics(event);
        
        // Check for health status changes
        LSPHealthStatus old_health = current_health_;
        evaluateHealth();
        
        if (old_health != current_health_ && health_change_callback_) {
            health_change_callback_(old_health, current_health_);
        }
        
        // Trigger event callback
        if (event_callback_) {
            event_callback_(event);
        }
        
        // Check alert conditions
        checkAlertConditions(event);
    }
    
    void recordLoadStart(const std::string& part_number) {
        LSPEvent event;
        event.type = LSPEventType::LOAD_STARTED;
        event.timestamp = std::chrono::system_clock::now();
        event.part_number = part_number;
        event.description = "Load started for " + part_number;
        
        load_start_times_[part_number] = event.timestamp;
        metrics_.total_loads_attempted++;
        
        recordEvent(event);
    }
    
    void recordLoadComplete(const std::string& part_number, 
                          const LSPLoadResult& result) {
        LSPEvent event;
        event.timestamp = std::chrono::system_clock::now();
        event.part_number = part_number;
        event.load_status = result.status;
        event.error_code = result.error_code;
        
        if (result.status == LSPLoadStatus::COMPLETED) {
            event.type = LSPEventType::LOAD_COMPLETED;
            event.description = "Load completed successfully for " + part_number;
            metrics_.successful_loads++;
            metrics_.last_successful_load = event.timestamp;
            
            // Calculate load time
            auto it = load_start_times_.find(part_number);
            if (it != load_start_times_.end()) {
                auto load_time = std::chrono::duration_cast<std::chrono::milliseconds>(
                    event.timestamp - it->second);
                updateLoadTimeMetrics(load_time);
                event.metadata["load_time_ms"] = std::to_string(load_time.count());
            }
            
        } else {
            event.type = LSPEventType::LOAD_FAILED;
            event.description = "Load failed for " + part_number + ": " + result.error_message;
            metrics_.failed_loads++;
            metrics_.last_failed_load = event.timestamp;
            
            consecutive_failures_++;
        }
        
        recordEvent(event);
    }
    
    void recordVerificationResult(const std::string& part_number, bool passed) {
        LSPEvent event;
        event.timestamp = std::chrono::system_clock::now();
        event.part_number = part_number;
        
        if (passed) {
            event.type = LSPEventType::VERIFICATION_PASSED;
            event.description = "Verification passed for " + part_number;
        } else {
            event.type = LSPEventType::VERIFICATION_FAILED;
            event.description = "Verification failed for " + part_number;
            metrics_.verification_failures++;
        }
        
        recordEvent(event);
    }
    
    LSPHealthStatus getOverallHealth() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return current_health_;
    }
    
    LSPHealthMetrics getHealthMetrics() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return metrics_;
    }
    
    LSPSystemReport generateSystemReport() const {
        std::lock_guard<std::mutex> lock(mutex_);
        
        LSPSystemReport report;
        report.overall_health = current_health_;
        report.metrics = metrics_;
        report.report_generated = std::chrono::system_clock::now();
        
        // Get recent events (last 50)
        size_t start_idx = event_history_.size() > 50 ? event_history_.size() - 50 : 0;
        report.recent_events = std::vector<LSPEvent>(
            event_history_.begin() + start_idx, event_history_.end());
        
        // Evaluate component health
        evaluateComponentHealth(report.component_health);
        
        // Generate warnings
        generateWarnings(report.active_warnings);
        
        // Generate recommendations
        generateRecommendations(report.recommendations);
        
        return report;
    }
    
    bool exportReport(const std::string& output_path, const std::string& format) const {
        auto report = generateSystemReport();
        
        if (format == "json") {
            Json::Value root;
            
            // Overall health
            root["overall_health"] = healthStatusToString(report.overall_health);
            root["report_generated"] = static_cast<Json::Int64>(std::chrono::system_clock::to_time_t(
                report.report_generated));
            
            // Metrics
            Json::Value metrics;
            metrics["total_loads_attempted"] = report.metrics.total_loads_attempted;
            metrics["successful_loads"] = report.metrics.successful_loads;
            metrics["failed_loads"] = report.metrics.failed_loads;
            metrics["rollbacks_performed"] = report.metrics.rollbacks_performed;
            metrics["verification_failures"] = report.metrics.verification_failures;
            metrics["signature_failures"] = report.metrics.signature_failures;
            metrics["average_load_time_ms"] = report.metrics.average_load_time.count();
            metrics["longest_load_time_ms"] = report.metrics.longest_load_time.count();
            root["metrics"] = metrics;
            
            // Component health
            Json::Value components;
            for (const auto& [comp, health] : report.component_health) {
                components[comp] = healthStatusToString(health);
            }
            root["component_health"] = components;
            
            // Recent events
            Json::Value events(Json::arrayValue);
            for (const auto& event : report.recent_events) {
                Json::Value evt;
                evt["type"] = eventTypeToString(event.type);
                evt["timestamp"] = static_cast<Json::Int64>(std::chrono::system_clock::to_time_t(event.timestamp));
                evt["part_number"] = event.part_number;
                evt["description"] = event.description;
                events.append(evt);
            }
            root["recent_events"] = events;
            
            // Warnings and recommendations
            Json::Value warnings(Json::arrayValue);
            for (const auto& warning : report.active_warnings) {
                warnings.append(warning);
            }
            root["active_warnings"] = warnings;
            
            Json::Value recommendations(Json::arrayValue);
            for (const auto& rec : report.recommendations) {
                recommendations.append(rec);
            }
            root["recommendations"] = recommendations;
            
            // Write to file
            std::ofstream file(output_path);
            if (file.is_open()) {
                Json::StreamWriterBuilder builder;
                std::unique_ptr<Json::StreamWriter> writer(builder.newStreamWriter());
                writer->write(root, &file);
                file.close();
                return true;
            }
        }
        
        return false;
    }
    
    void startMonitoring() {
        if (monitoring_active_) {
            return;
        }
        
        monitoring_active_ = true;
        monitoring_thread_ = std::thread([this]() {
            while (monitoring_active_) {
                // Periodic health evaluation
                evaluateHealth();
                
                // Check for stale events
                checkForStaleEvents();
                
                // Sleep for monitoring interval
                std::this_thread::sleep_for(std::chrono::seconds(5));
            }
        });
    }
    
    void stopMonitoring() {
        monitoring_active_ = false;
        if (monitoring_thread_.joinable()) {
            monitoring_thread_.join();
        }
    }
    
    void registerWithMaintenanceComputer() {
        auto& cmc = MaintenanceComputerInterface::getInstance();
        
        cmc.registerSystemStatusProvider("LSP_STATUS_MONITOR",
            [this]() -> MaintenanceComputerInterface::SystemHealthSnapshot {
                MaintenanceComputerInterface::SystemHealthSnapshot snapshot;
                snapshot.system_name = "LSP_STATUS_MONITOR";
                snapshot.timestamp = std::chrono::system_clock::now();
                
                // Map health status
                switch (current_health_) {
                    case LSPHealthStatus::HEALTHY:
                    case LSPHealthStatus::DEGRADED:
                        snapshot.overall_health = 
                            MaintenanceComputerInterface::HealthStatus::OPERATIONAL;
                        break;
                    case LSPHealthStatus::WARNING:
                        snapshot.overall_health = 
                            MaintenanceComputerInterface::HealthStatus::DEGRADED;
                        break;
                    case LSPHealthStatus::CRITICAL:
                    case LSPHealthStatus::FAILED:
                        snapshot.overall_health = 
                            MaintenanceComputerInterface::HealthStatus::FAILED;
                        break;
                    default:
                        snapshot.overall_health = 
                            MaintenanceComputerInterface::HealthStatus::DEGRADED;
                }
                
                // Add parameters
                snapshot.parameters["total_loads"] = 
                    std::to_string(metrics_.total_loads_attempted);
                snapshot.parameters["success_rate"] = 
                    std::to_string(calculateSuccessRate());
                snapshot.parameters["recent_failures"] = 
                    std::to_string(metrics_.failed_loads);
                
                return snapshot;
            });
    }
    
    void registerWithFlightDataRecorder() {
        auto& fdr = FlightDataRecorderInterface::getInstance();
        
        // Register LSP health as FDR parameter
        fdr.defineParameter("LSP_HEALTH_STATUS", 
            FlightDataRecorderInterface::ParameterType::SUPPLEMENTAL);
        fdr.defineParameter("LSP_LOAD_COUNT",
            FlightDataRecorderInterface::ParameterType::SUPPLEMENTAL);
        fdr.defineParameter("LSP_FAILURE_COUNT",
            FlightDataRecorderInterface::ParameterType::SUPPLEMENTAL);
    }
    
    PredictiveAnalysis analyzeTrends() const {
        std::lock_guard<std::mutex> lock(mutex_);
        
        PredictiveAnalysis analysis;
        
        // Calculate failure probability based on recent trends
        if (metrics_.total_loads_attempted > 0) {
            float recent_failure_rate = calculateRecentFailureRate();
            analysis.failure_probability = recent_failure_rate;
            
            // Identify risk factors
            if (recent_failure_rate > 0.1f) {
                analysis.risk_factors.push_back("High recent failure rate");
            }
            
            if (metrics_.verification_failures > thresholds_.max_verification_failures) {
                analysis.risk_factors.push_back("Excessive verification failures");
            }
            
            if (consecutive_failures_ >= thresholds_.max_consecutive_failures) {
                analysis.risk_factors.push_back("Multiple consecutive failures");
            }
        }
        
        // Estimate next maintenance
        auto days_since_last_success = std::chrono::duration_cast<std::chrono::hours>(
            std::chrono::system_clock::now() - metrics_.last_successful_load).count() / 24;
        
        if (days_since_last_success > 30) {
            analysis.next_maintenance_due = std::chrono::system_clock::now();
        } else {
            analysis.next_maintenance_due = metrics_.last_successful_load + 
                                           std::chrono::hours(24 * 30);
        }
        
        return analysis;
    }
    
private:
    mutable std::mutex mutex_;
    LSPHealthStatus current_health_{LSPHealthStatus::UNKNOWN};
    LSPHealthMetrics metrics_;
    std::vector<LSPEvent> event_history_;
    std::map<std::string, LSPHealthStatus> component_health_;
    
    EventCallback event_callback_;
    HealthChangeCallback health_change_callback_;
    
    AlertThresholds thresholds_;
    std::atomic<bool> monitoring_active_;
    std::thread monitoring_thread_;
    
    std::map<std::string, std::chrono::system_clock::time_point> load_start_times_;
    uint32_t consecutive_failures_{0};
    std::vector<std::chrono::milliseconds> recent_load_times_;
    
    static constexpr size_t max_event_history_ = 1000;
    static constexpr size_t max_recent_load_times_ = 100;
    
    void initializeThresholds() {
        thresholds_.max_consecutive_failures = 3;
        thresholds_.max_rollbacks_per_hour = 2;
        thresholds_.max_verification_failures = 5;
        thresholds_.max_load_duration = std::chrono::milliseconds(300000);
        thresholds_.failure_rate_threshold = 0.1f;
    }
    
    void updateMetrics(const LSPEvent& event) {
        switch (event.type) {
            case LSPEventType::ROLLBACK_COMPLETED:
                metrics_.rollbacks_performed++;
                break;
            case LSPEventType::SIGNATURE_INVALID:
                metrics_.signature_failures++;
                break;
            case LSPEventType::LOAD_COMPLETED:
                consecutive_failures_ = 0;
                break;
            default:
                break;
        }
    }
    
    void updateLoadTimeMetrics(std::chrono::milliseconds load_time) {
        recent_load_times_.push_back(load_time);
        if (recent_load_times_.size() > max_recent_load_times_) {
            recent_load_times_.erase(recent_load_times_.begin());
        }
        
        // Update average
        if (!recent_load_times_.empty()) {
            auto sum = std::accumulate(recent_load_times_.begin(), 
                                     recent_load_times_.end(),
                                     std::chrono::milliseconds(0));
            metrics_.average_load_time = sum / recent_load_times_.size();
        }
        
        // Update longest
        if (load_time > metrics_.longest_load_time) {
            metrics_.longest_load_time = load_time;
        }
    }
    
    void evaluateHealth() {
        LSPHealthStatus new_health = LSPHealthStatus::HEALTHY;
        
        // Check failure rate
        float failure_rate = calculateFailureRate();
        if (failure_rate > thresholds_.failure_rate_threshold) {
            new_health = std::max(new_health, LSPHealthStatus::WARNING);
        }
        
        // Check consecutive failures
        if (consecutive_failures_ >= thresholds_.max_consecutive_failures) {
            new_health = std::max(new_health, LSPHealthStatus::CRITICAL);
        }
        
        // Check recent rollbacks
        uint32_t recent_rollbacks = countRecentRollbacks();
        if (recent_rollbacks > thresholds_.max_rollbacks_per_hour) {
            new_health = std::max(new_health, LSPHealthStatus::WARNING);
        }
        
        // Check verification failures
        if (metrics_.verification_failures > thresholds_.max_verification_failures) {
            new_health = std::max(new_health, LSPHealthStatus::DEGRADED);
        }
        
        current_health_ = new_health;
    }
    
    void evaluateComponentHealth(std::map<std::string, LSPHealthStatus>& health) const {
        // Evaluate health of different components
        health["signature_verification"] = 
            metrics_.signature_failures > 0 ? LSPHealthStatus::WARNING : LSPHealthStatus::HEALTHY;
        
        health["load_performance"] = 
            metrics_.average_load_time > thresholds_.max_load_duration ? 
            LSPHealthStatus::DEGRADED : LSPHealthStatus::HEALTHY;
        
        health["version_management"] = LSPHealthStatus::HEALTHY;
        
        health["backup_system"] = LSPHealthStatus::HEALTHY;
    }
    
    void generateWarnings(std::vector<std::string>& warnings) const {
        if (consecutive_failures_ > 0) {
            warnings.push_back("Consecutive load failures detected: " + 
                             std::to_string(consecutive_failures_));
        }
        
        if (calculateFailureRate() > thresholds_.failure_rate_threshold) {
            warnings.push_back("High failure rate: " + 
                             std::to_string(calculateFailureRate() * 100) + "%");
        }
        
        if (metrics_.verification_failures > 0) {
            warnings.push_back("Verification failures detected: " + 
                             std::to_string(metrics_.verification_failures));
        }
    }
    
    void generateRecommendations(std::vector<std::string>& recommendations) const {
        if (consecutive_failures_ >= thresholds_.max_consecutive_failures) {
            recommendations.push_back("Perform system diagnostics to identify root cause");
            recommendations.push_back("Verify software package integrity");
        }
        
        if (metrics_.average_load_time > thresholds_.max_load_duration * 0.8) {
            recommendations.push_back("Consider optimizing load procedures");
            recommendations.push_back("Check system performance");
        }
    }
    
    void checkAlertConditions(const LSPEvent& event) {
        // Check for critical conditions that require alerts
        if (event.type == LSPEventType::WATCHDOG_TRIGGERED) {
            // Critical alert
        }
        
        if (consecutive_failures_ >= thresholds_.max_consecutive_failures) {
            // Warning alert
        }
    }
    
    void checkForStaleEvents() {
        // Check for loads that started but never completed
        auto now = std::chrono::system_clock::now();
        
        for (const auto& [part_number, start_time] : load_start_times_) {
            auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(
                now - start_time);
            
            if (elapsed > thresholds_.max_load_duration * 2) {
                // Stale load detected
                LSPEvent event;
                event.type = LSPEventType::LOAD_FAILED;
                event.timestamp = now;
                event.part_number = part_number;
                event.description = "Load timeout - no completion reported";
                event.error_code = LSPErrorCode::TIMEOUT;
                
                recordEvent(event);
                load_start_times_.erase(part_number);
            }
        }
    }
    
    float calculateFailureRate() const {
        if (metrics_.total_loads_attempted == 0) {
            return 0.0f;
        }
        return static_cast<float>(metrics_.failed_loads) / metrics_.total_loads_attempted;
    }
    
    float calculateSuccessRate() const {
        if (metrics_.total_loads_attempted == 0) {
            return 0.0f;
        }
        return static_cast<float>(metrics_.successful_loads) / metrics_.total_loads_attempted;
    }
    
    float calculateRecentFailureRate() const {
        // Calculate failure rate for last 10 loads
        int recent_count = 0;
        int recent_failures = 0;
        
        auto it = event_history_.rbegin();
        while (it != event_history_.rend() && recent_count < 10) {
            if (it->type == LSPEventType::LOAD_COMPLETED || 
                it->type == LSPEventType::LOAD_FAILED) {
                recent_count++;
                if (it->type == LSPEventType::LOAD_FAILED) {
                    recent_failures++;
                }
            }
            ++it;
        }
        
        return recent_count > 0 ? static_cast<float>(recent_failures) / recent_count : 0.0f;
    }
    
    uint32_t countRecentRollbacks() const {
        auto one_hour_ago = std::chrono::system_clock::now() - std::chrono::hours(1);
        
        return std::count_if(event_history_.begin(), event_history_.end(),
            [&](const LSPEvent& event) {
                return event.type == LSPEventType::ROLLBACK_COMPLETED &&
                       event.timestamp > one_hour_ago;
            });
    }
    
    std::string healthStatusToString(LSPHealthStatus status) const {
        switch (status) {
            case LSPHealthStatus::HEALTHY: return "HEALTHY";
            case LSPHealthStatus::DEGRADED: return "DEGRADED";
            case LSPHealthStatus::WARNING: return "WARNING";
            case LSPHealthStatus::CRITICAL: return "CRITICAL";
            case LSPHealthStatus::FAILED: return "FAILED";
            default: return "UNKNOWN";
        }
    }
    
    std::string eventTypeToString(LSPEventType type) const {
        switch (type) {
            case LSPEventType::LOAD_STARTED: return "LOAD_STARTED";
            case LSPEventType::LOAD_COMPLETED: return "LOAD_COMPLETED";
            case LSPEventType::LOAD_FAILED: return "LOAD_FAILED";
            case LSPEventType::VERIFICATION_PASSED: return "VERIFICATION_PASSED";
            case LSPEventType::VERIFICATION_FAILED: return "VERIFICATION_FAILED";
            case LSPEventType::ROLLBACK_INITIATED: return "ROLLBACK_INITIATED";
            case LSPEventType::ROLLBACK_COMPLETED: return "ROLLBACK_COMPLETED";
            case LSPEventType::WATCHDOG_TRIGGERED: return "WATCHDOG_TRIGGERED";
            case LSPEventType::SIGNATURE_VERIFIED: return "SIGNATURE_VERIFIED";
            case LSPEventType::SIGNATURE_INVALID: return "SIGNATURE_INVALID";
            case LSPEventType::VERSION_CONFLICT: return "VERSION_CONFLICT";
            case LSPEventType::DEPENDENCY_MISSING: return "DEPENDENCY_MISSING";
            case LSPEventType::MEMORY_ALLOCATED: return "MEMORY_ALLOCATED";
            case LSPEventType::MEMORY_RELEASED: return "MEMORY_RELEASED";
            case LSPEventType::BACKUP_CREATED: return "BACKUP_CREATED";
            case LSPEventType::BACKUP_RESTORED: return "BACKUP_RESTORED";
            default: return "UNKNOWN";
        }
    }
};

// Main class implementation
LSPStatusMonitor::LSPStatusMonitor() : pImpl(std::make_unique<Impl>()) {}
LSPStatusMonitor::~LSPStatusMonitor() = default;

void LSPStatusMonitor::recordEvent(const LSPEvent& event) {
    pImpl->recordEvent(event);
}

void LSPStatusMonitor::recordLoadStart(const std::string& part_number) {
    pImpl->recordLoadStart(part_number);
}

void LSPStatusMonitor::recordLoadComplete(const std::string& part_number,
                                        const LSPLoadResult& result) {
    pImpl->recordLoadComplete(part_number, result);
}

void LSPStatusMonitor::recordVerificationResult(const std::string& part_number, bool passed) {
    pImpl->recordVerificationResult(part_number, passed);
}

LSPHealthStatus LSPStatusMonitor::getOverallHealth() const {
    return pImpl->getOverallHealth();
}

LSPHealthMetrics LSPStatusMonitor::getHealthMetrics() const {
    return pImpl->getHealthMetrics();
}

LSPSystemReport LSPStatusMonitor::generateSystemReport() const {
    return pImpl->generateSystemReport();
}

bool LSPStatusMonitor::exportReport(const std::string& output_path, 
                                  const std::string& format) const {
    return pImpl->exportReport(output_path, format);
}

void LSPStatusMonitor::startMonitoring() {
    pImpl->startMonitoring();
}

void LSPStatusMonitor::stopMonitoring() {
    pImpl->stopMonitoring();
}

void LSPStatusMonitor::registerWithMaintenanceComputer() {
    pImpl->registerWithMaintenanceComputer();
}

void LSPStatusMonitor::registerWithFlightDataRecorder() {
    pImpl->registerWithFlightDataRecorder();
}

LSPStatusMonitor::PredictiveAnalysis LSPStatusMonitor::analyzeTrends() const {
    return pImpl->analyzeTrends();
}

}  // namespace autopilot
