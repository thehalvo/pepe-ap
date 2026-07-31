#ifndef COORDINATION_HEALTH_MONITOR_H
#define COORDINATION_HEALTH_MONITOR_H

#include "cross_system_coordination_framework.h"
#include <memory>
#include <chrono>
#include <vector>
#include <map>
#include <atomic>
#include <functional>

namespace ap {

/**
 * @brief Health status of coordination
 */
enum class CoordinationHealthStatus {
    HEALTHY,              // All systems coordinating properly
    DEGRADED,            // Some issues but functional
    CRITICAL,            // Major issues affecting safety
    FAILED               // Coordination failure
};

/**
 * @brief Coordination health event
 */
struct CoordinationHealthEvent {
    std::chrono::steady_clock::time_point timestamp;
    CoordinationHealthStatus status;
    std::string affected_system;
    std::string event_description;
    std::map<std::string, double> metrics;
    bool safety_impact;
};

/**
 * @brief Coordination performance thresholds
 */
struct CoordinationThresholds {
    std::chrono::milliseconds max_latency{50};         // Maximum coordination latency
    double min_success_rate = 0.99;                    // Minimum success rate
    double max_conflict_rate = 0.01;                   // Maximum conflict rate
    std::chrono::seconds max_system_silence{2};        // Maximum time without update
    size_t max_consecutive_failures = 3;               // Maximum consecutive failures
    double min_sensor_agreement = 0.95;                // Minimum sensor agreement rate
};

/**
 * @brief System coordination health metrics
 */
struct SystemCoordinationHealth {
    std::string system_id;
    CoordinationHealthStatus status;
    std::chrono::steady_clock::time_point last_successful_coordination;
    size_t consecutive_failures;
    double success_rate;
    double average_latency_ms;
    std::map<std::string, size_t> conflict_counts; // With other systems
    bool is_responsive;
};

/**
 * @brief Coordination Health Monitor
 *
 * Monitors the health and performance of the cross-system coordination
 * framework to ensure all systems are properly coordinating and meeting
 * timing requirements per DO-178C.
 *
 * Key features:
 * - Real-time health monitoring
 * - Performance tracking
 * - Anomaly detection
 * - Automatic degradation handling
 * - Health reporting for certification
 * - Recovery recommendations
 *
 * DAL: A (critical for system integration safety)
 */
class CoordinationHealthMonitor {
public:
    /**
     * @brief Configuration
     */
    struct Configuration {
        CoordinationThresholds thresholds;
        std::chrono::milliseconds monitoring_interval{100};
        bool enable_auto_recovery = true;
        bool enable_predictive_health = true;
        bool enable_detailed_logging = true;
        size_t health_history_size = 1000;
    };

    /**
     * @brief Constructor
     * @param framework Coordination framework to monitor
     * @param config Configuration
     */
    CoordinationHealthMonitor(
        std::shared_ptr<CrossSystemCoordinationFramework> framework);

    CoordinationHealthMonitor(
        std::shared_ptr<CrossSystemCoordinationFramework> framework,
        const Configuration& config);

    ~CoordinationHealthMonitor();

    /**
     * @brief Start health monitoring
     * @return Status code
     */
    StatusCode startMonitoring();

    /**
     * @brief Stop health monitoring
     */
    void stopMonitoring();

    /**
     * @brief Get overall coordination health
     * @return Health status
     */
    CoordinationHealthStatus getOverallHealth() const;

    /**
     * @brief Get health status for specific system
     * @param system_id System identifier
     * @return System health metrics
     */
    SystemCoordinationHealth getSystemHealth(const std::string& system_id) const;

    /**
     * @brief Get all system health statuses
     * @return Map of system health
     */
    std::map<std::string, SystemCoordinationHealth> getAllSystemHealth() const;

    /**
     * @brief Get recent health events
     * @param count Number of events to retrieve
     * @return Vector of health events
     */
    std::vector<CoordinationHealthEvent> getRecentHealthEvents(size_t count = 10) const;

    /**
     * @brief Check if specific coordination is healthy
     * @param system1 First system
     * @param system2 Second system
     * @return true if coordination healthy
     */
    bool isCoordinationHealthy(const std::string& system1, const std::string& system2) const;

    /**
     * @brief Get health report
     * @return Detailed health report
     */
    std::string generateHealthReport() const;

    /**
     * @brief Get recovery recommendations
     * @return Vector of recommended actions
     */
    std::vector<std::string> getRecoveryRecommendations() const;

    /**
     * @brief Register health event callback
     * @param callback Callback function
     */
    void registerHealthCallback(
        std::function<void(const CoordinationHealthEvent&)> callback);

    /**
     * @brief Force health check
     * @return Current health status
     */
    CoordinationHealthStatus performHealthCheck();

    /**
     * @brief Get performance trends
     * @return Map of metric name to trend data
     */
    std::map<std::string, std::vector<double>> getPerformanceTrends() const;

    /**
     * @brief Check if monitoring is active
     * @return true if monitoring
     */
    bool isMonitoring() const { return monitoring_active_.load(); }

private:
    /**
     * @brief Main monitoring loop
     */
    void monitoringLoop();

    /**
     * @brief Update system health metrics
     * @param system_id System to update
     */
    void updateSystemHealth(const std::string& system_id);

    /**
     * @brief Detect coordination anomalies
     * @return Vector of detected anomalies
     */
    std::vector<CoordinationHealthEvent> detectAnomalies();

    /**
     * @brief Calculate overall health from system health
     * @return Overall health status
     */
    CoordinationHealthStatus calculateOverallHealth() const;

    /**
     * @brief Check timing compliance
     * @param metrics Framework metrics
     * @return true if timing compliant
     */
    bool checkTimingCompliance(const std::map<std::string, double>& metrics) const;

    /**
     * @brief Check conflict rates
     * @return true if conflict rates acceptable
     */
    bool checkConflictRates() const;

    /**
     * @brief Attempt automatic recovery
     * @param issue Detected issue
     * @return true if recovery successful
     */
    bool attemptAutoRecovery(const CoordinationHealthEvent& issue);

    /**
     * @brief Update performance trends
     */
    void updatePerformanceTrends();

    /**
     * @brief Predict health issues
     * @return Predicted issues
     */
    std::vector<CoordinationHealthEvent> predictHealthIssues() const;

    /**
     * @brief Record health event
     * @param event Health event
     */
    void recordHealthEvent(const CoordinationHealthEvent& event);

    /**
     * @brief Notify callbacks
     * @param event Health event
     */
    void notifyCallbacks(const CoordinationHealthEvent& event);

    // Framework and configuration
    std::shared_ptr<CrossSystemCoordinationFramework> framework_;
    Configuration config_;

    // Monitoring state
    std::atomic<bool> monitoring_active_;
    std::unique_ptr<std::thread> monitoring_thread_;

    // Health tracking
    std::map<std::string, SystemCoordinationHealth> system_health_;
    std::vector<CoordinationHealthEvent> health_history_;
    CoordinationHealthStatus overall_health_;

    // Performance tracking
    std::map<std::string, std::vector<double>> performance_trends_;
    std::chrono::steady_clock::time_point last_check_time_;

    // Recovery tracking
    std::map<std::string, std::chrono::steady_clock::time_point> recovery_attempts_;
    std::vector<std::string> current_recommendations_;

    // Callbacks
    std::vector<std::function<void(const CoordinationHealthEvent&)>> callbacks_;

    // Thread safety
    mutable std::mutex mutex_;

    // Metrics
    struct HealthMetrics {
        size_t total_health_checks;
        size_t health_issues_detected;
        size_t auto_recoveries_attempted;
        size_t auto_recoveries_successful;
        size_t critical_events;
        double average_health_check_time_ms;
    } metrics_;
};

/**
 * @brief Coordination diagnostics tool
 */
class CoordinationDiagnostics {
public:
    /**
     * @brief Run comprehensive diagnostics
     * @param framework Framework to diagnose
     * @return Diagnostic report
     */
    static std::string runComprehensiveDiagnostics(
        std::shared_ptr<CrossSystemCoordinationFramework> framework);

    /**
     * @brief Test coordination between specific systems
     * @param framework Framework
     * @param system1 First system
     * @param system2 Second system
     * @return Test results
     */
    static std::map<std::string, bool> testSystemCoordination(
        std::shared_ptr<CrossSystemCoordinationFramework> framework,
        const std::string& system1,
        const std::string& system2);

    /**
     * @brief Measure coordination latency
     * @param framework Framework
     * @param iterations Number of test iterations
     * @return Latency statistics
     */
    static std::map<std::string, double> measureCoordinationLatency(
        std::shared_ptr<CrossSystemCoordinationFramework> framework,
        size_t iterations = 100);

    /**
     * @brief Stress test coordination
     * @param framework Framework
     * @param duration Test duration
     * @return Stress test results
     */
    static std::map<std::string, double> stressTestCoordination(
        std::shared_ptr<CrossSystemCoordinationFramework> framework,
        std::chrono::seconds duration);
};

/**
 * @brief Factory to create health monitor
 */
std::unique_ptr<CoordinationHealthMonitor> createHealthMonitor(
    std::shared_ptr<CrossSystemCoordinationFramework> framework,
    const CoordinationHealthMonitor::Configuration& config =
        CoordinationHealthMonitor::Configuration{});

} // namespace ap

#endif // COORDINATION_HEALTH_MONITOR_H