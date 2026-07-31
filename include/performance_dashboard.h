#ifndef PERFORMANCE_DASHBOARD_H
#define PERFORMANCE_DASHBOARD_H

#include "performance_metrics.h"
#include "error_management.h"
#include "ap_types.h"
#ifdef WEBSOCKET_ENABLED
#include <websocketpp/config/asio_no_tls.hpp>
#include <websocketpp/server.hpp>
#endif
#include <json/json.h>
#include <thread>
#include <chrono>
#include <atomic>
#include <unordered_set>
#include <queue>
#include <functional>

namespace ap {

/**
 * @brief Real-time performance monitoring dashboard
 *
 * Provides real-time visualization of system performance metrics
 * through a web-based dashboard with WebSocket streaming
 *
 * DAL: E (monitoring/visualization only)
 */
class PerformanceDashboard {
public:
    /**
     * @brief Dashboard configuration
     */
    struct Config {
        uint16_t websocket_port = 8080;      // WebSocket server port
        uint16_t http_port = 8081;           // HTTP server port for UI
        std::string ui_root = "./dashboard"; // Root directory for UI files
        uint32_t update_interval_ms = 100;   // Metric update interval
        uint32_t history_window_ms = 60000;  // 1 minute of history
        bool auto_start = false;             // Auto-start on initialization
        size_t max_clients = 10;             // Maximum concurrent clients
        size_t queue_size = 1000;            // Message queue size
    };

    /**
     * @brief Dashboard metric categories
     */
    enum class MetricCategory {
        FCC_PERFORMANCE,        // Flight Control Computer metrics
        SENSOR_FUSION,         // Sensor data fusion metrics
        ENVELOPE_PROTECTION,   // Flight envelope protection metrics
        STALL_PROTECTION,     // Stall protection system metrics
        MODE_MANAGER,         // Autopilot mode manager metrics
        SYSTEM_HEALTH,        // Overall system health metrics
        COMPLIANCE            // DO-178C compliance metrics
    };

    /**
     * @brief Real-time metric update
     */
    struct MetricUpdate {
        TimePoint timestamp;
        MetricCategory category;
        std::string component;
        std::string metric_name;
        double value;
        MetricUnit unit;
        bool threshold_exceeded;
        ErrorSeverity severity;
    };

    /**
     * @brief System status summary
     */
    struct SystemStatus {
        bool fcc_nominal;
        bool sensors_nominal;
        bool envelope_protection_active;
        bool stall_protection_active;
        std::string current_mode;
        double cpu_utilization;
        double memory_usage_mb;
        uint32_t active_warnings;
        uint32_t active_cautions;
    };

    PerformanceDashboard();
    ~PerformanceDashboard();

    /**
     * @brief Initialize the dashboard with configuration
     * @param config Dashboard configuration
     * @return Status code indicating success or failure
     */
    StatusCode initialize(const Config& config);

    /**
     * @brief Start the dashboard servers
     * @return Status code indicating success or failure
     */
    StatusCode start();

    /**
     * @brief Stop the dashboard servers
     * @return Status code indicating success or failure
     */
    StatusCode stop();

    /**
     * @brief Check if dashboard is running
     * @return true if running, false otherwise
     */
    bool isRunning() const;

    /**
     * @brief Register a metric category for monitoring
     * @param category Metric category
     * @param components List of components to monitor
     * @return Status code indicating success or failure
     */
    StatusCode registerCategory(MetricCategory category,
                               const std::vector<std::string>& components);

    /**
     * @brief Add custom metric visualization
     * @param name Metric name
     * @param type Visualization type (gauge, line, bar)
     * @param config JSON configuration for visualization
     * @return Status code indicating success or failure
     */
    StatusCode addCustomMetric(const std::string& name,
                              const std::string& type,
                              const Json::Value& config);

    /**
     * @brief Get current system status
     * @return System status summary
     */
    SystemStatus getSystemStatus() const;

    /**
     * @brief Set alert callback for threshold violations
     * @param callback Function to call on threshold violation
     */
    void setAlertCallback(std::function<void(const MetricUpdate&)> callback);

private:
#ifdef WEBSOCKET_ENABLED
    using WebSocketServer = websocketpp::server<websocketpp::config::asio>;
    using ConnectionHandle = websocketpp::connection_hdl;

    struct ClientConnection {
        ConnectionHandle handle;
        std::unordered_set<MetricCategory> subscribed_categories;
        std::chrono::steady_clock::time_point last_update;
    };
#else
    using WebSocketServer = void;
    using ConnectionHandle = int;

    struct ClientConnection {
        ConnectionHandle handle;
        std::unordered_set<MetricCategory> subscribed_categories;
        std::chrono::steady_clock::time_point last_update;
    };
#endif

    Config config_;
#ifdef WEBSOCKET_ENABLED
    std::unique_ptr<WebSocketServer> ws_server_;
#endif
    std::unique_ptr<std::thread> ws_thread_;
    std::unique_ptr<std::thread> http_thread_;
    std::unique_ptr<std::thread> metric_thread_;

    std::atomic<bool> running_;
    std::mutex clients_mutex_;
#ifdef WEBSOCKET_ENABLED
    std::unordered_map<ConnectionHandle, ClientConnection,
                       std::owner_less<ConnectionHandle>> clients_;
#else
    std::unordered_map<ConnectionHandle, ClientConnection> clients_;
#endif

    std::mutex queue_mutex_;
    std::queue<MetricUpdate> metric_queue_;

    std::unordered_map<MetricCategory, std::vector<std::string>> category_components_;
    std::unordered_map<std::string, Json::Value> custom_metrics_;

    std::function<void(const MetricUpdate&)> alert_callback_;

    PerformanceMetricsManager& metrics_manager_;

#ifdef WEBSOCKET_ENABLED
    // WebSocket handlers
    void onOpen(ConnectionHandle hdl);
    void onClose(ConnectionHandle hdl);
    void onMessage(ConnectionHandle hdl, WebSocketServer::message_ptr msg);
#endif

    // Server threads
    void runWebSocketServer();
    void runHTTPServer();
    void runMetricCollector();

    // Metric collection
    void collectFCCMetrics();
    void collectSensorMetrics();
    void collectEnvelopeProtectionMetrics();
    void collectStallProtectionMetrics();
    void collectModeManagerMetrics();
    void collectSystemHealthMetrics();
    void collectComplianceMetrics();

    // Data processing
    void processMetricQueue();
    void broadcastMetric(const MetricUpdate& update);
    Json::Value serializeMetricUpdate(const MetricUpdate& update);
    Json::Value serializeSystemStatus(const SystemStatus& status);

    // HTTP server for UI
    void handleHTTPRequest(const std::string& path, std::string& response);
    std::string getMimeType(const std::string& path);
    std::string readFile(const std::string& path);
};

/**
 * @brief Performance data aggregator
 *
 * Aggregates and processes performance metrics for dashboard display
 */
class PerformanceDataAggregator {
public:
    /**
     * @brief Time series data point
     */
    struct DataPoint {
        TimePoint timestamp;
        double value;
    };

    /**
     * @brief Aggregated metric data
     */
    struct AggregatedMetric {
        std::string name;
        std::string component;
        MetricType type;
        MetricUnit unit;
        std::vector<DataPoint> time_series;
        double current_value;
        double average;
        double min_value;
        double max_value;
        double p95_value;
        bool threshold_exceeded;
        TimePoint last_update;
    };

    PerformanceDataAggregator(size_t window_size_ms);

    /**
     * @brief Add metric data point
     * @param metric Metric data point to add
     */
    void addDataPoint(const MetricDataPoint& metric);

    /**
     * @brief Get aggregated metrics for a component
     * @param component Component name
     * @return Vector of aggregated metrics
     */
    std::vector<AggregatedMetric> getComponentMetrics(
        const std::string& component) const;

    /**
     * @brief Get aggregated metrics by type
     * @param type Metric type
     * @return Vector of aggregated metrics
     */
    std::vector<AggregatedMetric> getMetricsByType(MetricType type) const;

    /**
     * @brief Clear old data outside the window
     */
    void pruneOldData();

    /**
     * @brief Export metrics to JSON format
     * @return JSON representation of all metrics
     */
    Json::Value exportToJson() const;

private:
    struct MetricKey {
        std::string component;
        std::string name;
        MetricType type;

        bool operator==(const MetricKey& other) const;
    };

    struct MetricKeyHash {
        std::size_t operator()(const MetricKey& k) const;
    };

    size_t window_size_ms_;
    mutable std::mutex mutex_;
    std::unordered_map<MetricKey, AggregatedMetric, MetricKeyHash> metrics_;

    void updateStatistics(AggregatedMetric& metric);
    bool isWithinWindow(const TimePoint& timestamp) const;
};

/**
 * @brief Dashboard UI resource manager
 *
 * Manages static resources for the web-based dashboard UI
 */
class DashboardResourceManager {
public:
    DashboardResourceManager(const std::string& ui_root);

    /**
     * @brief Get dashboard HTML page
     * @return HTML content
     */
    std::string getDashboardHTML() const;

    /**
     * @brief Get JavaScript application
     * @return JavaScript content
     */
    std::string getDashboardJS() const;

    /**
     * @brief Get CSS styles
     * @return CSS content
     */
    std::string getDashboardCSS() const;

    /**
     * @brief Get resource by path
     * @param path Resource path
     * @return Resource content or empty if not found
     */
    std::string getResource(const std::string& path) const;

    /**
     * @brief Check if embedded resources should be used
     * @return true if using embedded resources
     */
    bool useEmbeddedResources() const;

private:
    std::string ui_root_;
    bool use_embedded_;

    // Embedded resources for standalone deployment
    static const std::string EMBEDDED_HTML;
    static const std::string EMBEDDED_JS;
    static const std::string EMBEDDED_CSS;

    std::string readFileContent(const std::string& path) const;
    bool fileExists(const std::string& path) const;
};

} // namespace ap

#endif // PERFORMANCE_DASHBOARD_H