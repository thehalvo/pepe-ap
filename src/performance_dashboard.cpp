#include "performance_dashboard.h"
#include <sstream>
#include <fstream>
#include <algorithm>
#include <iomanip>
#include <sys/stat.h>

namespace ap {

// Embedded HTML for dashboard UI
const std::string DashboardResourceManager::EMBEDDED_HTML = R"(
<!DOCTYPE html>
<html lang="en">
<head>
    <meta charset="UTF-8">
    <meta name="viewport" content="width=device-width, initial-scale=1.0">
    <title>Pepe Autopilot Performance Dashboard</title>
    <link rel="stylesheet" href="/dashboard.css">
    <script src="https://cdn.jsdelivr.net/npm/chart.js"></script>
</head>
<body>
    <div class="dashboard-container">
        <header>
            <h1>Pepe Autopilot Performance Monitoring Dashboard</h1>
            <div class="status-bar">
                <span id="connection-status" class="status-indicator">Disconnected</span>
                <span id="system-time"></span>
            </div>
        </header>

        <div class="metrics-grid">
            <!-- FCC Performance -->
            <div class="metric-card">
                <h2>Flight Control Computer</h2>
                <div class="metric-content">
                    <canvas id="fcc-chart"></canvas>
                    <div class="metric-stats">
                        <div class="stat">
                            <span class="label">CPU Usage:</span>
                            <span class="value" id="fcc-cpu">--</span>
                        </div>
                        <div class="stat">
                            <span class="label">Cycle Time:</span>
                            <span class="value" id="fcc-cycle">--</span>
                        </div>
                        <div class="stat">
                            <span class="label">Latency:</span>
                            <span class="value" id="fcc-latency">--</span>
                        </div>
                    </div>
                </div>
            </div>

            <!-- Sensor Fusion -->
            <div class="metric-card">
                <h2>Sensor Data Fusion</h2>
                <div class="metric-content">
                    <canvas id="sensor-chart"></canvas>
                    <div class="metric-stats">
                        <div class="stat">
                            <span class="label">Update Rate:</span>
                            <span class="value" id="sensor-rate">--</span>
                        </div>
                        <div class="stat">
                            <span class="label">Valid Sensors:</span>
                            <span class="value" id="sensor-valid">--</span>
                        </div>
                        <div class="stat">
                            <span class="label">Fusion Quality:</span>
                            <span class="value" id="sensor-quality">--</span>
                        </div>
                    </div>
                </div>
            </div>

            <!-- Envelope Protection -->
            <div class="metric-card">
                <h2>Flight Envelope Protection</h2>
                <div class="metric-content">
                    <canvas id="fep-chart"></canvas>
                    <div class="metric-stats">
                        <div class="stat">
                            <span class="label">Status:</span>
                            <span class="value" id="fep-status">--</span>
                        </div>
                        <div class="stat">
                            <span class="label">Margin:</span>
                            <span class="value" id="fep-margin">--</span>
                        </div>
                        <div class="stat">
                            <span class="label">Interventions:</span>
                            <span class="value" id="fep-interventions">--</span>
                        </div>
                    </div>
                </div>
            </div>

            <!-- System Health -->
            <div class="metric-card wide">
                <h2>System Health Overview</h2>
                <div class="metric-content">
                    <canvas id="health-chart"></canvas>
                    <div class="health-indicators">
                        <div class="indicator" id="health-fcc">FCC</div>
                        <div class="indicator" id="health-sensors">Sensors</div>
                        <div class="indicator" id="health-fep">FEP</div>
                        <div class="indicator" id="health-sps">SPS</div>
                        <div class="indicator" id="health-mode">Mode</div>
                    </div>
                </div>
            </div>

            <!-- DO-178C Compliance -->
            <div class="metric-card">
                <h2>DO-178C Compliance</h2>
                <div class="metric-content">
                    <div class="compliance-metrics">
                        <div class="compliance-item">
                            <span class="label">Timing Compliance:</span>
                            <div class="progress-bar">
                                <div class="progress" id="timing-compliance"></div>
                            </div>
                            <span class="percentage" id="timing-percent">--</span>
                        </div>
                        <div class="compliance-item">
                            <span class="label">CPU Utilization:</span>
                            <div class="progress-bar">
                                <div class="progress" id="cpu-compliance"></div>
                            </div>
                            <span class="percentage" id="cpu-percent">--</span>
                        </div>
                        <div class="compliance-item">
                            <span class="label">Memory Usage:</span>
                            <div class="progress-bar">
                                <div class="progress" id="memory-compliance"></div>
                            </div>
                            <span class="percentage" id="memory-percent">--</span>
                        </div>
                    </div>
                </div>
            </div>

            <!-- Alerts and Warnings -->
            <div class="metric-card">
                <h2>Active Alerts</h2>
                <div class="alert-list" id="alert-list">
                    <div class="no-alerts">No active alerts</div>
                </div>
            </div>
        </div>
    </div>

    <script src="/dashboard.js"></script>
</body>
</html>
)";

// Embedded CSS for dashboard styling
const std::string DashboardResourceManager::EMBEDDED_CSS = R"(
* {
    margin: 0;
    padding: 0;
    box-sizing: border-box;
}

body {
    font-family: -apple-system, BlinkMacSystemFont, 'Segoe UI', Roboto, sans-serif;
    background-color: #0a0a0a;
    color: #e0e0e0;
    line-height: 1.6;
}

.dashboard-container {
    max-width: 1920px;
    margin: 0 auto;
    padding: 20px;
}

header {
    background-color: #1a1a1a;
    padding: 20px;
    border-radius: 10px;
    margin-bottom: 20px;
    display: flex;
    justify-content: space-between;
    align-items: center;
}

h1 {
    font-size: 24px;
    color: #00d4ff;
}

.status-bar {
    display: flex;
    align-items: center;
    gap: 20px;
}

.status-indicator {
    padding: 8px 16px;
    border-radius: 20px;
    font-size: 14px;
    font-weight: 600;
}

.status-indicator.connected {
    background-color: #00ff88;
    color: #000;
}

.status-indicator.disconnected {
    background-color: #ff4444;
    color: #fff;
}

.metrics-grid {
    display: grid;
    grid-template-columns: repeat(auto-fit, minmax(400px, 1fr));
    gap: 20px;
}

.metric-card {
    background-color: #1a1a1a;
    border-radius: 10px;
    padding: 20px;
    box-shadow: 0 4px 6px rgba(0, 0, 0, 0.3);
}

.metric-card.wide {
    grid-column: span 2;
}

.metric-card h2 {
    font-size: 18px;
    margin-bottom: 15px;
    color: #00d4ff;
}

.metric-content {
    display: flex;
    flex-direction: column;
    gap: 15px;
}

canvas {
    max-height: 200px;
}

.metric-stats {
    display: flex;
    flex-direction: column;
    gap: 10px;
}

.stat {
    display: flex;
    justify-content: space-between;
    padding: 5px 10px;
    background-color: #252525;
    border-radius: 5px;
}

.stat .label {
    color: #999;
    font-size: 14px;
}

.stat .value {
    font-weight: 600;
    color: #00ff88;
}

.health-indicators {
    display: flex;
    justify-content: space-around;
    margin-top: 20px;
}

.indicator {
    padding: 10px 20px;
    border-radius: 5px;
    font-weight: 600;
    text-align: center;
    min-width: 80px;
}

.indicator.healthy {
    background-color: #00ff88;
    color: #000;
}

.indicator.warning {
    background-color: #ffaa00;
    color: #000;
}

.indicator.critical {
    background-color: #ff4444;
    color: #fff;
}

.compliance-metrics {
    display: flex;
    flex-direction: column;
    gap: 15px;
}

.compliance-item {
    display: flex;
    align-items: center;
    gap: 10px;
}

.compliance-item .label {
    flex: 0 0 140px;
    font-size: 14px;
    color: #999;
}

.progress-bar {
    flex: 1;
    height: 20px;
    background-color: #252525;
    border-radius: 10px;
    overflow: hidden;
}

.progress {
    height: 100%;
    background-color: #00ff88;
    transition: width 0.3s ease;
}

.percentage {
    flex: 0 0 50px;
    text-align: right;
    font-weight: 600;
}

.alert-list {
    max-height: 300px;
    overflow-y: auto;
}

.alert-item {
    padding: 10px;
    margin-bottom: 10px;
    border-radius: 5px;
    font-size: 14px;
}

.alert-item.warning {
    background-color: #553300;
    border-left: 4px solid #ffaa00;
}

.alert-item.critical {
    background-color: #551111;
    border-left: 4px solid #ff4444;
}

.no-alerts {
    text-align: center;
    color: #666;
    padding: 20px;
}
)";

// Embedded JavaScript for dashboard functionality
const std::string DashboardResourceManager::EMBEDDED_JS = R"(
class PerformanceDashboard {
    constructor() {
        this.ws = null;
        this.charts = {};
        this.reconnectInterval = 5000;
        this.maxDataPoints = 60; // 1 minute at 1Hz update rate

        this.initializeCharts();
        this.connectWebSocket();
        this.startTimeUpdate();
    }

    initializeCharts() {
        const chartOptions = {
            responsive: true,
            maintainAspectRatio: false,
            plugins: {
                legend: {
                    display: false
                }
            },
            scales: {
                x: {
                    type: 'time',
                    time: {
                        unit: 'second'
                    },
                    ticks: {
                        maxTicksLimit: 6,
                        color: '#999'
                    },
                    grid: {
                        color: '#333'
                    }
                },
                y: {
                    ticks: {
                        color: '#999'
                    },
                    grid: {
                        color: '#333'
                    }
                }
            }
        };

        // FCC Chart
        this.charts.fcc = new Chart(document.getElementById('fcc-chart'), {
            type: 'line',
            data: {
                datasets: [{
                    label: 'CPU Usage',
                    data: [],
                    borderColor: '#00d4ff',
                    backgroundColor: 'rgba(0, 212, 255, 0.1)',
                    tension: 0.4
                }]
            },
            options: {
                ...chartOptions,
                scales: {
                    ...chartOptions.scales,
                    y: {
                        ...chartOptions.scales.y,
                        max: 100,
                        min: 0
                    }
                }
            }
        });

        // Sensor Chart
        this.charts.sensor = new Chart(document.getElementById('sensor-chart'), {
            type: 'line',
            data: {
                datasets: [{
                    label: 'Update Rate',
                    data: [],
                    borderColor: '#00ff88',
                    backgroundColor: 'rgba(0, 255, 136, 0.1)',
                    tension: 0.4
                }]
            },
            options: chartOptions
        });

        // FEP Chart
        this.charts.fep = new Chart(document.getElementById('fep-chart'), {
            type: 'line',
            data: {
                datasets: [{
                    label: 'Protection Margin',
                    data: [],
                    borderColor: '#ffaa00',
                    backgroundColor: 'rgba(255, 170, 0, 0.1)',
                    tension: 0.4
                }]
            },
            options: chartOptions
        });

        // System Health Chart
        this.charts.health = new Chart(document.getElementById('health-chart'), {
            type: 'line',
            data: {
                datasets: [
                    {
                        label: 'Memory Usage',
                        data: [],
                        borderColor: '#ff6384',
                        backgroundColor: 'rgba(255, 99, 132, 0.1)',
                        tension: 0.4
                    },
                    {
                        label: 'Total Latency',
                        data: [],
                        borderColor: '#36a2eb',
                        backgroundColor: 'rgba(54, 162, 235, 0.1)',
                        tension: 0.4
                    }
                ]
            },
            options: chartOptions
        });
    }

    connectWebSocket() {
        const wsUrl = `ws://${window.location.hostname}:8080`;

        this.ws = new WebSocket(wsUrl);

        this.ws.onopen = () => {
            console.log('Connected to performance dashboard');
            this.updateConnectionStatus(true);

            // Subscribe to all categories
            this.ws.send(JSON.stringify({
                type: 'subscribe',
                categories: [
                    'FCC_PERFORMANCE',
                    'SENSOR_FUSION',
                    'ENVELOPE_PROTECTION',
                    'STALL_PROTECTION',
                    'MODE_MANAGER',
                    'SYSTEM_HEALTH',
                    'COMPLIANCE'
                ]
            }));
        };

        this.ws.onmessage = (event) => {
            const data = JSON.parse(event.data);
            this.handleMetricUpdate(data);
        };

        this.ws.onerror = (error) => {
            console.error('WebSocket error:', error);
        };

        this.ws.onclose = () => {
            console.log('Disconnected from performance dashboard');
            this.updateConnectionStatus(false);

            // Attempt to reconnect
            setTimeout(() => this.connectWebSocket(), this.reconnectInterval);
        };
    }

    updateConnectionStatus(connected) {
        const statusElement = document.getElementById('connection-status');
        if (connected) {
            statusElement.textContent = 'Connected';
            statusElement.className = 'status-indicator connected';
        } else {
            statusElement.textContent = 'Disconnected';
            statusElement.className = 'status-indicator disconnected';
        }
    }

    handleMetricUpdate(data) {
        if (data.type === 'metric_update') {
            this.updateMetric(data.metric);
        } else if (data.type === 'system_status') {
            this.updateSystemStatus(data.status);
        } else if (data.type === 'alert') {
            this.addAlert(data.alert);
        }
    }

    updateMetric(metric) {
        const timestamp = new Date(metric.timestamp);

        switch (metric.category) {
            case 'FCC_PERFORMANCE':
                this.updateFCCMetrics(metric, timestamp);
                break;
            case 'SENSOR_FUSION':
                this.updateSensorMetrics(metric, timestamp);
                break;
            case 'ENVELOPE_PROTECTION':
                this.updateFEPMetrics(metric, timestamp);
                break;
            case 'SYSTEM_HEALTH':
                this.updateHealthMetrics(metric, timestamp);
                break;
            case 'COMPLIANCE':
                this.updateComplianceMetrics(metric);
                break;
        }
    }

    updateFCCMetrics(metric, timestamp) {
        if (metric.metric_name === 'cpu_utilization') {
            this.addChartData(this.charts.fcc, timestamp, metric.value);
            document.getElementById('fcc-cpu').textContent = `${metric.value.toFixed(1)}%`;
        } else if (metric.metric_name === 'cycle_time') {
            document.getElementById('fcc-cycle').textContent = `${metric.value.toFixed(1)}ms`;
        } else if (metric.metric_name === 'latency') {
            document.getElementById('fcc-latency').textContent = `${metric.value.toFixed(1)}ms`;
        }
    }

    updateSensorMetrics(metric, timestamp) {
        if (metric.metric_name === 'update_rate') {
            this.addChartData(this.charts.sensor, timestamp, metric.value);
            document.getElementById('sensor-rate').textContent = `${metric.value.toFixed(0)}Hz`;
        } else if (metric.metric_name === 'valid_sensors') {
            document.getElementById('sensor-valid').textContent = metric.value.toString();
        } else if (metric.metric_name === 'fusion_quality') {
            document.getElementById('sensor-quality').textContent = `${metric.value.toFixed(1)}%`;
        }
    }

    updateFEPMetrics(metric, timestamp) {
        if (metric.metric_name === 'protection_margin') {
            this.addChartData(this.charts.fep, timestamp, metric.value);
            document.getElementById('fep-margin').textContent = `${metric.value.toFixed(1)}%`;
        } else if (metric.metric_name === 'status') {
            document.getElementById('fep-status').textContent = metric.value === 1 ? 'Active' : 'Standby';
        } else if (metric.metric_name === 'interventions') {
            document.getElementById('fep-interventions').textContent = metric.value.toString();
        }
    }

    updateHealthMetrics(metric, timestamp) {
        if (metric.metric_name === 'memory_usage') {
            this.addChartData(this.charts.health, timestamp, metric.value, 0);
        } else if (metric.metric_name === 'total_latency') {
            this.addChartData(this.charts.health, timestamp, metric.value, 1);
        }
    }

    updateComplianceMetrics(metric) {
        if (metric.metric_name === 'timing_compliance') {
            this.updateProgressBar('timing-compliance', 'timing-percent', metric.value);
        } else if (metric.metric_name === 'cpu_compliance') {
            this.updateProgressBar('cpu-compliance', 'cpu-percent', 100 - metric.value);
        } else if (metric.metric_name === 'memory_compliance') {
            this.updateProgressBar('memory-compliance', 'memory-percent', 100 - (metric.value / 100));
        }
    }

    updateProgressBar(barId, percentId, value) {
        const progress = document.getElementById(barId);
        const percent = document.getElementById(percentId);

        progress.style.width = `${value}%`;
        percent.textContent = `${value.toFixed(0)}%`;

        // Change color based on value
        if (value >= 90) {
            progress.style.backgroundColor = '#00ff88';
        } else if (value >= 70) {
            progress.style.backgroundColor = '#ffaa00';
        } else {
            progress.style.backgroundColor = '#ff4444';
        }
    }

    updateSystemStatus(status) {
        // Update health indicators
        this.updateIndicator('health-fcc', status.fcc_nominal);
        this.updateIndicator('health-sensors', status.sensors_nominal);
        this.updateIndicator('health-fep', status.envelope_protection_active);
        this.updateIndicator('health-sps', status.stall_protection_active);
        this.updateIndicator('health-mode', true); // Always show as healthy for mode

        // Update mode text
        const modeIndicator = document.getElementById('health-mode');
        modeIndicator.textContent = status.current_mode || 'MANUAL';
    }

    updateIndicator(id, isHealthy) {
        const indicator = document.getElementById(id);
        indicator.className = `indicator ${isHealthy ? 'healthy' : 'critical'}`;
    }

    addAlert(alert) {
        const alertList = document.getElementById('alert-list');
        const noAlertsDiv = alertList.querySelector('.no-alerts');

        if (noAlertsDiv) {
            noAlertsDiv.remove();
        }

        const alertItem = document.createElement('div');
        alertItem.className = `alert-item ${alert.severity}`;
        alertItem.innerHTML = `
            <strong>${new Date(alert.timestamp).toLocaleTimeString()}</strong>
            ${alert.component}: ${alert.message}
        `;

        alertList.insertBefore(alertItem, alertList.firstChild);

        // Keep only last 10 alerts
        while (alertList.children.length > 10) {
            alertList.removeChild(alertList.lastChild);
        }
    }

    addChartData(chart, timestamp, value, datasetIndex = 0) {
        const dataset = chart.data.datasets[datasetIndex];
        dataset.data.push({
            x: timestamp,
            y: value
        });

        // Remove old data points
        while (dataset.data.length > this.maxDataPoints) {
            dataset.data.shift();
        }

        chart.update('none'); // Update without animation for performance
    }

    startTimeUpdate() {
        setInterval(() => {
            const now = new Date();
            document.getElementById('system-time').textContent = now.toLocaleTimeString();
        }, 1000);
    }
}

// Initialize dashboard when page loads
document.addEventListener('DOMContentLoaded', () => {
    window.dashboard = new PerformanceDashboard();
});
)";

// PerformanceDashboard implementation

PerformanceDashboard::PerformanceDashboard()
    : running_(false)
    , metrics_manager_(PerformanceMetricsManager::getInstance()) {
}

PerformanceDashboard::~PerformanceDashboard() {
    stop();
}

StatusCode PerformanceDashboard::initialize(const Config& config) {
    config_ = config;

#ifdef WEBSOCKET_ENABLED
    try {
        // Initialize WebSocket server
        ws_server_ = std::make_unique<WebSocketServer>();
        ws_server_->set_access_channels(websocketpp::log::alevel::all);
        ws_server_->clear_access_channels(websocketpp::log::alevel::frame_payload);
        ws_server_->init_asio();

        // Set up handlers
        ws_server_->set_open_handler([this](ConnectionHandle hdl) {
            onOpen(hdl);
        });

        ws_server_->set_close_handler([this](ConnectionHandle hdl) {
            onClose(hdl);
        });

        ws_server_->set_message_handler([this](ConnectionHandle hdl, WebSocketServer::message_ptr msg) {
            onMessage(hdl, msg);
        });

        // Listen on configured port
        ws_server_->listen(config_.websocket_port);
        ws_server_->start_accept();

        return StatusCode::SUCCESS;
    } catch (const std::exception& e) {
        ErrorManager::getInstance().reportError(
            ErrorCode::INITIALIZATION_FAILED,
            ErrorSeverity::ERROR,
            "PerformanceDashboard",
            "Failed to initialize dashboard: " + std::string(e.what())
        );
        return StatusCode::INITIALIZATION_FAILED;
    }
#else
    return StatusCode::SUCCESS;
#endif
}

StatusCode PerformanceDashboard::start() {
    if (running_) {
        return StatusCode::ALREADY_RUNNING;
    }

#ifdef WEBSOCKET_ENABLED
    try {
        running_ = true;

        // Start WebSocket server thread
        ws_thread_ = std::make_unique<std::thread>([this] {
            runWebSocketServer();
        });

        // Start HTTP server thread
        http_thread_ = std::make_unique<std::thread>([this] {
            runHTTPServer();
        });

        // Start metric collector thread
        metric_thread_ = std::make_unique<std::thread>([this] {
            runMetricCollector();
        });

        return StatusCode::SUCCESS;
    } catch (const std::exception& e) {
        running_ = false;
        ErrorManager::getInstance().reportError(
            ErrorCode::OPERATION_FAILED,
            ErrorSeverity::ERROR,
            "PerformanceDashboard",
            "Failed to start dashboard: " + std::string(e.what())
        );
        return StatusCode::OPERATION_FAILED;
    }
#else
    return StatusCode::SUCCESS;
#endif
}

StatusCode PerformanceDashboard::stop() {
    if (!running_) {
        return StatusCode::SUCCESS;
    }

    running_ = false;

#ifdef WEBSOCKET_ENABLED
    try {
        // Stop WebSocket server
        if (ws_server_) {
            ws_server_->stop();
        }

        // Join threads
        if (ws_thread_ && ws_thread_->joinable()) {
            ws_thread_->join();
        }
        if (http_thread_ && http_thread_->joinable()) {
            http_thread_->join();
        }
        if (metric_thread_ && metric_thread_->joinable()) {
            metric_thread_->join();
        }

        return StatusCode::SUCCESS;
    } catch (const std::exception& e) {
        ErrorManager::getInstance().reportError(
            ErrorCode::OPERATION_FAILED,
            ErrorSeverity::WARNING,
            "PerformanceDashboard",
            "Error stopping dashboard: " + std::string(e.what())
        );
        return StatusCode::OPERATION_FAILED;
    }
#else
    return StatusCode::SUCCESS;
#endif
}

bool PerformanceDashboard::isRunning() const {
    return running_;
}

StatusCode PerformanceDashboard::registerCategory(MetricCategory category,
                                                const std::vector<std::string>& components) {
    std::lock_guard<std::mutex> lock(clients_mutex_);
    category_components_[category] = components;
    return StatusCode::SUCCESS;
}

StatusCode PerformanceDashboard::addCustomMetric(const std::string& name,
                                               const std::string& type,
                                               const Json::Value& config) {
    std::lock_guard<std::mutex> lock(clients_mutex_);
    custom_metrics_[name] = config;
    return StatusCode::SUCCESS;
}

PerformanceDashboard::SystemStatus PerformanceDashboard::getSystemStatus() const {
    SystemStatus status{};

    // Get status from various components
    auto fcc_stats = metrics_manager_.getMonitor().getStatistics(
        MetricType::CPU_UTILIZATION, "FCC");
    if (fcc_stats) {
        status.cpu_utilization = fcc_stats->getAverage();
        status.fcc_nominal = status.cpu_utilization < 70.0;
    }

    // Check sensor status
    auto sensor_stats = metrics_manager_.getMonitor().getStatistics(
        MetricType::ERROR_COUNT, "SensorFusion");
    if (sensor_stats) {
        status.sensors_nominal = sensor_stats->getAverage() < 1.0;
    }

    // Get memory usage
    auto memory_stats = metrics_manager_.getMonitor().getStatistics(
        MetricType::MEMORY_USAGE, "System");
    if (memory_stats) {
        status.memory_usage_mb = memory_stats->getAverage() / (1024.0 * 1024.0);
    }

    // Count warnings and cautions
    // This would be implemented based on error management system
    status.active_warnings = 0;
    status.active_cautions = 0;

    return status;
}

void PerformanceDashboard::setAlertCallback(
    std::function<void(const MetricUpdate&)> callback) {
    alert_callback_ = callback;
}

#ifdef WEBSOCKET_ENABLED
// WebSocket handlers
void PerformanceDashboard::onOpen(ConnectionHandle hdl) {
    std::lock_guard<std::mutex> lock(clients_mutex_);

    ClientConnection client;
    client.handle = hdl;
    client.last_update = std::chrono::steady_clock::now();

    clients_[hdl] = client;

    // Send initial system status
    Json::Value status_msg;
    status_msg["type"] = "system_status";
    status_msg["status"] = serializeSystemStatus(getSystemStatus());

    try {
        ws_server_->send(hdl, status_msg.toStyledString(),
                        websocketpp::frame::opcode::text);
    } catch (const std::exception& e) {
        // Handle send error
    }
}

void PerformanceDashboard::onClose(ConnectionHandle hdl) {
    std::lock_guard<std::mutex> lock(clients_mutex_);
    clients_.erase(hdl);
}

void PerformanceDashboard::onMessage(ConnectionHandle hdl, WebSocketServer::message_ptr msg) {
    try {
        Json::Value root;
        Json::Reader reader;

        if (!reader.parse(msg->get_payload(), root)) {
            return;
        }

        std::string msg_type = root.get("type", "").asString();

        if (msg_type == "subscribe") {
            std::lock_guard<std::mutex> lock(clients_mutex_);
            auto it = clients_.find(hdl);
            if (it != clients_.end()) {
                Json::Value categories = root["categories"];
                for (const auto& cat : categories) {
                    std::string cat_str = cat.asString();
                    if (cat_str == "FCC_PERFORMANCE") {
                        it->second.subscribed_categories.insert(MetricCategory::FCC_PERFORMANCE);
                    } else if (cat_str == "SENSOR_FUSION") {
                        it->second.subscribed_categories.insert(MetricCategory::SENSOR_FUSION);
                    } else if (cat_str == "ENVELOPE_PROTECTION") {
                        it->second.subscribed_categories.insert(MetricCategory::ENVELOPE_PROTECTION);
                    } else if (cat_str == "STALL_PROTECTION") {
                        it->second.subscribed_categories.insert(MetricCategory::STALL_PROTECTION);
                    } else if (cat_str == "MODE_MANAGER") {
                        it->second.subscribed_categories.insert(MetricCategory::MODE_MANAGER);
                    } else if (cat_str == "SYSTEM_HEALTH") {
                        it->second.subscribed_categories.insert(MetricCategory::SYSTEM_HEALTH);
                    } else if (cat_str == "COMPLIANCE") {
                        it->second.subscribed_categories.insert(MetricCategory::COMPLIANCE);
                    }
                }
            }
        }
    } catch (const std::exception& e) {
        // Handle parse error
    }
}
#endif

// Server thread implementations
void PerformanceDashboard::runWebSocketServer() {
#ifdef WEBSOCKET_ENABLED
    try {
        ws_server_->run();
    } catch (const std::exception& e) {
        ErrorManager::getInstance().reportError(
            ErrorCode::OPERATION_FAILED,
            ErrorSeverity::ERROR,
            "PerformanceDashboard",
            "WebSocket server error: " + std::string(e.what())
        );
    }
#endif
}

void PerformanceDashboard::runHTTPServer() {
    // Simple HTTP server for serving dashboard UI
    // In production, this would be replaced with a proper HTTP server
    // For now, we'll use the embedded resources
}

void PerformanceDashboard::runMetricCollector() {
    while (running_) {
        auto start = std::chrono::steady_clock::now();

        // Collect metrics from various subsystems
        collectFCCMetrics();
        collectSensorMetrics();
        collectEnvelopeProtectionMetrics();
        collectStallProtectionMetrics();
        collectModeManagerMetrics();
        collectSystemHealthMetrics();
        collectComplianceMetrics();

        // Process metric queue
        processMetricQueue();

        // Sleep for remaining time to maintain update interval
        auto elapsed = std::chrono::steady_clock::now() - start;
        auto sleep_time = std::chrono::milliseconds(config_.update_interval_ms) -
                         std::chrono::duration_cast<std::chrono::milliseconds>(elapsed);

        if (sleep_time.count() > 0) {
            std::this_thread::sleep_for(sleep_time);
        }
    }
}

// Metric collection methods
void PerformanceDashboard::collectFCCMetrics() {
    auto monitor = &metrics_manager_.getMonitor();

    // Get FCC CPU utilization
    auto cpu_stats = monitor->getStatistics(MetricType::CPU_UTILIZATION, "FCC");
    if (cpu_stats) {
        MetricUpdate update;
        update.timestamp = std::chrono::steady_clock::now();
        update.category = MetricCategory::FCC_PERFORMANCE;
        update.component = "FCC";
        update.metric_name = "cpu_utilization";
        update.value = cpu_stats->getAverage();
        update.unit = MetricUnit::PERCENTAGE;
        update.threshold_exceeded = update.value > 70.0;
        update.severity = update.threshold_exceeded ? ErrorSeverity::WARNING : ErrorSeverity::INFO;

        std::lock_guard<std::mutex> lock(queue_mutex_);
        metric_queue_.push(update);
    }

    // Get cycle time
    auto cycle_stats = monitor->getStatistics(MetricType::EXECUTION_TIME, "FCC", "control_loop");
    if (cycle_stats) {
        MetricUpdate update;
        update.timestamp = std::chrono::steady_clock::now();
        update.category = MetricCategory::FCC_PERFORMANCE;
        update.component = "FCC";
        update.metric_name = "cycle_time";
        update.value = cycle_stats->getAverage();
        update.unit = MetricUnit::MILLISECONDS;
        update.threshold_exceeded = update.value > 20.0;
        update.severity = update.threshold_exceeded ? ErrorSeverity::CRITICAL : ErrorSeverity::INFO;

        std::lock_guard<std::mutex> lock(queue_mutex_);
        metric_queue_.push(update);
    }

    // Get latency
    auto latency_stats = monitor->getStatistics(MetricType::LATENCY, "FCC", "sensor_to_actuator");
    if (latency_stats) {
        MetricUpdate update;
        update.timestamp = std::chrono::steady_clock::now();
        update.category = MetricCategory::FCC_PERFORMANCE;
        update.component = "FCC";
        update.metric_name = "latency";
        update.value = latency_stats->getAverage();
        update.unit = MetricUnit::MILLISECONDS;
        update.threshold_exceeded = update.value > 40.0;
        update.severity = update.threshold_exceeded ? ErrorSeverity::CRITICAL : ErrorSeverity::INFO;

        std::lock_guard<std::mutex> lock(queue_mutex_);
        metric_queue_.push(update);
    }
}

void PerformanceDashboard::collectSensorMetrics() {
    auto monitor = &metrics_manager_.getMonitor();

    // Get sensor update rate
    auto rate_stats = monitor->getStatistics(MetricType::THROUGHPUT, "SensorFusion");
    if (rate_stats) {
        MetricUpdate update;
        update.timestamp = std::chrono::steady_clock::now();
        update.category = MetricCategory::SENSOR_FUSION;
        update.component = "SensorFusion";
        update.metric_name = "update_rate";
        update.value = rate_stats->getAverage();
        update.unit = MetricUnit::HERTZ;
        update.threshold_exceeded = update.value < 40.0;
        update.severity = update.threshold_exceeded ? ErrorSeverity::WARNING : ErrorSeverity::INFO;

        std::lock_guard<std::mutex> lock(queue_mutex_);
        metric_queue_.push(update);
    }

    // Get valid sensor count
    auto valid_stats = monitor->getStatistics(MetricType::COUNT, "SensorFusion", "valid_sensors");
    if (valid_stats) {
        MetricUpdate update;
        update.timestamp = std::chrono::steady_clock::now();
        update.category = MetricCategory::SENSOR_FUSION;
        update.component = "SensorFusion";
        update.metric_name = "valid_sensors";
        update.value = valid_stats->getAverage();
        update.unit = MetricUnit::COUNT;
        update.threshold_exceeded = update.value < 2.0; // Need at least 2 valid sensors
        update.severity = update.threshold_exceeded ? ErrorSeverity::CRITICAL : ErrorSeverity::INFO;

        std::lock_guard<std::mutex> lock(queue_mutex_);
        metric_queue_.push(update);
    }
}

void PerformanceDashboard::collectEnvelopeProtectionMetrics() {
    auto monitor = &metrics_manager_.getMonitor();

    // Get protection margin
    auto margin_stats = monitor->getStatistics(MetricType::ACTUAL_VALUE, "FEP", "protection_margin");
    if (margin_stats) {
        MetricUpdate update;
        update.timestamp = std::chrono::steady_clock::now();
        update.category = MetricCategory::ENVELOPE_PROTECTION;
        update.component = "FEP";
        update.metric_name = "protection_margin";
        update.value = margin_stats->getAverage();
        update.unit = MetricUnit::PERCENTAGE;
        update.threshold_exceeded = update.value < 10.0;
        update.severity = update.threshold_exceeded ? ErrorSeverity::WARNING : ErrorSeverity::INFO;

        std::lock_guard<std::mutex> lock(queue_mutex_);
        metric_queue_.push(update);
    }
}

void PerformanceDashboard::collectStallProtectionMetrics() {
    // Similar implementation for stall protection metrics
}

void PerformanceDashboard::collectModeManagerMetrics() {
    // Similar implementation for mode manager metrics
}

void PerformanceDashboard::collectSystemHealthMetrics() {
    auto monitor = &metrics_manager_.getMonitor();

    // Get memory usage
    auto memory_stats = monitor->getStatistics(MetricType::MEMORY_USAGE, "System");
    if (memory_stats) {
        MetricUpdate update;
        update.timestamp = std::chrono::steady_clock::now();
        update.category = MetricCategory::SYSTEM_HEALTH;
        update.component = "System";
        update.metric_name = "memory_usage";
        update.value = memory_stats->getAverage() / (1024.0 * 1024.0); // Convert to MB
        update.unit = MetricUnit::MEGABYTES;
        update.threshold_exceeded = update.value > 500.0;
        update.severity = update.threshold_exceeded ? ErrorSeverity::WARNING : ErrorSeverity::INFO;

        std::lock_guard<std::mutex> lock(queue_mutex_);
        metric_queue_.push(update);
    }
}

void PerformanceDashboard::collectComplianceMetrics() {
    auto monitor = &metrics_manager_.getMonitor();

    // Get timing compliance
    auto timing_stats = monitor->getStatistics(MetricType::COMPLIANCE_STATUS, "System", "timing");
    if (timing_stats) {
        MetricUpdate update;
        update.timestamp = std::chrono::steady_clock::now();
        update.category = MetricCategory::COMPLIANCE;
        update.component = "System";
        update.metric_name = "timing_compliance";
        update.value = timing_stats->getAverage() * 100.0; // Convert to percentage
        update.unit = MetricUnit::PERCENTAGE;
        update.threshold_exceeded = update.value < 95.0;
        update.severity = update.threshold_exceeded ? ErrorSeverity::CRITICAL : ErrorSeverity::INFO;

        std::lock_guard<std::mutex> lock(queue_mutex_);
        metric_queue_.push(update);
    }
}

void PerformanceDashboard::processMetricQueue() {
    std::queue<MetricUpdate> local_queue;

    {
        std::lock_guard<std::mutex> lock(queue_mutex_);
        std::swap(local_queue, metric_queue_);
    }

    while (!local_queue.empty()) {
        auto& update = local_queue.front();
        broadcastMetric(update);

        // Call alert callback if threshold exceeded
        if (update.threshold_exceeded && alert_callback_) {
            alert_callback_(update);
        }

        local_queue.pop();
    }
}

void PerformanceDashboard::broadcastMetric(const MetricUpdate& update) {
#ifdef WEBSOCKET_ENABLED
    Json::Value msg;
    msg["type"] = "metric_update";
    msg["metric"] = serializeMetricUpdate(update);

    std::string payload = msg.toStyledString();

    std::lock_guard<std::mutex> lock(clients_mutex_);
    for (auto& [hdl, client] : clients_) {
        // Check if client is subscribed to this category
        if (client.subscribed_categories.count(update.category) > 0) {
            try {
                ws_server_->send(hdl, payload, websocketpp::frame::opcode::text);
                client.last_update = std::chrono::steady_clock::now();
            } catch (const std::exception& e) {
                // Handle send error - client might have disconnected
            }
        }
    }
#else
    (void)update;
#endif
}

Json::Value PerformanceDashboard::serializeMetricUpdate(const MetricUpdate& update) {
    Json::Value json;
    json["timestamp"] = std::chrono::duration_cast<std::chrono::milliseconds>(
        update.timestamp.time_since_epoch()).count();

    // Convert category enum to string
    switch (update.category) {
        case MetricCategory::FCC_PERFORMANCE:
            json["category"] = "FCC_PERFORMANCE";
            break;
        case MetricCategory::SENSOR_FUSION:
            json["category"] = "SENSOR_FUSION";
            break;
        case MetricCategory::ENVELOPE_PROTECTION:
            json["category"] = "ENVELOPE_PROTECTION";
            break;
        case MetricCategory::STALL_PROTECTION:
            json["category"] = "STALL_PROTECTION";
            break;
        case MetricCategory::MODE_MANAGER:
            json["category"] = "MODE_MANAGER";
            break;
        case MetricCategory::SYSTEM_HEALTH:
            json["category"] = "SYSTEM_HEALTH";
            break;
        case MetricCategory::COMPLIANCE:
            json["category"] = "COMPLIANCE";
            break;
    }

    json["component"] = update.component;
    json["metric_name"] = update.metric_name;
    json["value"] = update.value;
    json["unit"] = static_cast<int>(update.unit);
    json["threshold_exceeded"] = update.threshold_exceeded;
    json["severity"] = static_cast<int>(update.severity);

    return json;
}

Json::Value PerformanceDashboard::serializeSystemStatus(const SystemStatus& status) {
    Json::Value json;
    json["fcc_nominal"] = status.fcc_nominal;
    json["sensors_nominal"] = status.sensors_nominal;
    json["envelope_protection_active"] = status.envelope_protection_active;
    json["stall_protection_active"] = status.stall_protection_active;
    json["current_mode"] = status.current_mode;
    json["cpu_utilization"] = status.cpu_utilization;
    json["memory_usage_mb"] = status.memory_usage_mb;
    json["active_warnings"] = status.active_warnings;
    json["active_cautions"] = status.active_cautions;

    return json;
}

// PerformanceDataAggregator implementation

PerformanceDataAggregator::PerformanceDataAggregator(size_t window_size_ms)
    : window_size_ms_(window_size_ms) {
}

void PerformanceDataAggregator::addDataPoint(const MetricDataPoint& metric) {
    std::lock_guard<std::mutex> lock(mutex_);

    MetricKey key{metric.component, metric.operation, metric.type};

    auto it = metrics_.find(key);
    if (it == metrics_.end()) {
        AggregatedMetric agg;
        agg.name = metric.operation;
        agg.component = metric.component;
        agg.type = metric.type;
        agg.unit = metric.unit;
        agg.current_value = metric.value;
        agg.last_update = metric.timestamp;

        it = metrics_.emplace(key, agg).first;
    }

    // Add data point to time series
    it->second.time_series.push_back({metric.timestamp, metric.value});
    it->second.current_value = metric.value;
    it->second.last_update = metric.timestamp;

    // Update statistics
    updateStatistics(it->second);

    // Prune old data
    pruneOldData();
}

std::vector<PerformanceDataAggregator::AggregatedMetric>
PerformanceDataAggregator::getComponentMetrics(const std::string& component) const {
    std::lock_guard<std::mutex> lock(mutex_);

    std::vector<AggregatedMetric> result;
    for (const auto& [key, metric] : metrics_) {
        if (key.component == component) {
            result.push_back(metric);
        }
    }

    return result;
}

std::vector<PerformanceDataAggregator::AggregatedMetric>
PerformanceDataAggregator::getMetricsByType(MetricType type) const {
    std::lock_guard<std::mutex> lock(mutex_);

    std::vector<AggregatedMetric> result;
    for (const auto& [key, metric] : metrics_) {
        if (key.type == type) {
            result.push_back(metric);
        }
    }

    return result;
}

void PerformanceDataAggregator::pruneOldData() {
    auto now = std::chrono::system_clock::now();

    for (auto& [key, metric] : metrics_) {
        auto& ts = metric.time_series;
        ts.erase(std::remove_if(ts.begin(), ts.end(),
            [this, now](const DataPoint& dp) {
                return !isWithinWindow(dp.timestamp);
            }), ts.end());

        // Update statistics after pruning
        if (!ts.empty()) {
            updateStatistics(metric);
        }
    }
}

Json::Value PerformanceDataAggregator::exportToJson() const {
    std::lock_guard<std::mutex> lock(mutex_);

    Json::Value root;
    Json::Value metrics_array(Json::arrayValue);

    for (const auto& [key, metric] : metrics_) {
        Json::Value metric_json;
        metric_json["name"] = metric.name;
        metric_json["component"] = metric.component;
        metric_json["type"] = static_cast<int>(metric.type);
        metric_json["unit"] = static_cast<int>(metric.unit);
        metric_json["current_value"] = metric.current_value;
        metric_json["average"] = metric.average;
        metric_json["min"] = metric.min_value;
        metric_json["max"] = metric.max_value;
        metric_json["p95"] = metric.p95_value;
        metric_json["threshold_exceeded"] = metric.threshold_exceeded;

        Json::Value time_series(Json::arrayValue);
        for (const auto& dp : metric.time_series) {
            Json::Value point;
            point["timestamp"] = std::chrono::duration_cast<std::chrono::milliseconds>(
                dp.timestamp.time_since_epoch()).count();
            point["value"] = dp.value;
            time_series.append(point);
        }
        metric_json["time_series"] = time_series;

        metrics_array.append(metric_json);
    }

    root["metrics"] = metrics_array;
    root["window_size_ms"] = static_cast<Json::UInt64>(window_size_ms_);

    return root;
}

void PerformanceDataAggregator::updateStatistics(AggregatedMetric& metric) {
    if (metric.time_series.empty()) {
        return;
    }

    // Calculate average
    double sum = 0.0;
    for (const auto& dp : metric.time_series) {
        sum += dp.value;
    }
    metric.average = sum / metric.time_series.size();

    // Find min and max
    auto minmax = std::minmax_element(metric.time_series.begin(), metric.time_series.end(),
        [](const DataPoint& a, const DataPoint& b) {
            return a.value < b.value;
        });

    metric.min_value = minmax.first->value;
    metric.max_value = minmax.second->value;

    // Calculate 95th percentile
    std::vector<double> values;
    values.reserve(metric.time_series.size());
    for (const auto& dp : metric.time_series) {
        values.push_back(dp.value);
    }

    std::sort(values.begin(), values.end());
    size_t p95_index = static_cast<size_t>(values.size() * 0.95);
    metric.p95_value = values[std::min(p95_index, values.size() - 1)];
}

bool PerformanceDataAggregator::isWithinWindow(const TimePoint& timestamp) const {
    auto now = std::chrono::steady_clock::now();
    auto age = std::chrono::duration_cast<std::chrono::milliseconds>(now - timestamp);
    return age.count() <= static_cast<long>(window_size_ms_);
}

bool PerformanceDataAggregator::MetricKey::operator==(const MetricKey& other) const {
    return component == other.component &&
           name == other.name &&
           type == other.type;
}

std::size_t PerformanceDataAggregator::MetricKeyHash::operator()(const MetricKey& k) const {
    return std::hash<std::string>()(k.component) ^
           std::hash<std::string>()(k.name) ^
           std::hash<int>()(static_cast<int>(k.type));
}

// DashboardResourceManager implementation

DashboardResourceManager::DashboardResourceManager(const std::string& ui_root)
    : ui_root_(ui_root) {
    // Check if we should use embedded resources
    struct stat info;
    use_embedded_ = (stat(ui_root.c_str(), &info) != 0 || !(info.st_mode & S_IFDIR));
}

std::string DashboardResourceManager::getDashboardHTML() const {
    if (use_embedded_) {
        return EMBEDDED_HTML;
    }
    return readFileContent(ui_root_ + "/index.html");
}

std::string DashboardResourceManager::getDashboardJS() const {
    if (use_embedded_) {
        return EMBEDDED_JS;
    }
    return readFileContent(ui_root_ + "/dashboard.js");
}

std::string DashboardResourceManager::getDashboardCSS() const {
    if (use_embedded_) {
        return EMBEDDED_CSS;
    }
    return readFileContent(ui_root_ + "/dashboard.css");
}

std::string DashboardResourceManager::getResource(const std::string& path) const {
    if (path == "/" || path == "/index.html") {
        return getDashboardHTML();
    } else if (path == "/dashboard.js") {
        return getDashboardJS();
    } else if (path == "/dashboard.css") {
        return getDashboardCSS();
    }

    if (!use_embedded_) {
        return readFileContent(ui_root_ + path);
    }

    return "";
}

bool DashboardResourceManager::useEmbeddedResources() const {
    return use_embedded_;
}

std::string DashboardResourceManager::readFileContent(const std::string& path) const {
    std::ifstream file(path);
    if (!file.is_open()) {
        return "";
    }

    std::stringstream buffer;
    buffer << file.rdbuf();
    return buffer.str();
}

bool DashboardResourceManager::fileExists(const std::string& path) const {
    struct stat info;
    return stat(path.c_str(), &info) == 0;
}

} // namespace ap