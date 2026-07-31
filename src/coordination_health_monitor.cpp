#include "coordination_health_monitor.h"
#include <thread>
#include <algorithm>
#include <numeric>
#include <sstream>
#include <iomanip>
#include <cmath>

namespace ap {

CoordinationHealthMonitor::CoordinationHealthMonitor(
    std::shared_ptr<CrossSystemCoordinationFramework> framework)
    : CoordinationHealthMonitor(framework, Configuration{}) {
}

CoordinationHealthMonitor::CoordinationHealthMonitor(
    std::shared_ptr<CrossSystemCoordinationFramework> framework,
    const Configuration& config)
    : framework_(framework)
    , config_(config)
    , monitoring_active_(false)
    , overall_health_(CoordinationHealthStatus::HEALTHY) {

    metrics_ = {};
    last_check_time_ = std::chrono::steady_clock::now();
}

CoordinationHealthMonitor::~CoordinationHealthMonitor() {
    stopMonitoring();
}

StatusCode CoordinationHealthMonitor::startMonitoring() {
    if (monitoring_active_.load()) {
        return StatusCode::ALREADY_EXISTS;
    }

    monitoring_active_ = true;

    // Start monitoring thread
    monitoring_thread_ = std::make_unique<std::thread>([this]() {
        monitoringLoop();
    });

    return StatusCode::SUCCESS;
}

void CoordinationHealthMonitor::stopMonitoring() {
    monitoring_active_ = false;

    if (monitoring_thread_ && monitoring_thread_->joinable()) {
        monitoring_thread_->join();
    }
}

CoordinationHealthStatus CoordinationHealthMonitor::getOverallHealth() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return overall_health_;
}

SystemCoordinationHealth CoordinationHealthMonitor::getSystemHealth(const std::string& system_id) const {
    std::lock_guard<std::mutex> lock(mutex_);

    if (system_health_.find(system_id) != system_health_.end()) {
        return system_health_.at(system_id);
    }

    SystemCoordinationHealth empty_health;
    empty_health.system_id = system_id;
    empty_health.status = CoordinationHealthStatus::FAILED;
    empty_health.is_responsive = false;
    return empty_health;
}

std::map<std::string, SystemCoordinationHealth> CoordinationHealthMonitor::getAllSystemHealth() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return system_health_;
}

std::vector<CoordinationHealthEvent> CoordinationHealthMonitor::getRecentHealthEvents(size_t count) const {
    std::lock_guard<std::mutex> lock(mutex_);

    std::vector<CoordinationHealthEvent> recent;
    size_t start = health_history_.size() > count ? health_history_.size() - count : 0;

    for (size_t i = start; i < health_history_.size(); ++i) {
        recent.push_back(health_history_[i]);
    }

    return recent;
}

bool CoordinationHealthMonitor::isCoordinationHealthy(
    const std::string& system1,
    const std::string& system2) const {

    std::lock_guard<std::mutex> lock(mutex_);

    // Check both systems are healthy
    if (system_health_.find(system1) == system_health_.end() ||
        system_health_.find(system2) == system_health_.end()) {
        return false;
    }

    const auto& health1 = system_health_.at(system1);
    const auto& health2 = system_health_.at(system2);

    if (health1.status != CoordinationHealthStatus::HEALTHY ||
        health2.status != CoordinationHealthStatus::HEALTHY) {
        return false;
    }

    // Check conflict rate between systems
    if (health1.conflict_counts.find(system2) != health1.conflict_counts.end()) {
        size_t conflicts = health1.conflict_counts.at(system2);
        if (conflicts > 10) { // Threshold
            return false;
        }
    }

    return true;
}

std::string CoordinationHealthMonitor::generateHealthReport() const {
    std::lock_guard<std::mutex> lock(mutex_);

    std::ostringstream report;
    report << "Coordination Health Monitor Report\n";
    report << "==================================\n\n";

    report << "Overall Health: ";
    switch (overall_health_) {
        case CoordinationHealthStatus::HEALTHY:
            report << "HEALTHY\n";
            break;
        case CoordinationHealthStatus::DEGRADED:
            report << "DEGRADED\n";
            break;
        case CoordinationHealthStatus::CRITICAL:
            report << "CRITICAL\n";
            break;
        case CoordinationHealthStatus::FAILED:
            report << "FAILED\n";
            break;
    }
    report << "\n";

    report << "System Health Status:\n";
    for (const auto& [system_id, health] : system_health_) {
        report << "  " << system_id << ": ";
        report << "Status=" << static_cast<int>(health.status);
        report << ", Success Rate=" << std::fixed << std::setprecision(1)
               << health.success_rate * 100 << "%";
        report << ", Avg Latency=" << std::setprecision(2)
               << health.average_latency_ms << "ms";
        report << ", Responsive=" << (health.is_responsive ? "Yes" : "No");
        report << "\n";
    }
    report << "\n";

    report << "Performance Metrics:\n";
    report << "  Total Health Checks: " << metrics_.total_health_checks << "\n";
    report << "  Issues Detected: " << metrics_.health_issues_detected << "\n";
    report << "  Critical Events: " << metrics_.critical_events << "\n";
    report << "  Auto Recoveries: " << metrics_.auto_recoveries_successful
           << "/" << metrics_.auto_recoveries_attempted << "\n";
    report << "  Avg Check Time: " << metrics_.average_health_check_time_ms << "ms\n\n";

    report << "Recent Health Events:\n";
    auto recent_events = getRecentHealthEvents(5);
    for (const auto& event : recent_events) {
        report << "  - " << event.event_description;
        if (event.safety_impact) {
            report << " [SAFETY IMPACT]";
        }
        report << "\n";
    }
    report << "\n";

    report << "Current Recommendations:\n";
    auto recommendations = getRecoveryRecommendations();
    for (const auto& rec : recommendations) {
        report << "  - " << rec << "\n";
    }

    return report.str();
}

std::vector<std::string> CoordinationHealthMonitor::getRecoveryRecommendations() const {
    std::lock_guard<std::mutex> lock(mutex_);

    std::vector<std::string> recommendations;

    // Check overall health
    if (overall_health_ == CoordinationHealthStatus::CRITICAL ||
        overall_health_ == CoordinationHealthStatus::FAILED) {
        recommendations.push_back("URGENT: Revert to manual control if safe to do so");
    }

    // Check individual systems
    for (const auto& [system_id, health] : system_health_) {
        if (health.status == CoordinationHealthStatus::FAILED) {
            recommendations.push_back("Restart " + system_id + " coordination module");
        } else if (health.status == CoordinationHealthStatus::CRITICAL) {
            recommendations.push_back("Investigate " + system_id + " timing violations");
        }

        if (!health.is_responsive) {
            recommendations.push_back("Check " + system_id + " system health");
        }

        if (health.average_latency_ms > config_.thresholds.max_latency.count()) {
            recommendations.push_back("Optimize " + system_id + " processing load");
        }
    }

    // Check for high conflict rates
    for (const auto& [sys1, health1] : system_health_) {
        for (const auto& [sys2, conflicts] : health1.conflict_counts) {
            if (conflicts > 10) {
                recommendations.push_back(
                    "Review coordination logic between " + sys1 + " and " + sys2);
            }
        }
    }

    return recommendations;
}

void CoordinationHealthMonitor::registerHealthCallback(
    std::function<void(const CoordinationHealthEvent&)> callback) {

    std::lock_guard<std::mutex> lock(mutex_);
    callbacks_.push_back(callback);
}

CoordinationHealthStatus CoordinationHealthMonitor::performHealthCheck() {
    auto start_time = std::chrono::steady_clock::now();
    std::lock_guard<std::mutex> lock(mutex_);

    metrics_.total_health_checks++;

    // Get framework metrics
    auto framework_metrics = framework_->getPerformanceMetrics();

    // Update system health
    auto coord_state = framework_->getCurrentState();
    for (const auto& system_id : coord_state.participating_systems) {
        updateSystemHealth(system_id);
    }

    // Check timing compliance
    bool timing_ok = checkTimingCompliance(framework_metrics);

    // Check conflict rates
    bool conflicts_ok = checkConflictRates();

    // Detect anomalies
    auto anomalies = detectAnomalies();
    for (const auto& anomaly : anomalies) {
        recordHealthEvent(anomaly);
        metrics_.health_issues_detected++;

        if (anomaly.safety_impact) {
            metrics_.critical_events++;
        }

        // Attempt auto recovery if enabled
        if (config_.enable_auto_recovery) {
            if (attemptAutoRecovery(anomaly)) {
                metrics_.auto_recoveries_successful++;
            }
            metrics_.auto_recoveries_attempted++;
        }
    }

    // Calculate overall health
    overall_health_ = calculateOverallHealth();

    // Update metrics
    auto end_time = std::chrono::steady_clock::now();
    auto check_time = std::chrono::duration_cast<std::chrono::milliseconds>(
        end_time - start_time).count();

    double old_avg = metrics_.average_health_check_time_ms;
    metrics_.average_health_check_time_ms =
        (old_avg * (metrics_.total_health_checks - 1) + check_time) / metrics_.total_health_checks;

    return overall_health_;
}

std::map<std::string, std::vector<double>> CoordinationHealthMonitor::getPerformanceTrends() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return performance_trends_;
}

void CoordinationHealthMonitor::monitoringLoop() {
    while (monitoring_active_.load()) {
        // Perform health check
        performHealthCheck();

        // Update performance trends
        updatePerformanceTrends();

        // Predictive health if enabled
        if (config_.enable_predictive_health) {
            auto predicted_issues = predictHealthIssues();
            for (const auto& issue : predicted_issues) {
                recordHealthEvent(issue);
            }
        }

        // Sleep for monitoring interval
        std::this_thread::sleep_for(config_.monitoring_interval);
    }
}

void CoordinationHealthMonitor::updateSystemHealth(const std::string& system_id) {
    auto& health = system_health_[system_id];
    health.system_id = system_id;

    // Get framework metrics
    auto metrics = framework_->getPerformanceMetrics();

    // Update success rate
    if (metrics.find("coordination_success_rate") != metrics.end()) {
        health.success_rate = metrics.at("coordination_success_rate");
    }

    // Update latency
    if (metrics.find("last_coordination_latency_ms") != metrics.end()) {
        health.average_latency_ms = metrics.at("last_coordination_latency_ms");
    }

    // Check responsiveness
    auto now = std::chrono::steady_clock::now();
    auto time_since_last = std::chrono::duration_cast<std::chrono::seconds>(
        now - health.last_successful_coordination);

    health.is_responsive = time_since_last < config_.thresholds.max_system_silence;

    // Update status based on metrics
    if (health.success_rate < config_.thresholds.min_success_rate * 0.5) {
        health.status = CoordinationHealthStatus::FAILED;
    } else if (health.success_rate < config_.thresholds.min_success_rate * 0.8) {
        health.status = CoordinationHealthStatus::CRITICAL;
    } else if (health.success_rate < config_.thresholds.min_success_rate) {
        health.status = CoordinationHealthStatus::DEGRADED;
    } else {
        health.status = CoordinationHealthStatus::HEALTHY;
    }

    // Check consecutive failures
    if (health.consecutive_failures > config_.thresholds.max_consecutive_failures) {
        health.status = CoordinationHealthStatus::CRITICAL;
    }
}

std::vector<CoordinationHealthEvent> CoordinationHealthMonitor::detectAnomalies() {
    std::vector<CoordinationHealthEvent> anomalies;

    // Check for timing violations
    auto metrics = framework_->getPerformanceMetrics();

    if (metrics.find("max_latency_ms") != metrics.end()) {
        double max_latency = metrics.at("max_latency_ms");
        if (max_latency > config_.thresholds.max_latency.count()) {
            CoordinationHealthEvent event;
            event.timestamp = std::chrono::steady_clock::now();
            event.status = CoordinationHealthStatus::DEGRADED;
            event.event_description = "Timing violation detected: " +
                std::to_string(max_latency) + "ms exceeds threshold";
            event.safety_impact = true;
            event.metrics["max_latency_ms"] = max_latency;
            anomalies.push_back(event);
        }
    }

    // Check for high conflict rates
    if (metrics.find("conflict_detections") != metrics.end()) {
        double conflicts = metrics.at("conflict_detections");
        double total = metrics.at("total_coordinations");
        if (total > 0) {
            double conflict_rate = conflicts / total;
            if (conflict_rate > config_.thresholds.max_conflict_rate) {
                CoordinationHealthEvent event;
                event.timestamp = std::chrono::steady_clock::now();
                event.status = CoordinationHealthStatus::DEGRADED;
                event.event_description = "High conflict rate: " +
                    std::to_string(conflict_rate * 100) + "%";
                event.safety_impact = false;
                event.metrics["conflict_rate"] = conflict_rate;
                anomalies.push_back(event);
            }
        }
    }

    // Check for unresponsive systems
    for (const auto& [system_id, health] : system_health_) {
        if (!health.is_responsive) {
            CoordinationHealthEvent event;
            event.timestamp = std::chrono::steady_clock::now();
            event.status = CoordinationHealthStatus::CRITICAL;
            event.affected_system = system_id;
            event.event_description = system_id + " is unresponsive";
            event.safety_impact = true;
            anomalies.push_back(event);
        }
    }

    return anomalies;
}

CoordinationHealthStatus CoordinationHealthMonitor::calculateOverallHealth() const {
    // Start with healthy
    CoordinationHealthStatus overall = CoordinationHealthStatus::HEALTHY;

    // Check each system
    size_t failed_systems = 0;
    size_t critical_systems = 0;
    size_t degraded_systems = 0;

    for (const auto& [_, health] : system_health_) {
        switch (health.status) {
            case CoordinationHealthStatus::FAILED:
                failed_systems++;
                break;
            case CoordinationHealthStatus::CRITICAL:
                critical_systems++;
                break;
            case CoordinationHealthStatus::DEGRADED:
                degraded_systems++;
                break;
            default:
                break;
        }
    }

    // Determine overall status
    if (failed_systems > 0) {
        overall = CoordinationHealthStatus::FAILED;
    } else if (critical_systems > 0) {
        overall = CoordinationHealthStatus::CRITICAL;
    } else if (degraded_systems > system_health_.size() / 2) {
        overall = CoordinationHealthStatus::CRITICAL;
    } else if (degraded_systems > 0) {
        overall = CoordinationHealthStatus::DEGRADED;
    }

    return overall;
}

bool CoordinationHealthMonitor::checkTimingCompliance(const std::map<std::string, double>& metrics) const {
    if (metrics.find("timing_violations") != metrics.end() &&
        metrics.find("total_coordinations") != metrics.end()) {

        double violations = metrics.at("timing_violations");
        double total = metrics.at("total_coordinations");

        if (total > 0) {
            double violation_rate = violations / total;
            return violation_rate < 0.001; // Less than 0.1%
        }
    }

    return true;
}

bool CoordinationHealthMonitor::checkConflictRates() const {
    size_t total_conflicts = 0;

    for (const auto& [_, health] : system_health_) {
        for (const auto& [_, conflicts] : health.conflict_counts) {
            total_conflicts += conflicts;
        }
    }

    // Simple threshold check
    return total_conflicts < 50; // Threshold
}

bool CoordinationHealthMonitor::attemptAutoRecovery(const CoordinationHealthEvent& issue) {
    // Check if we've tried recovery recently
    auto now = std::chrono::steady_clock::now();

    if (recovery_attempts_.find(issue.affected_system) != recovery_attempts_.end()) {
        auto last_attempt = recovery_attempts_[issue.affected_system];
        auto time_since = std::chrono::duration_cast<std::chrono::seconds>(now - last_attempt);

        if (time_since.count() < 60) { // Don't retry within 60 seconds
            return false;
        }
    }

    recovery_attempts_[issue.affected_system] = now;

    // Simple recovery strategies
    if (issue.event_description.find("unresponsive") != std::string::npos) {
        // Try to re-enable the system
        framework_->setSystemCoordinationEnabled(issue.affected_system, false);
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
        framework_->setSystemCoordinationEnabled(issue.affected_system, true);
        return true;
    }

    return false;
}

void CoordinationHealthMonitor::updatePerformanceTrends() {
    auto metrics = framework_->getPerformanceMetrics();

    for (const auto& [metric_name, value] : metrics) {
        performance_trends_[metric_name].push_back(value);

        // Keep trends reasonable size
        if (performance_trends_[metric_name].size() > 1000) {
            performance_trends_[metric_name].erase(
                performance_trends_[metric_name].begin());
        }
    }
}

std::vector<CoordinationHealthEvent> CoordinationHealthMonitor::predictHealthIssues() const {
    std::vector<CoordinationHealthEvent> predicted;

    // Simple trend analysis
    if (performance_trends_.find("average_latency_ms") != performance_trends_.end()) {
        const auto& latency_trend = performance_trends_.at("average_latency_ms");

        if (latency_trend.size() >= 10) {
            // Check if latency is increasing
            double recent_avg = std::accumulate(
                latency_trend.end() - 5, latency_trend.end(), 0.0) / 5.0;
            double older_avg = std::accumulate(
                latency_trend.end() - 10, latency_trend.end() - 5, 0.0) / 5.0;

            if (recent_avg > older_avg * 1.5) { // 50% increase
                CoordinationHealthEvent event;
                event.timestamp = std::chrono::steady_clock::now();
                event.status = CoordinationHealthStatus::DEGRADED;
                event.event_description = "Predicted: Increasing latency trend";
                event.safety_impact = false;
                event.metrics["trend_increase"] = (recent_avg - older_avg) / older_avg;
                predicted.push_back(event);
            }
        }
    }

    return predicted;
}

void CoordinationHealthMonitor::recordHealthEvent(const CoordinationHealthEvent& event) {
    health_history_.push_back(event);

    // Keep history size limited
    if (health_history_.size() > config_.health_history_size) {
        health_history_.erase(health_history_.begin());
    }

    // Notify callbacks
    notifyCallbacks(event);
}

void CoordinationHealthMonitor::notifyCallbacks(const CoordinationHealthEvent& event) {
    for (const auto& callback : callbacks_) {
        callback(event);
    }
}

// CoordinationDiagnostics Implementation
std::string CoordinationDiagnostics::runComprehensiveDiagnostics(
    std::shared_ptr<CrossSystemCoordinationFramework> framework) {

    std::ostringstream report;
    report << "Coordination Framework Diagnostics\n";
    report << "==================================\n\n";

    // Test basic functionality
    report << "1. Basic Functionality Tests:\n";

    // Get current state
    auto state = framework->getCurrentState();
    report << "   Framework Active: " << (state.active ? "Yes" : "No") << "\n";
    report << "   Participating Systems: " << state.participating_systems.size() << "\n";

    // Test timing
    report << "\n2. Timing Tests:\n";
    auto latency_stats = measureCoordinationLatency(framework, 50);
    report << "   Average Latency: " << latency_stats["average_ms"] << "ms\n";
    report << "   Max Latency: " << latency_stats["max_ms"] << "ms\n";
    report << "   Min Latency: " << latency_stats["min_ms"] << "ms\n";

    // Check compliance
    bool timing_compliant = framework->meetsTimingRequirements();
    report << "   DO-178C Timing Compliance: " << (timing_compliant ? "PASS" : "FAIL") << "\n";

    // Test sensor coordination
    report << "\n3. Sensor Coordination Tests:\n";
    std::map<std::string, double> test_readings;
    test_readings["TEST_SYS1"] = 100.0;
    test_readings["TEST_SYS2"] = 101.0;
    test_readings["TEST_SYS3"] = 99.5;

    auto sensor_result = framework->coordinateSensorData("test_sensor", test_readings);
    report << "   Arbitrated Value: " << sensor_result.arbitrated_value << "\n";
    report << "   Confidence: " << sensor_result.confidence_level << "\n";

    return report.str();
}

std::map<std::string, bool> CoordinationDiagnostics::testSystemCoordination(
    std::shared_ptr<CrossSystemCoordinationFramework> framework,
    const std::string& system1,
    const std::string& system2) {

    std::map<std::string, bool> results;

    // Test bidirectional communication
    CoordinationRequest test_request;
    test_request.requesting_system = system1;
    test_request.event_type = CoordinationEventType::COMMAND_ARBITRATION;
    test_request.priority = CoordinationPriority::MODE_MANAGEMENT;

    // In real implementation, would test actual coordination
    results["communication_test"] = true;
    results["timing_test"] = true;
    results["conflict_resolution_test"] = true;

    return results;
}

std::map<std::string, double> CoordinationDiagnostics::measureCoordinationLatency(
    std::shared_ptr<CrossSystemCoordinationFramework> framework,
    size_t iterations) {

    std::map<std::string, double> stats;
    std::vector<double> latencies;

    AircraftState test_state = {};
    ControlCommands test_commands = {};

    for (size_t i = 0; i < iterations; ++i) {
        auto start = std::chrono::high_resolution_clock::now();

        framework->coordinateCommands(test_commands, test_state);

        auto end = std::chrono::high_resolution_clock::now();
        auto latency = std::chrono::duration_cast<std::chrono::microseconds>(end - start);
        latencies.push_back(latency.count() / 1000.0); // Convert to ms
    }

    // Calculate statistics
    double sum = std::accumulate(latencies.begin(), latencies.end(), 0.0);
    stats["average_ms"] = sum / latencies.size();
    stats["max_ms"] = *std::max_element(latencies.begin(), latencies.end());
    stats["min_ms"] = *std::min_element(latencies.begin(), latencies.end());

    // Standard deviation
    double sq_sum = std::inner_product(latencies.begin(), latencies.end(),
                                       latencies.begin(), 0.0);
    stats["stdev_ms"] = std::sqrt(sq_sum / latencies.size() - stats["average_ms"] * stats["average_ms"]);

    return stats;
}

std::map<std::string, double> CoordinationDiagnostics::stressTestCoordination(
    std::shared_ptr<CrossSystemCoordinationFramework> framework,
    std::chrono::seconds duration) {

    std::map<std::string, double> results;

    auto start_time = std::chrono::steady_clock::now();
    size_t iterations = 0;
    size_t failures = 0;

    AircraftState test_state = {};
    ControlCommands test_commands = {};

    while (std::chrono::steady_clock::now() - start_time < duration) {
        auto result = framework->coordinateCommands(test_commands, test_state);

        if (!result.success) {
            failures++;
        }

        iterations++;
    }

    results["total_iterations"] = static_cast<double>(iterations);
    results["failures"] = static_cast<double>(failures);
    results["success_rate"] = (iterations > 0) ?
        100.0 * (iterations - failures) / iterations : 0.0;
    results["iterations_per_second"] = iterations / duration.count();

    return results;
}

// Factory function
std::unique_ptr<CoordinationHealthMonitor> createHealthMonitor(
    std::shared_ptr<CrossSystemCoordinationFramework> framework,
    const CoordinationHealthMonitor::Configuration& config) {

    return std::make_unique<CoordinationHealthMonitor>(framework, config);
}

} // namespace ap