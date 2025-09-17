#include "performance_dashboard.h"
#include "performance_metrics.h"
#include "flight_control_computer.h"
#include "sensor_interface.h"
#include "flight_envelope_protection.h"
#include "stall_protection.h"
#include <iostream>
#include <thread>
#include <random>
#include <chrono>

using namespace ap;

/**
 * @brief Simulates FCC performance metrics
 */
class FCCSimulator {
public:
    FCCSimulator() : gen_(rd_()), cpu_dist_(30.0, 65.0), cycle_dist_(15.0, 19.0) {}

    void simulateMetrics() {
        auto& monitor = PerformanceMetricsManager::getInstance().getMonitor();

        // Simulate CPU utilization
        double cpu = cpu_dist_(gen_);
        monitor.recordMetric(MetricType::CPU_UTILIZATION, cpu, MetricUnit::PERCENTAGE,
                           "FCC", "");

        // Simulate cycle time
        double cycle_time = cycle_dist_(gen_);
        monitor.recordMetric(MetricType::EXECUTION_TIME, cycle_time, MetricUnit::MILLISECONDS,
                           "FCC", "control_loop");

        // Simulate latency
        double latency = cycle_time + (gen_() % 10) + 5.0;
        monitor.recordMetric(MetricType::LATENCY, latency, MetricUnit::MILLISECONDS,
                           "FCC", "sensor_to_actuator");

        // Simulate tracking accuracy
        double altitude_error = (gen_() % 30) - 15.0; // ±15 feet
        monitor.recordMetric(MetricType::TRACKING_ACCURACY, std::abs(altitude_error),
                           MetricUnit::FEET, "FCC", "altitude_hold");
    }

private:
    std::random_device rd_;
    std::mt19937 gen_;
    std::uniform_real_distribution<> cpu_dist_;
    std::uniform_real_distribution<> cycle_dist_;
};

/**
 * @brief Simulates sensor fusion metrics
 */
class SensorSimulator {
public:
    SensorSimulator() : gen_(rd_()), rate_dist_(45.0, 50.0), quality_dist_(85.0, 99.0) {}

    void simulateMetrics() {
        auto& monitor = PerformanceMetricsManager::getInstance().getMonitor();

        // Simulate update rate
        double rate = rate_dist_(gen_);
        monitor.recordMetric(MetricType::THROUGHPUT, rate, MetricUnit::HERTZ,
                           "SensorFusion", "");

        // Simulate valid sensor count
        int valid_sensors = (gen_() % 100 < 95) ? 4 : 3; // 95% chance of all sensors valid
        monitor.recordMetric(MetricType::COUNT, valid_sensors, MetricUnit::COUNT,
                           "SensorFusion", "valid_sensors");

        // Simulate fusion quality
        double quality = quality_dist_(gen_);
        monitor.recordMetric(MetricType::ACTUAL_VALUE, quality, MetricUnit::PERCENTAGE,
                           "SensorFusion", "fusion_quality");

        // Simulate error count
        int errors = (gen_() % 100 < 5) ? 1 : 0; // 5% chance of error
        monitor.recordMetric(MetricType::ERROR_COUNT, errors, MetricUnit::COUNT,
                           "SensorFusion", "");
    }

private:
    std::random_device rd_;
    std::mt19937 gen_;
    std::uniform_real_distribution<> rate_dist_;
    std::uniform_real_distribution<> quality_dist_;
};

/**
 * @brief Simulates flight envelope protection metrics
 */
class FEPSimulator {
public:
    FEPSimulator() : gen_(rd_()), margin_dist_(15.0, 50.0), interventions_(0) {}

    void simulateMetrics() {
        auto& monitor = PerformanceMetricsManager::getInstance().getMonitor();

        // Simulate protection margin
        double margin = margin_dist_(gen_);
        monitor.recordMetric(MetricType::ACTUAL_VALUE, margin, MetricUnit::PERCENTAGE,
                           "FEP", "protection_margin");

        // Simulate intervention timing
        if (margin < 20.0) {
            double response_time = 150.0 + (gen_() % 50); // 150-200ms
            monitor.recordMetric(MetricType::LATENCY, response_time, MetricUnit::MILLISECONDS,
                               "FEP", "intervention_response");
            interventions_++;
        }

        // Record intervention count
        monitor.recordMetric(MetricType::COUNT, interventions_, MetricUnit::COUNT,
                           "FEP", "total_interventions");
    }

private:
    std::random_device rd_;
    std::mt19937 gen_;
    std::uniform_real_distribution<> margin_dist_;
    int interventions_;
};

/**
 * @brief Simulates system health metrics
 */
class SystemHealthSimulator {
public:
    SystemHealthSimulator() : gen_(rd_()), memory_base_(100.0) {}

    void simulateMetrics() {
        auto& monitor = PerformanceMetricsManager::getInstance().getMonitor();

        // Simulate memory usage (slowly increasing)
        memory_base_ += 0.1;
        double memory = memory_base_ + (gen_() % 20);
        monitor.recordMetric(MetricType::MEMORY_USAGE, memory * 1024 * 1024,
                           MetricUnit::BYTES, "System", "");

        // Simulate total system latency
        double total_latency = 30.0 + (gen_() % 15);
        monitor.recordMetric(MetricType::LATENCY, total_latency, MetricUnit::MILLISECONDS,
                           "System", "total_pipeline");
    }

private:
    std::random_device rd_;
    std::mt19937 gen_;
    double memory_base_;
};

/**
 * @brief Simulates DO-178C compliance metrics
 */
class ComplianceSimulator {
public:
    ComplianceSimulator() : gen_(rd_) {}

    void simulateMetrics() {
        auto& monitor = PerformanceMetricsManager::getInstance().getMonitor();

        // Simulate timing compliance (percentage of cycles meeting timing requirements)
        double timing_compliance = 95.0 + (gen_() % 5); // 95-100%
        monitor.recordMetric(MetricType::COMPLIANCE_STATUS, timing_compliance / 100.0,
                           MetricUnit::BOOLEAN, "System", "timing");

        // Simulate CPU compliance (staying under 70% threshold)
        auto cpu_stats = monitor.getStatistics(MetricType::CPU_UTILIZATION, "FCC");
        if (cpu_stats) {
            double cpu_compliance = (cpu_stats->getAverage() <= 70.0) ? 1.0 : 0.0;
            monitor.recordMetric(MetricType::COMPLIANCE_STATUS, cpu_compliance,
                               MetricUnit::BOOLEAN, "System", "cpu_utilization");
        }

        // Simulate memory compliance
        auto memory_stats = monitor.getStatistics(MetricType::MEMORY_USAGE, "System");
        if (memory_stats) {
            double memory_mb = memory_stats->getAverage() / (1024.0 * 1024.0);
            double memory_compliance = (memory_mb <= 500.0) ? 1.0 : 0.0;
            monitor.recordMetric(MetricType::COMPLIANCE_STATUS, memory_compliance,
                               MetricUnit::BOOLEAN, "System", "memory_usage");
        }
    }

private:
    std::random_device rd_;
    std::mt19937 gen_;
};

int main() {
    std::cout << "Performance Dashboard Demo\n";
    std::cout << "=========================\n\n";

    // Initialize performance metrics manager
    PerformanceMetricsManager& metrics_mgr = PerformanceMetricsManager::getInstance();
    if (metrics_mgr.initialize() != StatusCode::SUCCESS) {
        std::cerr << "Failed to initialize metrics manager\n";
        return 1;
    }

    // Define standard thresholds
    metrics_mgr.defineStandardFCCThresholds();

    // Initialize performance dashboard
    PerformanceDashboard dashboard;
    PerformanceDashboard::Config config;
    config.websocket_port = 8080;
    config.http_port = 8081;
    config.update_interval_ms = 100;
    config.auto_start = false;

    if (dashboard.initialize(config) != StatusCode::SUCCESS) {
        std::cerr << "Failed to initialize dashboard\n";
        return 1;
    }

    // Register metric categories
    dashboard.registerCategory(PerformanceDashboard::MetricCategory::FCC_PERFORMANCE,
                              {"FCC"});
    dashboard.registerCategory(PerformanceDashboard::MetricCategory::SENSOR_FUSION,
                              {"SensorFusion"});
    dashboard.registerCategory(PerformanceDashboard::MetricCategory::ENVELOPE_PROTECTION,
                              {"FEP"});
    dashboard.registerCategory(PerformanceDashboard::MetricCategory::SYSTEM_HEALTH,
                              {"System"});
    dashboard.registerCategory(PerformanceDashboard::MetricCategory::COMPLIANCE,
                              {"System"});

    // Set up alert callback
    dashboard.setAlertCallback([](const PerformanceDashboard::MetricUpdate& update) {
        std::cout << "[ALERT] " << update.component << "/" << update.metric_name
                  << " threshold exceeded: " << update.value << "\n";
    });

    // Start dashboard
    if (dashboard.start() != StatusCode::SUCCESS) {
        std::cerr << "Failed to start dashboard\n";
        return 1;
    }

    std::cout << "Dashboard started successfully!\n";
    std::cout << "WebSocket server running on port " << config.websocket_port << "\n";
    std::cout << "Open http://localhost:" << config.http_port << " in your browser\n\n";

    // Create simulators
    FCCSimulator fcc_sim;
    SensorSimulator sensor_sim;
    FEPSimulator fep_sim;
    SystemHealthSimulator health_sim;
    ComplianceSimulator compliance_sim;

    // Simulation loop
    std::cout << "Starting metric simulation...\n";
    std::cout << "Press Ctrl+C to stop\n\n";

    try {
        while (true) {
            // Simulate metrics at different rates
            fcc_sim.simulateMetrics();
            sensor_sim.simulateMetrics();
            fep_sim.simulateMetrics();
            health_sim.simulateMetrics();
            compliance_sim.simulateMetrics();

            // Check thresholds
            metrics_mgr.getMonitor().checkThresholds();

            // Sleep for 100ms
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
        }
    } catch (const std::exception& e) {
        std::cerr << "Error: " << e.what() << "\n";
    }

    // Stop dashboard
    dashboard.stop();

    std::cout << "\nDashboard stopped.\n";

    // Generate final report
    std::cout << "\nFinal Performance Report:\n";
    std::cout << "========================\n";
    std::cout << metrics_mgr.generateReport() << "\n";

    return 0;
}