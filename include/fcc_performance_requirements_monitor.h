#ifndef FCC_PERFORMANCE_REQUIREMENTS_MONITOR_H
#define FCC_PERFORMANCE_REQUIREMENTS_MONITOR_H

#include "ap_types.h"
#include "certification.h"
#include "fcc_tracking_accuracy_validator.h"
#include "fcc_cpu_utilization_monitor.h"
#include <chrono>
#include <memory>
#include <mutex>
#include <atomic>
#include <map>
#include <vector>

namespace ap {

/**
 * @brief Real-time performance alert
 */
struct PerformanceAlert {
    TimePoint timestamp;
    std::string requirement_id;
    std::string alert_type;
    std::string description;
    double measured_value;
    double required_value;
    FlightPhase flight_phase;
    bool is_critical;
};

/**
 * @brief Performance requirements status
 */
struct PerformanceRequirementsStatus {
    // Altitude hold accuracy
    bool altitude_accuracy_compliant;
    double altitude_accuracy_current;
    double altitude_accuracy_trend;  // Positive = improving, negative = degrading
    size_t altitude_violations_last_minute;

    // Heading hold accuracy
    bool heading_accuracy_compliant;
    double heading_accuracy_current;
    double heading_accuracy_trend;
    size_t heading_violations_last_minute;

    // CPU utilization headroom
    bool cpu_headroom_compliant;
    double cpu_utilization_current;
    double cpu_utilization_peak_last_minute;
    double cpu_headroom_percent;  // Available headroom

    // Overall status
    bool all_requirements_met;
    size_t active_alerts;
    TimePoint last_update;
};

/**
 * @brief Certification evidence package
 */
struct FCCCertificationEvidencePackage {
    std::string requirement_id;
    std::string description;
    std::vector<std::string> test_results;
    std::map<std::string, double> performance_metrics;
    std::vector<std::string> compliance_artifacts;
    TimePoint generation_time;
    std::string approval_status;
};

/**
 * @brief FCC Performance Requirements Monitor
 *
 * Provides continuous monitoring and formal reporting of FCC performance
 * requirements per DO-178C DAL A/B:
 * - Continuous altitude hold accuracy monitoring during operation
 * - Formal tracking accuracy reporting for certification evidence
 * - CPU utilization headroom validation for fault detection capability
 *
 * DAL: A (certification-critical)
 */
class FCCPerformanceRequirementsMonitor {
public:
    // DO-178C Performance Requirements
    static constexpr Feet ALTITUDE_HOLD_ACCURACY_REQ = 50.0;      // ±50ft
    static constexpr Degrees HEADING_HOLD_ACCURACY_REQ = 2.0;     // ±2°
    static constexpr double MAX_CPU_UTILIZATION_REQ = 70.0;       // 70% max
    static constexpr double MIN_CPU_HEADROOM_REQ = 30.0;          // 30% headroom
    static constexpr size_t CONTINUOUS_MONITOR_WINDOW_SEC = 60;   // 1 minute window
    static constexpr size_t TREND_ANALYSIS_WINDOW_SEC = 300;      // 5 minute window

    FCCPerformanceRequirementsMonitor();
    ~FCCPerformanceRequirementsMonitor();

    /**
     * @brief Initialize the performance monitor
     * @param tracking_validator Shared pointer to tracking accuracy validator
     * @param cpu_monitor Shared pointer to CPU utilization monitor
     * @return Status code
     */
    StatusCode initialize(
        std::shared_ptr<FCCTrackingAccuracyValidator> tracking_validator,
        std::shared_ptr<FCCCpuUtilizationMonitor> cpu_monitor
    );

    /**
     * @brief Start continuous performance monitoring
     * @return Status code
     */
    StatusCode startContinuousMonitoring();

    /**
     * @brief Stop continuous monitoring
     * @return Status code
     */
    StatusCode stopContinuousMonitoring();

    /**
     * @brief Perform real-time performance check
     * @param flight_phase Current flight phase
     * @param autopilot_mode Current autopilot mode
     * @return Status code
     */
    StatusCode performRealtimeCheck(
        FlightPhase flight_phase,
        AutopilotMode autopilot_mode
    );

    /**
     * @brief Get current performance requirements status
     * @return Performance requirements status
     */
    PerformanceRequirementsStatus getStatus() const;

    /**
     * @brief Check if altitude hold accuracy is within requirements
     * @return true if compliant
     */
    bool isAltitudeAccuracyCompliant() const;

    /**
     * @brief Check if heading hold accuracy is within requirements
     * @return true if compliant
     */
    bool isHeadingAccuracyCompliant() const;

    /**
     * @brief Check if CPU headroom is sufficient
     * @return true if compliant
     */
    bool isCpuHeadroomSufficient() const;

    /**
     * @brief Get active performance alerts
     * @return Vector of active alerts
     */
    std::vector<PerformanceAlert> getActiveAlerts() const;

    /**
     * @brief Generate formal certification evidence report
     * @param output_dir Output directory for reports
     * @return true if successful
     */
    bool generateCertificationEvidence(const std::string& output_dir);

    /**
     * @brief Generate tracking accuracy certification report
     * @param filename Output filename
     * @return true if successful
     */
    bool generateTrackingAccuracyReport(const std::string& filename);

    /**
     * @brief Generate CPU utilization headroom report
     * @param filename Output filename
     * @return true if successful
     */
    bool generateCpuHeadroomReport(const std::string& filename);

    /**
     * @brief Create certification evidence package
     * @param requirement_id Requirement identifier
     * @return Certification evidence package
     */
    FCCCertificationEvidencePackage createEvidencePackage(
        const std::string& requirement_id
    );

    /**
     * @brief Enable/disable alert notifications
     * @param enabled Enable state
     */
    void setAlertNotifications(bool enabled);

    /**
     * @brief Set alert callback function
     * @param callback Function called when alert triggered
     */
    void setAlertCallback(std::function<void(const PerformanceAlert&)> callback);

    /**
     * @brief Get performance trend analysis
     * @return Map of metric name to trend value
     */
    std::map<std::string, double> getPerformanceTrends() const;

    /**
     * @brief Validate all performance requirements
     * @return true if all requirements met
     */
    bool validateAllRequirements() const;

    /**
     * @brief Get certification compliance summary
     * @return Human-readable compliance summary
     */
    std::string getComplianceSummary() const;

private:
    // Component references
    std::shared_ptr<FCCTrackingAccuracyValidator> tracking_validator_;
    std::shared_ptr<FCCCpuUtilizationMonitor> cpu_monitor_;

    // Monitoring state
    std::atomic<bool> initialized_;
    std::atomic<bool> continuous_monitoring_active_;
    std::unique_ptr<std::thread> monitor_thread_;
    std::atomic<bool> shutdown_requested_;

    // Performance status
    mutable std::mutex status_mutex_;
    PerformanceRequirementsStatus current_status_;
    TimePoint last_check_time_;

    // Alert management
    mutable std::mutex alerts_mutex_;
    std::vector<PerformanceAlert> active_alerts_;
    std::atomic<bool> alert_notifications_enabled_;
    std::function<void(const PerformanceAlert&)> alert_callback_;

    // Trend analysis
    struct TrendData {
        std::deque<std::pair<TimePoint, double>> values;
        double calculate_trend() const;
    };
    TrendData altitude_trend_data_;
    TrendData heading_trend_data_;
    TrendData cpu_trend_data_;

    // Certification tracking
    std::map<std::string, size_t> requirement_violations_;
    std::map<std::string, TimePoint> last_violation_time_;
    std::map<std::string, FCCCertificationEvidencePackage> evidence_packages_;

    /**
     * @brief Continuous monitoring thread function
     */
    void continuousMonitoringThread();

    /**
     * @brief Check altitude hold accuracy
     */
    void checkAltitudeHoldAccuracy();

    /**
     * @brief Check heading hold accuracy
     */
    void checkHeadingHoldAccuracy();

    /**
     * @brief Check CPU utilization headroom
     */
    void checkCpuUtilizationHeadroom();

    /**
     * @brief Update performance trends
     */
    void updatePerformanceTrends();

    /**
     * @brief Create performance alert
     * @param req_id Requirement ID
     * @param type Alert type
     * @param desc Description
     * @param measured Measured value
     * @param required Required value
     * @param critical Is critical alert
     * @return Performance alert
     */
    PerformanceAlert createAlert(
        const std::string& req_id,
        const std::string& type,
        const std::string& desc,
        double measured,
        double required,
        bool critical
    );

    /**
     * @brief Trigger performance alert
     * @param alert Alert to trigger
     */
    void triggerAlert(const PerformanceAlert& alert);

    /**
     * @brief Clear expired alerts
     */
    void clearExpiredAlerts();

    /**
     * @brief Log performance violation
     * @param requirement_id Requirement identifier
     * @param details Violation details
     */
    void logPerformanceViolation(
        const std::string& requirement_id,
        const std::string& details
    );

    /**
     * @brief Generate certification artifacts
     * @param requirement_id Requirement identifier
     * @return Vector of artifact filenames
     */
    std::vector<std::string> generateCertificationArtifacts(
        const std::string& requirement_id
    );
};

} // namespace ap

#endif // FCC_PERFORMANCE_REQUIREMENTS_MONITOR_H