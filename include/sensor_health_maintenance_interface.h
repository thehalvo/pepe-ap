#ifndef SENSOR_HEALTH_MAINTENANCE_INTERFACE_H
#define SENSOR_HEALTH_MAINTENANCE_INTERFACE_H

/**
 * @file sensor_health_maintenance_interface.h
 * @brief Sensor Health to Maintenance Data System Interface (IR-SIF-06)
 *
 * This component provides the integration between the sensor health prediction
 * system and the maintenance data system. It transmits sensor health reports,
 * anomaly detections, RUL predictions, and maintenance recommendations to the
 * Central Maintenance Computer (CMC) for recording and ground system download.
 *
 * DO-178C Level: DAL B (sensor health data affects flight control decisions)
 * Requirement: IR-SIF-06 - Sensor health information to maintenance data system
 *
 * Features:
 * - Periodic sensor health status updates to CMC
 * - Fault reporting for sensor degradation and anomalies
 * - RUL predictions and maintenance recommendations transmission
 * - ARINC 429/629 compliant data encoding
 * - Performance metrics and diagnostic capabilities
 */

#include "sensor_health_prediction_system.h"
#include "maintenance_computer_interface.h"
#include "ap_types.h"
#include <memory>
#include <atomic>
#include <mutex>
#include <chrono>
#include <functional>
#include <unordered_map>
#include <vector>
#include <string>

namespace ap { class SensorInterface; }

namespace autopilot {

// Forward declarations
class SensorHealthPredictionSystem;

/**
 * @brief Sensor fault codes for maintenance reporting
 *
 * ATA Chapter 34 (Navigation) fault codes for sensor health issues
 */
namespace SensorHealthFaultCodes {
    constexpr const char* SENSOR_DEGRADATION = "SH-001";
    constexpr const char* SENSOR_DRIFT_DETECTED = "SH-002";
    constexpr const char* SENSOR_BIAS_DETECTED = "SH-003";
    constexpr const char* SENSOR_PRECISION_LOSS = "SH-004";
    constexpr const char* SENSOR_INTERMITTENT_FAILURE = "SH-005";
    constexpr const char* SENSOR_STUCK_VALUE = "SH-006";
    constexpr const char* SENSOR_SPIKE_DETECTED = "SH-007";
    constexpr const char* SENSOR_CALIBRATION_LOSS = "SH-008";
    constexpr const char* SENSOR_RESPONSE_LAG = "SH-009";
    constexpr const char* SENSOR_NONLINEARITY = "SH-010";
    constexpr const char* SENSOR_RUL_CRITICAL = "SH-011";
    constexpr const char* SENSOR_MAINTENANCE_REQUIRED = "SH-012";
    constexpr const char* SENSOR_FAILED = "SH-013";
    constexpr const char* SENSOR_VALIDATION_FAILURE = "SH-014";
    constexpr const char* SENSOR_CROSS_TALK = "SH-015";
}

/**
 * @brief Configuration for sensor health maintenance interface
 */
struct SensorHealthMaintenanceConfig {
    // Update intervals
    std::chrono::milliseconds health_update_interval{1000};     // Health status update rate
    std::chrono::milliseconds fault_check_interval{100};        // Fault condition check rate
    std::chrono::milliseconds rul_update_interval{60000};       // RUL prediction update rate (1 min)

    // Fault reporting thresholds
    double degradation_fault_threshold{0.7};        // Report fault when health < this
    double critical_fault_threshold{0.5};           // Report critical fault when health < this
    double failed_fault_threshold{0.3};             // Report failure when health < this
    double rul_warning_hours{168.0};                // RUL warning threshold (1 week)
    double rul_critical_hours{24.0};                // RUL critical threshold (24 hours)
    double failure_probability_threshold{0.3};      // Alert when failure probability > this

    // ARINC labels for sensor health data
    avionics::ARINC429Label health_status_label{static_cast<avionics::ARINC429Label>(290)};
    avionics::ARINC429Label rul_data_label{static_cast<avionics::ARINC429Label>(291)};
    avionics::ARINC429Label degradation_data_label{static_cast<avionics::ARINC429Label>(292)};

    // Feature enables
    bool enable_periodic_updates{true};
    bool enable_anomaly_detection{true};
    bool enable_rul_prediction{true};
    bool enable_maintenance_recommendations{true};
    bool enable_trend_analysis{true};

    // System identification
    std::string system_id{"SENSOR_HEALTH_MONITOR"};
    std::string ata_chapter{"34"};  // ATA 34: Navigation

    // Logging and diagnostics
    bool enable_detailed_logging{true};
    size_t max_fault_history{1000};
};

/**
 * @brief Sensor health status summary for maintenance display
 */
struct SensorHealthSummary {
    std::string sensor_name;
    double health_score;                            // 0.0 to 1.0
    std::string health_status;                      // HEALTHY, DEGRADING, CRITICAL, FAILED
    double remaining_useful_life_hours;
    double failure_probability_24h;
    std::string dominant_failure_mode;
    bool maintenance_required;
    std::string maintenance_urgency;
    std::chrono::system_clock::time_point last_assessment;
    std::vector<std::string> active_anomalies;
    std::vector<std::string> maintenance_actions;
};

/**
 * @brief Performance metrics for the sensor health maintenance interface
 */
struct SensorHealthMaintenanceMetrics {
    uint64_t health_updates_sent{0};
    uint64_t faults_reported{0};
    uint64_t faults_cleared{0};
    uint64_t rul_updates_sent{0};
    uint64_t recommendations_sent{0};
    uint64_t transmission_errors{0};
    double average_update_latency_ms{0.0};
    std::chrono::steady_clock::time_point last_update;
    bool interface_healthy{true};
};

/**
 * @brief Sensor Health to Maintenance Interface
 *
 * Provides the bridge between the sensor health prediction system and
 * the maintenance computer interface per requirement IR-SIF-06.
 *
 * DAL: B (sensor health information affects flight control decisions)
 */
class SensorHealthMaintenanceInterface {
public:
    SensorHealthMaintenanceInterface();
    ~SensorHealthMaintenanceInterface();

    /**
     * @brief Initialize the interface with configuration
     * @param config Configuration parameters
     * @return Status code indicating success or failure
     */
    ap::StatusCode initialize(const SensorHealthMaintenanceConfig& config);

    /**
     * @brief Shutdown the interface
     * @return Status code indicating success or failure
     */
    ap::StatusCode shutdown();

    /**
     * @brief Set the sensor health prediction system source
     * @param health_system Shared pointer to health prediction system
     * @return Status code indicating success or failure
     */
    ap::StatusCode setSensorHealthSystem(
        std::shared_ptr<SensorHealthPredictionSystem> health_system);

    /**
     * @brief Set the maintenance computer interface destination
     * @param maintenance_interface Shared pointer to maintenance interface
     * @return Status code indicating success or failure
     */
    ap::StatusCode setMaintenanceInterface(
        std::shared_ptr<ap::MaintenanceComputerInterface> maintenance_interface);

    /**
     * @brief Process and transmit sensor health report
     * @param sensor_name Name of the sensor
     * @param health_report Health report from prediction system
     * @return Status code indicating success or failure
     */
    ap::StatusCode processHealthReport(
        const std::string& sensor_name,
        const SensorHealthPredictionSystem::HealthReport& health_report);

    /**
     * @brief Process and transmit sensor health indicators
     * @param sensor_name Name of the sensor
     * @param indicators Current health indicators
     * @return Status code indicating success or failure
     */
    ap::StatusCode processHealthIndicators(
        const std::string& sensor_name,
        const SensorHealthPredictionSystem::HealthIndicators& indicators);

    /**
     * @brief Update periodic health status to maintenance computer
     * @return Status code indicating success or failure
     */
    ap::StatusCode updatePeriodicHealthStatus(const ap::SensorInterface* sensors = nullptr);

    /**
     * @brief Report sensor anomaly to maintenance computer
     * @param sensor_name Name of the affected sensor
     * @param anomaly_type Type of anomaly detected
     * @param description Detailed description
     * @param severity Fault severity level
     * @return Status code indicating success or failure
     */
    ap::StatusCode reportSensorAnomaly(
        const std::string& sensor_name,
        const std::string& anomaly_type,
        const std::string& description,
        ap::MaintenancePriority severity = ap::MaintenancePriority::ADVISORY);

    /**
     * @brief Report sensor failure mode detection
     * @param sensor_name Name of the affected sensor
     * @param failure_mode Detected failure mode
     * @param probability Probability of this failure mode
     * @return Status code indicating success or failure
     */
    ap::StatusCode reportFailureModeDetection(
        const std::string& sensor_name,
        SensorHealthPredictionSystem::FailureMode failure_mode,
        double probability);

    /**
     * @brief Report RUL prediction to maintenance computer
     * @param sensor_name Name of the sensor
     * @param rul_hours Remaining useful life in hours
     * @param confidence_interval Confidence interval (+/- hours)
     * @return Status code indicating success or failure
     */
    ap::StatusCode reportRULPrediction(
        const std::string& sensor_name,
        double rul_hours,
        double confidence_interval);

    /**
     * @brief Report maintenance recommendation
     * @param sensor_name Name of the sensor
     * @param recommendation Maintenance recommendation text
     * @param urgency Urgency level
     * @return Status code indicating success or failure
     */
    ap::StatusCode reportMaintenanceRecommendation(
        const std::string& sensor_name,
        const std::string& recommendation,
        const std::string& urgency);

    /**
     * @brief Clear sensor fault when condition resolves
     * @param sensor_name Name of the sensor
     * @param fault_code Fault code to clear
     * @return Status code indicating success or failure
     */
    ap::StatusCode clearSensorFault(
        const std::string& sensor_name,
        const std::string& fault_code);

    /**
     * @brief Get health summary for all monitored sensors
     * @return Vector of sensor health summaries
     */
    std::vector<SensorHealthSummary> getAllSensorHealthSummaries() const;

    /**
     * @brief Get health summary for specific sensor
     * @param sensor_name Name of the sensor
     * @return Health summary if found
     */
    std::optional<SensorHealthSummary> getSensorHealthSummary(
        const std::string& sensor_name) const;

    /**
     * @brief Register callback for maintenance alerts
     * @param callback Function to call on new maintenance message
     * @return Callback ID for later removal
     */
    int registerAlertCallback(
        std::function<void(const std::string& sensor_name,
                          const ap::MaintenanceMessage& message)> callback);

    /**
     * @brief Unregister alert callback
     * @param callback_id ID returned from registerAlertCallback
     * @return true if callback was removed
     */
    bool unregisterAlertCallback(int callback_id);

    /**
     * @brief Perform built-in test
     * @return Status code indicating success or failure
     */
    ap::StatusCode performBuiltInTest();

    /**
     * @brief Check if interface is healthy
     * @return true if operating normally
     */
    bool isHealthy() const;

    /**
     * @brief Get interface performance metrics
     * @return Current performance metrics
     */
    SensorHealthMaintenanceMetrics getMetrics() const;

    /**
     * @brief Get configuration
     * @return Current configuration
     */
    const SensorHealthMaintenanceConfig& getConfig() const { return config_; }

    /**
     * @brief Update configuration
     * @param config New configuration
     */
    void updateConfig(const SensorHealthMaintenanceConfig& config);

    /**
     * @brief Generate certification compliance report
     * @return Compliance report string
     */
    std::string generateComplianceReport() const;

private:
    SensorHealthMaintenanceConfig config_;

    // Connected systems
    std::shared_ptr<SensorHealthPredictionSystem> health_system_;
    std::shared_ptr<ap::MaintenanceComputerInterface> maintenance_interface_;

    // State management
    std::atomic<bool> initialized_{false};
    std::atomic<bool> healthy_{true};

    // Sensor health tracking
    mutable std::mutex health_mutex_;
    std::unordered_map<std::string, SensorHealthSummary> sensor_summaries_;
    std::unordered_map<std::string, std::vector<std::string>> active_faults_;

    // Callback management
    mutable std::mutex callback_mutex_;
    std::unordered_map<int, std::function<void(const std::string&,
                                               const ap::MaintenanceMessage&)>> callbacks_;
    std::atomic<int> next_callback_id_{1};

    // Performance tracking
    mutable std::mutex metrics_mutex_;
    SensorHealthMaintenanceMetrics metrics_;

    // Timing
    std::chrono::steady_clock::time_point last_health_update_;
    std::chrono::steady_clock::time_point last_fault_check_;
    std::chrono::steady_clock::time_point last_rul_update_;

    // Internal methods

    /**
     * @brief Convert health report to maintenance message
     */
    ap::MaintenanceMessage convertToMaintenanceMessage(
        const std::string& sensor_name,
        const SensorHealthPredictionSystem::HealthReport& report) const;

    /**
     * @brief Convert health indicators to system health snapshot
     */
    ap::SystemHealthSnapshot convertToHealthSnapshot(
        const std::string& sensor_name,
        const SensorHealthPredictionSystem::HealthIndicators& indicators,
        double health_score) const;

    /**
     * @brief Get fault code for failure mode
     */
    std::string getFaultCodeForFailureMode(
        SensorHealthPredictionSystem::FailureMode mode) const;

    /**
     * @brief Get failure mode description
     */
    std::string getFailureModeDescription(
        SensorHealthPredictionSystem::FailureMode mode) const;

    /**
     * @brief Determine maintenance priority from health status
     */
    ap::MaintenancePriority determinePriority(
        const std::string& health_status,
        double health_score,
        double rul_hours) const;

    /**
     * @brief Determine fault classification from health status
     */
    ap::FaultClassification determineClassification(
        const std::string& health_status,
        double health_score) const;

    /**
     * @brief Update sensor summary from health report
     */
    void updateSensorSummary(
        const std::string& sensor_name,
        const SensorHealthPredictionSystem::HealthReport& report);

    /**
     * @brief Dispatch callbacks for new maintenance message
     */
    void dispatchCallbacks(
        const std::string& sensor_name,
        const ap::MaintenanceMessage& message);

    /**
     * @brief Generate unique message ID
     */
    std::string generateMessageId(const std::string& sensor_name) const;

    /**
     * @brief Update performance metrics
     */
    void updateMetrics(bool success, double latency_ms);
};

/**
 * @brief Factory function to create sensor health maintenance interface
 * @return Unique pointer to interface instance
 */
std::unique_ptr<SensorHealthMaintenanceInterface> createSensorHealthMaintenanceInterface();

} // namespace autopilot

#endif // SENSOR_HEALTH_MAINTENANCE_INTERFACE_H
