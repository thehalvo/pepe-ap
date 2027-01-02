#pragma once

#include "aural_alert_system.h"
#include "ap_types.h"
#include "timing_requirements_verification.h"
#include <chrono>
#include <vector>
#include <map>
#include <string>
#include <memory>
#include <mutex>

namespace ap {

/**
 * @brief Timing validation result for aural alerts
 */
struct AuralAlertTimingResult {
    std::string alert_id;
    AutopilotMode mode;
    AuralAlertPriority priority;
    std::chrono::steady_clock::time_point request_time;
    std::chrono::steady_clock::time_point playback_time;
    std::chrono::milliseconds measured_latency;
    std::chrono::milliseconds max_allowed_latency;
    bool compliant;
    bool do178c_compliant;
    std::string violation_reason;
};

/**
 * @brief Comprehensive timing metrics for aural alerts
 */
struct AuralAlertTimingMetrics {
    size_t total_alerts_validated;
    size_t timing_compliant_count;
    size_t do178c_compliant_count;
    double average_latency_ms;
    double max_latency_ms;
    double min_latency_ms;
    std::map<AuralAlertPriority, double> average_latency_by_priority;
    std::map<AuralAlertPriority, size_t> violation_count_by_priority;
    std::map<AutopilotMode, double> average_latency_by_mode;
    std::map<AutopilotMode, size_t> violation_count_by_mode;
    double do178c_compliance_percentage;
    size_t critical_violations;
    size_t warning_violations;
    size_t comprehensive_500ms_violations;
};

/**
 * @brief Aural Alert Timing Validator
 *
 * Validates aural alert timing for DO-178C compliance.
 * Monitors and reports on timing performance for all priority levels.
 * Generates certification evidence for aural alert system compliance.
 *
 * Key features:
 * - Real-time timing validation for all aural alerts
 * - Priority-based timing requirements enforcement
 * - DO-178C Section 2.2 compliance monitoring
 * - Comprehensive timing metrics and reporting
 * - Certification evidence generation
 *
 * DAL: A (loss of aural alerts could mask critical conditions)
 */
class AuralAlertTimingValidator {
public:
    /**
     * @brief Constructor
     */
    AuralAlertTimingValidator();

    ~AuralAlertTimingValidator();

    /**
     * @brief Initialize the timing validator
     * @param alert_system Pointer to aural alert system to monitor
     * @return Status code indicating success or failure
     */
    StatusCode initialize(std::shared_ptr<AuralAlertSystem> alert_system);

    /**
     * @brief Start timing validation for an alert
     * @param alert_id Alert identifier
     * @param mode Autopilot mode triggering the alert
     * @param priority Alert priority
     * @return Status code indicating success or failure
     */
    StatusCode startAlertTiming(const std::string& alert_id,
                               AutopilotMode mode,
                               AuralAlertPriority priority,
                               std::shared_ptr<AnnunciationDelivery> delivery = {});

    /**
     * @brief Complete timing validation when alert plays
     * @param alert_id Alert identifier
     * @return Timing result with compliance status
     */
    AuralAlertTimingResult completeAlertTiming(const std::string& alert_id);
    AuralAlertTimingResult failAlertTiming(
        const std::string& alert_id,
        TimePoint failure_time,
        const std::string& reason);
    void cancelAlertTiming(const std::string& alert_id);

    /**
     * @brief Validate timing for a complete alert cycle
     * @param alert Active alert to validate
     * @return Timing result with compliance status
     */
    AuralAlertTimingResult validateAlertTiming(const ActiveAuralAlert& alert);

    /**
     * @brief Get comprehensive timing metrics
     * @return Current timing metrics
     */
    AuralAlertTimingMetrics getTimingMetrics() const;

    /**
     * @brief Check if system meets DO-178C requirements
     * @return True if compliant with DO-178C timing requirements
     */
    bool isDO178CCompliant() const;

    /**
     * @brief Get timing violations report
     * @return Vector of timing violation descriptions
     */
    std::vector<AuralAlertTimingResult> getTimingViolations() const;

    /**
     * @brief Generate DO-178C compliance report
     * @return Formatted compliance report string
     */
    std::string generateDO178CComplianceReport() const;

    /**
     * @brief Clear all timing data and metrics
     */
    void reset();

    /**
     * @brief Set custom timing requirements for testing
     * @param priority Alert priority
     * @param max_latency Maximum allowed latency
     * @return Status code indicating success or failure
     */
    StatusCode setCustomTimingRequirement(AuralAlertPriority priority,
                                         std::chrono::milliseconds max_latency);

    /**
     * @brief Enable detailed timing logging
     * @param enabled True to enable detailed logging
     */
    void setDetailedLogging(bool enabled);

    /**
     * @brief Export timing data for certification evidence
     * @param filepath Path to export file
     * @return Status code indicating success or failure
     */
    StatusCode exportTimingData(const std::string& filepath) const;

    /**
     * @brief Validate comprehensive 500ms requirement
     * @param latency Measured latency
     * @return True if meets DO-178C 500ms requirement
     */
    static bool validateComprehensive500msRequirement(std::chrono::milliseconds latency);

    /**
     * @brief Get maximum allowed latency for priority
     * @param priority Alert priority
     * @return Maximum allowed latency per DO-178C
     */
    static std::chrono::milliseconds getMaxAllowedLatency(AuralAlertPriority priority);

private:
    /**
     * @brief Alert timing entry
     */
    struct AlertTimingEntry {
        std::string alert_id;
        AutopilotMode mode;
        AuralAlertPriority priority;
        std::chrono::steady_clock::time_point start_time;
        std::chrono::steady_clock::time_point end_time;
        std::shared_ptr<AnnunciationDelivery> delivery;
    };

    /**
     * @brief Update internal timing metrics
     * @param result Timing result to incorporate
     */
    void updateMetrics(const AuralAlertTimingResult& result);

    /**
     * @brief Log timing violation
     * @param result Timing result with violation
     */
    void logTimingViolation(const AuralAlertTimingResult& result);

    /**
     * @brief Calculate DO-178C compliance percentage
     * @return Compliance percentage (0-100)
     */
    double calculateDO178CCompliance() const;

    // Aural alert system reference
    std::shared_ptr<AuralAlertSystem> aural_alert_system_;
    int alert_callback_id_ = -1;
    bool timingCompliantUnlocked() const;

    // Active timing entries
    std::map<std::string, AlertTimingEntry> active_timings_;

    // Completed timing results
    std::vector<AuralAlertTimingResult> completed_timings_;

    // Timing violations
    std::vector<AuralAlertTimingResult> timing_violations_;

    // Timing metrics
    AuralAlertTimingMetrics metrics_;

    // Custom timing requirements (for testing)
    std::map<AuralAlertPriority, std::chrono::milliseconds> custom_requirements_;

    // Configuration
    bool initialized_;
    bool detailed_logging_;

    // Thread safety
    mutable std::mutex mutex_;
};

/**
 * @brief Factory function to create aural alert timing validator
 * @return Unique pointer to timing validator
 */
std::unique_ptr<AuralAlertTimingValidator> createAuralAlertTimingValidator();

} // namespace ap
