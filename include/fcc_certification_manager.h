#ifndef FCC_CERTIFICATION_MANAGER_H
#define FCC_CERTIFICATION_MANAGER_H

#include "ap_types.h"
#include "fcc_tracking_accuracy_validator.h"
#include "fcc_loop_delay_validator.h"
#include "fcc_cpu_utilization_monitor.h"
#include "fcc_fault_detection_timing_tracker.h"
#include "fcc_mcdc_coverage_reporter.h"
#include "fcc_performance_requirements_monitor.h"
#include <memory>
#include <string>

namespace ap {

/**
 * @brief FCC Certification Manager
 *
 * Integrates all DO-178C certification validation components for the
 * Flight Control Computer. Provides centralized management of:
 * - Tracking accuracy validation
 * - Loop delay validation
 * - CPU utilization monitoring
 * - Fault detection timing tracking
 * - MC/DC coverage reporting
 * - Performance requirements continuous monitoring
 *
 * DAL: A (certification-critical)
 */
class FCCCertificationManager {
public:
    FCCCertificationManager();
    ~FCCCertificationManager() = default;

    /**
     * @brief Initialize all certification components
     * @return Status code
     */
    StatusCode initialize();

    /**
     * @brief Get tracking accuracy validator
     * @return Shared pointer to validator
     */
    std::shared_ptr<FCCTrackingAccuracyValidator> getTrackingAccuracyValidator() {
        return tracking_accuracy_validator_;
    }

    /**
     * @brief Get loop delay validator
     * @return Shared pointer to validator
     */
    std::shared_ptr<FCCLoopDelayValidator> getLoopDelayValidator() {
        return loop_delay_validator_;
    }

    /**
     * @brief Get CPU utilization monitor
     * @return Shared pointer to monitor
     */
    std::shared_ptr<FCCCpuUtilizationMonitor> getCpuUtilizationMonitor() {
        return cpu_utilization_monitor_;
    }

    /**
     * @brief Get fault detection timing tracker
     * @return Shared pointer to tracker
     */
    std::shared_ptr<FCCFaultDetectionTimingTracker> getFaultDetectionTracker() {
        return fault_detection_tracker_;
    }

    /**
     * @brief Get MC/DC coverage reporter
     * @return Shared pointer to reporter
     */
    std::shared_ptr<FCCMCDCCoverageReporter> getMCDCReporter() {
        return mcdc_reporter_;
    }

    /**
     * @brief Get performance requirements monitor
     * @return Shared pointer to performance monitor
     */
    std::shared_ptr<FCCPerformanceRequirementsMonitor> getPerformanceMonitor() {
        return performance_monitor_;
    }

    /**
     * @brief Generate comprehensive certification report
     * @param output_dir Output directory for reports
     * @return true if all reports generated successfully
     */
    bool generateCertificationReports(const std::string& output_dir);

    /**
     * @brief Check overall certification compliance
     * @return Map of requirement ID to compliance status
     */
    std::map<std::string, bool> getOverallComplianceStatus() const;

    /**
     * @brief Enable continuous validation for all components
     * @param enabled Enable state
     */
    void setContinuousValidation(bool enabled);

    /**
     * @brief Get certification readiness summary
     * @return Human-readable summary
     */
    std::string getCertificationReadinessSummary() const;

private:
    // Certification components
    std::shared_ptr<FCCTrackingAccuracyValidator> tracking_accuracy_validator_;
    std::shared_ptr<FCCLoopDelayValidator> loop_delay_validator_;
    std::shared_ptr<FCCCpuUtilizationMonitor> cpu_utilization_monitor_;
    std::shared_ptr<FCCFaultDetectionTimingTracker> fault_detection_tracker_;
    std::shared_ptr<FCCMCDCCoverageReporter> mcdc_reporter_;
    std::shared_ptr<FCCPerformanceRequirementsMonitor> performance_monitor_;

    // State
    bool initialized_ = false;
};

} // namespace ap

#endif // FCC_CERTIFICATION_MANAGER_H