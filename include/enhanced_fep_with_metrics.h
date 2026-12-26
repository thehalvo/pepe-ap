#ifndef ENHANCED_FEP_WITH_METRICS_H
#define ENHANCED_FEP_WITH_METRICS_H

#include "flight_envelope_protection.h"
#include "fep_performance_metrics.h"
#include "fep_safety_allocation.h"
#include "fep_flight_data_logger.h"
#include "warning_system.h"
#include "aircraft_configuration.h"
#include <memory>
#include <vector>
#include <string>
#include <unordered_map>
#include <mutex>
#include <atomic>
#include <chrono>

namespace ap {

class EnhancedFEPWithMetrics : public FlightEnvelopeProtection {
public:
    explicit EnhancedFEPWithMetrics(const AircraftConfiguration& config,
                                  WarningSystem* warning_system = nullptr);

    ~EnhancedFEPWithMetrics() override = default;

    StatusCode initialize() override;
    StatusCode update(const AircraftState& state) override;
    ControlCommands protectCommands(const ControlCommands& commands) override;
    std::pair<size_t, size_t> getTimingComplianceStats() const override;
    double getLastResponseTimeMs() const override;
    double getLastAoAControlErrorDegrees() const override;
    uint16_t getLastAppliedProtectionLimitMask() const override;
    FEPInterventionDeliveryToken getInterventionDeliveryToken(
        uint16_t limit_mask) const override;
    void recordInterventionDeliveryAttempt(
        const FEPInterventionDeliveryToken& token,
        TimePoint attempted_at,
        bool accepted) override;
    FEPInterventionTimingEvidence getInterventionTimingEvidence() const override;
    void setEnabled(bool enabled) override;
    bool isEnabled() const override;
    bool isProtectionActive() const override;
    std::vector<EnvelopeLimit> getLimits() const override;
    ProtectionStatus getProtectionStatus(LimitType type) const override;
    StatusCode registerCoordinationCallback(ProtectionCoordinationCallback callback) override;
    StatusCode notifyProtectionStatus(const ProtectionStatus& status) override;
    AircraftConfigurationChangeData getCurrentConfiguration() const override;
    bool isConfigurationChangeInterfaceActive() const override;
    StatusCode onAircraftConfigurationChange(const AircraftConfigurationChangeData& config_data) override;
    StatusCode registerConfigurationChangeCallback(AircraftConfigurationChangeCallback callback) override;

    std::shared_ptr<FEPPerformanceMetricsCollector> getMetricsCollector() const;
    const FEPPerformanceMonitor& getPerformanceMonitor() const;
    StatusCode setFlightDataRecorder(
        std::shared_ptr<FlightDataRecorderInterface> fdr_interface) override;
    bool isFDRLoggingEnabled() const;
    std::string getFDRComplianceReport() const;
    bool meetsPerformanceRequirements() const;
    std::string generateComprehensiveReport() const;
    StatusCode exportCertificationData(const std::string& filename) const;
    StatusCode performComprehensiveSelfTest();

private:
    void checkForLimitApproach(const AircraftState& state);
    void recordLimitViolations(const AircraftState& state);
    bool isProtectionApplied(const ControlCommands& original, const ControlCommands& protected_cmds) const;
    FEPEngagementType determineEngagementType(const ControlCommands& original, const ControlCommands& protected_cmds) const;
    FEPEngagementType mapLimitToEngagementType(LimitType limit_type) const;
    StatusCode registerEnvelopeViolationWarnings();
    WarningConfig createSpeedWarningConfig(const std::string& id, const std::string& message, const std::string& color);
    WarningConfig createAoAWarningConfig(const std::string& id, const std::string& message, const std::string& color);
    WarningConfig createBankWarningConfig(const std::string& id, const std::string& message, const std::string& color);
    WarningConfig createPitchWarningConfig(const std::string& id, const std::string& message, const std::string& color);
    WarningConfig createLoadFactorWarningConfig(const std::string& id, const std::string& message, const std::string& color);
    void checkAndActivateEnvelopeWarnings(const AircraftState& state);
    bool detectEnvelopeExceedance(const AircraftState& state) const;
    std::string determineEnvelopeParameter(const AircraftState& state) const;
    void recordAccuracyMetrics();
    void validateCertificationTiming(double detection_time_ms, double intervention_time_ms, double total_time_ms, const std::string& envelope_param);
    void recordCertificationViolation(const std::string& requirement_id, const std::string& requirement_desc, double measured_value, double required_value, const std::string& context);
    void updateCertificationTimingStatistics(double detection_time_ms, double intervention_time_ms, double total_time_ms);
    std::string generateCertificationTimingReport() const;
    bool isCertificationCompliant() const;

    AircraftConfiguration aircraft_config_;
    std::shared_ptr<FlightEnvelopeProtection> base_fep_;
    std::shared_ptr<FEPPerformanceMetricsCollector> metrics_collector_;
    std::unique_ptr<FEPPerformanceMonitor> performance_monitor_;
    std::unique_ptr<FEPFlightDataLogger> fdr_logger_;
    AircraftState current_state_;
    WarningSystem* warning_system_;
    std::unique_ptr<WarningSystem> owned_warning_system_;
    std::unordered_map<LimitType, std::string> limit_warning_ids_;
    std::unordered_map<LimitType, bool> warning_active_state_;

    struct CertificationTimingRecord {
        std::chrono::system_clock::time_point timestamp;
        std::string requirement_id;
        std::string envelope_parameter;
        double detection_time_ms;
        double intervention_time_ms;
        double total_time_ms;
        double required_max_time_ms;
        bool compliant;
        DesignAssuranceLevel dal;
        std::string description;
    };

    struct CertificationViolation {
        std::chrono::system_clock::time_point timestamp;
        std::string requirement_id;
        std::string description;
        double measured_value;
        double required_value;
        double excess_value;
        std::string context;
        DesignAssuranceLevel dal;
        bool critical;
    };

    struct CertificationTimingStatistics {
        size_t total_measurements = 0;
        double min_detection_time = 0.0;
        double max_detection_time = 0.0;
        double avg_detection_time = 0.0;
        double min_intervention_time = 0.0;
        double max_intervention_time = 0.0;
        double avg_intervention_time = 0.0;
        double min_total_time = 0.0;
        double max_total_time = 0.0;
        double avg_total_time = 0.0;
        double compliance_rate = 1.0;
        std::chrono::system_clock::time_point last_update;
    };

    std::vector<CertificationTimingRecord> certification_timing_log_;
    std::vector<CertificationViolation> certification_violations_;
    CertificationTimingStatistics timing_stats_;

    std::atomic<size_t> total_timing_validations_{0};
    std::atomic<size_t> compliant_timing_validations_{0};
    std::atomic<size_t> non_compliant_timing_validations_{0};
    std::atomic<double> last_detection_phase_ms_{0.0};
    std::atomic<double> last_intervention_phase_ms_{0.0};
    std::array<uint64_t, FEP_LIMIT_TYPE_COUNT> reported_timing_event_ids_{};

    mutable std::mutex certification_mutex_;
};

std::unique_ptr<EnhancedFEPWithMetrics> createEnhancedFEPWithMetrics(
    const AircraftConfiguration& config, WarningSystem* warning_system = nullptr);

} // namespace ap

#endif // ENHANCED_FEP_WITH_METRICS_H
