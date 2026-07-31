#ifndef FEP_CATEGORY_ANOMALY_TRACKER_H
#define FEP_CATEGORY_ANOMALY_TRACKER_H

#include "issue_anomaly_tracker.h"
#include "flight_envelope_protection.h"
#include <memory>
#include <vector>
#include <map>
#include <string>
#include <chrono>

namespace ap {
namespace certification {

/**
 * @brief Category 1/2 anomaly classifications per DO-178C
 */
enum class AnomalyCategory {
    CATEGORY_1,  // Catastrophic or Hazardous anomalies
    CATEGORY_2,  // Major anomalies
    CATEGORY_3,  // Minor anomalies
    CATEGORY_4   // No effect anomalies
};

/**
 * @brief FEP-specific anomaly types
 */
enum class FEPAnomalyType {
    TIMING_VIOLATION,           // Response time > 200ms
    ENVELOPE_EXCEEDANCE,        // Unprotected limit exceedance
    RECOVERY_FAILURE,           // Failed to recover to safe flight
    CONTROL_AUTHORITY_LOSS,     // Insufficient control remaining
    SENSOR_DEGRADATION,         // Degraded sensor affecting FEP
    INTERVENTION_OSCILLATION,   // FEP intervention instability
    FALSE_ACTIVATION,           // Unnecessary FEP activation
    MISSED_PROTECTION,          // Failed to protect when needed
    PILOT_OVERRIDE_FAILURE,     // Cannot override when required
    COORDINATION_CONFLICT       // Conflict with other systems
};

/**
 * @brief Enhanced anomaly record for FEP
 */
struct FEPAnomalyRecord : public IssueRecord {
    AnomalyCategory category;
    FEPAnomalyType anomaly_type;

    // Context data
    std::string flight_phase;
    AircraftState aircraft_state_at_detection;
    std::vector<EnvelopeLimit> active_limits;

    // Impact assessment
    double safety_impact_score;      // 0-100 scale
    double mission_impact_score;     // 0-100 scale
    bool affects_certification;
    std::vector<std::string> affected_requirements;

    // Detection data
    std::string detection_method;    // "Simulator", "HIL", "Flight Test", etc.
    double confidence_level;         // Detection confidence 0-1
    std::map<std::string, double> telemetry_snapshot;

    // Mitigation
    std::string immediate_action;
    std::string long_term_mitigation;
    bool workaround_available;
};

/**
 * @brief Anomaly detection rule
 */
struct AnomalyDetectionRule {
    std::string rule_id;
    std::string name;
    FEPAnomalyType anomaly_type;
    AnomalyCategory default_category;

    // Detection logic
    std::function<bool(const AircraftState&, const ControlCommands&, const ControlCommands&)> detector;

    // Thresholds
    std::map<std::string, double> thresholds;
    bool enabled;
};

/**
 * @brief Category 1/2 anomaly tracker for FEP
 *
 * Specialized tracker for FEP-specific anomalies with
 * enhanced categorization per DO-178C requirements
 *
 * DAL: A (certification critical)
 */
class FEPCategoryAnomalyTracker {
public:
    FEPCategoryAnomalyTracker();
    ~FEPCategoryAnomalyTracker();

    /**
     * @brief Initialize the anomaly tracker
     * @param base_tracker Base issue tracker
     * @param fep FEP instance to monitor
     * @return Success status
     */
    bool initialize(std::shared_ptr<IssueAnomalyTracker> base_tracker,
                   std::shared_ptr<FlightEnvelopeProtection> fep);

    /**
     * @brief Register anomaly detection rule
     * @param rule Detection rule
     */
    void registerDetectionRule(const AnomalyDetectionRule& rule);

    /**
     * @brief Process FEP state for anomaly detection
     * @param state Current aircraft state
     * @param pilot_cmd Pilot commands
     * @param fep_cmd FEP output commands
     * @param response_time_ms FEP response time
     */
    void processState(const AircraftState& state,
                     const ControlCommands& pilot_cmd,
                     const ControlCommands& fep_cmd,
                     double response_time_ms);

    /**
     * @brief Report a detected anomaly
     * @param anomaly Anomaly record
     * @return Created issue ID
     */
    std::string reportAnomaly(const FEPAnomalyRecord& anomaly);

    /**
     * @brief Get all Category 1 anomalies
     * @return Vector of Category 1 anomalies
     */
    std::vector<FEPAnomalyRecord> getCategory1Anomalies() const;

    /**
     * @brief Get all Category 2 anomalies
     * @return Vector of Category 2 anomalies
     */
    std::vector<FEPAnomalyRecord> getCategory2Anomalies() const;

    /**
     * @brief Get anomaly statistics
     * @return Map of statistics
     */
    std::map<std::string, int> getAnomalyStatistics() const;

    /**
     * @brief Check if system meets certification criteria
     * @return True if no open Cat 1/2 anomalies
     */
    bool meetsCertificationCriteria() const;

    /**
     * @brief Generate Category 1/2 compliance report
     * @param output_path Report output path
     * @return Success status
     */
    bool generateComplianceReport(const std::string& output_path) const;

    /**
     * @brief Set anomaly categorization criteria
     * @param type Anomaly type
     * @param criteria Categorization criteria
     */
    void setCategoryCriteria(FEPAnomalyType type,
                           std::function<AnomalyCategory(const FEPAnomalyRecord&)> criteria);

    /**
     * @brief Enable real-time monitoring
     * @param callback Callback for Cat 1/2 anomalies
     */
    void enableRealTimeMonitoring(
        std::function<void(const FEPAnomalyRecord&)> callback);

private:
    struct TrackerState;
    std::unique_ptr<TrackerState> state_;

    // Internal methods
    void initializeDefaultRules();
    AnomalyCategory categorizeAnomaly(const FEPAnomalyRecord& anomaly);
    double calculateSafetyImpact(const FEPAnomalyRecord& anomaly);
    void checkTimingRequirements(double response_time_ms);
    void checkEnvelopeProtection(const AircraftState& state);
    void checkControlAuthority(const ControlCommands& pilot,
                             const ControlCommands& fep);
    void analyzeRecoveryCapability(const AircraftState& state);
    std::string getAnomalyTypeName(FEPAnomalyType type) const;
    std::string issueStatusToString(IssueStatus status) const;
};

/**
 * @brief Standard anomaly detection rules for FEP
 */
class StandardFEPAnomalyRules {
public:
    static AnomalyDetectionRule createTimingViolationRule();
    static AnomalyDetectionRule createEnvelopeExceedanceRule();
    static AnomalyDetectionRule createRecoveryFailureRule();
    static AnomalyDetectionRule createControlAuthorityRule();
    static AnomalyDetectionRule createOscillationRule();
    static AnomalyDetectionRule createFalseActivationRule();
    static AnomalyDetectionRule createMissedProtectionRule();
    static AnomalyDetectionRule createOverrideFailureRule();

    static std::vector<AnomalyDetectionRule> getAllStandardRules();
};

/**
 * @brief Anomaly trend analyzer
 */
class AnomalyTrendAnalyzer {
public:
    /**
     * @brief Analyze anomaly trends over time
     * @param anomalies Historical anomalies
     * @return Trend analysis results
     */
    static std::map<std::string, double> analyzeTrends(
        const std::vector<FEPAnomalyRecord>& anomalies);

    /**
     * @brief Predict future anomaly likelihood
     * @param anomalies Historical data
     * @param horizon_days Prediction horizon
     * @return Predicted anomaly rates
     */
    static std::map<FEPAnomalyType, double> predictAnomalies(
        const std::vector<FEPAnomalyRecord>& anomalies,
        int horizon_days);

    /**
     * @brief Identify systemic issues
     * @param anomalies Anomaly records
     * @return Systemic issue descriptions
     */
    static std::vector<std::string> identifySystemicIssues(
        const std::vector<FEPAnomalyRecord>& anomalies);
};

} // namespace certification
} // namespace ap

#endif // FEP_CATEGORY_ANOMALY_TRACKER_H