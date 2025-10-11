#ifndef SPS_MARGIN_VALIDATION_FRAMEWORK_H
#define SPS_MARGIN_VALIDATION_FRAMEWORK_H

#include "ap_types.h"
#include "stall_protection.h"
#include "stall_protection_metrics.h"
#include "aircraft_configuration.h"
#include "flight_envelope_calculator.h"
#include <vector>
#include <memory>
#include <chrono>
#include <map>
#include <string>
#include <functional>

namespace ap {
namespace validation {

/**
 * @brief Margin types to validate
 */
enum class MarginType {
    AOA_MARGIN,              // Angle of attack margin to stall
    SPEED_MARGIN,            // Airspeed margin above stall
    WARNING_MARGIN,          // Margin at warning activation
    PUSHER_MARGIN,          // Margin at pusher activation
    RECOVERY_MARGIN,        // Margin after recovery action
    CONFIGURATION_MARGIN    // Margin for specific configurations
};

/**
 * @brief Design margin specification
 */
struct DesignMarginSpec {
    MarginType type;
    double design_value;           // Design margin value
    double tolerance;              // Acceptable tolerance (±)
    std::string units;             // Units (degrees, knots, etc.)
    std::string requirement_id;    // Traceability to requirement

    // Conditions where margin applies
    struct Conditions {
        double min_altitude_ft;
        double max_altitude_ft;
        double min_weight_lbs;
        double max_weight_lbs;
        double min_cg_percent;
        double max_cg_percent;
        int flap_position;         // -1 for any
        bool gear_extended;        // -1 for any
        double min_airspeed_kts;
        double max_airspeed_kts;
    } conditions;

    // Certification requirements
    bool is_mandatory;             // Required for certification
    std::string certification_ref; // DO-178C/ARP4754A reference
};

/**
 * @brief Measured margin data point
 */
struct MeasuredMarginPoint {
    std::chrono::steady_clock::time_point timestamp;
    AircraftState flight_conditions;
    MarginType type;
    double measured_value;
    double design_value;
    double deviation;              // measured - design
    bool within_tolerance;
    std::string notes;
};

/**
 * @brief Margin validation result
 */
struct MarginValidationResult {
    DesignMarginSpec spec;
    std::vector<MeasuredMarginPoint> measurements;

    // Statistical analysis
    double mean_measured;
    double std_deviation;
    double min_measured;
    double max_measured;
    double percentile_95;
    double percentile_5;

    // Compliance assessment
    bool meets_design_spec;
    double compliance_percentage;   // % of measurements within tolerance
    int total_measurements;
    int compliant_measurements;

    // Trend analysis
    double trend_slope;            // Change over time/conditions
    bool shows_degradation;        // Margin decreasing over time

    // Risk assessment
    double safety_factor;          // Actual margin / required margin
    std::string risk_level;        // LOW, MEDIUM, HIGH
};

/**
 * @brief Margin validation test configuration
 */
struct MarginValidationTestConfig {
    std::string test_name;
    std::string description;

    // Test conditions
    std::vector<AircraftState> test_points;
    std::vector<DesignMarginSpec> margins_to_validate;

    // Test execution parameters
    double duration_per_point_sec;
    double stabilization_time_sec;
    double data_collection_rate_hz;

    // Acceptance criteria
    double min_compliance_percentage;  // e.g., 95%
    double max_deviation_allowed;      // Maximum single deviation
    int min_samples_per_condition;     // Minimum data points
};

/**
 * @brief Comprehensive margin validation framework
 *
 * Validates that measured stall protection margins match design specifications
 * across all flight conditions per DO-178C requirements
 *
 * DAL: A (critical for certification)
 */
class SPSMarginValidationFramework {
public:
    SPSMarginValidationFramework();
    ~SPSMarginValidationFramework();

    /**
     * @brief Initialize the framework
     * @param sps Stall protection system
     * @param metrics Metrics collection system
     * @param envelope Flight envelope calculator
     * @return Success status
     */
    bool initialize(std::shared_ptr<StallProtectionSystem> sps,
                   std::shared_ptr<StallProtectionMetrics> metrics,
                   std::shared_ptr<FlightEnvelopeCalculator> envelope);

    /**
     * @brief Load design margin specifications
     * @param specs Vector of design specifications
     * @return Success status
     */
    bool loadDesignSpecs(const std::vector<DesignMarginSpec>& specs);

    /**
     * @brief Execute margin validation test
     * @param config Test configuration
     * @return Validation results for each margin
     */
    std::vector<MarginValidationResult> executeValidation(
        const MarginValidationTestConfig& config);

    /**
     * @brief Validate margins at specific flight condition
     * @param state Aircraft state
     * @param specs Margins to validate
     * @return Measured margin points
     */
    std::vector<MeasuredMarginPoint> validateAt(
        const AircraftState& state,
        const std::vector<DesignMarginSpec>& specs);

    /**
     * @brief Analyze validation results
     * @param results Validation results
     * @return Analysis summary
     */
    std::map<std::string, double> analyzeResults(
        const std::vector<MarginValidationResult>& results);

    /**
     * @brief Generate certification report
     * @param results Validation results
     * @param filepath Output file path
     * @return Success status
     */
    bool generateCertificationReport(
        const std::vector<MarginValidationResult>& results,
        const std::string& filepath);

    /**
     * @brief Check if all margins meet certification requirements
     * @param results Validation results
     * @return True if all requirements met
     */
    bool meetsCertificationRequirements(
        const std::vector<MarginValidationResult>& results);

    /**
     * @brief Set real-time monitoring callback
     * @param callback Function called during validation
     */
    void setMonitoringCallback(
        std::function<void(const MeasuredMarginPoint&)> callback);

    /**
     * @brief Get recommended design adjustments
     * @param results Validation results
     * @return Recommendations for margin adjustments
     */
    std::vector<std::string> getDesignRecommendations(
        const std::vector<MarginValidationResult>& results);

private:
    struct Implementation;
    std::unique_ptr<Implementation> impl_;

    // Margin measurement methods
    double measureAoAMargin(const AircraftState& state);
    double measureSpeedMargin(const AircraftState& state);
    double measureWarningMargin(const AircraftState& state);
    double measurePusherMargin(const AircraftState& state);
    double measureRecoveryMargin(const AircraftState& state);
    double measureConfigurationMargin(const AircraftState& state,
                                    const DesignMarginSpec& spec);

    // Analysis methods
    void calculateStatistics(MarginValidationResult& result);
    void analyzeTrends(MarginValidationResult& result);
    void assessRisk(MarginValidationResult& result);
    bool isWithinConditions(const AircraftState& state,
                           const DesignMarginSpec::Conditions& conditions);
};

/**
 * @brief Factory for standard margin specifications
 */
class MarginSpecificationFactory {
public:
    // Basic margin specifications
    static DesignMarginSpec createAoAWarningMargin();
    static DesignMarginSpec createAoAPusherMargin();
    static DesignMarginSpec createSpeedWarningMargin();
    static DesignMarginSpec createSpeedPusherMargin();

    // Configuration-specific margins
    static DesignMarginSpec createLandingConfigMargin();
    static DesignMarginSpec createTakeoffConfigMargin();
    static DesignMarginSpec createCleanConfigMargin();

    // Condition-specific margins
    static DesignMarginSpec createHighAltitudeMargin();
    static DesignMarginSpec createHeavyWeightMargin();
    static DesignMarginSpec createAftCGMargin();

    // Environmental margins
    static DesignMarginSpec createIcingMargin();
    static DesignMarginSpec createTurbulenceMargin();

    // Complete specification set
    static std::vector<DesignMarginSpec> createFullSpecificationSet();
};

/**
 * @brief Margin trend analyzer
 */
class MarginTrendAnalyzer {
public:
    /**
     * @brief Analyze margin trends over time
     * @param measurements Time series of margin measurements
     * @return Trend analysis results
     */
    static std::map<std::string, double> analyzeTrends(
        const std::vector<MeasuredMarginPoint>& measurements);

    /**
     * @brief Detect margin degradation
     * @param measurements Historical measurements
     * @return True if degradation detected
     */
    static bool detectDegradation(
        const std::vector<MeasuredMarginPoint>& measurements);

    /**
     * @brief Predict future margin values
     * @param measurements Historical measurements
     * @param forecast_hours Hours to forecast
     * @return Predicted margin values
     */
    static std::vector<std::pair<double, double>> predictMargins(
        const std::vector<MeasuredMarginPoint>& measurements,
        double forecast_hours);

    /**
     * @brief Identify factors affecting margins
     * @param measurements Measurements with various conditions
     * @return Map of factors to correlation coefficients
     */
    static std::map<std::string, double> identifyInfluencingFactors(
        const std::vector<MeasuredMarginPoint>& measurements);
};

/**
 * @brief Margin compliance validator
 */
class MarginComplianceValidator {
public:
    /**
     * @brief Validate 5-knot speed margin requirement
     * @param measurements Speed margin measurements
     * @return Compliance assessment
     */
    static MarginValidationResult validateSpeedMarginRequirement(
        const std::vector<MeasuredMarginPoint>& measurements);

    /**
     * @brief Validate 3-second warning time requirement
     * @param measurements Warning activation data
     * @return Compliance assessment
     */
    static MarginValidationResult validateWarningTimeRequirement(
        const std::vector<MeasuredMarginPoint>& measurements);

    /**
     * @brief Validate AoA margin consistency
     * @param aoa_measurements AoA margin data
     * @param speed_measurements Speed margin data
     * @return Consistency assessment
     */
    static bool validateMarginConsistency(
        const std::vector<MeasuredMarginPoint>& aoa_measurements,
        const std::vector<MeasuredMarginPoint>& speed_measurements);

    /**
     * @brief Generate DO-178C compliance evidence
     * @param results All validation results
     * @return Compliance evidence document
     */
    static std::string generateComplianceEvidence(
        const std::vector<MarginValidationResult>& results);
};

/**
 * @brief Advanced margin analysis tools
 */
class AdvancedMarginAnalysis {
public:
    /**
     * @brief Monte Carlo margin analysis
     * @param nominal_conditions Nominal flight conditions
     * @param variations Parameter variations to test
     * @param num_simulations Number of Monte Carlo runs
     * @return Statistical margin distribution
     */
    static std::map<std::string, std::vector<double>> monteCarloAnalysis(
        const AircraftState& nominal_conditions,
        const std::map<std::string, std::pair<double, double>>& variations,
        int num_simulations);

    /**
     * @brief Sensitivity analysis
     * @param base_state Base aircraft state
     * @param parameters Parameters to vary
     * @return Sensitivity coefficients
     */
    static std::map<std::string, double> sensitivityAnalysis(
        const AircraftState& base_state,
        const std::vector<std::string>& parameters);

    /**
     * @brief Worst-case margin analysis
     * @param config Aircraft configuration
     * @return Worst-case margin conditions and values
     */
    static std::map<MarginType, std::pair<AircraftState, double>> worstCaseAnalysis(
        const AircraftConfiguration& config);

    /**
     * @brief Machine learning-based margin prediction
     * @param training_data Historical margin data
     * @param conditions Conditions to predict for
     * @return Predicted margins with confidence intervals
     */
    static std::map<MarginType, std::pair<double, double>> predictMargins(
        const std::vector<MeasuredMarginPoint>& training_data,
        const AircraftState& conditions);
};

} // namespace validation
} // namespace ap

#endif // SPS_MARGIN_VALIDATION_FRAMEWORK_H