/**
 * @file fmea_analysis_generator.h
 * @brief Formal FMEA/FMECA Analysis Generator for DO-178C/ARP4761 Certification
 *
 * This module provides a dedicated FMEA/FMECA computational engine that produces
 * formal failure modes and effects analysis artifacts meeting certification
 * authority expectations per ARP4761 and MIL-STD-1629A requirements.
 *
 * Features:
 *   Risk Priority Number (RPN) calculation: Severity x Occurrence x Detection
 *   Criticality analysis per MIL-STD-1629A (Mode Criticality, Item Criticality)
 *   Monte Carlo uncertainty analysis for probability parameters
 *   Pareto analysis for prioritizing failure modes
 *   Single point failure detection and flagging
 *   Risk matrix generation with configurable thresholds
 *   Importance measures for failure mode ranking
 *   ARP4761 compliant report generation
 *   Export to multiple formats (HTML, JSON, CSV)
 *
 * Requirements addressed:
 *   CR-SYS-03: System level hazard analyses per ARP4754A
 *   CR-SYS-04: Fault tree analyses for catastrophic and hazardous conditions
 *   CR-DEL-03: System Safety Assessment artifacts
 *   DR-FCC-03: System level safety analyses per ARP4754A
 *
 * @copyright Copyright (c) 2025
 */

#ifndef FMEA_ANALYSIS_GENERATOR_H
#define FMEA_ANALYSIS_GENERATOR_H

#include <string>
#include <vector>
#include <map>
#include <set>
#include <memory>
#include <functional>
#include <cstdint>
#include <optional>

namespace fmea {

/**
 * @brief ARP4761 failure condition severity categories
 */
enum class SeverityCategory {
    CATASTROPHIC = 1,       ///< Failure conditions preventing continued safe flight (1e-9)
    HAZARDOUS = 2,          ///< Large reduction in safety margins (1e-7)
    MAJOR = 3,              ///< Significant reduction in safety margins (1e-5)
    MINOR = 4,              ///< Slight reduction in safety margins (1e-3)
    NO_SAFETY_EFFECT = 5    ///< No effect on safety
};

/**
 * @brief Severity rating for RPN calculation (1 to 10 scale per SAE J1739)
 */
enum class SeverityRating {
    NONE = 1,               ///< No effect
    VERY_MINOR = 2,         ///< Very minor effect
    MINOR = 3,              ///< Minor effect, slight annoyance
    VERY_LOW = 4,           ///< Very low severity
    LOW = 5,                ///< Low severity
    MODERATE = 6,           ///< Moderate severity
    HIGH = 7,               ///< High severity
    VERY_HIGH = 8,          ///< Very high severity
    HAZARDOUS_WARNING = 9,  ///< Potential safety issue with warning
    HAZARDOUS_NO_WARNING = 10 ///< Potential safety issue without warning
};

/**
 * @brief Occurrence rating for RPN calculation (1 to 10 scale per SAE J1739)
 */
enum class OccurrenceRating {
    ALMOST_IMPOSSIBLE = 1,  ///< Less than 1 in 1,500,000
    REMOTE = 2,             ///< 1 in 150,000
    VERY_LOW = 3,           ///< 1 in 15,000
    LOW = 4,                ///< 1 in 2,000
    MODERATELY_LOW = 5,     ///< 1 in 400
    MODERATE = 6,           ///< 1 in 80
    MODERATELY_HIGH = 7,    ///< 1 in 20
    HIGH = 8,               ///< 1 in 8
    VERY_HIGH = 9,          ///< 1 in 3
    ALMOST_CERTAIN = 10     ///< 1 in 2 or higher
};

/**
 * @brief Detection rating for RPN calculation (1 to 10 scale per SAE J1739)
 */
enum class DetectionRating {
    ALMOST_CERTAIN = 1,     ///< Detection almost certain
    VERY_HIGH = 2,          ///< Very high likelihood of detection
    HIGH = 3,               ///< High likelihood of detection
    MODERATELY_HIGH = 4,    ///< Moderately high detection
    MODERATE = 5,           ///< Moderate detection capability
    LOW = 6,                ///< Low detection capability
    VERY_LOW = 7,           ///< Very low detection capability
    REMOTE = 8,             ///< Remote chance of detection
    VERY_REMOTE = 9,        ///< Very remote chance of detection
    ALMOST_IMPOSSIBLE = 10  ///< Detection almost impossible
};

/**
 * @brief Failure effect level for FMECA per MIL-STD-1629A
 */
enum class FailureEffectLevel {
    LOCAL,          ///< Effect at the immediate component level
    NEXT_HIGHER,    ///< Effect at the next higher assembly level
    END_EFFECT      ///< Effect at the system/aircraft level
};

/**
 * @brief Risk level classification for risk matrix
 */
enum class RiskLevel {
    LOW,            ///< Acceptable without mitigation
    MEDIUM,         ///< Requires monitoring
    HIGH,           ///< Requires mitigation action
    CRITICAL        ///< Unacceptable, immediate action required
};

/**
 * @brief Failure mode category for classification
 */
enum class FailureModeCategory {
    OPEN_CIRCUIT,           ///< Electrical open failure
    SHORT_CIRCUIT,          ///< Electrical short failure
    DRIFT,                  ///< Parameter drift out of tolerance
    INTERMITTENT,           ///< Intermittent operation
    STUCK,                  ///< Mechanical stuck/jammed
    LEAKAGE,                ///< Fluid or electrical leakage
    ERRATIC_OUTPUT,         ///< Erratic or noisy output
    NO_OUTPUT,              ///< Complete loss of output
    FALSE_OUTPUT,           ///< False or spurious output
    DEGRADED_OUTPUT,        ///< Reduced performance
    OUT_OF_TOLERANCE,       ///< Out of specified tolerance
    STRUCTURAL_FAILURE,     ///< Physical structural failure
    SOFTWARE_ERROR,         ///< Software related failure
    TIMING_FAILURE,         ///< Timing or synchronization failure
    DATA_CORRUPTION,        ///< Data integrity failure
    OTHER                   ///< Other failure mode
};

/**
 * @brief Failure mode definition with FMEA/FMECA data
 */
struct FailureMode {
    std::string failure_mode_id;
    std::string component_id;
    std::string component_name;
    std::string component_part_number;
    std::string function_description;

    std::string failure_mode_description;
    FailureModeCategory category = FailureModeCategory::OTHER;
    std::string failure_cause;
    std::string failure_mechanism;

    std::string local_effect;
    std::string next_higher_effect;
    std::string end_effect;

    SeverityCategory severity_category = SeverityCategory::NO_SAFETY_EFFECT;
    SeverityRating severity_rating = SeverityRating::NONE;
    OccurrenceRating occurrence_rating = OccurrenceRating::ALMOST_IMPOSSIBLE;
    DetectionRating detection_rating = DetectionRating::ALMOST_CERTAIN;

    double failure_rate = 0.0;                    ///< Lambda (failures per hour)
    double failure_rate_lower_bound = 0.0;        ///< 5th percentile
    double failure_rate_upper_bound = 0.0;        ///< 95th percentile
    double mode_failure_probability = 0.0;        ///< Alpha (probability this mode occurs given component failure)
    double conditional_probability = 0.0;         ///< Beta (probability of end effect given mode)
    double exposure_time = 0.0;                   ///< Operating time in hours

    std::string detection_method;
    std::string compensating_provisions;
    std::string mitigation_actions;
    std::string recommended_actions;
    std::string responsible_party;
    std::string action_due_date;
    bool action_completed = false;

    std::string data_source;
    std::string data_reference;

    std::vector<std::string> hazard_ids;
    std::vector<std::string> requirement_ids;
    std::vector<std::string> test_ids;

    bool is_single_point_failure = false;
    bool is_latent_failure = false;
    bool is_common_cause = false;
    std::string common_cause_group;

    std::string notes;
};

/**
 * @brief Risk Priority Number calculation result
 */
struct RPNResult {
    std::string failure_mode_id;
    uint32_t severity;              ///< S rating (1 to 10)
    uint32_t occurrence;            ///< O rating (1 to 10)
    uint32_t detection;             ///< D rating (1 to 10)
    uint32_t rpn;                   ///< RPN = S x O x D (1 to 1000)
    RiskLevel risk_level;
    bool requires_action;
    std::string action_recommendation;
};

/**
 * @brief Mode Criticality Number per MIL-STD-1629A
 *
 * Cm = alpha * beta * lambda * t
 * Where:
 *   alpha = mode failure probability
 *   beta = conditional probability of end effect
 *   lambda = part failure rate
 *   t = operating time
 */
struct ModeCriticalityNumber {
    std::string failure_mode_id;
    double alpha;                   ///< Mode failure probability
    double beta;                    ///< Conditional probability
    double lambda;                  ///< Part failure rate
    double operating_time;          ///< Operating time (hours)
    double criticality_number;      ///< Cm = alpha * beta * lambda * t
    SeverityCategory severity;
};

/**
 * @brief Item Criticality Number per MIL-STD-1629A
 *
 * Cr = Sum of all Cm for the item at a given severity level
 */
struct ItemCriticalityNumber {
    std::string item_id;
    std::string item_name;
    std::map<SeverityCategory, double> criticality_by_severity;
    double total_criticality;
    std::vector<std::string> contributing_modes;
};

/**
 * @brief Importance measures for failure mode ranking
 */
struct FailureModeImportance {
    std::string failure_mode_id;
    double rpn_contribution;            ///< Contribution to total RPN
    double criticality_contribution;    ///< Contribution to item criticality
    double risk_contribution;           ///< Weighted risk contribution
    uint32_t pareto_rank;               ///< Rank in Pareto analysis
    double cumulative_risk_percent;     ///< Cumulative percentage for Pareto
    bool is_vital_few;                  ///< In top 20% (Pareto principle)
};

/**
 * @brief Uncertainty analysis results for FMECA
 */
struct FMECAUncertaintyResults {
    double mean_criticality;
    double median_criticality;
    double std_deviation;
    double percentile_5;
    double percentile_95;
    double error_factor;
    std::vector<std::pair<double, double>> criticality_distribution;
    uint64_t monte_carlo_samples;
};

/**
 * @brief Risk matrix cell definition
 */
struct RiskMatrixCell {
    SeverityCategory severity;
    OccurrenceRating occurrence;
    RiskLevel risk_level;
    std::string color_code;
    std::vector<std::string> failure_mode_ids;
    uint32_t failure_mode_count;
};

/**
 * @brief Complete FMEA analysis results
 */
struct FMEAResults {
    std::string analysis_id;
    std::string analysis_date;
    std::string analyst;
    std::string system_name;
    std::string document_number;
    std::string revision;

    std::vector<FailureMode> failure_modes;
    std::vector<RPNResult> rpn_results;
    std::vector<ModeCriticalityNumber> mode_criticalities;
    std::vector<ItemCriticalityNumber> item_criticalities;
    std::vector<FailureModeImportance> importance_rankings;

    std::vector<std::vector<RiskMatrixCell>> risk_matrix;

    uint64_t total_failure_modes;
    uint64_t single_point_failures;
    uint64_t latent_failures;
    uint64_t common_cause_failures;

    double total_rpn;
    double average_rpn;
    double max_rpn;
    uint32_t rpn_threshold;
    uint64_t modes_above_threshold;

    double total_criticality;
    std::map<SeverityCategory, double> criticality_by_severity;

    uint64_t high_risk_modes;
    uint64_t critical_risk_modes;
    uint64_t modes_requiring_action;

    FMECAUncertaintyResults uncertainty;

    double computation_time_seconds;
    std::string calculation_method;

    std::vector<std::string> traced_hazards;
    std::vector<std::string> traced_requirements;

    bool meets_safety_objectives;
    std::string compliance_statement;
};

/**
 * @brief Configuration for FMEA report generation
 */
struct FMEAReportConfig {
    std::string title;
    std::string document_number;
    std::string revision;
    std::string author;
    std::string approver;

    bool include_risk_matrix;
    bool include_pareto_chart;
    bool include_criticality_matrix;
    bool include_uncertainty;
    bool include_traceability;
    bool include_recommendations;

    uint32_t rpn_threshold;             ///< RPN threshold for highlighting
    uint32_t max_failure_modes_displayed;
    bool sort_by_rpn;
    bool sort_by_criticality;
    bool highlight_single_point_failures;

    int diagram_width;
    int diagram_height;
    std::string font_family;
    int font_size;
    bool use_colors;
    bool compact_mode;
};

/**
 * @brief FMEA/FMECA Analysis Generator
 *
 * Produces formal FMEA and FMECA analysis artifacts meeting certification
 * authority expectations per ARP4761 and MIL-STD-1629A guidelines.
 */
class FMEAAnalysisGenerator {
public:
    FMEAAnalysisGenerator();
    explicit FMEAAnalysisGenerator(const std::string& system_name);
    ~FMEAAnalysisGenerator();

    FMEAAnalysisGenerator(const FMEAAnalysisGenerator&) = delete;
    FMEAAnalysisGenerator& operator=(const FMEAAnalysisGenerator&) = delete;
    FMEAAnalysisGenerator(FMEAAnalysisGenerator&&) noexcept;
    FMEAAnalysisGenerator& operator=(FMEAAnalysisGenerator&&) noexcept;

    void setSystemName(const std::string& name);
    std::string getSystemName() const;
    void setOperatingTime(double hours);
    void setRPNThreshold(uint32_t threshold);

    void addFailureMode(const FailureMode& mode);
    void updateFailureMode(const std::string& mode_id, const FailureMode& mode);
    void removeFailureMode(const std::string& mode_id);

    void setFailureRate(const std::string& mode_id, double failure_rate);
    void setFailureRateBounds(const std::string& mode_id,
                               double lower_bound, double upper_bound);
    void setModeFailureProbability(const std::string& mode_id, double alpha);
    void setConditionalProbability(const std::string& mode_id, double beta);

    void setSeverityRating(const std::string& mode_id, SeverityRating rating);
    void setOccurrenceRating(const std::string& mode_id, OccurrenceRating rating);
    void setDetectionRating(const std::string& mode_id, DetectionRating rating);
    void setSeverityCategory(const std::string& mode_id, SeverityCategory category);

    void linkModeToHazard(const std::string& mode_id, const std::string& hazard_id);
    void linkModeToRequirement(const std::string& mode_id, const std::string& requirement_id);
    void linkModeToTest(const std::string& mode_id, const std::string& test_id);

    void markAsSinglePointFailure(const std::string& mode_id, bool is_spf);
    void markAsLatentFailure(const std::string& mode_id, bool is_latent);
    void addCommonCauseGroup(const std::string& group_id,
                             const std::vector<std::string>& mode_ids);

    RPNResult calculateRPN(const std::string& mode_id) const;
    std::vector<RPNResult> calculateAllRPNs() const;

    ModeCriticalityNumber calculateModeCriticality(const std::string& mode_id) const;
    std::vector<ModeCriticalityNumber> calculateAllModeCriticalities() const;

    ItemCriticalityNumber calculateItemCriticality(const std::string& item_id) const;
    std::vector<ItemCriticalityNumber> calculateAllItemCriticalities() const;

    std::vector<FailureModeImportance> calculateImportanceMeasures() const;
    std::vector<std::pair<std::string, uint32_t>> rankByRPN() const;
    std::vector<std::pair<std::string, double>> rankByCriticality() const;
    std::vector<std::pair<std::string, double>> performParetoAnalysis() const;

    FMECAUncertaintyResults analyzeUncertainty(uint64_t num_samples) const;

    std::vector<std::vector<RiskMatrixCell>> generateRiskMatrix() const;
    RiskLevel getRiskLevel(SeverityCategory severity, OccurrenceRating occurrence) const;

    std::vector<FailureMode> getSinglePointFailures() const;
    std::vector<FailureMode> getLatentFailures() const;
    std::vector<FailureMode> getCommonCauseFailures() const;
    std::vector<FailureMode> getHighRiskModes() const;
    std::vector<FailureMode> getModesAboveRPNThreshold() const;
    std::vector<FailureMode> getModesRequiringAction() const;

    FMEAResults analyze();
    FMEAResults analyzeWithMonteCarlo(uint64_t num_samples);

    std::string generateFMEAWorksheetSVG(int width = 1400, int height = 1000) const;
    std::string generateRiskMatrixSVG(int width = 800, int height = 600) const;
    std::string generateParetoChartSVG(int width = 1000, int height = 500) const;
    std::string generateCriticalityMatrixSVG(int width = 800, int height = 600) const;

    std::string generateARP4761Report(const FMEAResults& results,
                                       const FMEAReportConfig& config) const;
    std::string generateMILSTD1629AReport(const FMEAResults& results,
                                           const FMEAReportConfig& config) const;
    std::string generateFMEAWorksheet() const;
    std::string generateCriticalityReport() const;
    std::string generateTraceabilityMatrix() const;
    std::string generateRecommendationsReport() const;

    bool exportToJSON(const std::string& filepath) const;
    bool exportResultsToJSON(const std::string& filepath,
                             const FMEAResults& results) const;
    bool importFromJSON(const std::string& filepath);
    bool exportToHTML(const std::string& filepath,
                      const FMEAResults& results) const;
    bool exportToCSV(const std::string& filepath) const;

    bool generateCertificationPackage(const std::string& output_directory) const;

    bool validateAnalysis() const;
    std::vector<std::string> getValidationErrors() const;

    size_t getFailureModeCount() const;
    std::vector<std::string> getFailureModeIds() const;
    std::vector<std::string> getItemIds() const;

    void clear();

    void buildAutopilotFCCFMEA();
    void buildSensorInterfaceFMEA();
    void buildFlightEnvelopeProtectionFMEA();
    void buildStallProtectionFMEA();
    void buildModeManagerFMEA();

private:
    struct Implementation;
    std::unique_ptr<Implementation> impl_;

    uint32_t severityRatingToValue(SeverityRating rating) const;
    uint32_t occurrenceRatingToValue(OccurrenceRating rating) const;
    uint32_t detectionRatingToValue(DetectionRating rating) const;

    double occurrenceRatingToProbability(OccurrenceRating rating) const;
    OccurrenceRating probabilityToOccurrenceRating(double probability) const;

    RiskLevel calculateRiskLevel(uint32_t rpn) const;
    std::string riskLevelToColor(RiskLevel level) const;
    std::string riskLevelToString(RiskLevel level) const;

    std::string severityCategoryToString(SeverityCategory category) const;
    std::string severityRatingToString(SeverityRating rating) const;
    std::string occurrenceRatingToString(OccurrenceRating rating) const;
    std::string detectionRatingToString(DetectionRating rating) const;
    std::string failureModeCategoryToString(FailureModeCategory category) const;

    double severityToProbabilityRequirement(SeverityCategory severity) const;

    std::string formatProbability(double prob) const;
    std::string formatCriticality(double criticality) const;
};

/**
 * @brief Factory for creating standard autopilot FMEA instances
 */
class AutopilotFMEAFactory {
public:
    static std::unique_ptr<FMEAAnalysisGenerator> createFCCFMEA();
    static std::unique_ptr<FMEAAnalysisGenerator> createSensorFusionFMEA();
    static std::unique_ptr<FMEAAnalysisGenerator> createEnvelopeProtectionFMEA();
    static std::unique_ptr<FMEAAnalysisGenerator> createStallProtectionFMEA();
    static std::unique_ptr<FMEAAnalysisGenerator> createModeManagerFMEA();
    static std::unique_ptr<FMEAAnalysisGenerator> createCompleteAutopilotFMEA();
};

std::string severityCategoryToString(SeverityCategory category);
std::string severityRatingToString(SeverityRating rating);
std::string occurrenceRatingToString(OccurrenceRating rating);
std::string detectionRatingToString(DetectionRating rating);
std::string riskLevelToString(RiskLevel level);
std::string failureModeCategoryToString(FailureModeCategory category);

SeverityCategory stringToSeverityCategory(const std::string& str);
SeverityRating stringToSeverityRating(const std::string& str);
OccurrenceRating stringToOccurrenceRating(const std::string& str);
DetectionRating stringToDetectionRating(const std::string& str);
RiskLevel stringToRiskLevel(const std::string& str);
FailureModeCategory stringToFailureModeCategory(const std::string& str);

}  // namespace fmea

#endif  // FMEA_ANALYSIS_GENERATOR_H
