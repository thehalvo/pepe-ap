/**
 * @file fault_tree_analysis_generator.h
 * @brief Formal Fault Tree Analysis Generator for DO-178C/ARP4761 Certification
 *
 * This module provides a dedicated FTA tool that produces formal fault tree analysis
 * artifacts meeting certification authority expectations per CR-SYS-04 requirements.
 *
 * Features:
 *   Graphical fault tree diagram generation with SAE standard symbols
 *   Minimal cut set calculation using MOCUS algorithm with absorption
 *   Probability of top event calculation with uncertainty analysis
 *   Traceability from basic events to system hazards
 *   ARP4761 compliant report generation
 *   Export to multiple formats (SVG, DOT, PDF, JSON)
 *
 * Requirements addressed:
 *   CR-SYS-04: Fault tree analyses for catastrophic and hazardous conditions
 *   CR-SYS-03: System level hazard analyses per ARP4754A
 *   CR-DEL-03: System Safety Assessment artifacts
 *
 * @copyright Copyright (c) 2025
 */

#ifndef FAULT_TREE_ANALYSIS_GENERATOR_H
#define FAULT_TREE_ANALYSIS_GENERATOR_H

#include <string>
#include <vector>
#include <map>
#include <set>
#include <memory>
#include <functional>
#include <cstdint>
#include <optional>

namespace fta {

/**
 * @brief SAE standard gate types for fault tree analysis
 */
enum class GateType {
    AND,            ///< All inputs must occur for output (flat bottom)
    OR,             ///< Any input causes output (pointed bottom)
    XOR,            ///< Exactly one input causes output
    PRIORITY_AND,   ///< Inputs must occur in specific sequence
    INHIBIT,        ///< Output occurs if input and condition present
    VOTING,         ///< M out of N inputs required (k/n gate)
    NOT,            ///< Logical complement
    TRANSFER_IN,    ///< Transfer from another tree
    TRANSFER_OUT    ///< Transfer to another tree
};

/**
 * @brief SAE standard event types for fault tree analysis
 */
enum class EventType {
    TOP,            ///< Top level undesired event (rectangle)
    INTERMEDIATE,   ///< Intermediate event with sub events (rectangle)
    BASIC,          ///< Basic failure event with probability (circle)
    UNDEVELOPED,    ///< Event not further developed (diamond)
    HOUSE,          ///< House event, always true or false (pentagon)
    CONDITIONING,   ///< Conditioning event for INHIBIT gate (oval)
    EXTERNAL        ///< External event, developed elsewhere (triangle)
};

/**
 * @brief Failure probability distribution types
 */
enum class DistributionType {
    POINT_ESTIMATE,     ///< Single probability value
    EXPONENTIAL,        ///< Exponential (constant failure rate)
    WEIBULL,            ///< Weibull distribution
    LOGNORMAL,          ///< Lognormal distribution
    UNIFORM,            ///< Uniform distribution between bounds
    BETA                ///< Beta distribution
};

/**
 * @brief ARP4761 failure condition severity categories
 */
enum class SeverityCategory {
    CATASTROPHIC,       ///< Failure conditions that prevent continued safe flight (1e-9)
    HAZARDOUS,          ///< Large reduction in safety margins (1e-7)
    MAJOR,              ///< Significant reduction in safety margins (1e-5)
    MINOR,              ///< Slight reduction in safety margins (1e-3)
    NO_SAFETY_EFFECT    ///< No effect on safety
};

/**
 * @brief Basic event definition with probability data
 */
struct BasicEvent {
    std::string event_id;
    std::string name;
    std::string description;

    double probability = 0.0;                     ///< Point probability per flight hour
    double failure_rate = 0.0;                    ///< Failure rate (lambda) per hour
    double exposure_time = 0.0;                   ///< Mission exposure time in hours
    double mean_time_to_failure = 0.0;            ///< MTTF in hours

    DistributionType distribution = DistributionType::POINT_ESTIMATE;
    std::vector<double> distribution_params;

    double probability_lower_bound = 0.0;
    double probability_upper_bound = 0.0;
    double error_factor = 0.0;                    ///< For lognormal: 95th/50th percentile ratio

    std::string data_source;                ///< Source of failure data
    std::string data_reference;             ///< Reference document

    std::string failure_mode;               ///< Associated failure mode
    std::string component_id;               ///< Associated component
    std::vector<std::string> hazard_ids;    ///< Linked hazard identifiers
    std::vector<std::string> requirement_ids; ///< Linked requirement identifiers

    bool is_common_cause = false;                   ///< Part of common cause group
    std::string common_cause_group;         ///< Common cause group identifier
    double beta_factor = 0.0;                     ///< Beta factor for CCF modeling
};

/**
 * @brief Intermediate or top event definition
 */
struct GateEvent {
    std::string event_id;
    std::string name;
    std::string description;

    EventType event_type = EventType::INTERMEDIATE;                   ///< TOP or INTERMEDIATE
    GateType gate_type = GateType::OR;
    std::vector<std::string> input_ids;     ///< Input event identifiers

    uint32_t voting_k = 0;                      ///< K value for voting gates
    uint32_t voting_n = 0;                      ///< N value for voting gates

    std::string conditioning_event_id;      ///< For INHIBIT gates
    double conditioning_probability = 1.0;        ///< Conditioning event probability

    std::vector<std::string> hazard_ids;
    std::vector<std::string> requirement_ids;
};

/**
 * @brief Minimal cut set with probability and importance measures
 */
struct MinimalCutSet {
    std::string cut_set_id;
    std::vector<std::string> basic_events;
    uint32_t order;                         ///< Number of events in cut set

    double probability;                     ///< Cut set probability
    double probability_lower;               ///< Lower bound
    double probability_upper;               ///< Upper bound

    double fussell_vesely_importance;       ///< FV importance
    double risk_achievement_worth;          ///< RAW
    double risk_reduction_worth;            ///< RRW

    bool is_single_point_failure;           ///< True if order == 1
    bool contains_common_cause;
    std::vector<std::string> common_cause_groups;

    std::string contributing_hazards;       ///< Traced hazards
};

/**
 * @brief Importance measure results for a basic event
 */
struct ImportanceMeasures {
    std::string event_id;
    double fussell_vesely;                  ///< Fractional contribution to top event
    double birnbaum;                        ///< Rate of change of top event
    double risk_achievement_worth;          ///< Impact if event is certain
    double risk_reduction_worth;            ///< Impact if event is impossible
    double criticality;                     ///< Birnbaum * probability
    uint64_t cut_set_count;                 ///< Number of cut sets containing event
};

/**
 * @brief Uncertainty analysis results
 */
struct UncertaintyResults {
    double mean_probability;
    double median_probability;
    double std_deviation;
    double percentile_5;
    double percentile_95;
    double error_factor;
    std::vector<std::pair<double, double>> probability_distribution;
    uint64_t monte_carlo_samples;
};

/**
 * @brief FTA quantitative analysis results
 */
struct FTAResults {
    std::string analysis_id;
    std::string analysis_date;
    std::string analyst;
    std::string system_name;

    std::string top_event_id;
    std::string top_event_description;

    double top_event_probability;
    double top_event_probability_lower;
    double top_event_probability_upper;
    double top_event_failure_rate;

    SeverityCategory severity;
    double probability_requirement;
    bool meets_requirement;
    std::string compliance_statement;

    std::vector<MinimalCutSet> minimal_cut_sets;
    uint64_t total_cut_sets;
    uint64_t single_point_failures;

    std::map<std::string, ImportanceMeasures> importance_measures;
    std::vector<std::pair<std::string, double>> ranked_basic_events;
    std::vector<std::pair<std::string, double>> dominant_cut_sets;

    double independent_failure_probability;
    double common_cause_failure_probability;
    double common_cause_fraction;

    UncertaintyResults uncertainty;

    double computation_time_seconds;
    std::string calculation_method;

    std::vector<std::string> traced_hazards;
    std::vector<std::string> traced_requirements;
};

/**
 * @brief Configuration for FTA report generation
 */
struct FTAReportConfig {
    std::string title;
    std::string document_number;
    std::string revision;
    std::string author;
    std::string approver;

    bool include_diagram;
    bool include_cut_sets;
    bool include_importance;
    bool include_uncertainty;
    bool include_traceability;

    uint32_t max_cut_sets_displayed;
    uint32_t max_cut_set_order;

    int diagram_width;
    int diagram_height;
    std::string font_family;
    int font_size;
    bool show_probabilities;
    bool use_colors;
    bool compact_mode;
};

/**
 * @brief Fault Tree Analysis Generator
 *
 * Produces formal fault tree analysis artifacts meeting certification authority
 * expectations per ARP4761 and DO-178C guidelines. Generates graphical fault trees,
 * calculates minimal cut sets, computes probability of top event occurrence, and
 * provides traceability from basic events to system hazards.
 */
class FaultTreeAnalysisGenerator {
public:
    FaultTreeAnalysisGenerator();
    explicit FaultTreeAnalysisGenerator(const std::string& system_name);
    ~FaultTreeAnalysisGenerator();

    FaultTreeAnalysisGenerator(const FaultTreeAnalysisGenerator&) = delete;
    FaultTreeAnalysisGenerator& operator=(const FaultTreeAnalysisGenerator&) = delete;
    FaultTreeAnalysisGenerator(FaultTreeAnalysisGenerator&&) noexcept;
    FaultTreeAnalysisGenerator& operator=(FaultTreeAnalysisGenerator&&) noexcept;

    void setSystemName(const std::string& name);
    std::string getSystemName() const;

    void setTopEvent(const std::string& event_id,
                     const std::string& name,
                     const std::string& description,
                     GateType gate_type);

    void addGateEvent(const GateEvent& event);
    void addBasicEvent(const BasicEvent& event);

    void setGateInputs(const std::string& gate_id,
                       const std::vector<std::string>& input_ids);

    void setEventProbability(const std::string& event_id, double probability);
    void setEventFailureRate(const std::string& event_id,
                            double failure_rate,
                            double exposure_time_hours);
    void setEventDistribution(const std::string& event_id,
                             DistributionType distribution,
                             const std::vector<double>& params);
    void setEventUncertainty(const std::string& event_id,
                            double lower_bound,
                            double upper_bound,
                            double error_factor = 3.0);

    void addCommonCauseGroup(const std::string& group_id,
                            const std::vector<std::string>& event_ids,
                            double beta_factor);

    void linkEventToHazard(const std::string& event_id,
                          const std::string& hazard_id);
    void linkEventToRequirement(const std::string& event_id,
                               const std::string& requirement_id);

    void setSeverityCategory(SeverityCategory severity);
    void setMissionTime(double hours);

    FTAResults analyze();
    FTAResults analyzeWithMonteCarlo(uint64_t num_samples);

    double computeTopEventProbability() const;
    double computeTopEventProbabilityRareEvent() const;
    double computeTopEventProbabilityExact() const;

    std::vector<MinimalCutSet> findMinimalCutSets(uint32_t max_order = 10) const;
    std::vector<MinimalCutSet> findDominantCutSets(double threshold) const;

    std::map<std::string, ImportanceMeasures> computeImportanceMeasures() const;
    std::vector<std::pair<std::string, double>> rankBasicEventsByImportance() const;

    UncertaintyResults analyzeUncertainty(uint64_t num_samples) const;

    std::string generateFaultTreeSVG(int width = 1400, int height = 1000) const;
    std::string generateFaultTreeDOT() const;
    bool exportFaultTreePNG(const std::string& filepath) const;
    bool exportFaultTreePDF(const std::string& filepath) const;

    std::string generateARP4761Report(const FTAResults& results,
                                      const FTAReportConfig& config) const;
    std::string generateCutSetReport(const std::vector<MinimalCutSet>& cut_sets) const;
    std::string generateImportanceReport(
        const std::map<std::string, ImportanceMeasures>& measures) const;
    std::string generateTraceabilityMatrix() const;

    bool exportToJSON(const std::string& filepath) const;
    bool exportResultsToJSON(const std::string& filepath,
                            const FTAResults& results) const;
    bool importFromJSON(const std::string& filepath);

    bool exportToHTML(const std::string& filepath,
                     const FTAResults& results) const;

    bool generateCertificationPackage(const std::string& output_directory) const;

    bool validateTree() const;
    std::vector<std::string> getValidationErrors() const;

    size_t getBasicEventCount() const;
    size_t getGateEventCount() const;
    std::vector<std::string> getBasicEventIds() const;
    std::vector<std::string> getGateEventIds() const;

    void clear();

    void buildAutopilotLossOfControlTree();
    void buildStallProtectionFailureTree();
    void buildEnvelopeProtectionFailureTree();
    void buildSensorFusionFailureTree();

private:
    struct Implementation;
    std::unique_ptr<Implementation> impl_;

    void findCutSetsMOCUS(const std::string& event_id,
                          std::vector<std::set<std::string>>& cut_sets) const;
    void absorbCutSets(std::vector<std::set<std::string>>& cut_sets) const;
    double calculateCutSetProbability(const std::set<std::string>& cut_set) const;
    double calculateEventProbability(const std::string& event_id) const;
    std::string formatProbability(double prob) const;
    std::string severityToString(SeverityCategory severity) const;
    double severityToProbabilityRequirement(SeverityCategory severity) const;
    std::string gateTypeToSymbol(GateType type) const;
    std::string eventTypeToShape(EventType type) const;
};

/**
 * @brief Factory for creating standard autopilot FTA instances
 */
class AutopilotFTAFactory {
public:
    static std::unique_ptr<FaultTreeAnalysisGenerator> createFCCFailureFTA();
    static std::unique_ptr<FaultTreeAnalysisGenerator> createSensorFusionFailureFTA();
    static std::unique_ptr<FaultTreeAnalysisGenerator> createEnvelopeProtectionFailureFTA();
    static std::unique_ptr<FaultTreeAnalysisGenerator> createStallProtectionFailureFTA();
    static std::unique_ptr<FaultTreeAnalysisGenerator> createModeManagerFailureFTA();
    static std::unique_ptr<FaultTreeAnalysisGenerator> createCompleteCatastrophicFTA();
};

std::string gateTypeToString(GateType type);
std::string eventTypeToString(EventType type);
std::string severityCategoryToString(SeverityCategory severity);
GateType stringToGateType(const std::string& str);
EventType stringToEventType(const std::string& str);
SeverityCategory stringToSeverityCategory(const std::string& str);

}  // namespace fta

#endif  // FAULT_TREE_ANALYSIS_GENERATOR_H
