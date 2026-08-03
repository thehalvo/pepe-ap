#ifndef QUANTITATIVE_SAFETY_ANALYSIS_H
#define QUANTITATIVE_SAFETY_ANALYSIS_H

#include <string>
#include <vector>
#include <map>
#include <memory>
#include <chrono>
#include <functional>
#include <random>
#include <atomic>
#include <mutex>
#include <optional>
#include "ap_types.h"
#include "system_safety_assessment.h"
#include "certification.h"

/**
 * @file quantitative_safety_analysis.h
 * @brief ARP4761 Quantitative Probabilistic Safety Analysis Tools
 *
 * This file provides quantitative safety analysis capabilities per ARP4761
 * methods for computing actual probability values. It implements:
 * - Markov Chain Modeling for system reliability analysis
 * - Monte Carlo Failure Simulation for statistical probability estimation
 * - Failure Probability Tree Analysis (FPTA) for numerical probability calculations
 * - Dependency Diagram Analysis for redundant system evaluation
 *
 * Requirements Addressed:
 * - CR-SYS-03: System level hazard analyses per ARP4754A
 * - CR-SYS-04: Fault tree analyses for catastrophic and hazardous conditions
 * - CR-SYS-05: Common cause failure analysis for redundant systems
 * - DR-FCC-03: System level safety analyses per ARP4754A
 * - SR-FEP-03: System level hazard analyses per ARP4754A
 */

namespace ap {
namespace safety {

/**
 * @brief Probability requirement thresholds per ARP4761
 */
struct ProbabilityThresholds {
    static constexpr double CATASTROPHIC = 1e-9;    // Extremely improbable
    static constexpr double HAZARDOUS = 1e-7;       // Extremely remote
    static constexpr double MAJOR = 1e-5;           // Remote
    static constexpr double MINOR = 1e-3;           // Probable
    static constexpr double NO_EFFECT = 1.0;        // No requirement
};

/**
 * @brief Failure distribution type for component modeling
 */
enum class FailureDistribution {
    EXPONENTIAL,       // Constant failure rate (memoryless)
    WEIBULL,          // Shape parameter for wear-out/infant mortality
    LOGNORMAL,        // Time to failure for complex systems
    NORMAL,           // Symmetric failure times
    GAMMA,            // Sum of exponential failure processes
    BETA,             // Bounded failure times
    EMPIRICAL         // Based on measured data
};

/**
 * @brief Repair distribution type for maintainable systems
 */
enum class RepairDistribution {
    EXPONENTIAL,       // Constant repair rate
    LOGNORMAL,        // Repair times with high variability
    NORMAL,           // Symmetric repair times
    DETERMINISTIC,    // Fixed repair time
    NONE              // Non-repairable system
};

/**
 * @brief Component failure model for probabilistic analysis
 */
struct ComponentFailureModel {
    std::string component_id;
    std::string component_name;

    // Failure parameters
    FailureDistribution failure_distribution;
    double failure_rate_per_hour;              // Lambda for exponential
    double weibull_shape;                      // Beta for Weibull
    double weibull_scale;                      // Eta for Weibull
    std::vector<double> distribution_params;   // General distribution parameters

    // Repair parameters
    RepairDistribution repair_distribution;
    double mean_time_to_repair_hours;          // MTTR
    double repair_rate_per_hour;               // Mu for exponential
    bool is_repairable;

    // Failure mode information
    std::vector<std::string> failure_modes;
    std::map<std::string, double> failure_mode_fractions;
    FailureConditionCategory worst_case_severity;

    // Coverage factors
    double diagnostic_coverage;                // BIT/monitoring coverage (0.0 to 1.0)
    double fault_tolerance_coverage;           // Redundancy coverage (0.0 to 1.0)

    // Common cause factors
    double beta_factor;                        // Beta factor method (0.0 to 1.0)
    std::vector<std::string> common_cause_groups;

    // Empirical data
    std::vector<double> empirical_failure_times;
    double operating_hours_accumulated;
    uint32_t failures_observed;

    // Data source and uncertainty
    std::string data_source;
    double uncertainty_factor;                 // Error factor for sensitivity
};

/**
 * @brief Markov state definition for reliability modeling
 */
struct MarkovState {
    std::string state_id;
    std::string description;

    // State characteristics
    bool is_operational{false};       // System operational in this state
    bool is_failed{false};            // System failed (absorbing or not)
    bool is_degraded{false};          // System degraded but operational
    bool is_absorbing{false};         // Absorbing state (no transitions out)

    // Safety classification
    FailureConditionCategory safety_effect{FailureConditionCategory::NO_SAFETY_EFFECT};

    // Component status in this state
    std::map<std::string, bool> component_status; // true = working, false = failed

    // State probability (result from analysis)
    double steady_state_probability{0.0};
    double transient_probability{0.0};
};

/**
 * @brief Markov transition definition
 */
struct MarkovTransition {
    std::string from_state;
    std::string to_state;
    double transition_rate{0.0};       // Rate per hour
    std::string transition_type;      // "failure", "repair", "reconfiguration"
    std::string associated_component; // Component causing transition
    std::string failure_mode;         // Specific failure mode if applicable
};

/**
 * @brief Markov model analysis results
 */
struct MarkovAnalysisResults {
    // Reliability metrics
    double system_unreliability;              // Probability of failure by mission end
    double system_reliability;                // 1 - unreliability
    double mean_time_to_failure_hours;        // MTTF
    double mean_time_between_failures_hours;  // MTBF (if repairable)
    double availability;                      // Steady state availability
    double unavailability;                    // 1 - availability

    // State probabilities
    std::map<std::string, double> steady_state_probabilities;
    std::map<std::string, std::vector<std::pair<double, double>>> transient_probabilities; // time -> prob

    // Failure probability by severity
    double catastrophic_failure_probability;
    double hazardous_failure_probability;
    double major_failure_probability;
    double minor_failure_probability;

    // Sensitivity results
    std::map<std::string, double> component_importance_factors;
    std::map<std::string, double> parameter_sensitivities;

    // Convergence information
    bool converged;
    double convergence_error;
    uint64_t iterations_performed;
    double computation_time_seconds;

    // Mission specific results
    double mission_success_probability;
    std::vector<std::pair<double, double>> reliability_vs_time; // time -> R(t)
};

/**
 * @brief Markov Chain Reliability Analyzer
 *
 * Implements continuous time Markov chain (CTMC) analysis for system
 * reliability and availability calculations per ARP4761 methods.
 */
class MarkovChainAnalyzer {
public:
    MarkovChainAnalyzer();
    ~MarkovChainAnalyzer();

    // Model construction
    void addState(const MarkovState& state);
    void addTransition(const MarkovTransition& transition);
    void setInitialState(const std::string& state_id);
    void setInitialDistribution(const std::map<std::string, double>& distribution);

    // Component based model building
    void addComponent(const ComponentFailureModel& component);
    void buildStateSpaceFromComponents(const std::vector<std::string>& component_ids);

    // Analysis configuration
    void setMissionDuration(double hours);
    void setTimeStep(double hours);
    void setConvergenceTolerance(double tolerance);
    void setMaxIterations(uint64_t max_iter);
    void enableCommonCauseFailures(bool enable);

    // Analysis methods
    MarkovAnalysisResults analyzeReliability();
    MarkovAnalysisResults analyzeAvailability();
    MarkovAnalysisResults analyzeTransientBehavior(double time_horizon);

    // Steady state analysis
    std::map<std::string, double> computeSteadyStateProbabilities();
    double computeSteadyStateAvailability();

    // Transient analysis
    std::vector<std::pair<double, double>> computeReliabilityFunction(double max_time);
    std::vector<std::pair<double, double>> computeAvailabilityFunction(double max_time);
    double computeUnreliabilityAtTime(double time);

    // MTTF and MTBF calculation
    double computeMTTF();
    double computeMTBF();

    // Importance and sensitivity
    std::map<std::string, double> computeBirnbaumImportance();
    std::map<std::string, double> computeCriticalityImportance();
    std::map<std::string, double> computeFussellVeselyImportance();
    std::map<std::string, double> sensitivityToFailureRate(const std::string& component_id);

    // Model validation
    bool validateModel() const;
    std::vector<std::string> getModelValidationIssues() const;

    // Export and reporting
    std::string generateMarkovDiagram() const;
    std::string generateTransitionMatrix() const;
    void exportToJSON(const std::string& filepath) const;
    std::string generateARP4761Report() const;

    // Progress monitoring
    void setProgressCallback(std::function<void(double)> callback);
    double getProgress() const;
    void cancelAnalysis();

private:
    class Implementation;
    std::unique_ptr<Implementation> impl_;
};

/**
 * @brief Monte Carlo failure simulation configuration
 */
struct MonteCarloFailureConfig {
    uint64_t num_simulations = 1000000;       // Number of simulation trials
    uint64_t seed = 0;                        // Random seed (0 = random)
    uint32_t parallel_threads = 0;            // 0 = auto detect

    // Mission parameters
    double mission_duration_hours = 10.0;     // Single mission duration
    double simulation_time_step_hours = 0.1;  // Time step for simulation

    // Confidence parameters
    double confidence_level = 0.95;           // Confidence interval level
    double relative_error_target = 0.01;      // Target relative error (1%)
    bool use_adaptive_sampling = true;        // Adaptive sample size

    // Importance sampling for rare events
    bool use_importance_sampling = true;
    double importance_bias_factor = 10.0;     // Bias factor for rare events

    // Common cause modeling
    bool model_common_cause_failures = true;
    double common_cause_beta_factor = 0.05;   // Default beta factor

    // Repair modeling
    bool model_repairs = false;               // Include repair processes
    bool model_scheduled_maintenance = false; // Include scheduled maintenance

    // Output options
    bool generate_histograms = true;
    bool save_individual_trials = false;
    uint32_t histogram_bins = 100;
};

/**
 * @brief Monte Carlo failure simulation results
 */
struct MonteCarloFailureResults {
    // Basic probability estimates
    double failure_probability_estimate;
    double failure_probability_lower_bound;
    double failure_probability_upper_bound;
    double confidence_level;

    // Statistics
    uint64_t total_simulations;
    uint64_t failure_count;
    double mean_time_to_failure;
    double median_time_to_failure;
    double std_deviation_ttf;
    double coefficient_of_variation;

    // Failure distribution
    std::vector<std::pair<double, double>> failure_time_histogram;
    std::vector<std::pair<double, double>> unreliability_curve;
    std::vector<std::pair<double, double>> failure_rate_curve;

    // Failure mode breakdown
    std::map<std::string, uint64_t> failure_mode_counts;
    std::map<std::string, double> failure_mode_probabilities;

    // Component contribution
    std::map<std::string, uint64_t> component_failure_counts;
    std::map<std::string, double> component_criticality;

    // Common cause failures
    uint64_t common_cause_failure_count;
    double common_cause_fraction;

    // Minimal cut set frequencies
    std::map<std::string, uint64_t> cut_set_frequencies;

    // Convergence metrics
    bool converged;
    double relative_error_achieved;
    std::vector<std::pair<uint64_t, double>> convergence_history;

    // Performance
    double computation_time_seconds;
    double simulations_per_second;

    // ARP4761 compliance
    FailureConditionCategory meets_requirement_for;
    bool meets_probability_target;
    double probability_target;
};

/**
 * @brief Monte Carlo Failure Simulator
 *
 * Performs statistical failure probability estimation using Monte Carlo
 * methods with importance sampling for rare event estimation.
 */
class MonteCarloFailureSimulator {
public:
    MonteCarloFailureSimulator();
    ~MonteCarloFailureSimulator();

    // Configuration
    void configure(const MonteCarloFailureConfig& config);

    // Component model setup
    void addComponent(const ComponentFailureModel& component);
    void addComponentDependency(const std::string& component_id,
                               const std::vector<std::string>& depends_on);
    void setSystemFailureCriteria(std::function<bool(const std::map<std::string, bool>&)> criteria);

    // Common cause failure modeling
    void addCommonCauseGroup(const std::string& group_id,
                            const std::vector<std::string>& component_ids,
                            double beta_factor);

    // System structure definition
    void defineSeriesSystem(const std::vector<std::string>& component_ids);
    void defineParallelSystem(const std::vector<std::string>& component_ids);
    void defineKOutOfNSystem(size_t k, const std::vector<std::string>& component_ids);
    void defineComplexSystem(const std::string& reliability_expression);

    // Run simulation
    MonteCarloFailureResults simulate();
    MonteCarloFailureResults simulateWithMission(double mission_duration_hours);
    MonteCarloFailureResults simulateMultipleMissions(double mission_duration_hours,
                                                      uint32_t num_missions);

    // Incremental simulation
    void startIncrementalSimulation();
    bool runAdditionalSimulations(uint64_t additional_count);
    MonteCarloFailureResults getCurrentResults();
    bool hasConverged() const;

    // Importance sampling configuration
    void setImportanceDistribution(const std::string& component_id,
                                  FailureDistribution distribution,
                                  const std::vector<double>& params);
    void enableCrossEntropyOptimization(bool enable);

    // Sensitivity analysis
    std::map<std::string, double> computeSensitivityIndices();
    std::vector<std::pair<std::string, double>> rankComponentsByCriticality();

    // Validation
    bool validateSystemModel() const;
    std::vector<std::string> getValidationIssues() const;

    // Export and reporting
    void exportResultsToJSON(const std::string& filepath,
                            const MonteCarloFailureResults& results) const;
    std::string generateARP4761Report(const MonteCarloFailureResults& results) const;

    // Progress monitoring
    void setProgressCallback(std::function<void(double)> callback);
    double getProgress() const;
    void cancelSimulation();

private:
    class Implementation;
    std::unique_ptr<Implementation> impl_;
};

/**
 * @brief FTA gate type for probability calculations
 */
enum class FTAGateType {
    AND,              // All inputs must occur
    OR,               // Any input causes output
    XOR,              // Exactly one input
    PRIORITY_AND,     // Inputs in specific order
    INHIBIT,          // Conditional event
    VOTING,           // k out of n inputs
    NOT,              // Complement
    TRANSFER_IN,      // Transfer from another tree
    TRANSFER_OUT      // Transfer to another tree
};

/**
 * @brief FTA event definition with probability data
 */
struct FPTAEvent {
    std::string event_id;
    std::string event_name;
    std::string description;

    // Event classification
    bool is_basic_event;          // True for basic events (leaf nodes)
    bool is_intermediate_event;   // True for gates with children
    bool is_top_event;            // True for root event
    bool is_undeveloped;          // Event not further developed
    bool is_house_event;          // Fixed probability event (0 or 1)
    bool is_common_cause_event;   // Common cause basic event

    // Gate information (for intermediate events)
    FTAGateType gate_type;
    uint32_t voting_k;            // k for voting gates
    std::vector<std::string> input_events;

    // Probability data (for basic events)
    double probability;                    // Point probability estimate
    double failure_rate;                   // Failure rate per hour
    double exposure_time;                  // Exposure time in hours
    double mean_time_to_failure;           // MTTF in hours
    FailureDistribution distribution;
    std::vector<double> distribution_params;

    // Uncertainty
    double probability_lower_bound;
    double probability_upper_bound;
    double uncertainty_error_factor;

    // Common cause
    std::string common_cause_group;
    double beta_factor;

    // Data source
    std::string data_source;
    std::string data_reference;
};

/**
 * @brief Minimal cut set with probability
 */
struct MinimalCutSet {
    std::string cut_set_id;
    std::vector<std::string> basic_events;
    uint32_t order;                        // Number of events in cut set

    double probability;                    // Cut set probability
    double fussell_vesely_importance;      // F-V importance
    double risk_achievement_worth;         // RAW
    double risk_reduction_worth;           // RRW

    bool contains_common_cause;
    std::vector<std::string> common_cause_groups;
};

/**
 * @brief FPTA quantitative analysis results
 */
struct FPTAResults {
    // Top event probability
    std::string top_event_id;
    double top_event_probability;
    double top_event_probability_lower;
    double top_event_probability_upper;

    // Failure rate (if applicable)
    double top_event_failure_rate;

    // Event probabilities
    std::map<std::string, double> event_probabilities;

    // Minimal cut sets
    std::vector<MinimalCutSet> minimal_cut_sets;
    uint64_t total_cut_sets;
    uint64_t single_point_failures;

    // Importance measures
    std::map<std::string, double> fussell_vesely_importance;
    std::map<std::string, double> birnbaum_importance;
    std::map<std::string, double> risk_achievement_worth;
    std::map<std::string, double> risk_reduction_worth;

    // Dominant contributors
    std::vector<std::pair<std::string, double>> dominant_cut_sets;
    std::vector<std::pair<std::string, double>> dominant_basic_events;

    // Common cause analysis
    double independent_failure_probability;
    double common_cause_failure_probability;
    double common_cause_fraction;

    // Uncertainty analysis
    std::vector<std::pair<double, double>> probability_distribution;
    double percentile_5;
    double percentile_50;
    double percentile_95;
    double mean_probability;
    double std_deviation;

    // ARP4761 compliance
    FailureConditionCategory severity_classification;
    double probability_requirement;
    bool meets_probability_requirement;
    std::string compliance_statement;

    // Computation metrics
    double computation_time_seconds;
    std::string calculation_method;
};

/**
 * @brief Failure Probability Tree Analyzer
 *
 * Performs quantitative fault tree analysis with numerical probability
 * calculations per ARP4761 FPTA methods.
 */
class FailureProbabilityTreeAnalyzer {
public:
    FailureProbabilityTreeAnalyzer();
    ~FailureProbabilityTreeAnalyzer();

    // Tree construction
    void setTopEvent(const std::string& event_id, const std::string& description);
    void addEvent(const FPTAEvent& event);
    void addGate(const std::string& gate_id,
                FTAGateType type,
                const std::vector<std::string>& inputs);
    void addVotingGate(const std::string& gate_id,
                      uint32_t k,
                      const std::vector<std::string>& inputs);

    // Basic event probability assignment
    void setEventProbability(const std::string& event_id, double probability);
    void setEventFailureRate(const std::string& event_id,
                            double failure_rate,
                            double exposure_time);
    void setEventDistribution(const std::string& event_id,
                             FailureDistribution distribution,
                             const std::vector<double>& params);
    void setEventUncertainty(const std::string& event_id,
                            double lower_bound,
                            double upper_bound);

    // Common cause failure modeling
    void addCommonCauseGroup(const std::string& group_id,
                            const std::vector<std::string>& event_ids,
                            double beta_factor);
    void enableBetaFactorMethod(bool enable);
    void enableAlphaFactorMethod(bool enable);
    void enableMGLMethod(bool enable);

    // Analysis methods
    FPTAResults analyze();
    FPTAResults analyzeWithExposureTime(double hours);
    FPTAResults analyzeWithMonteCarlo(uint64_t num_simulations);

    // Cut set analysis
    std::vector<MinimalCutSet> findMinimalCutSets(uint32_t max_order = 10);
    std::vector<MinimalCutSet> findDominantCutSets(double probability_threshold);

    // Probability calculations
    double computeTopEventProbability();
    double computeTopEventFailureRate();
    std::map<std::string, double> computeAllEventProbabilities();

    // Importance analysis
    std::map<std::string, double> computeFussellVeselyImportance();
    std::map<std::string, double> computeBirnbaumImportance();
    std::map<std::string, double> computeRiskAchievementWorth();
    std::map<std::string, double> computeRiskReductionWorth();
    std::vector<std::pair<std::string, double>> rankBasicEventsByImportance();

    // Uncertainty analysis
    FPTAResults analyzeUncertainty(uint64_t monte_carlo_samples);
    std::vector<std::pair<double, double>> computeProbabilityDistribution(
        uint64_t num_samples, uint32_t num_bins);
    std::pair<double, double> computeConfidenceInterval(double confidence_level);

    // Sensitivity analysis
    std::map<std::string, double> computeSensitivityToBasicEvents();
    std::map<std::string, std::pair<double, double>> computeSensitivityRanges(
        double variation_percent);

    // Tree validation
    bool validateTree() const;
    std::vector<std::string> getValidationIssues() const;
    bool hasCircularDependencies() const;
    bool allBasicEventsHaveProbabilities() const;

    // Export and visualization
    void exportToOpenPSA(const std::string& filepath) const;
    void exportToJSON(const std::string& filepath) const;
    std::string generateTreeDiagram() const;
    std::string generateCutSetReport() const;
    std::string generateARP4761Report(const FPTAResults& results) const;

    // Import from SSA
    void importFromSSA(const SystemSafetyAssessment& ssa,
                      const std::string& failure_condition_id);

private:
    class Implementation;
    std::unique_ptr<Implementation> impl_;
};

/**
 * @brief Reliability Block Diagram node types
 */
enum class RBDNodeType {
    SERIES,
    PARALLEL,
    VOTING,
    STANDBY,
    LOAD_SHARING,
    BRIDGE
};

/**
 * @brief Dependency Diagram Analyzer
 *
 * Performs reliability analysis using Reliability Block Diagrams
 * and Dependency Diagrams per ARP4761.
 */
class DependencyDiagramAnalyzer {
public:
    DependencyDiagramAnalyzer();
    ~DependencyDiagramAnalyzer();

    // Block definition
    void addBlock(const std::string& block_id,
                 const ComponentFailureModel& failure_model);

    // Structure definition
    void defineSeriesPath(const std::string& path_id,
                         const std::vector<std::string>& blocks);
    void defineParallelPath(const std::string& path_id,
                           const std::vector<std::string>& blocks);
    void defineVotingPath(const std::string& path_id,
                         uint32_t k,
                         const std::vector<std::string>& blocks);
    void defineStandbyPath(const std::string& path_id,
                          const std::string& primary,
                          const std::vector<std::string>& standbys,
                          double switching_reliability);

    // Dependency modeling
    void addFunctionalDependency(const std::string& dependent,
                                const std::string& dependency);
    void addCommonEnvironment(const std::vector<std::string>& blocks);
    void addSharedResource(const std::string& resource_id,
                          const std::vector<std::string>& users);

    // Analysis
    double computeSystemReliability(double time);
    double computeSystemAvailability();
    std::vector<std::pair<double, double>> computeReliabilityFunction(
        double max_time, double step);

    // Path analysis
    std::vector<std::vector<std::string>> findMinimalPaths();
    std::vector<std::vector<std::string>> findMinimalCutSets();

    // Export
    void exportDiagram(const std::string& filepath, const std::string& format) const;
    std::string generateReport() const;

private:
    class Implementation;
    std::unique_ptr<Implementation> impl_;
};

/**
 * @brief Integrated quantitative safety analysis suite
 */
class QuantitativeSafetyAnalysisSuite {
public:
    QuantitativeSafetyAnalysisSuite();
    ~QuantitativeSafetyAnalysisSuite();

    // Initialize from SSA
    void initializeFromSSA(std::shared_ptr<SystemSafetyAssessment> ssa);

    // Component library management
    void loadComponentDatabase(const std::string& database_path);
    void addComponentToLibrary(const ComponentFailureModel& component);
    ComponentFailureModel getComponentFromLibrary(const std::string& component_id) const;

    // Analysis tools access
    MarkovChainAnalyzer& getMarkovAnalyzer();
    MonteCarloFailureSimulator& getMonteCarloSimulator();
    FailureProbabilityTreeAnalyzer& getFPTAAnalyzer();
    DependencyDiagramAnalyzer& getDependencyAnalyzer();

    // Integrated analysis
    struct IntegratedAnalysisResults {
        MarkovAnalysisResults markov_results;
        MonteCarloFailureResults monte_carlo_results;
        FPTAResults fpta_results;

        // Cross validation
        double markov_monte_carlo_difference;
        double fpta_monte_carlo_difference;
        bool results_consistent;
        std::string consistency_notes;

        // Final recommendation
        double recommended_probability_estimate;
        double recommended_uncertainty_range;
        std::string analysis_method_recommendation;
    };

    IntegratedAnalysisResults runIntegratedAnalysis(
        const std::string& failure_condition_id,
        double mission_duration_hours);

    // Certification evidence generation
    void generateARP4761CertificationPackage(
        const std::string& output_directory,
        const IntegratedAnalysisResults& results);

    // Report generation
    std::string generateQuantitativeAnalysisReport(
        const IntegratedAnalysisResults& results) const;
    std::string generateSafetyAssessmentSummary(
        const IntegratedAnalysisResults& results) const;

    // Compliance checking
    bool checkProbabilityCompliance(
        const IntegratedAnalysisResults& results,
        FailureConditionCategory required_category) const;
    std::vector<std::string> getComplianceIssues(
        const IntegratedAnalysisResults& results,
        FailureConditionCategory required_category) const;

private:
    class Implementation;
    std::unique_ptr<Implementation> impl_;
};

/**
 * @brief Factory for creating standard autopilot quantitative analyses
 */
class QuantitativeAnalysisFactory {
public:
    /**
     * @brief Create FCC reliability analysis
     */
    static std::unique_ptr<MarkovChainAnalyzer> createFCCReliabilityAnalysis();

    /**
     * @brief Create FEP reliability analysis
     */
    static std::unique_ptr<MarkovChainAnalyzer> createFEPReliabilityAnalysis();

    /**
     * @brief Create sensor fusion reliability analysis
     */
    static std::unique_ptr<MarkovChainAnalyzer> createSensorFusionReliabilityAnalysis();

    /**
     * @brief Create stall protection reliability analysis
     */
    static std::unique_ptr<MarkovChainAnalyzer> createStallProtectionReliabilityAnalysis();

    /**
     * @brief Create dual redundant FCC Markov model
     */
    static std::unique_ptr<MarkovChainAnalyzer> createDualRedundantFCCModel(
        double primary_failure_rate,
        double secondary_failure_rate,
        double common_cause_beta);

    /**
     * @brief Create triple redundant sensor model
     */
    static std::unique_ptr<MarkovChainAnalyzer> createTripleRedundantSensorModel(
        double sensor_failure_rate,
        double common_cause_beta);

    /**
     * @brief Create FPTA for loss of flight control
     */
    static std::unique_ptr<FailureProbabilityTreeAnalyzer> createLossOfControlFPTA();

    /**
     * @brief Create FPTA for envelope protection failure
     */
    static std::unique_ptr<FailureProbabilityTreeAnalyzer> createEnvelopeProtectionFailureFPTA();

    /**
     * @brief Add standard avionics component failure rates
     */
    static void addStandardComponentDatabase(QuantitativeSafetyAnalysisSuite& suite);
};

} // namespace safety
} // namespace ap

#endif // QUANTITATIVE_SAFETY_ANALYSIS_H
