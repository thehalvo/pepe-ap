#ifndef MONTE_CARLO_TIMING_ANALYSIS_H
#define MONTE_CARLO_TIMING_ANALYSIS_H

#include <memory>
#include <vector>
#include <map>
#include <string>
#include <functional>
#include <chrono>
#include <random>
#include <atomic>
#include <thread>
#include <mutex>
#include <optional>
#include <variant>

#include "ap_types.h"
#include "certification.h"
#include "timing_analysis_tools.h"
#include "wcet_analysis_tools.h"
#include "statistical_analysis.h"

namespace ap {
namespace analysis {

/**
 * @brief Monte Carlo simulation configuration for timing analysis
 * 
 * Supports DO-178C DAL A/B certification requirements for
 * statistical worst-case timing analysis
 */
struct MonteCarloConfig {
    // Simulation parameters
    uint64_t num_simulations = 1000000;       // Number of Monte Carlo runs
    uint64_t seed = 0;                        // Random seed (0 = random)
    uint32_t parallel_threads = 0;            // 0 = auto-detect
    
    // Timing variation parameters
    double cpu_frequency_variation = 0.02;    // ±2% CPU frequency variation
    double cache_miss_probability = 0.05;     // 5% cache miss probability
    double interrupt_rate_hz = 1000;          // Average interrupt rate
    double context_switch_overhead_us = 50;   // Context switch overhead
    
    // Environmental variations
    double temperature_variation_c = 20.0;    // ±20°C temperature variation
    double voltage_variation_percent = 5.0;   // ±5% voltage variation
    double electromagnetic_noise_level = 0.1; // EMI noise level (0-1)
    
    // System load variations
    double min_cpu_load = 0.2;               // Minimum background CPU load
    double max_cpu_load = 0.7;               // Maximum background CPU load
    double bus_contention_probability = 0.1; // Bus contention probability
    double memory_contention_factor = 1.2;   // Memory access contention
    
    // Analysis parameters
    double confidence_level = 0.9999;         // 99.99% confidence (DAL A)
    double exceedance_probability = 1e-9;    // 10^-9 per hour (catastrophic)
    bool include_rare_events = true;         // Include rare timing events
    bool model_hardware_faults = true;       // Model transient hardware faults
    
    // Output options
    bool generate_distributions = true;       // Generate timing distributions
    bool generate_confidence_bounds = true;   // Generate confidence intervals
    bool generate_certification_report = true;// Generate DO-178C report
    bool save_raw_data = false;              // Save all simulation data
};

/**
 * @brief Statistical distribution types for timing parameters
 */
enum class DistributionType {
    UNIFORM,           // Uniform distribution
    NORMAL,            // Normal (Gaussian) distribution
    LOGNORMAL,         // Log-normal distribution
    EXPONENTIAL,       // Exponential distribution
    WEIBULL,          // Weibull distribution
    GAMMA,            // Gamma distribution
    BETA,             // Beta distribution
    EMPIRICAL         // Empirical distribution from data
};

/**
 * @brief Timing parameter with statistical distribution
 */
struct TimingParameter {
    std::string name;
    DistributionType distribution;
    std::vector<double> parameters;  // Distribution-specific parameters
    double min_value;                // Hard minimum bound
    double max_value;                // Hard maximum bound
    std::string units;               // Time units (us, ms, etc.)
    
    // Empirical data for EMPIRICAL distribution
    std::vector<double> empirical_samples;
};

/**
 * @brief System model for Monte Carlo simulation
 */
struct MonteCarloSystemModel {
    // Component timing models
    std::map<std::string, TimingParameter> component_timings;
    
    // Inter-component dependencies
    std::map<std::string, std::vector<std::string>> execution_dependencies;
    std::map<std::string, std::vector<std::string>> data_dependencies;
    
    // Resource contention models
    struct ResourceModel {
        std::string resource_name;
        uint32_t num_instances;
        DistributionType access_time_distribution;
        std::vector<double> access_time_params;
        double contention_probability;
    };
    std::vector<ResourceModel> shared_resources;
    
    // Interrupt and preemption models
    struct InterruptModel {
        std::string interrupt_name;
        DistributionType arrival_distribution;
        std::vector<double> arrival_params;
        TimingParameter service_time;
        uint32_t priority;
    };
    std::vector<InterruptModel> interrupts;
    
    // Environmental factor models
    std::map<std::string, std::function<double(double)>> environmental_factors;
};

/**
 * @brief Monte Carlo simulation results
 */
struct MonteCarloResults {
    // Basic statistics
    uint64_t num_simulations_completed;
    double mean_execution_time_ms;
    double median_execution_time_ms;
    double std_deviation_ms;
    double variance_ms2;
    
    // Extreme value statistics
    double worst_case_observed_ms;
    double best_case_observed_ms;
    double percentile_99_ms;
    double percentile_999_ms;
    double percentile_9999_ms;
    double percentile_99999_ms;
    
    // Statistical bounds
    struct ConfidenceBound {
        double confidence_level;
        double lower_bound_ms;
        double upper_bound_ms;
        double exceedance_probability;
    };
    std::vector<ConfidenceBound> confidence_bounds;
    
    // Distribution analysis
    std::vector<std::pair<double, double>> timing_histogram;  // (time_ms, frequency)
    std::vector<std::pair<double, double>> cdf_points;       // Cumulative distribution
    std::vector<std::pair<double, double>> exceedance_curve; // Exceedance probability
    
    // Component-level results
    struct ComponentStats {
        double mean_time_ms = 0.0;
        double max_time_ms = 0.0;
        double contribution_percent = 0.0;
        uint64_t critical_path_count = 0;
    };
    std::map<std::string, ComponentStats> component_statistics;
    
    // Critical path analysis
    struct CriticalPath {
        std::vector<std::string> components;
        double total_time_ms;
        double probability;
    };
    std::vector<CriticalPath> top_critical_paths;
    
    // Certification metrics
    struct CertificationMetrics {
        double probabilistic_wcet_ms;      // WCET at required confidence
        double safety_margin_percent;      // Margin to deadline
        bool meets_dal_a_requirements;     // Meets DO-178C DAL A
        bool meets_dal_b_requirements;     // Meets DO-178C DAL B
        std::string certification_summary;
    } certification;
    
    // Convergence metrics
    struct ConvergenceMetrics {
        bool converged;
        uint64_t convergence_iteration;
        double convergence_error;
        std::vector<std::pair<uint64_t, double>> convergence_history;
    } convergence;
};

/**
 * @brief Monte Carlo Timing Analysis Engine
 * 
 * Performs statistical worst-case execution time analysis using
 * Monte Carlo methods for DO-178C certification
 */
class MonteCarloTimingAnalysis {
public:
    MonteCarloTimingAnalysis();
    ~MonteCarloTimingAnalysis();
    
    // Configuration
    void configure(const MonteCarloConfig& config);
    
    // Model setup
    void setSystemModel(const MonteCarloSystemModel& model);
    void addTimingParameter(const TimingParameter& parameter);
    void addResourceContention(const MonteCarloSystemModel::ResourceModel& resource);
    void addInterruptModel(const MonteCarloSystemModel::InterruptModel& interrupt);
    
    // Run analysis
    MonteCarloResults analyze(const std::string& function_name);
    MonteCarloResults analyzeEndToEnd(const std::string& start_component,
                                     const std::string& end_component);
    MonteCarloResults analyzeSystem();
    
    // Incremental analysis
    void startIncrementalAnalysis(const std::string& analysis_id);
    bool updateIncrementalAnalysis(const std::string& analysis_id, 
                                  uint64_t additional_simulations);
    MonteCarloResults getIncrementalResults(const std::string& analysis_id);
    
    // Sensitivity analysis
    struct SensitivityResults {
        std::map<std::string, double> parameter_sensitivities;
        std::vector<std::pair<std::string, std::string>> correlated_parameters;
        std::map<std::string, double> variance_contributions;
    };
    SensitivityResults performSensitivityAnalysis(const std::string& function_name);
    
    // Rare event simulation
    struct RareEventResults {
        std::vector<std::pair<std::string, double>> rare_event_probabilities;
        std::map<std::string, double> conditional_wcets;
        double combined_rare_event_wcet_ms;
    };
    RareEventResults analyzeRareEvents(const std::string& function_name);
    
    // Statistical validation
    struct ValidationResults {
        bool distribution_test_passed;
        double kolmogorov_smirnov_statistic;
        double anderson_darling_statistic;
        bool independence_test_passed;
        bool stationarity_test_passed;
    };
    ValidationResults validateResults(const MonteCarloResults& results);
    
    // Certification support
    void generateDO178CReport(const MonteCarloResults& results,
                             const std::string& output_path);
    void generateStatisticalEvidence(const MonteCarloResults& results,
                                   const std::string& output_path);
    
    // Visualization
    void generateTimingDistributionPlot(const MonteCarloResults& results,
                                       const std::string& output_path);
    void generateExceedanceCurvePlot(const MonteCarloResults& results,
                                    const std::string& output_path);
    void generateConvergencePlot(const MonteCarloResults& results,
                                const std::string& output_path);
    
    // Progress monitoring
    void setProgressCallback(std::function<void(double)> callback);
    double getProgress() const;
    void cancelAnalysis();
    
private:
    class Implementation;
    std::unique_ptr<Implementation> impl_;
};

/**
 * @brief Statistical extreme value analysis for timing
 */
class ExtremeValueAnalysis {
public:
    /**
     * @brief Extreme value distribution types
     */
    enum class EVDType {
        GUMBEL,      // Type I - Gumbel distribution
        FRECHET,     // Type II - Fréchet distribution
        WEIBULL_MAX, // Type III - Weibull distribution
        GEV          // Generalized Extreme Value distribution
    };
    
    /**
     * @brief Fit extreme value distribution to timing data
     */
    struct EVDFitResult {
        EVDType distribution_type;
        std::vector<double> parameters;
        double goodness_of_fit;
        double return_level_100_year;
        double return_level_1000_year;
    };
    
    static EVDFitResult fitExtremeValueDistribution(
        const std::vector<double>& max_timing_samples);
    
    /**
     * @brief Estimate probabilistic WCET using EVD
     */
    static double estimateProbabilisticWCET(
        const EVDFitResult& evd_fit,
        double exceedance_probability);
    
    /**
     * @brief Block maxima method for EVD
     */
    static std::vector<double> extractBlockMaxima(
        const std::vector<double>& timing_samples,
        size_t block_size);
    
    /**
     * @brief Peak over threshold method
     */
    static std::vector<double> extractPeaksOverThreshold(
        const std::vector<double>& timing_samples,
        double threshold_percentile);
};

/**
 * @brief Importance sampling for rare timing events
 */
class ImportanceSampling {
public:
    /**
     * @brief Importance sampling configuration
     */
    struct ISConfig {
        std::function<double(const std::vector<double>&)> importance_function;
        double target_probability;
        uint64_t min_samples;
        uint64_t max_samples;
    };
    
    /**
     * @brief Run importance sampling
     */
    static MonteCarloResults runImportanceSampling(
        const MonteCarloSystemModel& model,
        const ISConfig& config);
    
    /**
     * @brief Adaptive importance sampling
     */
    static MonteCarloResults runAdaptiveImportanceSampling(
        const MonteCarloSystemModel& model,
        double target_probability);
};

/**
 * @brief Bootstrap methods for confidence intervals
 */
class BootstrapAnalysis {
public:
    /**
     * @brief Bootstrap configuration
     */
    struct BootstrapConfig {
        uint32_t num_bootstrap_samples = 10000;
        double confidence_level = 0.95;
        bool use_bca_correction = true;  // Bias-corrected and accelerated
    };
    
    /**
     * @brief Compute bootstrap confidence intervals
     */
    static MonteCarloResults::ConfidenceBound computeBootstrapCI(
        const std::vector<double>& timing_samples,
        const BootstrapConfig& config);
    
    /**
     * @brief Bootstrap prediction intervals
     */
    static std::pair<double, double> computePredictionInterval(
        const std::vector<double>& timing_samples,
        double confidence_level,
        uint32_t future_samples = 1);
};

/**
 * @brief Monte Carlo analysis for autopilot systems
 */
class AutopilotMonteCarloAnalysis {
public:
    /**
     * @brief Create system model for FCC timing
     */
    static MonteCarloSystemModel createFCCTimingModel();
    
    /**
     * @brief Create system model for sensor fusion
     */
    static MonteCarloSystemModel createSensorFusionModel();
    
    /**
     * @brief Create system model for envelope protection
     */
    static MonteCarloSystemModel createEnvelopeProtectionModel();
    
    /**
     * @brief Create system model for full autopilot
     */
    static MonteCarloSystemModel createFullAutopilotModel();
    
    /**
     * @brief Run certification analysis
     */
    static bool runCertificationAnalysis(
        const std::string& component,
        DesignAssuranceLevel dal,
        const std::string& report_dir);
};

} // namespace analysis
} // namespace ap

#endif // MONTE_CARLO_TIMING_ANALYSIS_H