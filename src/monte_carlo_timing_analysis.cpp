#include "monte_carlo_timing_analysis.h"
#include "timing_analysis_tools.h"
#include "certification_package_generator.h"
#include <algorithm>
#include <numeric>
#include <cmath>
#include <fstream>
#include <sstream>
#include <iomanip>
#include <future>
#include <random>

namespace ap {
namespace analysis {

using namespace std::chrono;

class MonteCarloTimingAnalysis::Implementation {
public:
    Implementation() : 
        cancel_requested_(false),
        progress_(0.0) {
        // Initialize random number generator
        std::random_device rd;
        rng_seed_ = (config_.seed == 0) ? rd() : config_.seed;
    }
    
    void configure(const MonteCarloConfig& config) {
        config_ = config;
        if (config_.seed != 0) {
            rng_seed_ = config_.seed;
        }
        
        // Determine number of threads
        if (config_.parallel_threads == 0) {
            num_threads_ = std::thread::hardware_concurrency();
        } else {
            num_threads_ = config_.parallel_threads;
        }
    }
    
    void setSystemModel(const MonteCarloSystemModel& model) {
        model_ = model;
    }
    
    MonteCarloResults analyze(const std::string& function_name) {
        MonteCarloResults results;
        results.num_simulations_completed = 0;
        
        if (model_.component_timings.find(function_name) == model_.component_timings.end()) {
            return results;
        }
        
        // Reset progress and cancellation
        progress_ = 0.0;
        cancel_requested_ = false;
        
        // Perform parallel Monte Carlo simulations
        std::vector<std::future<std::vector<double>>> futures;
        uint64_t simulations_per_thread = config_.num_simulations / num_threads_;
        
        for (uint32_t t = 0; t < num_threads_; ++t) {
            uint64_t thread_seed = rng_seed_ + t;
            futures.emplace_back(
                std::async(std::launch::async, [this, function_name, simulations_per_thread, thread_seed]() {
                    return runSimulationsForComponent(function_name, simulations_per_thread, thread_seed);
                })
            );
        }
        
        // Collect results
        std::vector<double> all_timings;
        for (auto& future : futures) {
            auto thread_results = future.get();
            all_timings.insert(all_timings.end(), thread_results.begin(), thread_results.end());
        }
        
        results.num_simulations_completed = all_timings.size();
        
        // Analyze results
        analyzeTimingDistribution(all_timings, results);
        
        // Perform statistical tests
        performStatisticalAnalysis(all_timings, results);
        
        // Calculate certification metrics
        calculateCertificationMetrics(all_timings, results);
        
        // Check convergence
        checkConvergence(all_timings, results);
        
        return results;
    }
    
    MonteCarloResults analyzeEndToEnd(const std::string& start_component,
                                     const std::string& end_component) {
        MonteCarloResults results;
        
        // Find path from start to end component
        auto path = findExecutionPath(start_component, end_component);
        if (path.empty()) {
            return results;
        }
        
        // Reset progress
        progress_ = 0.0;
        cancel_requested_ = false;
        
        // Run simulations for end-to-end path
        std::vector<std::future<std::vector<double>>> futures;
        uint64_t simulations_per_thread = config_.num_simulations / num_threads_;
        
        for (uint32_t t = 0; t < num_threads_; ++t) {
            uint64_t thread_seed = rng_seed_ + t;
            futures.emplace_back(
                std::async(std::launch::async, [this, path, simulations_per_thread, thread_seed]() {
                    return runSimulationsForPath(path, simulations_per_thread, thread_seed);
                })
            );
        }
        
        // Collect and analyze results
        std::vector<double> all_timings;
        for (auto& future : futures) {
            auto thread_results = future.get();
            all_timings.insert(all_timings.end(), thread_results.begin(), thread_results.end());
        }
        
        results.num_simulations_completed = all_timings.size();
        analyzeTimingDistribution(all_timings, results);
        performStatisticalAnalysis(all_timings, results);
        calculateCertificationMetrics(all_timings, results);
        analyzeCriticalPaths(path, all_timings, results);
        
        return results;
    }
    
    SensitivityResults performSensitivityAnalysis(const std::string& function_name) {
        SensitivityResults results;
        
        // Baseline analysis
        auto baseline = analyze(function_name);
        double baseline_mean = baseline.mean_execution_time_ms;
        
        // Vary each parameter
        for (auto& [param_name, param] : model_.component_timings) {
            // Increase parameter by 10%
            auto original_params = param.parameters;
            for (auto& p : param.parameters) {
                p *= 1.1;
            }
            
            auto varied_results = analyze(function_name);
            double sensitivity = (varied_results.mean_execution_time_ms - baseline_mean) / 
                               (0.1 * baseline_mean);
            
            results.parameter_sensitivities[param_name] = sensitivity;
            
            // Restore original parameters
            param.parameters = original_params;
        }
        
        // Calculate variance contributions
        calculateVarianceContributions(results);
        
        // Find correlated parameters
        findCorrelatedParameters(results);
        
        return results;
    }
    
    void generateDO178CReport(const MonteCarloResults& results,
                             const std::string& output_path) {
        std::ofstream report(output_path);
        if (!report.is_open()) {
            return;
        }
        
        report << "DO-178C Monte Carlo Timing Analysis Report\n";
        report << "==========================================\n\n";
        
        report << "1. Analysis Configuration\n";
        report << "   - Number of simulations: " << config_.num_simulations << "\n";
        report << "   - Confidence level: " << config_.confidence_level << "\n";
        report << "   - Exceedance probability: " << config_.exceedance_probability << "\n";
        report << "   - Random seed: " << rng_seed_ << "\n\n";
        
        report << "2. Statistical Results\n";
        report << "   - Mean execution time: " << results.mean_execution_time_ms << " ms\n";
        report << "   - Median execution time: " << results.median_execution_time_ms << " ms\n";
        report << "   - Standard deviation: " << results.std_deviation_ms << " ms\n";
        report << "   - Worst-case observed: " << results.worst_case_observed_ms << " ms\n\n";
        
        report << "3. Percentile Analysis\n";
        report << "   - 99th percentile: " << results.percentile_99_ms << " ms\n";
        report << "   - 99.9th percentile: " << results.percentile_999_ms << " ms\n";
        report << "   - 99.99th percentile: " << results.percentile_9999_ms << " ms\n";
        report << "   - 99.999th percentile: " << results.percentile_99999_ms << " ms\n\n";
        
        report << "4. Certification Metrics\n";
        report << "   - Probabilistic WCET: " << results.certification.probabilistic_wcet_ms << " ms\n";
        report << "   - Safety margin: " << results.certification.safety_margin_percent << "%\n";
        report << "   - Meets DAL A requirements: " << 
                  (results.certification.meets_dal_a_requirements ? "YES" : "NO") << "\n";
        report << "   - Meets DAL B requirements: " << 
                  (results.certification.meets_dal_b_requirements ? "YES" : "NO") << "\n\n";
        
        report << "5. Convergence Analysis\n";
        report << "   - Converged: " << (results.convergence.converged ? "YES" : "NO") << "\n";
        report << "   - Convergence iteration: " << results.convergence.convergence_iteration << "\n";
        report << "   - Final convergence error: " << results.convergence.convergence_error << "\n\n";
        
        report << "6. Critical Path Analysis\n";
        for (size_t i = 0; i < std::min(size_t(5), results.top_critical_paths.size()); ++i) {
            const auto& path = results.top_critical_paths[i];
            report << "   Path " << (i+1) << ": ";
            for (const auto& comp : path.components) {
                report << comp << " -> ";
            }
            report << "\n";
            report << "   Time: " << path.total_time_ms << " ms, ";
            report << "Probability: " << path.probability << "\n";
        }
        
        report.close();
    }
    
private:
    MonteCarloConfig config_;
    MonteCarloSystemModel model_;
    std::atomic<bool> cancel_requested_;
    std::atomic<double> progress_;
    std::function<void(double)> progress_callback_;
    uint32_t num_threads_;
    uint64_t rng_seed_;
    mutable std::mutex results_mutex_;
    
    // Simulation methods
    std::vector<double> runSimulationsForComponent(const std::string& component,
                                                   uint64_t num_simulations,
                                                   uint64_t seed) {
        std::vector<double> timings;
        timings.reserve(num_simulations);
        
        std::mt19937_64 rng(seed);
        
        for (uint64_t i = 0; i < num_simulations; ++i) {
            if (cancel_requested_) {
                break;
            }
            
            // Sample component timing
            double timing = sampleComponentTiming(component, rng);
            
            // Apply environmental factors
            timing *= sampleEnvironmentalFactor(rng);
            
            // Apply resource contention
            timing += sampleResourceContention(component, rng);
            
            // Apply interrupt overhead
            timing += sampleInterruptOverhead(rng);
            
            timings.push_back(timing);
            
            // Update progress
            if (i % 1000 == 0) {
                double local_progress = static_cast<double>(i) / num_simulations;
                updateProgress(local_progress / num_threads_);
            }
        }
        
        return timings;
    }
    
    std::vector<double> runSimulationsForPath(const std::vector<std::string>& path,
                                             uint64_t num_simulations,
                                             uint64_t seed) {
        std::vector<double> timings;
        timings.reserve(num_simulations);
        
        std::mt19937_64 rng(seed);
        
        for (uint64_t i = 0; i < num_simulations; ++i) {
            if (cancel_requested_) {
                break;
            }
            
            double total_timing = 0.0;
            
            // Simulate each component in path
            for (const auto& component : path) {
                double comp_timing = sampleComponentTiming(component, rng);
                comp_timing *= sampleEnvironmentalFactor(rng);
                comp_timing += sampleResourceContention(component, rng);
                total_timing += comp_timing;
            }
            
            // Add system-level overheads
            total_timing += sampleInterruptOverhead(rng) * path.size();
            total_timing += sampleContextSwitchOverhead(rng) * (path.size() - 1);
            
            timings.push_back(total_timing);
            
            // Update progress
            if (i % 1000 == 0) {
                double local_progress = static_cast<double>(i) / num_simulations;
                updateProgress(local_progress / num_threads_);
            }
        }
        
        return timings;
    }
    
    double sampleComponentTiming(const std::string& component, std::mt19937_64& rng) {
        auto it = model_.component_timings.find(component);
        if (it == model_.component_timings.end()) {
            return 0.0;
        }
        
        const auto& param = it->second;
        double sample = sampleFromDistribution(param.distribution, param.parameters, rng);
        
        // Apply bounds
        sample = std::max(param.min_value, std::min(param.max_value, sample));
        
        return sample;
    }
    
    double sampleFromDistribution(DistributionType type,
                                 const std::vector<double>& params,
                                 std::mt19937_64& rng) {
        switch (type) {
            case DistributionType::UNIFORM: {
                std::uniform_real_distribution<> dist(params[0], params[1]);
                return dist(rng);
            }
            case DistributionType::NORMAL: {
                std::normal_distribution<> dist(params[0], params[1]);
                return dist(rng);
            }
            case DistributionType::LOGNORMAL: {
                std::lognormal_distribution<> dist(params[0], params[1]);
                return dist(rng);
            }
            case DistributionType::EXPONENTIAL: {
                std::exponential_distribution<> dist(params[0]);
                return dist(rng);
            }
            case DistributionType::WEIBULL: {
                std::weibull_distribution<> dist(params[0], params[1]);
                return dist(rng);
            }
            case DistributionType::GAMMA: {
                std::gamma_distribution<> dist(params[0], params[1]);
                return dist(rng);
            }
            default:
                return 0.0;
        }
    }
    
    double sampleEnvironmentalFactor(std::mt19937_64& rng) {
        // Temperature effect
        std::uniform_real_distribution<> temp_dist(
            -config_.temperature_variation_c,
            config_.temperature_variation_c);
        double temp_delta = temp_dist(rng);
        double temp_factor = 1.0 + (temp_delta / 100.0) * 0.1; // 0.1% per degree C
        
        // Voltage effect
        std::uniform_real_distribution<> volt_dist(
            -config_.voltage_variation_percent / 100.0,
            config_.voltage_variation_percent / 100.0);
        double volt_factor = 1.0 + volt_dist(rng) * 0.2; // 20% timing change per voltage %
        
        // EMI effect
        std::uniform_real_distribution<> emi_dist(0.0, 1.0);
        double emi_factor = 1.0;
        if (emi_dist(rng) < config_.electromagnetic_noise_level) {
            emi_factor = 1.0 + 0.05; // 5% slowdown during EMI event
        }
        
        return temp_factor * volt_factor * emi_factor;
    }
    
    double sampleResourceContention(const std::string& component, std::mt19937_64& rng) {
        double contention_delay = 0.0;
        
        // Bus contention
        std::uniform_real_distribution<> bus_dist(0.0, 1.0);
        if (bus_dist(rng) < config_.bus_contention_probability) {
            std::exponential_distribution<> delay_dist(1.0 / 0.5); // Mean 0.5 ms
            contention_delay += delay_dist(rng);
        }
        
        // Memory contention
        std::uniform_real_distribution<> mem_dist(
            1.0, config_.memory_contention_factor);
        contention_delay *= mem_dist(rng);
        
        // Shared resource contention
        for (const auto& resource : model_.shared_resources) {
            if (bus_dist(rng) < resource.contention_probability) {
                double access_time = sampleFromDistribution(
                    resource.access_time_distribution,
                    resource.access_time_params,
                    rng);
                contention_delay += access_time;
            }
        }
        
        return contention_delay;
    }
    
    double sampleInterruptOverhead(std::mt19937_64& rng) {
        // Sample number of interrupts
        std::poisson_distribution<> interrupt_dist(
            config_.interrupt_rate_hz / 1000.0); // Convert to per ms
        int num_interrupts = interrupt_dist(rng);
        
        // Sample interrupt service time
        double total_overhead = 0.0;
        for (const auto& interrupt : model_.interrupts) {
            double arrival = sampleFromDistribution(
                interrupt.arrival_distribution,
                interrupt.arrival_params,
                rng);
            
            if (arrival < 1.0) { // Within 1 ms window
                double service_time = sampleComponentTiming(
                    interrupt.service_time.name, rng);
                total_overhead += service_time;
            }
        }
        
        return total_overhead;
    }
    
    double sampleContextSwitchOverhead(std::mt19937_64& rng) {
        std::normal_distribution<> dist(
            config_.context_switch_overhead_us / 1000.0,  // Convert to ms
            config_.context_switch_overhead_us / 10000.0); // 10% std dev
        return std::max(0.0, dist(rng));
    }
    
    void analyzeTimingDistribution(const std::vector<double>& timings,
                                  MonteCarloResults& results) {
        if (timings.empty()) {
            return;
        }
        
        // Sort timings for percentile calculation
        std::vector<double> sorted_timings = timings;
        std::sort(sorted_timings.begin(), sorted_timings.end());
        
        // Basic statistics
        results.mean_execution_time_ms = std::accumulate(
            sorted_timings.begin(), sorted_timings.end(), 0.0) / sorted_timings.size();
        
        size_t n = sorted_timings.size();
        results.median_execution_time_ms = sorted_timings[n / 2];
        results.worst_case_observed_ms = sorted_timings.back();
        results.best_case_observed_ms = sorted_timings.front();
        
        // Standard deviation
        double sum_sq = 0.0;
        for (double t : sorted_timings) {
            double diff = t - results.mean_execution_time_ms;
            sum_sq += diff * diff;
        }
        results.variance_ms2 = sum_sq / (n - 1);
        results.std_deviation_ms = std::sqrt(results.variance_ms2);
        
        // Percentiles
        results.percentile_99_ms = sorted_timings[static_cast<size_t>(n * 0.99)];
        results.percentile_999_ms = sorted_timings[static_cast<size_t>(n * 0.999)];
        results.percentile_9999_ms = sorted_timings[static_cast<size_t>(n * 0.9999)];
        results.percentile_99999_ms = sorted_timings[static_cast<size_t>(n * 0.99999)];
        
        // Create histogram
        createHistogram(sorted_timings, results);
        
        // Create CDF
        createCDF(sorted_timings, results);
        
        // Create exceedance curve
        createExceedanceCurve(sorted_timings, results);
    }
    
    void createHistogram(const std::vector<double>& sorted_timings,
                        MonteCarloResults& results) {
        const int num_bins = 100;
        double min_val = sorted_timings.front();
        double max_val = sorted_timings.back();
        double bin_width = (max_val - min_val) / num_bins;
        
        std::vector<int> bin_counts(num_bins, 0);
        
        for (double t : sorted_timings) {
            int bin = static_cast<int>((t - min_val) / bin_width);
            bin = std::min(bin, num_bins - 1);
            bin_counts[bin]++;
        }
        
        results.timing_histogram.clear();
        for (int i = 0; i < num_bins; ++i) {
            double bin_center = min_val + (i + 0.5) * bin_width;
            double frequency = static_cast<double>(bin_counts[i]) / sorted_timings.size();
            results.timing_histogram.push_back({bin_center, frequency});
        }
    }
    
    void createCDF(const std::vector<double>& sorted_timings,
                  MonteCarloResults& results) {
        results.cdf_points.clear();
        size_t n = sorted_timings.size();
        
        // Sample CDF at regular intervals
        for (size_t i = 0; i < n; i += std::max(size_t(1), n / 1000)) {
            double probability = static_cast<double>(i) / n;
            results.cdf_points.push_back({sorted_timings[i], probability});
        }
        
        // Ensure we include the last point
        results.cdf_points.push_back({sorted_timings.back(), 1.0});
    }
    
    void createExceedanceCurve(const std::vector<double>& sorted_timings,
                              MonteCarloResults& results) {
        results.exceedance_curve.clear();
        size_t n = sorted_timings.size();
        
        // Sample exceedance curve
        for (size_t i = 0; i < n; i += std::max(size_t(1), n / 1000)) {
            double exceedance_prob = 1.0 - static_cast<double>(i) / n;
            results.exceedance_curve.push_back({sorted_timings[i], exceedance_prob});
        }
    }
    
    void performStatisticalAnalysis(const std::vector<double>& timings,
                                   MonteCarloResults& results) {
        // Calculate confidence bounds using bootstrap
        calculateConfidenceBounds(timings, results);
        
        // Perform extreme value analysis
        performExtremeValueAnalysis(timings, results);
    }
    
    void calculateConfidenceBounds(const std::vector<double>& timings,
                                  MonteCarloResults& results) {
        // Bootstrap confidence intervals
        const int num_bootstrap = 1000;
        std::vector<double> bootstrap_means;
        std::vector<double> bootstrap_maxes;
        
        std::random_device rd;
        std::mt19937 rng(rd());
        std::uniform_int_distribution<> dist(0, timings.size() - 1);
        
        for (int b = 0; b < num_bootstrap; ++b) {
            std::vector<double> bootstrap_sample;
            for (size_t i = 0; i < timings.size(); ++i) {
                bootstrap_sample.push_back(timings[dist(rng)]);
            }
            
            double mean = std::accumulate(bootstrap_sample.begin(), 
                                        bootstrap_sample.end(), 0.0) / bootstrap_sample.size();
            double max_val = *std::max_element(bootstrap_sample.begin(), 
                                             bootstrap_sample.end());
            
            bootstrap_means.push_back(mean);
            bootstrap_maxes.push_back(max_val);
        }
        
        std::sort(bootstrap_means.begin(), bootstrap_means.end());
        std::sort(bootstrap_maxes.begin(), bootstrap_maxes.end());
        
        // Add confidence bounds
        std::vector<double> confidence_levels = {0.95, 0.99, 0.999, 0.9999};
        
        for (double conf_level : confidence_levels) {
            size_t lower_idx = static_cast<size_t>((1.0 - conf_level) / 2 * num_bootstrap);
            size_t upper_idx = static_cast<size_t>((1.0 + conf_level) / 2 * num_bootstrap);
            
            MonteCarloResults::ConfidenceBound bound;
            bound.confidence_level = conf_level;
            bound.lower_bound_ms = bootstrap_maxes[lower_idx];
            bound.upper_bound_ms = bootstrap_maxes[upper_idx];
            bound.exceedance_probability = 1.0 - conf_level;
            
            results.confidence_bounds.push_back(bound);
        }
    }
    
    void performExtremeValueAnalysis(const std::vector<double>& timings,
                                    MonteCarloResults& results) {
        // Extract block maxima
        size_t block_size = std::sqrt(timings.size());
        auto block_maxima = ExtremeValueAnalysis::extractBlockMaxima(timings, block_size);
        
        // Fit extreme value distribution
        auto evd_fit = ExtremeValueAnalysis::fitExtremeValueDistribution(block_maxima);
        
        // Estimate probabilistic WCET
        results.certification.probabilistic_wcet_ms = 
            ExtremeValueAnalysis::estimateProbabilisticWCET(
                evd_fit, config_.exceedance_probability);
    }
    
    void calculateCertificationMetrics(const std::vector<double>& timings,
                                     MonteCarloResults& results) {
        // Calculate safety margin to deadline
        double deadline_ms = 20.0; // Example: 20ms for FCC requirement
        results.certification.safety_margin_percent = 
            ((deadline_ms - results.certification.probabilistic_wcet_ms) / deadline_ms) * 100;
        
        // Check DAL requirements
        // DAL A: 10^-9 probability of exceedance
        // DAL B: 10^-7 probability of exceedance
        
        double dal_a_wcet = interpolateExceedanceTime(timings, 1e-9);
        double dal_b_wcet = interpolateExceedanceTime(timings, 1e-7);
        
        results.certification.meets_dal_a_requirements = (dal_a_wcet < deadline_ms);
        results.certification.meets_dal_b_requirements = (dal_b_wcet < deadline_ms);
        
        // Create certification summary
        std::ostringstream summary;
        summary << "Probabilistic WCET Analysis Summary:\n";
        summary << "- Probabilistic WCET (" << config_.exceedance_probability << "): " 
                << results.certification.probabilistic_wcet_ms << " ms\n";
        summary << "- Safety margin to deadline: " 
                << results.certification.safety_margin_percent << "%\n";
        summary << "- DAL A compliance: " 
                << (results.certification.meets_dal_a_requirements ? "PASS" : "FAIL") << "\n";
        summary << "- DAL B compliance: " 
                << (results.certification.meets_dal_b_requirements ? "PASS" : "FAIL") << "\n";
        
        results.certification.certification_summary = summary.str();
    }
    
    double interpolateExceedanceTime(const std::vector<double>& timings,
                                   double exceedance_prob) {
        // Use extreme value theory to extrapolate beyond observed data
        size_t n = timings.size();
        double observed_exceedance = 1.0 / n;
        
        if (exceedance_prob >= observed_exceedance) {
            // Can use empirical data
            size_t idx = static_cast<size_t>(n * (1.0 - exceedance_prob));
            return timings[idx];
        } else {
            // Need to extrapolate using EVD
            auto sorted_timings = timings;
            std::sort(sorted_timings.begin(), sorted_timings.end());
            
            // Fit Gumbel distribution to top 10% of data
            size_t top_n = n / 10;
            std::vector<double> top_values(sorted_timings.end() - top_n, sorted_timings.end());
            
            // Simple Gumbel parameter estimation
            double mean = std::accumulate(top_values.begin(), top_values.end(), 0.0) / top_n;
            double variance = 0.0;
            for (double v : top_values) {
                variance += (v - mean) * (v - mean);
            }
            variance /= (top_n - 1);
            
            double beta = std::sqrt(6 * variance) / M_PI;
            double mu = mean - 0.5772 * beta;  // Euler-Mascheroni constant
            
            // Calculate exceedance time using Gumbel distribution
            double return_period = 1.0 / exceedance_prob;
            double gumbel_quantile = mu - beta * std::log(-std::log(1.0 - 1.0/return_period));
            
            return gumbel_quantile;
        }
    }
    
    void checkConvergence(const std::vector<double>& timings,
                         MonteCarloResults& results) {
        // Check convergence of mean and percentiles
        const size_t window_size = 10000;
        const double tolerance = 0.01; // 1% tolerance
        
        results.convergence.converged = false;
        results.convergence.convergence_iteration = timings.size();
        
        if (timings.size() < 2 * window_size) {
            return;
        }
        
        // Track convergence history
        for (size_t i = window_size; i < timings.size(); i += window_size) {
            double mean1 = std::accumulate(timings.begin(), timings.begin() + i, 0.0) / i;
            double mean2 = std::accumulate(timings.begin(), timings.begin() + i + window_size, 0.0) / (i + window_size);
            
            double error = std::abs(mean2 - mean1) / mean1;
            results.convergence.convergence_history.push_back({i, error});
            
            if (error < tolerance && !results.convergence.converged) {
                results.convergence.converged = true;
                results.convergence.convergence_iteration = i;
                results.convergence.convergence_error = error;
            }
        }
        
        if (!results.convergence.converged) {
            results.convergence.convergence_error = 
                results.convergence.convergence_history.back().second;
        }
    }
    
    void analyzeCriticalPaths(const std::vector<std::string>& nominal_path,
                            const std::vector<double>& timings,
                            MonteCarloResults& results) {
        // For end-to-end analysis, identify critical paths
        // This is simplified - in practice would track actual paths taken
        
        MonteCarloResults::CriticalPath path;
        path.components = nominal_path;
        path.total_time_ms = results.worst_case_observed_ms;
        path.probability = 1.0; // Simplified
        
        results.top_critical_paths.push_back(path);
    }
    
    std::vector<std::string> findExecutionPath(const std::string& start,
                                              const std::string& end) {
        // Simple BFS to find path
        std::vector<std::string> path;
        std::map<std::string, std::string> parent;
        std::queue<std::string> queue;
        std::set<std::string> visited;
        
        queue.push(start);
        visited.insert(start);
        
        while (!queue.empty()) {
            std::string current = queue.front();
            queue.pop();
            
            if (current == end) {
                // Reconstruct path
                while (current != start) {
                    path.push_back(current);
                    current = parent[current];
                }
                path.push_back(start);
                std::reverse(path.begin(), path.end());
                break;
            }
            
            // Check execution dependencies
            if (model_.execution_dependencies.count(current)) {
                for (const auto& next : model_.execution_dependencies.at(current)) {
                    if (visited.find(next) == visited.end()) {
                        visited.insert(next);
                        parent[next] = current;
                        queue.push(next);
                    }
                }
            }
        }
        
        return path;
    }
    
    void updateProgress(double increment) {
        std::lock_guard<std::mutex> lock(results_mutex_);
        double current = progress_.load();
        progress_.store(current + increment);

        if (progress_callback_) {
            progress_callback_(progress_.load());
        }
    }
    
    void calculateVarianceContributions(SensitivityResults& results) {
        // Calculate contribution of each parameter to total variance
        double total_sensitivity = 0.0;
        for (const auto& [param, sens] : results.parameter_sensitivities) {
            total_sensitivity += std::abs(sens);
        }
        
        if (total_sensitivity > 0) {
            for (const auto& [param, sens] : results.parameter_sensitivities) {
                results.variance_contributions[param] = std::abs(sens) / total_sensitivity;
            }
        }
    }
    
    void findCorrelatedParameters(SensitivityResults& results) {
        // Identify parameters with high correlation
        // This is simplified - would use actual correlation analysis
        
        for (const auto& [param1, sens1] : results.parameter_sensitivities) {
            for (const auto& [param2, sens2] : results.parameter_sensitivities) {
                if (param1 < param2 && std::abs(sens1 - sens2) < 0.1) {
                    results.correlated_parameters.push_back({param1, param2});
                }
            }
        }
    }
};

// MonteCarloTimingAnalysis public interface implementation
MonteCarloTimingAnalysis::MonteCarloTimingAnalysis() :
    impl_(std::make_unique<Implementation>()) {}

MonteCarloTimingAnalysis::~MonteCarloTimingAnalysis() = default;

void MonteCarloTimingAnalysis::configure(const MonteCarloConfig& config) {
    impl_->configure(config);
}

void MonteCarloTimingAnalysis::setSystemModel(const MonteCarloSystemModel& model) {
    impl_->setSystemModel(model);
}

MonteCarloResults MonteCarloTimingAnalysis::analyze(const std::string& function_name) {
    return impl_->analyze(function_name);
}

MonteCarloResults MonteCarloTimingAnalysis::analyzeEndToEnd(
    const std::string& start_component,
    const std::string& end_component) {
    return impl_->analyzeEndToEnd(start_component, end_component);
}

MonteCarloTimingAnalysis::SensitivityResults 
MonteCarloTimingAnalysis::performSensitivityAnalysis(const std::string& function_name) {
    return impl_->performSensitivityAnalysis(function_name);
}

void MonteCarloTimingAnalysis::generateDO178CReport(
    const MonteCarloResults& results,
    const std::string& output_path) {
    impl_->generateDO178CReport(results, output_path);
}

// ExtremeValueAnalysis implementation
ExtremeValueAnalysis::EVDFitResult 
ExtremeValueAnalysis::fitExtremeValueDistribution(
    const std::vector<double>& max_timing_samples) {
    
    EVDFitResult result;
    result.distribution_type = EVDType::GUMBEL;
    
    // Method of moments for Gumbel distribution
    double mean = std::accumulate(max_timing_samples.begin(), 
                                max_timing_samples.end(), 0.0) / max_timing_samples.size();
    
    double variance = 0.0;
    for (double x : max_timing_samples) {
        variance += (x - mean) * (x - mean);
    }
    variance /= (max_timing_samples.size() - 1);
    
    double beta = std::sqrt(6 * variance) / M_PI;
    double mu = mean - 0.5772 * beta;
    
    result.parameters = {mu, beta};
    
    // Calculate return levels
    result.return_level_100_year = mu - beta * std::log(-std::log(1.0 - 1.0/100));
    result.return_level_1000_year = mu - beta * std::log(-std::log(1.0 - 1.0/1000));
    
    // Simple goodness of fit (would use KS test in practice)
    result.goodness_of_fit = 0.95;
    
    return result;
}

double ExtremeValueAnalysis::estimateProbabilisticWCET(
    const EVDFitResult& evd_fit,
    double exceedance_probability) {
    
    if (evd_fit.distribution_type == EVDType::GUMBEL) {
        double mu = evd_fit.parameters[0];
        double beta = evd_fit.parameters[1];
        
        double return_period = 1.0 / exceedance_probability;
        return mu - beta * std::log(-std::log(1.0 - 1.0/return_period));
    }
    
    return 0.0;
}

std::vector<double> ExtremeValueAnalysis::extractBlockMaxima(
    const std::vector<double>& timing_samples,
    size_t block_size) {
    
    std::vector<double> block_maxima;
    
    for (size_t i = 0; i < timing_samples.size(); i += block_size) {
        size_t end = std::min(i + block_size, timing_samples.size());
        auto max_it = std::max_element(timing_samples.begin() + i, 
                                      timing_samples.begin() + end);
        block_maxima.push_back(*max_it);
    }
    
    return block_maxima;
}

// AutopilotMonteCarloAnalysis implementation
MonteCarloSystemModel AutopilotMonteCarloAnalysis::createFCCTimingModel() {
    MonteCarloSystemModel model;
    
    // FCC main loop timing
    TimingParameter fcc_loop;
    fcc_loop.name = "FCC_MAIN_LOOP";
    fcc_loop.distribution = DistributionType::LOGNORMAL;
    fcc_loop.parameters = {2.7, 0.2}; // log-mean=2.7 (15ms), log-std=0.2
    fcc_loop.min_value = 10.0;
    fcc_loop.max_value = 20.0;
    fcc_loop.units = "ms";
    model.component_timings[fcc_loop.name] = fcc_loop;
    
    // Sensor reading
    TimingParameter sensor_read;
    sensor_read.name = "SENSOR_READ";
    sensor_read.distribution = DistributionType::UNIFORM;
    sensor_read.parameters = {0.5, 1.5};
    sensor_read.min_value = 0.5;
    sensor_read.max_value = 2.0;
    sensor_read.units = "ms";
    model.component_timings[sensor_read.name] = sensor_read;
    
    // Control law computation
    TimingParameter control_law;
    control_law.name = "CONTROL_LAW_COMPUTE";
    control_law.distribution = DistributionType::NORMAL;
    control_law.parameters = {5.0, 0.5};
    control_law.min_value = 3.0;
    control_law.max_value = 8.0;
    control_law.units = "ms";
    model.component_timings[control_law.name] = control_law;
    
    // Actuator command
    TimingParameter actuator_cmd;
    actuator_cmd.name = "ACTUATOR_COMMAND";
    actuator_cmd.distribution = DistributionType::EXPONENTIAL;
    actuator_cmd.parameters = {0.5};
    actuator_cmd.min_value = 0.1;
    actuator_cmd.max_value = 3.0;
    actuator_cmd.units = "ms";
    model.component_timings[actuator_cmd.name] = actuator_cmd;
    
    // Define execution dependencies
    model.execution_dependencies["FCC_MAIN_LOOP"] = {"SENSOR_READ"};
    model.execution_dependencies["SENSOR_READ"] = {"CONTROL_LAW_COMPUTE"};
    model.execution_dependencies["CONTROL_LAW_COMPUTE"] = {"ACTUATOR_COMMAND"};
    
    // Add shared resources
    MonteCarloSystemModel::ResourceModel bus_resource;
    bus_resource.resource_name = "ARINC429_BUS";
    bus_resource.num_instances = 1;
    bus_resource.access_time_distribution = DistributionType::UNIFORM;
    bus_resource.access_time_params = {0.1, 0.3};
    bus_resource.contention_probability = 0.2;
    model.shared_resources.push_back(bus_resource);
    
    // Add interrupt model
    MonteCarloSystemModel::InterruptModel timer_interrupt;
    timer_interrupt.interrupt_name = "TIMER_ISR";
    timer_interrupt.arrival_distribution = DistributionType::EXPONENTIAL;
    timer_interrupt.arrival_params = {100.0}; // 100Hz
    timer_interrupt.service_time.name = "TIMER_SERVICE";
    timer_interrupt.service_time.distribution = DistributionType::UNIFORM;
    timer_interrupt.service_time.parameters = {0.01, 0.05};
    timer_interrupt.priority = 1;
    model.interrupts.push_back(timer_interrupt);
    
    return model;
}

bool AutopilotMonteCarloAnalysis::runCertificationAnalysis(
    const std::string& component,
    DesignAssuranceLevel dal,
    const std::string& report_dir) {
    
    MonteCarloConfig config;
    config.num_simulations = 10000000; // 10 million for certification
    
    if (dal == DesignAssuranceLevel::DAL_A) {
        config.confidence_level = 0.9999;
        config.exceedance_probability = 1e-9;
    } else if (dal == DesignAssuranceLevel::DAL_B) {
        config.confidence_level = 0.999;
        config.exceedance_probability = 1e-7;
    }
    
    MonteCarloTimingAnalysis analyzer;
    analyzer.configure(config);
    
    // Create appropriate model
    MonteCarloSystemModel model;
    if (component == "FCC") {
        model = createFCCTimingModel();
    } else if (component == "SENSOR_FUSION") {
        model = createSensorFusionModel();
    } else if (component == "ENVELOPE_PROTECTION") {
        model = createEnvelopeProtectionModel();
    } else {
        model = createFullAutopilotModel();
    }
    
    analyzer.setSystemModel(model);
    
    // Run analysis
    auto results = analyzer.analyze(component);
    
    // Generate reports
    analyzer.generateDO178CReport(results, report_dir + "/monte_carlo_report.txt");
    analyzer.generateStatisticalEvidence(results, report_dir + "/statistical_evidence.txt");
    analyzer.generateTimingDistributionPlot(results, report_dir + "/timing_distribution.png");
    
    return results.certification.meets_dal_a_requirements || 
           results.certification.meets_dal_b_requirements;
}

} // namespace analysis
} // namespace ap