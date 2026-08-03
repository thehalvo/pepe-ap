#include "quantitative_safety_analysis.h"
#include "logger.h"
#include <algorithm>
#include <cmath>
#include <numeric>
#include <queue>
#include <set>
#include <sstream>
#include <fstream>
#include <iomanip>
#include <thread>
#include <future>
#include <Eigen/Dense>
#include <json/json.h>

namespace ap {
namespace safety {

// ===========================================================================
// MarkovChainAnalyzer Implementation
// ===========================================================================

class MarkovChainAnalyzer::Implementation {
public:
    Implementation() = default;

    // State and transition storage
    std::map<std::string, MarkovState> states_;
    std::vector<MarkovTransition> transitions_;
    std::string initial_state_;
    std::map<std::string, double> initial_distribution_;

    // Component models
    std::map<std::string, ComponentFailureModel> components_;

    // Configuration
    double mission_duration_hours_ = 10.0;
    double time_step_hours_ = 0.01;
    double convergence_tolerance_ = 1e-12;
    uint64_t max_iterations_ = 100000;
    bool common_cause_enabled_ = true;

    // Progress monitoring
    std::function<void(double)> progress_callback_;
    std::atomic<double> progress_{0.0};
    std::atomic<bool> cancelled_{false};

    // Build transition rate matrix Q
    Eigen::MatrixXd buildTransitionMatrix() const {
        size_t n = states_.size();
        Eigen::MatrixXd Q = Eigen::MatrixXd::Zero(n, n);

        // Create state index mapping
        std::map<std::string, size_t> state_index;
        size_t idx = 0;
        for (const auto& [state_id, state] : states_) {
            state_index[state_id] = idx++;
        }

        // Fill transition rates
        for (const auto& trans : transitions_) {
            size_t from_idx = state_index.at(trans.from_state);
            size_t to_idx = state_index.at(trans.to_state);
            Q(from_idx, to_idx) = trans.transition_rate;
        }

        // Set diagonal elements (negative sum of row)
        for (size_t i = 0; i < n; ++i) {
            double row_sum = 0.0;
            for (size_t j = 0; j < n; ++j) {
                if (i != j) {
                    row_sum += Q(i, j);
                }
            }
            Q(i, i) = -row_sum;
        }

        return Q;
    }

    // Solve steady state: pi * Q = 0, sum(pi) = 1
    std::map<std::string, double> solveSteadyState() const {
        size_t n = states_.size();
        if (n == 0) return {};

        Eigen::MatrixXd Q = buildTransitionMatrix();

        // Replace last column with ones for normalization constraint
        Eigen::MatrixXd A = Q.transpose();
        for (size_t i = 0; i < n; ++i) {
            A(n - 1, i) = 1.0;
        }

        // RHS: zeros except last = 1
        Eigen::VectorXd b = Eigen::VectorXd::Zero(n);
        b(n - 1) = 1.0;

        // Solve using LU decomposition
        Eigen::VectorXd pi = A.fullPivLu().solve(b);

        // Map results back to state names
        std::map<std::string, double> result;
        size_t idx = 0;
        for (const auto& [state_id, state] : states_) {
            result[state_id] = std::max(0.0, pi(idx++));
        }

        return result;
    }

    // Compute transient probabilities using matrix exponential
    std::map<std::string, std::vector<std::pair<double, double>>>
    solveTransient(double max_time) {
        size_t n = states_.size();
        if (n == 0) return {};

        Eigen::MatrixXd Q = buildTransitionMatrix();

        // Initial probability vector
        Eigen::VectorXd p0 = Eigen::VectorXd::Zero(n);
        size_t idx = 0;
        std::map<std::string, size_t> state_index;
        for (const auto& [state_id, state] : states_) {
            state_index[state_id] = idx;
            if (initial_distribution_.count(state_id)) {
                p0(idx) = initial_distribution_.at(state_id);
            } else if (state_id == initial_state_) {
                p0(idx) = 1.0;
            }
            idx++;
        }

        // Normalize if needed
        double sum = p0.sum();
        if (sum > 0) p0 /= sum;
        else p0(0) = 1.0;

        // Result storage
        std::map<std::string, std::vector<std::pair<double, double>>> result;
        for (const auto& [state_id, state] : states_) {
            result[state_id] = {};
        }

        // Time stepping using uniformization method
        double lambda = 0.0;
        for (size_t i = 0; i < n; ++i) {
            lambda = std::max(lambda, -Q(i, i));
        }
        lambda *= 1.01; // Slightly larger for numerical stability

        Eigen::MatrixXd P = Eigen::MatrixXd::Identity(n, n) + Q / lambda;

        size_t num_steps = static_cast<size_t>(max_time / time_step_hours_) + 1;
        Eigen::VectorXd p = p0;

        for (size_t step = 0; step <= num_steps; ++step) {
            if (cancelled_) break;

            double t = step * time_step_hours_;

            // Store current probabilities
            idx = 0;
            for (const auto& [state_id, state] : states_) {
                result[state_id].push_back({t, p(idx++)});
            }

            // Advance using Poisson weighted sum (truncated)
            double dt = time_step_hours_;
            int max_terms = static_cast<int>(lambda * dt) + 30;
            double exp_ldt = std::exp(-lambda * dt);

            Eigen::VectorXd p_new = Eigen::VectorXd::Zero(n);
            Eigen::VectorXd p_power = p;
            double poisson_term = exp_ldt;

            for (int k = 0; k <= max_terms; ++k) {
                p_new += poisson_term * p_power;
                p_power = P * p_power;
                poisson_term *= (lambda * dt) / (k + 1);
                if (poisson_term < 1e-15) break;
            }

            p = p_new;

            progress_ = static_cast<double>(step) / num_steps;
            if (progress_callback_) progress_callback_(progress_);
        }

        return result;
    }

    // Compute MTTF by integrating reliability function
    double computeMTTFInternal() const {
        // For absorbing Markov chain, MTTF = (I - Q_t)^{-1} * 1
        // where Q_t is the transient sub-matrix

        size_t n = states_.size();
        std::vector<std::string> transient_states;
        std::vector<std::string> absorbing_states;
        std::map<std::string, size_t> trans_index;

        size_t idx = 0;
        for (const auto& [state_id, state] : states_) {
            if (state.is_absorbing) {
                absorbing_states.push_back(state_id);
            } else {
                trans_index[state_id] = idx++;
                transient_states.push_back(state_id);
            }
        }

        if (transient_states.empty()) return 0.0;

        size_t n_t = transient_states.size();
        Eigen::MatrixXd Q_t = Eigen::MatrixXd::Zero(n_t, n_t);

        for (const auto& trans : transitions_) {
            if (trans_index.count(trans.from_state) &&
                trans_index.count(trans.to_state)) {
                Q_t(trans_index[trans.from_state], trans_index[trans.to_state]) =
                    trans.transition_rate;
            }
        }

        // Set diagonal
        for (size_t i = 0; i < n_t; ++i) {
            double row_sum = 0.0;
            for (const auto& trans : transitions_) {
                if (trans_index.count(trans.from_state) &&
                    trans_index[trans.from_state] == i) {
                    row_sum += trans.transition_rate;
                }
            }
            Q_t(i, i) = -row_sum;
        }

        // MTTF = -Q_t^{-1} * 1
        Eigen::MatrixXd neg_Q_t_inv = (-Q_t).inverse();
        Eigen::VectorXd ones = Eigen::VectorXd::Ones(n_t);
        Eigen::VectorXd mttf_vec = neg_Q_t_inv * ones;

        // Return MTTF from initial state
        if (trans_index.count(initial_state_)) {
            return mttf_vec(trans_index[initial_state_]);
        }

        // Average over initial distribution
        double mttf = 0.0;
        for (const auto& [state_id, prob] : initial_distribution_) {
            if (trans_index.count(state_id)) {
                mttf += prob * mttf_vec(trans_index[state_id]);
            }
        }
        return mttf > 0 ? mttf : mttf_vec.mean();
    }
};

MarkovChainAnalyzer::MarkovChainAnalyzer()
    : impl_(std::make_unique<Implementation>()) {
    AP_LOG_DEBUG(Subsystem::GENERAL,"MarkovChainAnalyzer created");
}

MarkovChainAnalyzer::~MarkovChainAnalyzer() = default;

void MarkovChainAnalyzer::addState(const MarkovState& state) {
    impl_->states_[state.state_id] = state;
}

void MarkovChainAnalyzer::addTransition(const MarkovTransition& transition) {
    impl_->transitions_.push_back(transition);
}

void MarkovChainAnalyzer::setInitialState(const std::string& state_id) {
    impl_->initial_state_ = state_id;
    impl_->initial_distribution_.clear();
    impl_->initial_distribution_[state_id] = 1.0;
}

void MarkovChainAnalyzer::setInitialDistribution(
    const std::map<std::string, double>& distribution) {
    impl_->initial_distribution_ = distribution;
}

void MarkovChainAnalyzer::addComponent(const ComponentFailureModel& component) {
    impl_->components_[component.component_id] = component;
}

void MarkovChainAnalyzer::buildStateSpaceFromComponents(
    const std::vector<std::string>& component_ids) {

    impl_->states_.clear();
    impl_->transitions_.clear();

    size_t n_components = component_ids.size();
    size_t n_states = 1 << n_components; // 2^n states

    // Generate all possible states
    for (size_t state_bits = 0; state_bits < n_states; ++state_bits) {
        MarkovState state;
        std::stringstream ss;
        ss << "S" << state_bits;
        state.state_id = ss.str();

        bool all_working = true;
        bool any_working = false;

        for (size_t i = 0; i < n_components; ++i) {
            bool working = (state_bits & (1 << i)) == 0;
            state.component_status[component_ids[i]] = working;
            if (!working) all_working = false;
            if (working) any_working = true;
        }

        state.is_operational = any_working;
        state.is_failed = !any_working;
        state.is_degraded = any_working && !all_working;
        state.is_absorbing = state.is_failed;

        if (state.is_failed) {
            state.safety_effect = FailureConditionCategory::CATASTROPHIC;
        } else if (state.is_degraded) {
            state.safety_effect = FailureConditionCategory::MAJOR;
        } else {
            state.safety_effect = FailureConditionCategory::NO_SAFETY_EFFECT;
        }

        ss.str("");
        ss << "State with ";
        bool first = true;
        for (size_t i = 0; i < n_components; ++i) {
            if (!first) ss << ", ";
            first = false;
            ss << component_ids[i] << "="
               << (state.component_status[component_ids[i]] ? "OK" : "FAILED");
        }
        state.description = ss.str();

        impl_->states_[state.state_id] = state;

        if (all_working) {
            impl_->initial_state_ = state.state_id;
        }
    }

    // Generate transitions (single component failures/repairs)
    for (size_t from_bits = 0; from_bits < n_states; ++from_bits) {
        for (size_t comp_idx = 0; comp_idx < n_components; ++comp_idx) {
            bool comp_working = (from_bits & (1 << comp_idx)) == 0;
            const auto& component = impl_->components_[component_ids[comp_idx]];

            if (comp_working) {
                // Failure transition
                size_t to_bits = from_bits | (1 << comp_idx);
                MarkovTransition trans;
                trans.from_state = "S" + std::to_string(from_bits);
                trans.to_state = "S" + std::to_string(to_bits);
                trans.transition_rate = component.failure_rate_per_hour;
                trans.transition_type = "failure";
                trans.associated_component = component_ids[comp_idx];
                impl_->transitions_.push_back(trans);
            } else if (component.is_repairable) {
                // Repair transition
                size_t to_bits = from_bits & ~(1 << comp_idx);
                MarkovTransition trans;
                trans.from_state = "S" + std::to_string(from_bits);
                trans.to_state = "S" + std::to_string(to_bits);
                trans.transition_rate = component.repair_rate_per_hour;
                trans.transition_type = "repair";
                trans.associated_component = component_ids[comp_idx];
                impl_->transitions_.push_back(trans);
            }
        }
    }

    AP_LOG_INFO(Subsystem::GENERAL,"Built Markov model with " + std::to_string(impl_->states_.size()) +
                 " states and " + std::to_string(impl_->transitions_.size()) + " transitions");
}

void MarkovChainAnalyzer::setMissionDuration(double hours) {
    impl_->mission_duration_hours_ = hours;
}

void MarkovChainAnalyzer::setTimeStep(double hours) {
    impl_->time_step_hours_ = hours;
}

void MarkovChainAnalyzer::setConvergenceTolerance(double tolerance) {
    impl_->convergence_tolerance_ = tolerance;
}

void MarkovChainAnalyzer::setMaxIterations(uint64_t max_iter) {
    impl_->max_iterations_ = max_iter;
}

void MarkovChainAnalyzer::enableCommonCauseFailures(bool enable) {
    impl_->common_cause_enabled_ = enable;
}

MarkovAnalysisResults MarkovChainAnalyzer::analyzeReliability() {
    MarkovAnalysisResults results;
    auto start_time = std::chrono::steady_clock::now();

    // Compute transient probabilities
    auto transient = impl_->solveTransient(impl_->mission_duration_hours_);
    results.transient_probabilities = transient;

    // Extract reliability (probability of being in operational states)
    double unreliability = 0.0;
    for (const auto& [state_id, state] : impl_->states_) {
        if (state.is_failed) {
            const auto& probs = transient[state_id];
            if (!probs.empty()) {
                unreliability += probs.back().second;
            }
        }
    }

    results.system_unreliability = unreliability;
    results.system_reliability = 1.0 - unreliability;
    results.mean_time_to_failure_hours = impl_->computeMTTFInternal();

    // Build reliability vs time curve
    for (const auto& [state_id, state] : impl_->states_) {
        if (state.is_failed) continue;
        const auto& probs = transient[state_id];
        for (size_t i = 0; i < probs.size(); ++i) {
            if (i >= results.reliability_vs_time.size()) {
                results.reliability_vs_time.push_back({probs[i].first, 0.0});
            }
            results.reliability_vs_time[i].second += probs[i].second;
        }
    }

    // Probability by severity
    results.catastrophic_failure_probability = 0.0;
    results.hazardous_failure_probability = 0.0;
    results.major_failure_probability = 0.0;
    results.minor_failure_probability = 0.0;

    for (const auto& [state_id, state] : impl_->states_) {
        const auto& probs = transient[state_id];
        if (probs.empty()) continue;
        double prob = probs.back().second;

        switch (state.safety_effect) {
            case FailureConditionCategory::CATASTROPHIC:
                results.catastrophic_failure_probability += prob;
                break;
            case FailureConditionCategory::HAZARDOUS:
                results.hazardous_failure_probability += prob;
                break;
            case FailureConditionCategory::MAJOR:
                results.major_failure_probability += prob;
                break;
            case FailureConditionCategory::MINOR:
                results.minor_failure_probability += prob;
                break;
            default:
                break;
        }
    }

    results.mission_success_probability = results.system_reliability;
    results.converged = true;
    results.iterations_performed = 0;

    auto end_time = std::chrono::steady_clock::now();
    results.computation_time_seconds =
        std::chrono::duration<double>(end_time - start_time).count();

    return results;
}

MarkovAnalysisResults MarkovChainAnalyzer::analyzeAvailability() {
    MarkovAnalysisResults results;
    auto start_time = std::chrono::steady_clock::now();

    // Compute steady state probabilities
    auto steady_state = impl_->solveSteadyState();
    results.steady_state_probabilities = steady_state;

    // Availability is sum of probabilities in operational states
    double availability = 0.0;
    for (const auto& [state_id, state] : impl_->states_) {
        if (state.is_operational) {
            availability += steady_state[state_id];
        }
    }

    results.availability = availability;
    results.unavailability = 1.0 - availability;

    // For repairable systems, MTBF calculation
    double total_failure_rate = 0.0;
    for (const auto& trans : impl_->transitions_) {
        if (trans.transition_type == "failure") {
            total_failure_rate += trans.transition_rate *
                steady_state[trans.from_state];
        }
    }
    if (total_failure_rate > 0) {
        results.mean_time_between_failures_hours = 1.0 / total_failure_rate;
    }

    results.converged = true;

    auto end_time = std::chrono::steady_clock::now();
    results.computation_time_seconds =
        std::chrono::duration<double>(end_time - start_time).count();

    return results;
}

MarkovAnalysisResults MarkovChainAnalyzer::analyzeTransientBehavior(double time_horizon) {
    impl_->mission_duration_hours_ = time_horizon;
    return analyzeReliability();
}

std::map<std::string, double> MarkovChainAnalyzer::computeSteadyStateProbabilities() {
    return impl_->solveSteadyState();
}

double MarkovChainAnalyzer::computeSteadyStateAvailability() {
    auto results = analyzeAvailability();
    return results.availability;
}

std::vector<std::pair<double, double>> MarkovChainAnalyzer::computeReliabilityFunction(
    double max_time) {
    impl_->mission_duration_hours_ = max_time;
    auto results = analyzeReliability();
    return results.reliability_vs_time;
}

double MarkovChainAnalyzer::computeMTTF() {
    return impl_->computeMTTFInternal();
}

double MarkovChainAnalyzer::computeMTBF() {
    auto results = analyzeAvailability();
    return results.mean_time_between_failures_hours;
}

std::map<std::string, double> MarkovChainAnalyzer::computeBirnbaumImportance() {
    std::map<std::string, double> importance;

    double base_unreliability = analyzeReliability().system_unreliability;

    for (const auto& [comp_id, component] : impl_->components_) {
        // Temporarily set component failure rate to 0 (perfect)
        double original_rate = component.failure_rate_per_hour;
        impl_->components_[comp_id].failure_rate_per_hour = 0.0;

        // Rebuild and reanalyze
        std::vector<std::string> comp_ids;
        for (const auto& [id, comp] : impl_->components_) {
            comp_ids.push_back(id);
        }
        buildStateSpaceFromComponents(comp_ids);
        double perfect_unreliability = analyzeReliability().system_unreliability;

        // Restore and calculate importance
        impl_->components_[comp_id].failure_rate_per_hour = original_rate;
        importance[comp_id] = base_unreliability - perfect_unreliability;
    }

    // Rebuild original model
    std::vector<std::string> comp_ids;
    for (const auto& [id, comp] : impl_->components_) {
        comp_ids.push_back(id);
    }
    buildStateSpaceFromComponents(comp_ids);

    return importance;
}

bool MarkovChainAnalyzer::validateModel() const {
    return getModelValidationIssues().empty();
}

std::vector<std::string> MarkovChainAnalyzer::getModelValidationIssues() const {
    std::vector<std::string> issues;

    if (impl_->states_.empty()) {
        issues.push_back("No states defined in the Markov model");
    }

    if (impl_->transitions_.empty()) {
        issues.push_back("No transitions defined in the Markov model");
    }

    if (impl_->initial_state_.empty() && impl_->initial_distribution_.empty()) {
        issues.push_back("No initial state or distribution specified");
    }

    // Check all transitions reference valid states
    for (const auto& trans : impl_->transitions_) {
        if (!impl_->states_.count(trans.from_state)) {
            issues.push_back("Transition references unknown from_state: " +
                           trans.from_state);
        }
        if (!impl_->states_.count(trans.to_state)) {
            issues.push_back("Transition references unknown to_state: " +
                           trans.to_state);
        }
        if (trans.transition_rate < 0) {
            issues.push_back("Negative transition rate for: " +
                           trans.from_state + " -> " + trans.to_state);
        }
    }

    // Check initial distribution sums to 1
    if (!impl_->initial_distribution_.empty()) {
        double sum = 0.0;
        for (const auto& [state_id, prob] : impl_->initial_distribution_) {
            sum += prob;
            if (!impl_->states_.count(state_id)) {
                issues.push_back("Initial distribution references unknown state: " +
                               state_id);
            }
        }
        if (std::abs(sum - 1.0) > 1e-6) {
            issues.push_back("Initial distribution does not sum to 1.0: " +
                           std::to_string(sum));
        }
    }

    return issues;
}

std::string MarkovChainAnalyzer::generateARP4761Report() const {
    std::stringstream ss;
    ss << "ARP4761 MARKOV CHAIN RELIABILITY ANALYSIS REPORT\n";
    ss << "================================================\n\n";

    ss << "1. MODEL SUMMARY\n";
    ss << "----------------\n";
    ss << "Number of states: " << impl_->states_.size() << "\n";
    ss << "Number of transitions: " << impl_->transitions_.size() << "\n";
    ss << "Number of components: " << impl_->components_.size() << "\n\n";

    ss << "2. STATE DEFINITIONS\n";
    ss << "--------------------\n";
    for (const auto& [state_id, state] : impl_->states_) {
        ss << "State " << state_id << ": " << state.description << "\n";
        ss << "  Operational: " << (state.is_operational ? "Yes" : "No") << "\n";
        ss << "  Safety Effect: ";
        switch (state.safety_effect) {
            case FailureConditionCategory::CATASTROPHIC: ss << "Catastrophic"; break;
            case FailureConditionCategory::HAZARDOUS: ss << "Hazardous"; break;
            case FailureConditionCategory::MAJOR: ss << "Major"; break;
            case FailureConditionCategory::MINOR: ss << "Minor"; break;
            default: ss << "No Safety Effect"; break;
        }
        ss << "\n\n";
    }

    ss << "3. TRANSITION RATES\n";
    ss << "-------------------\n";
    for (const auto& trans : impl_->transitions_) {
        ss << trans.from_state << " -> " << trans.to_state;
        ss << ": " << std::scientific << trans.transition_rate << " per hour";
        ss << " (" << trans.transition_type << ")\n";
    }

    return ss.str();
}

void MarkovChainAnalyzer::setProgressCallback(std::function<void(double)> callback) {
    impl_->progress_callback_ = callback;
}

double MarkovChainAnalyzer::getProgress() const {
    return impl_->progress_;
}

void MarkovChainAnalyzer::cancelAnalysis() {
    impl_->cancelled_ = true;
}

// ===========================================================================
// MonteCarloFailureSimulator Implementation
// ===========================================================================

class MonteCarloFailureSimulator::Implementation {
public:
    MonteCarloFailureConfig config_;
    std::map<std::string, ComponentFailureModel> components_;
    std::map<std::string, std::vector<std::string>> dependencies_;
    std::function<bool(const std::map<std::string, bool>&)> failure_criteria_;

    // Common cause groups
    struct CommonCauseGroup {
        std::string group_id;
        std::vector<std::string> component_ids;
        double beta_factor;
    };
    std::vector<CommonCauseGroup> common_cause_groups_;

    // System structure
    enum class SystemType { SERIES, PARALLEL, K_OUT_OF_N, COMPLEX };
    SystemType system_type_ = SystemType::SERIES;
    std::vector<std::string> system_components_;
    size_t k_value_ = 1;
    std::string reliability_expression_;

    // Random number generation
    std::mt19937_64 rng_;
    std::mutex rng_mutex_;

    // Progress monitoring
    std::function<void(double)> progress_callback_;
    std::atomic<double> progress_{0.0};
    std::atomic<bool> cancelled_{false};

    // Generate failure time for a component
    double generateFailureTime(const ComponentFailureModel& comp) {
        std::lock_guard<std::mutex> lock(rng_mutex_);

        switch (comp.failure_distribution) {
            case FailureDistribution::EXPONENTIAL: {
                std::exponential_distribution<double> dist(comp.failure_rate_per_hour);
                return dist(rng_);
            }
            case FailureDistribution::WEIBULL: {
                std::weibull_distribution<double> dist(comp.weibull_shape,
                                                       comp.weibull_scale);
                return dist(rng_);
            }
            case FailureDistribution::LOGNORMAL: {
                double mu = comp.distribution_params.size() > 0 ?
                           comp.distribution_params[0] : 0.0;
                double sigma = comp.distribution_params.size() > 1 ?
                              comp.distribution_params[1] : 1.0;
                std::lognormal_distribution<double> dist(mu, sigma);
                return dist(rng_);
            }
            case FailureDistribution::NORMAL: {
                double mean = comp.distribution_params.size() > 0 ?
                             comp.distribution_params[0] : comp.mean_time_to_repair_hours;
                double stddev = comp.distribution_params.size() > 1 ?
                               comp.distribution_params[1] : mean * 0.1;
                std::normal_distribution<double> dist(mean, stddev);
                return std::max(0.0, dist(rng_));
            }
            default: {
                std::exponential_distribution<double> dist(comp.failure_rate_per_hour);
                return dist(rng_);
            }
        }
    }

    // Check if system has failed given component states
    bool systemFailed(const std::map<std::string, bool>& component_states) {
        if (failure_criteria_) {
            return failure_criteria_(component_states);
        }

        switch (system_type_) {
            case SystemType::SERIES: {
                for (const auto& comp_id : system_components_) {
                    if (!component_states.at(comp_id)) {
                        return true; // Any failure causes system failure
                    }
                }
                return false;
            }
            case SystemType::PARALLEL: {
                for (const auto& comp_id : system_components_) {
                    if (component_states.at(comp_id)) {
                        return false; // Any working component means system works
                    }
                }
                return true;
            }
            case SystemType::K_OUT_OF_N: {
                size_t working_count = 0;
                for (const auto& comp_id : system_components_) {
                    if (component_states.at(comp_id)) {
                        working_count++;
                    }
                }
                return working_count < k_value_;
            }
            default:
                return false;
        }
    }

    struct SingleTrialResult {
        bool failed = false;
        double failure_time = std::numeric_limits<double>::max();
        std::string failure_component_id;
    };

    // Run single simulation trial
    SingleTrialResult runSingleTrial(double mission_duration) {
        std::map<std::string, bool> component_states;
        std::map<std::string, double> failure_times;

        // Initialize all components as working
        for (const auto& [comp_id, comp] : components_) {
            component_states[comp_id] = true;
            failure_times[comp_id] = generateFailureTime(comp);
        }

        // Apply common cause failures
        if (config_.model_common_cause_failures) {
            std::uniform_real_distribution<double> uniform(0.0, 1.0);
            std::lock_guard<std::mutex> lock(rng_mutex_);

            for (const auto& ccg : common_cause_groups_) {
                if (uniform(rng_) < ccg.beta_factor) {
                    // Common cause failure occurs
                    double cc_time = std::numeric_limits<double>::max();
                    for (const auto& comp_id : ccg.component_ids) {
                        cc_time = std::min(cc_time, failure_times[comp_id]);
                    }
                    for (const auto& comp_id : ccg.component_ids) {
                        failure_times[comp_id] = cc_time;
                    }
                }
            }
        }

        // Find first system failure time
        SingleTrialResult result;

        // Process events in time order
        std::vector<std::pair<double, std::string>> events;
        for (const auto& [comp_id, time] : failure_times) {
            events.push_back({time, comp_id});
        }
        std::sort(events.begin(), events.end());

        for (const auto& [time, comp_id] : events) {
            if (time > mission_duration) break;

            component_states[comp_id] = false;

            if (systemFailed(component_states)) {
                result.failed = true;
                result.failure_time = time;
                result.failure_component_id = comp_id;
                break;
            }
        }

        return result;
    }
};

MonteCarloFailureSimulator::MonteCarloFailureSimulator()
    : impl_(std::make_unique<Implementation>()) {
    AP_LOG_DEBUG(Subsystem::GENERAL,"MonteCarloFailureSimulator created");
}

MonteCarloFailureSimulator::~MonteCarloFailureSimulator() = default;

void MonteCarloFailureSimulator::configure(const MonteCarloFailureConfig& config) {
    impl_->config_ = config;
    if (config.seed != 0) {
        impl_->rng_.seed(config.seed);
    } else {
        std::random_device rd;
        impl_->rng_.seed(rd());
    }
}

void MonteCarloFailureSimulator::addComponent(const ComponentFailureModel& component) {
    impl_->components_[component.component_id] = component;
    impl_->system_components_.push_back(component.component_id);
}

void MonteCarloFailureSimulator::addComponentDependency(
    const std::string& component_id,
    const std::vector<std::string>& depends_on) {
    impl_->dependencies_[component_id] = depends_on;
}

void MonteCarloFailureSimulator::setSystemFailureCriteria(
    std::function<bool(const std::map<std::string, bool>&)> criteria) {
    impl_->failure_criteria_ = criteria;
    impl_->system_type_ = Implementation::SystemType::COMPLEX;
}

void MonteCarloFailureSimulator::addCommonCauseGroup(
    const std::string& group_id,
    const std::vector<std::string>& component_ids,
    double beta_factor) {
    Implementation::CommonCauseGroup ccg;
    ccg.group_id = group_id;
    ccg.component_ids = component_ids;
    ccg.beta_factor = beta_factor;
    impl_->common_cause_groups_.push_back(ccg);
}

void MonteCarloFailureSimulator::defineSeriesSystem(
    const std::vector<std::string>& component_ids) {
    impl_->system_type_ = Implementation::SystemType::SERIES;
    impl_->system_components_ = component_ids;
}

void MonteCarloFailureSimulator::defineParallelSystem(
    const std::vector<std::string>& component_ids) {
    impl_->system_type_ = Implementation::SystemType::PARALLEL;
    impl_->system_components_ = component_ids;
}

void MonteCarloFailureSimulator::defineKOutOfNSystem(
    size_t k, const std::vector<std::string>& component_ids) {
    impl_->system_type_ = Implementation::SystemType::K_OUT_OF_N;
    impl_->system_components_ = component_ids;
    impl_->k_value_ = k;
}

MonteCarloFailureResults MonteCarloFailureSimulator::simulate() {
    return simulateWithMission(impl_->config_.mission_duration_hours);
}

MonteCarloFailureResults MonteCarloFailureSimulator::simulateWithMission(
    double mission_duration_hours) {

    MonteCarloFailureResults results;
    auto start_time = std::chrono::steady_clock::now();

    uint64_t num_sims = impl_->config_.num_simulations;
    uint64_t failure_count = 0;
    std::vector<double> failure_times;
    std::map<std::string, uint64_t> component_failure_counts;

    impl_->cancelled_ = false;

    if (num_sims == 0) {
        results.total_simulations = 0;
        results.failure_count = 0;
        results.failure_probability_estimate = 0.0;
        results.failure_probability_lower_bound = 0.0;
        results.failure_probability_upper_bound = 1.0;
        results.confidence_level = impl_->config_.confidence_level;
        results.relative_error_achieved = 1.0;
        results.converged = false;
        return results;
    }

    // Initialize component failure counts
    for (const auto& [comp_id, comp] : impl_->components_) {
        component_failure_counts[comp_id] = 0;
    }

    // Determine number of threads
    uint32_t num_threads = impl_->config_.parallel_threads;
    if (num_threads == 0) {
        num_threads = std::thread::hardware_concurrency();
    }
    if (num_threads == 0) num_threads = 1;
    num_threads = std::min<uint32_t>(num_threads, static_cast<uint32_t>(num_sims));

    // Thread local results
    struct ThreadResults {
        uint64_t failures = 0;
        std::vector<double> failure_times;
        std::map<std::string, uint64_t> component_failures;
    };
    std::vector<ThreadResults> thread_results(num_threads);

    // Run simulations in parallel
    std::vector<std::thread> threads;
    uint64_t base_sims_per_thread = num_sims / num_threads;
    uint64_t remainder = num_sims % num_threads;
    std::atomic<uint64_t> completed_simulations{0};

    for (uint32_t t = 0; t < num_threads; ++t) {
        uint64_t thread_simulations = base_sims_per_thread + (t < remainder ? 1 : 0);
        threads.emplace_back([this, t, thread_simulations, mission_duration_hours,
                             &thread_results, num_sims, &completed_simulations]() {
            ThreadResults& tr = thread_results[t];

            for (uint64_t i = 0; i < thread_simulations; ++i) {
                if (impl_->cancelled_) break;

                auto trial = impl_->runSingleTrial(mission_duration_hours);
                if (trial.failed) {
                    tr.failures++;
                    tr.failure_times.push_back(trial.failure_time);
                    if (!trial.failure_component_id.empty()) {
                        tr.component_failures[trial.failure_component_id]++;
                    }
                }

                uint64_t completed = completed_simulations.fetch_add(1) + 1;
                if (t == 0 && (i % 10000 == 0 || completed == num_sims)) {
                    impl_->progress_ = static_cast<double>(completed) / num_sims;
                    if (impl_->progress_callback_) {
                        impl_->progress_callback_(impl_->progress_);
                    }
                }
            }
        });
    }

    for (auto& thread : threads) {
        thread.join();
    }

    // Aggregate results
    for (const auto& tr : thread_results) {
        failure_count += tr.failures;
        failure_times.insert(failure_times.end(),
                            tr.failure_times.begin(), tr.failure_times.end());
        for (const auto& [comp_id, count] : tr.component_failures) {
            component_failure_counts[comp_id] += count;
        }
    }

    // Calculate statistics
    results.total_simulations = num_sims;
    results.failure_count = failure_count;
    results.failure_probability_estimate =
        static_cast<double>(failure_count) / num_sims;

    // Confidence interval using Wilson score
    double p = results.failure_probability_estimate;
    double z = 1.96; // 95% confidence
    if (impl_->config_.confidence_level > 0.99) z = 2.576;
    else if (impl_->config_.confidence_level > 0.95) z = 1.96;
    else z = 1.645;

    double n = static_cast<double>(num_sims);
    double denom = 1.0 + z * z / n;
    double center = (p + z * z / (2 * n)) / denom;
    double margin = z * std::sqrt((p * (1 - p) + z * z / (4 * n)) / n) / denom;

    results.failure_probability_lower_bound = std::max(0.0, center - margin);
    results.failure_probability_upper_bound = std::min(1.0, center + margin);
    results.confidence_level = impl_->config_.confidence_level;

    // Failure time statistics
    if (!failure_times.empty()) {
        std::sort(failure_times.begin(), failure_times.end());

        double sum = std::accumulate(failure_times.begin(), failure_times.end(), 0.0);
        results.mean_time_to_failure = sum / failure_times.size();
        results.median_time_to_failure = failure_times[failure_times.size() / 2];

        double sq_sum = 0.0;
        for (double t : failure_times) {
            sq_sum += (t - results.mean_time_to_failure) *
                     (t - results.mean_time_to_failure);
        }
        results.std_deviation_ttf = std::sqrt(sq_sum / failure_times.size());
        results.coefficient_of_variation =
            results.std_deviation_ttf / results.mean_time_to_failure;

        // Build histogram
        if (impl_->config_.generate_histograms) {
            uint32_t num_bins = impl_->config_.histogram_bins;
            double min_time = failure_times.front();
            double max_time = failure_times.back();
            double bin_width = (max_time - min_time) / num_bins;

            results.failure_time_histogram.resize(num_bins);
            for (uint32_t i = 0; i < num_bins; ++i) {
                results.failure_time_histogram[i] = {
                    min_time + (i + 0.5) * bin_width, 0.0
                };
            }

            for (double t : failure_times) {
                size_t bin = std::min(static_cast<size_t>((t - min_time) / bin_width),
                                     static_cast<size_t>(num_bins - 1));
                results.failure_time_histogram[bin].second += 1.0 / failure_times.size();
            }
        }
    }

    // Component criticality
    for (const auto& [comp_id, count] : component_failure_counts) {
        results.component_failure_counts[comp_id] = count;
        results.component_criticality[comp_id] = failure_count == 0
            ? 0.0
            : static_cast<double>(count) / failure_count;
    }

    // Convergence check
    results.relative_error_achieved = p > 0.0
        ? margin / p
        : results.failure_probability_upper_bound;
    results.converged = results.relative_error_achieved <=
                       impl_->config_.relative_error_target;

    // ARP4761 compliance check
    if (results.failure_probability_estimate <= ProbabilityThresholds::CATASTROPHIC) {
        results.meets_requirement_for = FailureConditionCategory::CATASTROPHIC;
    } else if (results.failure_probability_estimate <= ProbabilityThresholds::HAZARDOUS) {
        results.meets_requirement_for = FailureConditionCategory::HAZARDOUS;
    } else if (results.failure_probability_estimate <= ProbabilityThresholds::MAJOR) {
        results.meets_requirement_for = FailureConditionCategory::MAJOR;
    } else if (results.failure_probability_estimate <= ProbabilityThresholds::MINOR) {
        results.meets_requirement_for = FailureConditionCategory::MINOR;
    } else {
        results.meets_requirement_for = FailureConditionCategory::NO_SAFETY_EFFECT;
    }

    auto end_time = std::chrono::steady_clock::now();
    results.computation_time_seconds =
        std::chrono::duration<double>(end_time - start_time).count();
    results.simulations_per_second = results.computation_time_seconds > 0.0
        ? num_sims / results.computation_time_seconds
        : 0.0;

    AP_LOG_INFO(Subsystem::GENERAL,"Monte Carlo simulation completed: " +
                std::to_string(failure_count) + "/" + std::to_string(num_sims) +
                " failures, P=" + std::to_string(results.failure_probability_estimate));

    return results;
}

std::string MonteCarloFailureSimulator::generateARP4761Report(
    const MonteCarloFailureResults& results) const {

    std::stringstream ss;
    ss << "ARP4761 MONTE CARLO FAILURE SIMULATION REPORT\n";
    ss << "==============================================\n\n";

    ss << "1. SIMULATION CONFIGURATION\n";
    ss << "---------------------------\n";
    ss << "Number of simulations: " << results.total_simulations << "\n";
    ss << "Mission duration: " << impl_->config_.mission_duration_hours << " hours\n";
    ss << "Confidence level: " << (impl_->config_.confidence_level * 100) << "%\n";
    ss << "Common cause modeling: " <<
          (impl_->config_.model_common_cause_failures ? "Enabled" : "Disabled") << "\n\n";

    ss << "2. PROBABILITY RESULTS\n";
    ss << "----------------------\n";
    ss << std::scientific << std::setprecision(4);
    ss << "Failure probability: " << results.failure_probability_estimate << "\n";
    ss << "Lower bound (" << (results.confidence_level * 100) << "%): "
       << results.failure_probability_lower_bound << "\n";
    ss << "Upper bound (" << (results.confidence_level * 100) << "%): "
       << results.failure_probability_upper_bound << "\n";
    ss << "Relative error: " << (results.relative_error_achieved * 100) << "%\n\n";

    ss << "3. FAILURE TIME STATISTICS\n";
    ss << "--------------------------\n";
    ss << std::fixed << std::setprecision(2);
    ss << "Mean time to failure: " << results.mean_time_to_failure << " hours\n";
    ss << "Median time to failure: " << results.median_time_to_failure << " hours\n";
    ss << "Standard deviation: " << results.std_deviation_ttf << " hours\n";
    ss << "Coefficient of variation: " << results.coefficient_of_variation << "\n\n";

    ss << "4. ARP4761 COMPLIANCE\n";
    ss << "---------------------\n";
    ss << "Meets requirement for: ";
    switch (results.meets_requirement_for) {
        case FailureConditionCategory::CATASTROPHIC:
            ss << "Catastrophic (< 1E-9)\n"; break;
        case FailureConditionCategory::HAZARDOUS:
            ss << "Hazardous (< 1E-7)\n"; break;
        case FailureConditionCategory::MAJOR:
            ss << "Major (< 1E-5)\n"; break;
        case FailureConditionCategory::MINOR:
            ss << "Minor (< 1E-3)\n"; break;
        default:
            ss << "No safety requirement met\n"; break;
    }

    ss << "\n5. PERFORMANCE\n";
    ss << "--------------\n";
    ss << "Computation time: " << results.computation_time_seconds << " seconds\n";
    ss << "Simulations per second: " << results.simulations_per_second << "\n";
    ss << "Converged: " << (results.converged ? "Yes" : "No") << "\n";

    return ss.str();
}

void MonteCarloFailureSimulator::setProgressCallback(
    std::function<void(double)> callback) {
    impl_->progress_callback_ = callback;
}

double MonteCarloFailureSimulator::getProgress() const {
    return impl_->progress_;
}

void MonteCarloFailureSimulator::cancelSimulation() {
    impl_->cancelled_ = true;
}

// ===========================================================================
// FailureProbabilityTreeAnalyzer Implementation
// ===========================================================================

class FailureProbabilityTreeAnalyzer::Implementation {
public:
    std::string top_event_id_;
    std::map<std::string, FPTAEvent> events_;

    // Common cause groups
    struct CCGroup {
        std::string group_id;
        std::vector<std::string> event_ids;
        double beta_factor;
    };
    std::vector<CCGroup> common_cause_groups_;
    bool use_beta_factor_method_ = true;

    // Calculate gate probability
    double calculateGateProbability(const std::string& gate_id) {
        const auto& event = events_.at(gate_id);

        if (event.is_basic_event) {
            return event.probability;
        }

        std::vector<double> input_probs;
        for (const auto& input_id : event.input_events) {
            input_probs.push_back(calculateGateProbability(input_id));
        }

        switch (event.gate_type) {
            case FTAGateType::AND: {
                double prob = 1.0;
                for (double p : input_probs) {
                    prob *= p;
                }
                return prob;
            }
            case FTAGateType::OR: {
                double prob = 1.0;
                for (double p : input_probs) {
                    prob *= (1.0 - p);
                }
                return 1.0 - prob;
            }
            case FTAGateType::XOR: {
                // Exclusive OR: exactly one event
                double prob = 0.0;
                for (size_t i = 0; i < input_probs.size(); ++i) {
                    double term = input_probs[i];
                    for (size_t j = 0; j < input_probs.size(); ++j) {
                        if (i != j) term *= (1.0 - input_probs[j]);
                    }
                    prob += term;
                }
                return prob;
            }
            case FTAGateType::VOTING: {
                // k out of n voting gate
                size_t n = input_probs.size();
                size_t k = event.voting_k;
                double prob = 0.0;

                // Sum over all combinations of k or more successes
                for (size_t num_successes = k; num_successes <= n; ++num_successes) {
                    // Generate all combinations of num_successes items
                    std::vector<bool> selector(n, false);
                    std::fill(selector.begin(), selector.begin() + num_successes, true);

                    do {
                        double term = 1.0;
                        for (size_t i = 0; i < n; ++i) {
                            if (selector[i]) {
                                term *= input_probs[i];
                            } else {
                                term *= (1.0 - input_probs[i]);
                            }
                        }
                        prob += term;
                    } while (std::prev_permutation(selector.begin(), selector.end()));
                }
                return prob;
            }
            case FTAGateType::NOT: {
                if (input_probs.size() == 1) {
                    return 1.0 - input_probs[0];
                }
                return 0.0;
            }
            default:
                return 0.0;
        }
    }

    // Find minimal cut sets using MOCUS algorithm
    std::vector<std::set<std::string>> findMCS(const std::string& gate_id) {
        const auto& event = events_.at(gate_id);

        if (event.is_basic_event) {
            return {{gate_id}};
        }

        std::vector<std::set<std::string>> result;

        if (event.gate_type == FTAGateType::OR) {
            // OR gate: union of child cut sets
            for (const auto& input_id : event.input_events) {
                auto child_mcs = findMCS(input_id);
                result.insert(result.end(), child_mcs.begin(), child_mcs.end());
            }
        } else if (event.gate_type == FTAGateType::AND) {
            // AND gate: cross product of child cut sets
            std::vector<std::set<std::string>> cross_product = {{}};

            for (const auto& input_id : event.input_events) {
                auto child_mcs = findMCS(input_id);
                std::vector<std::set<std::string>> new_cross;

                for (const auto& existing : cross_product) {
                    for (const auto& child : child_mcs) {
                        std::set<std::string> combined = existing;
                        combined.insert(child.begin(), child.end());
                        new_cross.push_back(combined);
                    }
                }
                cross_product = new_cross;
            }
            result = cross_product;
        }

        // Remove non-minimal cut sets
        std::vector<std::set<std::string>> minimal;
        for (const auto& cs : result) {
            bool is_minimal = true;
            for (const auto& other : result) {
                if (&cs != &other && other.size() < cs.size()) {
                    bool is_subset = std::includes(cs.begin(), cs.end(),
                                                  other.begin(), other.end());
                    if (is_subset) {
                        is_minimal = false;
                        break;
                    }
                }
            }
            if (is_minimal) {
                minimal.push_back(cs);
            }
        }

        return minimal;
    }
};

FailureProbabilityTreeAnalyzer::FailureProbabilityTreeAnalyzer()
    : impl_(std::make_unique<Implementation>()) {
    AP_LOG_DEBUG(Subsystem::GENERAL,"FailureProbabilityTreeAnalyzer created");
}

FailureProbabilityTreeAnalyzer::~FailureProbabilityTreeAnalyzer() = default;

void FailureProbabilityTreeAnalyzer::setTopEvent(
    const std::string& event_id, const std::string& description) {
    impl_->top_event_id_ = event_id;

    FPTAEvent event;
    event.event_id = event_id;
    event.event_name = event_id;
    event.description = description;
    event.is_basic_event = false;
    event.is_intermediate_event = true;
    event.is_top_event = true;
    impl_->events_[event_id] = event;
}

void FailureProbabilityTreeAnalyzer::addEvent(const FPTAEvent& event) {
    impl_->events_[event.event_id] = event;
}

void FailureProbabilityTreeAnalyzer::addGate(
    const std::string& gate_id,
    FTAGateType type,
    const std::vector<std::string>& inputs) {

    FPTAEvent& event = impl_->events_[gate_id];
    event.event_id = gate_id;
    event.is_basic_event = false;
    event.is_intermediate_event = true;
    event.gate_type = type;
    event.input_events = inputs;
}

void FailureProbabilityTreeAnalyzer::addVotingGate(
    const std::string& gate_id,
    uint32_t k,
    const std::vector<std::string>& inputs) {

    FPTAEvent& event = impl_->events_[gate_id];
    event.event_id = gate_id;
    event.is_basic_event = false;
    event.is_intermediate_event = true;
    event.gate_type = FTAGateType::VOTING;
    event.voting_k = k;
    event.input_events = inputs;
}

void FailureProbabilityTreeAnalyzer::setEventProbability(
    const std::string& event_id, double probability) {
    impl_->events_[event_id].probability = probability;
    impl_->events_[event_id].is_basic_event = true;
}

void FailureProbabilityTreeAnalyzer::setEventFailureRate(
    const std::string& event_id,
    double failure_rate,
    double exposure_time) {
    auto& event = impl_->events_[event_id];
    event.failure_rate = failure_rate;
    event.exposure_time = exposure_time;
    // P = 1 - exp(-lambda * t) approximated as lambda * t for small probabilities
    event.probability = 1.0 - std::exp(-failure_rate * exposure_time);
    event.is_basic_event = true;
}

void FailureProbabilityTreeAnalyzer::setEventDistribution(
    const std::string& event_id,
    FailureDistribution distribution,
    const std::vector<double>& params) {
    auto& event = impl_->events_[event_id];
    event.distribution = distribution;
    event.distribution_params = params;
}

void FailureProbabilityTreeAnalyzer::setEventUncertainty(
    const std::string& event_id,
    double lower_bound,
    double upper_bound) {
    auto& event = impl_->events_[event_id];
    event.probability_lower_bound = lower_bound;
    event.probability_upper_bound = upper_bound;
    event.uncertainty_error_factor = std::sqrt(upper_bound / lower_bound);
}

void FailureProbabilityTreeAnalyzer::addCommonCauseGroup(
    const std::string& group_id,
    const std::vector<std::string>& event_ids,
    double beta_factor) {
    Implementation::CCGroup ccg;
    ccg.group_id = group_id;
    ccg.event_ids = event_ids;
    ccg.beta_factor = beta_factor;
    impl_->common_cause_groups_.push_back(ccg);
}

void FailureProbabilityTreeAnalyzer::enableBetaFactorMethod(bool enable) {
    impl_->use_beta_factor_method_ = enable;
}

FPTAResults FailureProbabilityTreeAnalyzer::analyze() {
    FPTAResults results;
    auto start_time = std::chrono::steady_clock::now();

    results.top_event_id = impl_->top_event_id_;

    // Calculate top event probability
    results.top_event_probability = impl_->calculateGateProbability(impl_->top_event_id_);

    // Calculate all event probabilities
    for (auto& [event_id, event] : impl_->events_) {
        if (event.is_basic_event) {
            results.event_probabilities[event_id] = event.probability;
        } else {
            results.event_probabilities[event_id] =
                impl_->calculateGateProbability(event_id);
        }
    }

    // Find minimal cut sets
    auto mcs_sets = impl_->findMCS(impl_->top_event_id_);
    results.total_cut_sets = mcs_sets.size();
    results.single_point_failures = 0;

    for (const auto& mcs : mcs_sets) {
        MinimalCutSet cut_set;
        std::stringstream ss;
        for (const auto& event_id : mcs) {
            cut_set.basic_events.push_back(event_id);
            if (!ss.str().empty()) ss << "*";
            ss << event_id;
        }
        cut_set.cut_set_id = ss.str();
        cut_set.order = mcs.size();

        // Calculate cut set probability (product of basic events)
        cut_set.probability = 1.0;
        for (const auto& event_id : mcs) {
            cut_set.probability *= impl_->events_[event_id].probability;
        }

        if (cut_set.order == 1) {
            results.single_point_failures++;
        }

        results.minimal_cut_sets.push_back(cut_set);
    }

    // Sort cut sets by probability (descending)
    std::sort(results.minimal_cut_sets.begin(), results.minimal_cut_sets.end(),
              [](const MinimalCutSet& a, const MinimalCutSet& b) {
                  return a.probability > b.probability;
              });

    // Calculate importance measures
    for (const auto& [event_id, event] : impl_->events_) {
        if (!event.is_basic_event) continue;

        // Fussell-Vesely importance
        double fv = 0.0;
        for (const auto& mcs : results.minimal_cut_sets) {
            if (std::find(mcs.basic_events.begin(), mcs.basic_events.end(),
                         event_id) != mcs.basic_events.end()) {
                fv += mcs.probability;
            }
        }
        fv /= results.top_event_probability;
        results.fussell_vesely_importance[event_id] = fv;

        // Birnbaum importance (partial derivative)
        double original_prob = event.probability;
        impl_->events_[event_id].probability = 1.0;
        double prob_if_failed = impl_->calculateGateProbability(impl_->top_event_id_);
        impl_->events_[event_id].probability = 0.0;
        double prob_if_working = impl_->calculateGateProbability(impl_->top_event_id_);
        impl_->events_[event_id].probability = original_prob;
        results.birnbaum_importance[event_id] = prob_if_failed - prob_if_working;

        // Risk Achievement Worth
        if (prob_if_working > 0) {
            results.risk_achievement_worth[event_id] =
                prob_if_failed / results.top_event_probability;
        }

        // Risk Reduction Worth
        results.risk_reduction_worth[event_id] =
            results.top_event_probability / (prob_if_working + 1e-15);
    }

    // Identify dominant contributors
    for (const auto& [event_id, fv] : results.fussell_vesely_importance) {
        results.dominant_basic_events.push_back({event_id, fv});
    }
    std::sort(results.dominant_basic_events.begin(), results.dominant_basic_events.end(),
              [](const auto& a, const auto& b) { return a.second > b.second; });

    for (size_t i = 0; i < std::min(size_t(10), results.minimal_cut_sets.size()); ++i) {
        results.dominant_cut_sets.push_back({
            results.minimal_cut_sets[i].cut_set_id,
            results.minimal_cut_sets[i].probability / results.top_event_probability
        });
    }

    // ARP4761 compliance
    if (results.top_event_probability <= ProbabilityThresholds::CATASTROPHIC) {
        results.meets_probability_requirement = true;
        results.severity_classification = FailureConditionCategory::CATASTROPHIC;
        results.probability_requirement = ProbabilityThresholds::CATASTROPHIC;
    } else if (results.top_event_probability <= ProbabilityThresholds::HAZARDOUS) {
        results.meets_probability_requirement = true;
        results.severity_classification = FailureConditionCategory::HAZARDOUS;
        results.probability_requirement = ProbabilityThresholds::HAZARDOUS;
    } else if (results.top_event_probability <= ProbabilityThresholds::MAJOR) {
        results.meets_probability_requirement = true;
        results.severity_classification = FailureConditionCategory::MAJOR;
        results.probability_requirement = ProbabilityThresholds::MAJOR;
    } else {
        results.meets_probability_requirement = false;
        results.severity_classification = FailureConditionCategory::NO_SAFETY_EFFECT;
    }

    results.compliance_statement = results.meets_probability_requirement ?
        "Top event probability meets ARP4761 requirements for " +
        std::string(results.severity_classification == FailureConditionCategory::CATASTROPHIC ?
                   "Catastrophic" :
                   (results.severity_classification == FailureConditionCategory::HAZARDOUS ?
                    "Hazardous" : "Major")) + " failure conditions" :
        "Top event probability does NOT meet ARP4761 requirements";

    auto end_time = std::chrono::steady_clock::now();
    results.computation_time_seconds =
        std::chrono::duration<double>(end_time - start_time).count();
    results.calculation_method = "Analytical (rare event approximation)";

    return results;
}

double FailureProbabilityTreeAnalyzer::computeTopEventProbability() {
    return impl_->calculateGateProbability(impl_->top_event_id_);
}

std::vector<MinimalCutSet> FailureProbabilityTreeAnalyzer::findMinimalCutSets(
    uint32_t max_order) {
    auto results = analyze();
    std::vector<MinimalCutSet> filtered;

    for (const auto& mcs : results.minimal_cut_sets) {
        if (mcs.order <= max_order) {
            filtered.push_back(mcs);
        }
    }

    return filtered;
}

std::map<std::string, double> FailureProbabilityTreeAnalyzer::computeFussellVeselyImportance() {
    return analyze().fussell_vesely_importance;
}

std::map<std::string, double> FailureProbabilityTreeAnalyzer::computeBirnbaumImportance() {
    return analyze().birnbaum_importance;
}

bool FailureProbabilityTreeAnalyzer::validateTree() const {
    return getValidationIssues().empty();
}

std::vector<std::string> FailureProbabilityTreeAnalyzer::getValidationIssues() const {
    std::vector<std::string> issues;

    if (impl_->top_event_id_.empty()) {
        issues.push_back("No top event defined");
    }

    if (impl_->events_.empty()) {
        issues.push_back("No events defined in fault tree");
    }

    // Check all referenced events exist
    for (const auto& [event_id, event] : impl_->events_) {
        for (const auto& input_id : event.input_events) {
            if (!impl_->events_.count(input_id)) {
                issues.push_back("Event " + event_id + " references unknown input: " +
                               input_id);
            }
        }
    }

    // Check basic events have probabilities
    for (const auto& [event_id, event] : impl_->events_) {
        if (event.is_basic_event && event.probability < 0) {
            issues.push_back("Basic event " + event_id + " has no probability assigned");
        }
    }

    return issues;
}

std::string FailureProbabilityTreeAnalyzer::generateARP4761Report(
    const FPTAResults& results) const {

    std::stringstream ss;
    ss << "ARP4761 FAILURE PROBABILITY TREE ANALYSIS (FPTA) REPORT\n";
    ss << "========================================================\n\n";

    ss << "1. ANALYSIS SUMMARY\n";
    ss << "-------------------\n";
    ss << "Top Event: " << results.top_event_id << "\n";
    ss << "Total Cut Sets: " << results.total_cut_sets << "\n";
    ss << "Single Point Failures: " << results.single_point_failures << "\n";
    ss << "Calculation Method: " << results.calculation_method << "\n\n";

    ss << "2. TOP EVENT PROBABILITY\n";
    ss << "------------------------\n";
    ss << std::scientific << std::setprecision(4);
    ss << "Probability: " << results.top_event_probability << " per flight hour\n\n";

    ss << "3. MINIMAL CUT SET ANALYSIS\n";
    ss << "---------------------------\n";
    ss << "Top 10 Dominant Cut Sets:\n";
    for (size_t i = 0; i < std::min(size_t(10), results.minimal_cut_sets.size()); ++i) {
        const auto& mcs = results.minimal_cut_sets[i];
        ss << "  " << (i + 1) << ". " << mcs.cut_set_id;
        ss << " (Order " << mcs.order << "): " << mcs.probability << "\n";
    }
    ss << "\n";

    ss << "4. BASIC EVENT IMPORTANCE ANALYSIS\n";
    ss << "----------------------------------\n";
    ss << std::setw(20) << "Event" << " | ";
    ss << std::setw(12) << "F-V Import" << " | ";
    ss << std::setw(12) << "Birnbaum" << " | ";
    ss << std::setw(12) << "RAW" << " | ";
    ss << std::setw(12) << "RRW" << "\n";
    ss << std::string(80, '-') << "\n";

    for (const auto& [event_id, fv] : results.fussell_vesely_importance) {
        ss << std::setw(20) << event_id << " | ";
        ss << std::setw(12) << fv << " | ";
        ss << std::setw(12) << results.birnbaum_importance.at(event_id) << " | ";
        ss << std::setw(12) << results.risk_achievement_worth.at(event_id) << " | ";
        ss << std::setw(12) << results.risk_reduction_worth.at(event_id) << "\n";
    }
    ss << "\n";

    ss << "5. ARP4761 COMPLIANCE\n";
    ss << "---------------------\n";
    ss << results.compliance_statement << "\n";
    ss << "Meets probability requirement: " <<
          (results.meets_probability_requirement ? "YES" : "NO") << "\n";

    return ss.str();
}

// ===========================================================================
// DependencyDiagramAnalyzer Implementation
// ===========================================================================

class DependencyDiagramAnalyzer::Implementation {
public:
    std::map<std::string, ComponentFailureModel> blocks_;
    std::map<std::string, std::vector<std::string>> series_paths_;
    std::map<std::string, std::vector<std::string>> parallel_paths_;
};

DependencyDiagramAnalyzer::DependencyDiagramAnalyzer()
    : impl_(std::make_unique<Implementation>()) {}

DependencyDiagramAnalyzer::~DependencyDiagramAnalyzer() = default;

void DependencyDiagramAnalyzer::addBlock(
    const std::string& block_id,
    const ComponentFailureModel& failure_model) {
    impl_->blocks_[block_id] = failure_model;
}

void DependencyDiagramAnalyzer::defineSeriesPath(
    const std::string& path_id,
    const std::vector<std::string>& blocks) {
    impl_->series_paths_[path_id] = blocks;
}

void DependencyDiagramAnalyzer::defineParallelPath(
    const std::string& path_id,
    const std::vector<std::string>& blocks) {
    impl_->parallel_paths_[path_id] = blocks;
}

double DependencyDiagramAnalyzer::computeSystemReliability(double time) {
    // Calculate reliability using block structure
    // For now, assume simple series-parallel structure

    double reliability = 1.0;

    // Series paths reduce reliability
    for (const auto& [path_id, blocks] : impl_->series_paths_) {
        for (const auto& block_id : blocks) {
            const auto& block = impl_->blocks_[block_id];
            double block_rel = std::exp(-block.failure_rate_per_hour * time);
            reliability *= block_rel;
        }
    }

    // Parallel paths improve reliability
    for (const auto& [path_id, blocks] : impl_->parallel_paths_) {
        double parallel_unreliability = 1.0;
        for (const auto& block_id : blocks) {
            const auto& block = impl_->blocks_[block_id];
            double block_rel = std::exp(-block.failure_rate_per_hour * time);
            parallel_unreliability *= (1.0 - block_rel);
        }
        reliability *= (1.0 - parallel_unreliability);
    }

    return reliability;
}

// ===========================================================================
// QuantitativeSafetyAnalysisSuite Implementation
// ===========================================================================

class QuantitativeSafetyAnalysisSuite::Implementation {
public:
    std::shared_ptr<SystemSafetyAssessment> ssa_;
    std::map<std::string, ComponentFailureModel> component_library_;

    MarkovChainAnalyzer markov_analyzer_;
    MonteCarloFailureSimulator monte_carlo_simulator_;
    FailureProbabilityTreeAnalyzer fpta_analyzer_;
    DependencyDiagramAnalyzer dependency_analyzer_;
};

QuantitativeSafetyAnalysisSuite::QuantitativeSafetyAnalysisSuite()
    : impl_(std::make_unique<Implementation>()) {
    AP_LOG_INFO(Subsystem::GENERAL,"QuantitativeSafetyAnalysisSuite initialized");
}

QuantitativeSafetyAnalysisSuite::~QuantitativeSafetyAnalysisSuite() = default;

void QuantitativeSafetyAnalysisSuite::initializeFromSSA(
    std::shared_ptr<SystemSafetyAssessment> ssa) {
    impl_->ssa_ = ssa;
}

void QuantitativeSafetyAnalysisSuite::addComponentToLibrary(
    const ComponentFailureModel& component) {
    impl_->component_library_[component.component_id] = component;
}

ComponentFailureModel QuantitativeSafetyAnalysisSuite::getComponentFromLibrary(
    const std::string& component_id) const {
    return impl_->component_library_.at(component_id);
}

MarkovChainAnalyzer& QuantitativeSafetyAnalysisSuite::getMarkovAnalyzer() {
    return impl_->markov_analyzer_;
}

MonteCarloFailureSimulator& QuantitativeSafetyAnalysisSuite::getMonteCarloSimulator() {
    return impl_->monte_carlo_simulator_;
}

FailureProbabilityTreeAnalyzer& QuantitativeSafetyAnalysisSuite::getFPTAAnalyzer() {
    return impl_->fpta_analyzer_;
}

DependencyDiagramAnalyzer& QuantitativeSafetyAnalysisSuite::getDependencyAnalyzer() {
    return impl_->dependency_analyzer_;
}

QuantitativeSafetyAnalysisSuite::IntegratedAnalysisResults
QuantitativeSafetyAnalysisSuite::runIntegratedAnalysis(
    const std::string& failure_condition_id,
    double mission_duration_hours) {

    IntegratedAnalysisResults results;

    // Run Markov analysis
    impl_->markov_analyzer_.setMissionDuration(mission_duration_hours);
    results.markov_results = impl_->markov_analyzer_.analyzeReliability();

    // Run Monte Carlo simulation
    results.monte_carlo_results = impl_->monte_carlo_simulator_.simulateWithMission(
        mission_duration_hours);

    // Run FPTA analysis
    results.fpta_results = impl_->fpta_analyzer_.analyze();

    // Cross validate results
    double markov_prob = results.markov_results.system_unreliability;
    double mc_prob = results.monte_carlo_results.failure_probability_estimate;
    double fpta_prob = results.fpta_results.top_event_probability;

    results.markov_monte_carlo_difference = std::abs(markov_prob - mc_prob) /
                                            std::max(markov_prob, mc_prob);
    results.fpta_monte_carlo_difference = std::abs(fpta_prob - mc_prob) /
                                          std::max(fpta_prob, mc_prob);

    // Check consistency (within 10%)
    results.results_consistent =
        results.markov_monte_carlo_difference < 0.1 &&
        results.fpta_monte_carlo_difference < 0.1;

    if (results.results_consistent) {
        results.consistency_notes = "All three analysis methods produce consistent results";
    } else {
        results.consistency_notes = "Results show significant variation between methods. "
                                   "Review model assumptions and input data.";
    }

    // Recommend probability estimate (conservative: take maximum)
    results.recommended_probability_estimate = std::max({markov_prob, mc_prob, fpta_prob});
    results.recommended_uncertainty_range =
        results.monte_carlo_results.failure_probability_upper_bound -
        results.monte_carlo_results.failure_probability_lower_bound;

    // Recommend analysis method based on system type
    results.analysis_method_recommendation =
        "For certification evidence, use FPTA as primary method with "
        "Monte Carlo validation. Use Markov analysis for availability metrics.";

    AP_LOG_INFO(Subsystem::GENERAL,"Integrated analysis completed for " + failure_condition_id);

    return results;
}

std::string QuantitativeSafetyAnalysisSuite::generateQuantitativeAnalysisReport(
    const IntegratedAnalysisResults& results) const {

    std::stringstream ss;
    ss << "ARP4761 QUANTITATIVE SAFETY ANALYSIS REPORT\n";
    ss << "============================================\n\n";

    ss << "1. ANALYSIS METHODS COMPARISON\n";
    ss << "------------------------------\n";
    ss << std::scientific << std::setprecision(4);
    ss << "Markov Chain Analysis:       " << results.markov_results.system_unreliability << "\n";
    ss << "Monte Carlo Simulation:      " << results.monte_carlo_results.failure_probability_estimate << "\n";
    ss << "Fault Probability Tree (FPTA): " << results.fpta_results.top_event_probability << "\n\n";

    ss << "2. CROSS VALIDATION\n";
    ss << "-------------------\n";
    ss << std::fixed << std::setprecision(1);
    ss << "Markov vs Monte Carlo difference: " <<
          (results.markov_monte_carlo_difference * 100) << "%\n";
    ss << "FPTA vs Monte Carlo difference:   " <<
          (results.fpta_monte_carlo_difference * 100) << "%\n";
    ss << "Results consistent: " << (results.results_consistent ? "YES" : "NO") << "\n";
    ss << "Notes: " << results.consistency_notes << "\n\n";

    ss << "3. RECOMMENDED VALUES\n";
    ss << "---------------------\n";
    ss << std::scientific << std::setprecision(4);
    ss << "Probability estimate: " << results.recommended_probability_estimate << "\n";
    ss << "Uncertainty range:    " << results.recommended_uncertainty_range << "\n";
    ss << "Analysis recommendation: " << results.analysis_method_recommendation << "\n";

    return ss.str();
}

bool QuantitativeSafetyAnalysisSuite::checkProbabilityCompliance(
    const IntegratedAnalysisResults& results,
    FailureConditionCategory required_category) const {

    double threshold;
    switch (required_category) {
        case FailureConditionCategory::CATASTROPHIC:
            threshold = ProbabilityThresholds::CATASTROPHIC;
            break;
        case FailureConditionCategory::HAZARDOUS:
            threshold = ProbabilityThresholds::HAZARDOUS;
            break;
        case FailureConditionCategory::MAJOR:
            threshold = ProbabilityThresholds::MAJOR;
            break;
        case FailureConditionCategory::MINOR:
            threshold = ProbabilityThresholds::MINOR;
            break;
        default:
            return true;
    }

    return results.recommended_probability_estimate <= threshold;
}

// ===========================================================================
// QuantitativeAnalysisFactory Implementation
// ===========================================================================

std::unique_ptr<MarkovChainAnalyzer>
QuantitativeAnalysisFactory::createDualRedundantFCCModel(
    double primary_failure_rate,
    double secondary_failure_rate,
    double common_cause_beta) {

    auto analyzer = std::make_unique<MarkovChainAnalyzer>();

    // Create components
    ComponentFailureModel primary;
    primary.component_id = "FCC_PRIMARY";
    primary.component_name = "Primary Flight Control Computer";
    primary.failure_distribution = FailureDistribution::EXPONENTIAL;
    primary.failure_rate_per_hour = primary_failure_rate;
    primary.is_repairable = false;
    primary.beta_factor = common_cause_beta;
    primary.common_cause_groups = {"FCC_GROUP"};
    analyzer->addComponent(primary);

    ComponentFailureModel secondary;
    secondary.component_id = "FCC_SECONDARY";
    secondary.component_name = "Secondary Flight Control Computer";
    secondary.failure_distribution = FailureDistribution::EXPONENTIAL;
    secondary.failure_rate_per_hour = secondary_failure_rate;
    secondary.is_repairable = false;
    secondary.beta_factor = common_cause_beta;
    secondary.common_cause_groups = {"FCC_GROUP"};
    analyzer->addComponent(secondary);

    // Build state space
    analyzer->buildStateSpaceFromComponents({"FCC_PRIMARY", "FCC_SECONDARY"});

    return analyzer;
}

std::unique_ptr<MarkovChainAnalyzer>
QuantitativeAnalysisFactory::createTripleRedundantSensorModel(
    double sensor_failure_rate,
    double common_cause_beta) {

    auto analyzer = std::make_unique<MarkovChainAnalyzer>();

    for (int i = 1; i <= 3; ++i) {
        ComponentFailureModel sensor;
        sensor.component_id = "SENSOR_" + std::to_string(i);
        sensor.component_name = "Sensor " + std::to_string(i);
        sensor.failure_distribution = FailureDistribution::EXPONENTIAL;
        sensor.failure_rate_per_hour = sensor_failure_rate;
        sensor.is_repairable = false;
        sensor.beta_factor = common_cause_beta;
        sensor.common_cause_groups = {"SENSOR_GROUP"};
        analyzer->addComponent(sensor);
    }

    analyzer->buildStateSpaceFromComponents({"SENSOR_1", "SENSOR_2", "SENSOR_3"});

    return analyzer;
}

std::unique_ptr<FailureProbabilityTreeAnalyzer>
QuantitativeAnalysisFactory::createLossOfControlFPTA() {

    auto analyzer = std::make_unique<FailureProbabilityTreeAnalyzer>();

    // Top event
    analyzer->setTopEvent("LOSS_OF_CONTROL", "Loss of aircraft control");

    // Intermediate events
    analyzer->addGate("LOSS_OF_CONTROL", FTAGateType::OR,
                     {"FCC_FAILURE", "SENSOR_FAILURE", "ACTUATOR_FAILURE"});

    analyzer->addGate("FCC_FAILURE", FTAGateType::AND,
                     {"FCC_PRIMARY_FAIL", "FCC_SECONDARY_FAIL"});

    analyzer->addVotingGate("SENSOR_FAILURE", 2,
                           {"AOA_SENSOR_1_FAIL", "AOA_SENSOR_2_FAIL", "AOA_SENSOR_3_FAIL"});

    analyzer->addGate("ACTUATOR_FAILURE", FTAGateType::AND,
                     {"ELEVATOR_FAIL", "RUDDER_FAIL"});

    // Basic events with failure rates (per flight hour)
    analyzer->setEventFailureRate("FCC_PRIMARY_FAIL", 1e-6, 1.0);
    analyzer->setEventFailureRate("FCC_SECONDARY_FAIL", 1e-6, 1.0);
    analyzer->setEventFailureRate("AOA_SENSOR_1_FAIL", 1e-5, 1.0);
    analyzer->setEventFailureRate("AOA_SENSOR_2_FAIL", 1e-5, 1.0);
    analyzer->setEventFailureRate("AOA_SENSOR_3_FAIL", 1e-5, 1.0);
    analyzer->setEventFailureRate("ELEVATOR_FAIL", 1e-7, 1.0);
    analyzer->setEventFailureRate("RUDDER_FAIL", 1e-7, 1.0);

    // Common cause group for sensors
    analyzer->addCommonCauseGroup("AOA_SENSORS",
                                  {"AOA_SENSOR_1_FAIL", "AOA_SENSOR_2_FAIL", "AOA_SENSOR_3_FAIL"},
                                  0.05);

    return analyzer;
}

void QuantitativeAnalysisFactory::addStandardComponentDatabase(
    QuantitativeSafetyAnalysisSuite& suite) {

    // Standard avionics component failure rates (per flight hour)

    ComponentFailureModel fcc;
    fcc.component_id = "FCC_STANDARD";
    fcc.component_name = "Flight Control Computer";
    fcc.failure_distribution = FailureDistribution::EXPONENTIAL;
    fcc.failure_rate_per_hour = 1e-6;
    fcc.worst_case_severity = FailureConditionCategory::CATASTROPHIC;
    fcc.diagnostic_coverage = 0.99;
    fcc.data_source = "Industry standard avionics data";
    suite.addComponentToLibrary(fcc);

    ComponentFailureModel aoa_sensor;
    aoa_sensor.component_id = "AOA_SENSOR_STANDARD";
    aoa_sensor.component_name = "Angle of Attack Sensor";
    aoa_sensor.failure_distribution = FailureDistribution::EXPONENTIAL;
    aoa_sensor.failure_rate_per_hour = 1e-5;
    aoa_sensor.worst_case_severity = FailureConditionCategory::HAZARDOUS;
    aoa_sensor.diagnostic_coverage = 0.95;
    aoa_sensor.data_source = "Industry standard sensor data";
    suite.addComponentToLibrary(aoa_sensor);

    ComponentFailureModel actuator;
    actuator.component_id = "ACTUATOR_STANDARD";
    actuator.component_name = "Flight Control Actuator";
    actuator.failure_distribution = FailureDistribution::EXPONENTIAL;
    actuator.failure_rate_per_hour = 1e-7;
    actuator.worst_case_severity = FailureConditionCategory::HAZARDOUS;
    actuator.diagnostic_coverage = 0.98;
    actuator.data_source = "Industry standard actuator data";
    suite.addComponentToLibrary(actuator);

    ComponentFailureModel air_data;
    air_data.component_id = "AIR_DATA_COMPUTER";
    air_data.component_name = "Air Data Computer";
    air_data.failure_distribution = FailureDistribution::EXPONENTIAL;
    air_data.failure_rate_per_hour = 5e-6;
    air_data.worst_case_severity = FailureConditionCategory::HAZARDOUS;
    air_data.diagnostic_coverage = 0.97;
    air_data.data_source = "Industry standard avionics data";
    suite.addComponentToLibrary(air_data);

    ComponentFailureModel inertial;
    inertial.component_id = "INS_STANDARD";
    inertial.component_name = "Inertial Navigation System";
    inertial.failure_distribution = FailureDistribution::EXPONENTIAL;
    inertial.failure_rate_per_hour = 2e-6;
    inertial.worst_case_severity = FailureConditionCategory::MAJOR;
    inertial.diagnostic_coverage = 0.96;
    inertial.data_source = "Industry standard navigation data";
    suite.addComponentToLibrary(inertial);

    AP_LOG_INFO(Subsystem::GENERAL,"Standard component database loaded with " +
                std::to_string(5) + " components");
}

} // namespace safety
} // namespace ap
