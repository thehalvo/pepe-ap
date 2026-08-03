/**
 * @file fault_tree_analysis_generator.cpp
 * @brief Implementation of Formal Fault Tree Analysis Generator
 *
 * Implements FTA tool per CR-SYS-04 requirements for DO-178C/ARP4761 certification.
 */

#include "fault_tree_analysis_generator.h"
#include <sstream>
#include <iomanip>
#include <fstream>
#include <algorithm>
#include <numeric>
#include <cmath>
#include <chrono>
#include <random>
#include <queue>
#include <functional>

namespace fta {

struct FaultTreeAnalysisGenerator::Implementation {
    std::string system_name_;
    std::string top_event_id_;
    SeverityCategory severity_ = SeverityCategory::CATASTROPHIC;
    double mission_time_ = 1.0;

    std::map<std::string, BasicEvent> basic_events_;
    std::map<std::string, GateEvent> gate_events_;
    std::map<std::string, std::vector<std::string>> common_cause_groups_;
    std::map<std::string, double> common_cause_beta_factors_;

    std::map<std::string, std::vector<std::string>> event_to_hazards_;
    std::map<std::string, std::vector<std::string>> event_to_requirements_;

    mutable std::vector<std::set<std::string>> cached_cut_sets_;
    mutable bool cut_sets_valid_ = false;
};

FaultTreeAnalysisGenerator::FaultTreeAnalysisGenerator()
    : impl_(std::make_unique<Implementation>()) {
}

FaultTreeAnalysisGenerator::FaultTreeAnalysisGenerator(const std::string& system_name)
    : impl_(std::make_unique<Implementation>()) {
    impl_->system_name_ = system_name;
}

FaultTreeAnalysisGenerator::~FaultTreeAnalysisGenerator() = default;

FaultTreeAnalysisGenerator::FaultTreeAnalysisGenerator(FaultTreeAnalysisGenerator&&) noexcept = default;
FaultTreeAnalysisGenerator& FaultTreeAnalysisGenerator::operator=(FaultTreeAnalysisGenerator&&) noexcept = default;

void FaultTreeAnalysisGenerator::setSystemName(const std::string& name) {
    impl_->system_name_ = name;
}

std::string FaultTreeAnalysisGenerator::getSystemName() const {
    return impl_->system_name_;
}

void FaultTreeAnalysisGenerator::setTopEvent(const std::string& event_id,
                                              const std::string& name,
                                              const std::string& description,
                                              GateType gate_type) {
    impl_->top_event_id_ = event_id;
    impl_->cut_sets_valid_ = false;

    GateEvent top;
    top.event_id = event_id;
    top.name = name;
    top.description = description;
    top.event_type = EventType::TOP;
    top.gate_type = gate_type;
    top.voting_k = 0;
    top.voting_n = 0;
    impl_->gate_events_[event_id] = top;
}

void FaultTreeAnalysisGenerator::addGateEvent(const GateEvent& event) {
    impl_->gate_events_[event.event_id] = event;
    if (event.event_type == EventType::TOP) {
        impl_->top_event_id_ = event.event_id;
    }
    impl_->cut_sets_valid_ = false;

    for (const auto& hazard_id : event.hazard_ids) {
        impl_->event_to_hazards_[event.event_id].push_back(hazard_id);
    }
    for (const auto& req_id : event.requirement_ids) {
        impl_->event_to_requirements_[event.event_id].push_back(req_id);
    }
}

void FaultTreeAnalysisGenerator::addBasicEvent(const BasicEvent& event) {
    impl_->basic_events_[event.event_id] = event;
    impl_->cut_sets_valid_ = false;

    for (const auto& hazard_id : event.hazard_ids) {
        impl_->event_to_hazards_[event.event_id].push_back(hazard_id);
    }
    for (const auto& req_id : event.requirement_ids) {
        impl_->event_to_requirements_[event.event_id].push_back(req_id);
    }
}

void FaultTreeAnalysisGenerator::setGateInputs(const std::string& gate_id,
                                                const std::vector<std::string>& input_ids) {
    auto it = impl_->gate_events_.find(gate_id);
    if (it != impl_->gate_events_.end()) {
        it->second.input_ids = input_ids;
        impl_->cut_sets_valid_ = false;
    }
}

void FaultTreeAnalysisGenerator::setEventProbability(const std::string& event_id,
                                                      double probability) {
    auto it = impl_->basic_events_.find(event_id);
    if (it != impl_->basic_events_.end()) {
        it->second.probability = probability;
        it->second.distribution = DistributionType::POINT_ESTIMATE;
    }
}

void FaultTreeAnalysisGenerator::setEventFailureRate(const std::string& event_id,
                                                      double failure_rate,
                                                      double exposure_time_hours) {
    auto it = impl_->basic_events_.find(event_id);
    if (it != impl_->basic_events_.end()) {
        it->second.failure_rate = failure_rate;
        it->second.exposure_time = exposure_time_hours;
        it->second.probability = 1.0 - std::exp(-failure_rate * exposure_time_hours);
        it->second.mean_time_to_failure = 1.0 / failure_rate;
        it->second.distribution = DistributionType::EXPONENTIAL;
    }
}

void FaultTreeAnalysisGenerator::setEventDistribution(const std::string& event_id,
                                                       DistributionType distribution,
                                                       const std::vector<double>& params) {
    auto it = impl_->basic_events_.find(event_id);
    if (it != impl_->basic_events_.end()) {
        it->second.distribution = distribution;
        it->second.distribution_params = params;
    }
}

void FaultTreeAnalysisGenerator::setEventUncertainty(const std::string& event_id,
                                                      double lower_bound,
                                                      double upper_bound,
                                                      double error_factor) {
    auto it = impl_->basic_events_.find(event_id);
    if (it != impl_->basic_events_.end()) {
        it->second.probability_lower_bound = lower_bound;
        it->second.probability_upper_bound = upper_bound;
        it->second.error_factor = error_factor;
    }
}

void FaultTreeAnalysisGenerator::addCommonCauseGroup(const std::string& group_id,
                                                      const std::vector<std::string>& event_ids,
                                                      double beta_factor) {
    impl_->common_cause_groups_[group_id] = event_ids;
    impl_->common_cause_beta_factors_[group_id] = beta_factor;

    for (const auto& event_id : event_ids) {
        auto it = impl_->basic_events_.find(event_id);
        if (it != impl_->basic_events_.end()) {
            it->second.is_common_cause = true;
            it->second.common_cause_group = group_id;
            it->second.beta_factor = beta_factor;
        }
    }
}

void FaultTreeAnalysisGenerator::linkEventToHazard(const std::string& event_id,
                                                    const std::string& hazard_id) {
    impl_->event_to_hazards_[event_id].push_back(hazard_id);
}

void FaultTreeAnalysisGenerator::linkEventToRequirement(const std::string& event_id,
                                                         const std::string& requirement_id) {
    impl_->event_to_requirements_[event_id].push_back(requirement_id);
}

void FaultTreeAnalysisGenerator::setSeverityCategory(SeverityCategory severity) {
    impl_->severity_ = severity;
}

void FaultTreeAnalysisGenerator::setMissionTime(double hours) {
    impl_->mission_time_ = hours;
}

void FaultTreeAnalysisGenerator::findCutSetsMOCUS(const std::string& event_id,
                                                   std::vector<std::set<std::string>>& cut_sets) const {
    auto basic_it = impl_->basic_events_.find(event_id);
    if (basic_it != impl_->basic_events_.end()) {
        cut_sets.push_back({event_id});
        return;
    }

    auto gate_it = impl_->gate_events_.find(event_id);
    if (gate_it == impl_->gate_events_.end()) {
        return;
    }

    const GateEvent& gate = gate_it->second;

    if (gate.input_ids.empty()) {
        return;
    }

    if (gate.gate_type == GateType::OR) {
        for (const auto& input_id : gate.input_ids) {
            std::vector<std::set<std::string>> input_cut_sets;
            findCutSetsMOCUS(input_id, input_cut_sets);
            for (const auto& cs : input_cut_sets) {
                cut_sets.push_back(cs);
            }
        }
    } else if (gate.gate_type == GateType::AND) {
        std::vector<std::set<std::string>> combined = {{}};

        for (const auto& input_id : gate.input_ids) {
            std::vector<std::set<std::string>> input_cut_sets;
            findCutSetsMOCUS(input_id, input_cut_sets);

            std::vector<std::set<std::string>> new_combined;
            for (const auto& existing : combined) {
                for (const auto& input_cs : input_cut_sets) {
                    std::set<std::string> merged = existing;
                    merged.insert(input_cs.begin(), input_cs.end());
                    new_combined.push_back(merged);
                }
            }
            combined = std::move(new_combined);
        }

        for (const auto& cs : combined) {
            cut_sets.push_back(cs);
        }
    } else if (gate.gate_type == GateType::VOTING) {
        uint32_t k = gate.voting_k;
        size_t n = gate.input_ids.size();

        if (k == 0 || k > n) {
            return;
        }

        std::vector<std::vector<std::set<std::string>>> all_input_cut_sets;
        for (const auto& input_id : gate.input_ids) {
            std::vector<std::set<std::string>> input_cut_sets;
            findCutSetsMOCUS(input_id, input_cut_sets);
            all_input_cut_sets.push_back(input_cut_sets);
        }

        std::vector<size_t> indices(n);
        std::iota(indices.begin(), indices.end(), 0);

        std::function<void(size_t, size_t, std::vector<size_t>&)> generateCombinations;
        generateCombinations = [&](size_t start, size_t depth, std::vector<size_t>& combo) {
            if (depth == k) {
                std::vector<std::set<std::string>> combined = {{}};
                for (size_t idx : combo) {
                    std::vector<std::set<std::string>> new_combined;
                    for (const auto& existing : combined) {
                        for (const auto& input_cs : all_input_cut_sets[idx]) {
                            std::set<std::string> merged = existing;
                            merged.insert(input_cs.begin(), input_cs.end());
                            new_combined.push_back(merged);
                        }
                    }
                    combined = std::move(new_combined);
                }
                for (const auto& cs : combined) {
                    cut_sets.push_back(cs);
                }
                return;
            }

            for (size_t i = start; i < n; ++i) {
                combo.push_back(i);
                generateCombinations(i + 1, depth + 1, combo);
                combo.pop_back();
            }
        };

        std::vector<size_t> combo;
        generateCombinations(0, 0, combo);
    } else if (gate.gate_type == GateType::XOR) {
        for (const auto& input_id : gate.input_ids) {
            std::vector<std::set<std::string>> input_cut_sets;
            findCutSetsMOCUS(input_id, input_cut_sets);
            for (const auto& cs : input_cut_sets) {
                cut_sets.push_back(cs);
            }
        }
    }
}

void FaultTreeAnalysisGenerator::absorbCutSets(std::vector<std::set<std::string>>& cut_sets) const {
    std::sort(cut_sets.begin(), cut_sets.end(),
              [](const std::set<std::string>& a, const std::set<std::string>& b) {
                  return a.size() < b.size();
              });

    std::vector<std::set<std::string>> minimal;

    for (const auto& cs : cut_sets) {
        bool is_superset = false;
        for (const auto& existing : minimal) {
            if (std::includes(cs.begin(), cs.end(), existing.begin(), existing.end())) {
                is_superset = true;
                break;
            }
        }
        if (!is_superset) {
            minimal.push_back(cs);
        }
    }

    cut_sets = std::move(minimal);
}

std::vector<MinimalCutSet> FaultTreeAnalysisGenerator::findMinimalCutSets(uint32_t max_order) const {
    if (!impl_->cut_sets_valid_) {
        impl_->cached_cut_sets_.clear();
        if (!impl_->top_event_id_.empty()) {
            findCutSetsMOCUS(impl_->top_event_id_, impl_->cached_cut_sets_);
            absorbCutSets(impl_->cached_cut_sets_);
        }
        impl_->cut_sets_valid_ = true;
    }

    std::vector<MinimalCutSet> result;
    uint64_t index = 1;

    for (const auto& cs : impl_->cached_cut_sets_) {
        if (cs.size() > max_order) {
            continue;
        }

        MinimalCutSet mcs;
        mcs.cut_set_id = "MCS_" + std::to_string(index++);
        mcs.basic_events = std::vector<std::string>(cs.begin(), cs.end());
        mcs.order = static_cast<uint32_t>(cs.size());
        mcs.probability = calculateCutSetProbability(cs);
        mcs.is_single_point_failure = (mcs.order == 1);

        mcs.contains_common_cause = false;
        for (const auto& event_id : cs) {
            auto it = impl_->basic_events_.find(event_id);
            if (it != impl_->basic_events_.end() && it->second.is_common_cause) {
                mcs.contains_common_cause = true;
                mcs.common_cause_groups.push_back(it->second.common_cause_group);
            }
        }

        result.push_back(mcs);
    }

    std::sort(result.begin(), result.end(),
              [](const MinimalCutSet& a, const MinimalCutSet& b) {
                  return a.probability > b.probability;
              });

    return result;
}

std::vector<MinimalCutSet> FaultTreeAnalysisGenerator::findDominantCutSets(double threshold) const {
    auto all_cut_sets = findMinimalCutSets();
    std::vector<MinimalCutSet> dominant;

    for (const auto& mcs : all_cut_sets) {
        if (mcs.probability >= threshold) {
            dominant.push_back(mcs);
        }
    }

    return dominant;
}

double FaultTreeAnalysisGenerator::calculateCutSetProbability(const std::set<std::string>& cut_set) const {
    double prob = 1.0;
    for (const auto& event_id : cut_set) {
        auto it = impl_->basic_events_.find(event_id);
        if (it != impl_->basic_events_.end()) {
            prob *= it->second.probability;
        }
    }
    return prob;
}

double FaultTreeAnalysisGenerator::calculateEventProbability(const std::string& event_id) const {
    auto basic_it = impl_->basic_events_.find(event_id);
    if (basic_it != impl_->basic_events_.end()) {
        return basic_it->second.probability;
    }

    auto gate_it = impl_->gate_events_.find(event_id);
    if (gate_it == impl_->gate_events_.end()) {
        return 0.0;
    }

    const GateEvent& gate = gate_it->second;

    if (gate.input_ids.empty()) {
        return 0.0;
    }

    double result = 0.0;

    switch (gate.gate_type) {
        case GateType::AND: {
            result = 1.0;
            for (const auto& input_id : gate.input_ids) {
                result *= calculateEventProbability(input_id);
            }
            break;
        }
        case GateType::OR: {
            result = 1.0;
            for (const auto& input_id : gate.input_ids) {
                double p = calculateEventProbability(input_id);
                result *= (1.0 - p);
            }
            result = 1.0 - result;
            break;
        }
        case GateType::VOTING: {
            uint32_t k = gate.voting_k;
            size_t n = gate.input_ids.size();
            if (k == 0) {
                result = 1.0;
                break;
            }
            if (k > n) {
                result = 0.0;
                break;
            }

            std::vector<double> probs;
            for (const auto& input_id : gate.input_ids) {
                probs.push_back(calculateEventProbability(input_id));
            }

            std::vector<double> failure_distribution(n + 1, 0.0);
            failure_distribution[0] = 1.0;
            size_t processed = 0;
            for (double probability : probs) {
                ++processed;
                for (size_t failures = processed; failures > 0; --failures) {
                    failure_distribution[failures] =
                        failure_distribution[failures] * (1.0 - probability) +
                        failure_distribution[failures - 1] * probability;
                }
                failure_distribution[0] *= (1.0 - probability);
            }

            result = 0.0;
            for (size_t failures = k; failures <= n; ++failures) {
                result += failure_distribution[failures];
            }
            break;
        }
        case GateType::XOR: {
            for (const auto& input_id : gate.input_ids) {
                result += calculateEventProbability(input_id);
            }
            break;
        }
        case GateType::INHIBIT: {
            if (!gate.input_ids.empty()) {
                result = calculateEventProbability(gate.input_ids[0]) * gate.conditioning_probability;
            }
            break;
        }
        default:
            result = 0.0;
            break;
    }

    return result;
}

double FaultTreeAnalysisGenerator::computeTopEventProbability() const {
    return computeTopEventProbabilityExact();
}

double FaultTreeAnalysisGenerator::computeTopEventProbabilityRareEvent() const {
    auto cut_sets = findMinimalCutSets();

    double probability = 0.0;
    for (const auto& mcs : cut_sets) {
        probability += mcs.probability;
    }

    return std::min(probability, 1.0);
}

double FaultTreeAnalysisGenerator::computeTopEventProbabilityExact() const {
    if (impl_->top_event_id_.empty()) {
        return 0.0;
    }
    return calculateEventProbability(impl_->top_event_id_);
}

std::map<std::string, ImportanceMeasures> FaultTreeAnalysisGenerator::computeImportanceMeasures() const {
    std::map<std::string, ImportanceMeasures> measures;

    double top_prob = computeTopEventProbability();
    auto cut_sets = findMinimalCutSets();

    for (const auto& [event_id, event] : impl_->basic_events_) {
        ImportanceMeasures im;
        im.event_id = event_id;

        double fv_numerator = 0.0;
        im.cut_set_count = 0;

        for (const auto& mcs : cut_sets) {
            bool contains_event = std::find(mcs.basic_events.begin(), mcs.basic_events.end(),
                                           event_id) != mcs.basic_events.end();
            if (contains_event) {
                fv_numerator += mcs.probability;
                im.cut_set_count++;
            }
        }

        im.fussell_vesely = (top_prob > 0) ? (fv_numerator / top_prob) : 0.0;

        double prob_q1 = 0.0;
        double prob_q0 = 0.0;

        for (const auto& mcs : cut_sets) {
            bool contains_event = std::find(mcs.basic_events.begin(), mcs.basic_events.end(),
                                           event_id) != mcs.basic_events.end();

            if (contains_event) {
                double other_prob = mcs.probability / event.probability;
                prob_q1 += other_prob;
            } else {
                prob_q0 += mcs.probability;
            }
        }

        double top_q1 = prob_q1 + prob_q0;
        double top_q0 = prob_q0;

        im.birnbaum = top_q1 - top_q0;
        im.criticality = im.birnbaum * event.probability;

        im.risk_achievement_worth = (top_prob > 0) ? (top_q1 / top_prob) : 0.0;
        im.risk_reduction_worth = (top_q0 > 0) ? (top_prob / top_q0) : 0.0;

        measures[event_id] = im;
    }

    return measures;
}

std::vector<std::pair<std::string, double>> FaultTreeAnalysisGenerator::rankBasicEventsByImportance() const {
    auto measures = computeImportanceMeasures();

    std::vector<std::pair<std::string, double>> ranked;
    for (const auto& [event_id, im] : measures) {
        ranked.push_back({event_id, im.fussell_vesely});
    }

    std::sort(ranked.begin(), ranked.end(),
              [](const auto& a, const auto& b) { return a.second > b.second; });

    return ranked;
}

UncertaintyResults FaultTreeAnalysisGenerator::analyzeUncertainty(uint64_t num_samples) const {
    UncertaintyResults results;
    results.monte_carlo_samples = num_samples;

    std::random_device rd;
    std::mt19937 gen(rd());

    std::vector<double> samples;
    samples.reserve(num_samples);

    for (uint64_t i = 0; i < num_samples; ++i) {
        for (auto& [event_id, event] : impl_->basic_events_) {
            double lower = event.probability_lower_bound;
            double upper = event.probability_upper_bound;

            if (lower <= 0 || upper <= 0) {
                lower = event.probability / event.error_factor;
                upper = event.probability * event.error_factor;
            }

            if (event.distribution == DistributionType::LOGNORMAL && lower > 0 && upper > 0) {
                double mean_ln = std::log(event.probability);
                double sigma_ln = std::log(event.error_factor) / 1.645;

                std::lognormal_distribution<> dist(mean_ln, sigma_ln);
                const_cast<BasicEvent&>(event).probability = dist(gen);
            } else if (lower < upper) {
                std::uniform_real_distribution<> dist(lower, upper);
                const_cast<BasicEvent&>(event).probability = dist(gen);
            }
        }

        double sample_prob = computeTopEventProbabilityRareEvent();
        samples.push_back(sample_prob);
    }

    std::sort(samples.begin(), samples.end());

    results.percentile_5 = samples[static_cast<size_t>(0.05 * num_samples)];
    results.median_probability = samples[num_samples / 2];
    results.percentile_95 = samples[static_cast<size_t>(0.95 * num_samples)];

    results.mean_probability = std::accumulate(samples.begin(), samples.end(), 0.0) / num_samples;

    double sq_sum = 0.0;
    for (double s : samples) {
        sq_sum += (s - results.mean_probability) * (s - results.mean_probability);
    }
    results.std_deviation = std::sqrt(sq_sum / num_samples);

    results.error_factor = (results.percentile_95 > 0 && results.percentile_5 > 0)
                           ? std::sqrt(results.percentile_95 / results.percentile_5)
                           : 3.0;

    size_t num_bins = 50;
    double min_val = samples.front();
    double max_val = samples.back();
    double bin_width = (max_val - min_val) / num_bins;

    results.probability_distribution.resize(num_bins);
    for (size_t i = 0; i < num_bins; ++i) {
        double bin_center = min_val + (i + 0.5) * bin_width;
        size_t count = std::count_if(samples.begin(), samples.end(),
                                      [&](double s) {
                                          return s >= min_val + i * bin_width &&
                                                 s < min_val + (i + 1) * bin_width;
                                      });
        results.probability_distribution[i] = {bin_center, static_cast<double>(count) / num_samples};
    }

    return results;
}

FTAResults FaultTreeAnalysisGenerator::analyze() {
    auto start_time = std::chrono::steady_clock::now();

    FTAResults results;
    results.analysis_id = "FTA_" + impl_->system_name_ + "_" +
                          std::to_string(std::chrono::system_clock::now().time_since_epoch().count());

    auto now = std::chrono::system_clock::now();
    auto time_t_now = std::chrono::system_clock::to_time_t(now);
    std::stringstream ss;
    ss << std::put_time(std::localtime(&time_t_now), "%Y-%m-%d %H:%M:%S");
    results.analysis_date = ss.str();

    results.system_name = impl_->system_name_;
    results.top_event_id = impl_->top_event_id_;

    auto top_it = impl_->gate_events_.find(impl_->top_event_id_);
    if (top_it != impl_->gate_events_.end()) {
        results.top_event_description = top_it->second.description;
    }

    results.top_event_probability = computeTopEventProbabilityRareEvent();
    results.top_event_failure_rate = results.top_event_probability / impl_->mission_time_;

    results.minimal_cut_sets = findMinimalCutSets();
    results.total_cut_sets = results.minimal_cut_sets.size();

    results.single_point_failures = 0;
    for (const auto& mcs : results.minimal_cut_sets) {
        if (mcs.is_single_point_failure) {
            results.single_point_failures++;
        }
    }

    results.importance_measures = computeImportanceMeasures();
    results.ranked_basic_events = rankBasicEventsByImportance();

    results.severity = impl_->severity_;
    results.probability_requirement = severityToProbabilityRequirement(impl_->severity_);
    results.meets_requirement = results.top_event_probability <= results.probability_requirement;

    if (results.meets_requirement) {
        results.compliance_statement = "The top event probability of " +
                                       formatProbability(results.top_event_probability) +
                                       " meets the " + severityToString(impl_->severity_) +
                                       " requirement of " +
                                       formatProbability(results.probability_requirement) +
                                       " per flight hour.";
    } else {
        results.compliance_statement = "WARNING: The top event probability of " +
                                       formatProbability(results.top_event_probability) +
                                       " EXCEEDS the " + severityToString(impl_->severity_) +
                                       " requirement of " +
                                       formatProbability(results.probability_requirement) +
                                       " per flight hour. Mitigation required.";
    }

    results.independent_failure_probability = 0.0;
    results.common_cause_failure_probability = 0.0;
    for (const auto& mcs : results.minimal_cut_sets) {
        if (mcs.contains_common_cause) {
            results.common_cause_failure_probability += mcs.probability;
        } else {
            results.independent_failure_probability += mcs.probability;
        }
    }
    results.common_cause_fraction = (results.top_event_probability > 0)
                                     ? results.common_cause_failure_probability / results.top_event_probability
                                     : 0.0;

    for (const auto& mcs : results.minimal_cut_sets) {
        results.dominant_cut_sets.push_back({mcs.cut_set_id, mcs.probability});
    }

    std::set<std::string> all_hazards;
    std::set<std::string> all_requirements;

    for (const auto& [event_id, hazards] : impl_->event_to_hazards_) {
        for (const auto& h : hazards) {
            all_hazards.insert(h);
        }
    }
    for (const auto& [event_id, reqs] : impl_->event_to_requirements_) {
        for (const auto& r : reqs) {
            all_requirements.insert(r);
        }
    }

    results.traced_hazards = std::vector<std::string>(all_hazards.begin(), all_hazards.end());
    results.traced_requirements = std::vector<std::string>(all_requirements.begin(), all_requirements.end());

    results.calculation_method = "MOCUS algorithm with rare event approximation";

    auto end_time = std::chrono::steady_clock::now();
    results.computation_time_seconds =
        std::chrono::duration<double>(end_time - start_time).count();

    return results;
}

FTAResults FaultTreeAnalysisGenerator::analyzeWithMonteCarlo(uint64_t num_samples) {
    FTAResults results = analyze();
    results.uncertainty = analyzeUncertainty(num_samples);
    results.top_event_probability_lower = results.uncertainty.percentile_5;
    results.top_event_probability_upper = results.uncertainty.percentile_95;
    results.calculation_method = "MOCUS algorithm with Monte Carlo uncertainty analysis (" +
                                 std::to_string(num_samples) + " samples)";
    return results;
}

std::string FaultTreeAnalysisGenerator::generateFaultTreeSVG(int width, int height) const {
    std::stringstream svg;

    if (impl_->gate_events_.empty() && impl_->basic_events_.empty()) {
        svg << "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n";
        svg << "<svg xmlns=\"http://www.w3.org/2000/svg\" viewBox=\"0 0 400 200\">\n";
        svg << "<text x=\"200\" y=\"100\" text-anchor=\"middle\" "
            << "font-family=\"Arial\" font-size=\"14\">No fault tree events defined</text>\n";
        svg << "</svg>\n";
        return svg.str();
    }

    const int node_width = 140;
    const int node_height = 75;
    const int gate_size = 50;
    const int vertical_spacing = 140;
    const int horizontal_spacing = 160;

    std::map<std::string, std::pair<int, int>> positions;
    std::map<int, int> level_counts;
    std::map<int, int> level_current;

    std::function<void(const std::string&, int)> countNodes;
    countNodes = [this, &countNodes, &level_counts](const std::string& event_id, int level) {
        level_counts[level]++;
        auto gate_it = impl_->gate_events_.find(event_id);
        if (gate_it != impl_->gate_events_.end()) {
            for (const auto& child_id : gate_it->second.input_ids) {
                countNodes(child_id, level + 1);
            }
        }
    };

    if (!impl_->top_event_id_.empty()) {
        countNodes(impl_->top_event_id_, 0);
    }

    int max_level = 0;
    int max_width_count = 0;
    for (const auto& [level, count] : level_counts) {
        max_level = std::max(max_level, level);
        max_width_count = std::max(max_width_count, count);
    }

    int actual_width = std::max(width, max_width_count * (node_width + horizontal_spacing) + 100);
    int actual_height = std::max(height, (max_level + 1) * vertical_spacing + 300);

    std::function<void(const std::string&, int)> assignPositions;
    assignPositions = [this, &assignPositions, &positions, &level_counts, &level_current,
                       node_width, horizontal_spacing, vertical_spacing, actual_width]
                      (const std::string& event_id, int level) {
        if (positions.find(event_id) != positions.end()) {
            return;
        }

        int count_at_level = level_counts[level];
        int current_index = level_current[level]++;

        int total_width = count_at_level * (node_width + horizontal_spacing) - horizontal_spacing;
        int start_x = (actual_width - total_width) / 2;

        int x = start_x + current_index * (node_width + horizontal_spacing) + node_width / 2;
        int y = 100 + level * vertical_spacing;
        positions[event_id] = {x, y};

        auto gate_it = impl_->gate_events_.find(event_id);
        if (gate_it != impl_->gate_events_.end()) {
            for (const auto& child_id : gate_it->second.input_ids) {
                assignPositions(child_id, level + 1);
            }
        }
    };

    if (!impl_->top_event_id_.empty()) {
        assignPositions(impl_->top_event_id_, 0);
    }

    svg << "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n";
    svg << "<svg xmlns=\"http://www.w3.org/2000/svg\" viewBox=\"0 0 "
        << actual_width << " " << actual_height << "\">\n";

    svg << "<defs>\n";

    svg << "  <linearGradient id=\"topEventGrad\" x1=\"0%\" y1=\"0%\" x2=\"0%\" y2=\"100%\">\n";
    svg << "    <stop offset=\"0%\" style=\"stop-color:#c0392b\"/>\n";
    svg << "    <stop offset=\"100%\" style=\"stop-color:#922b21\"/>\n";
    svg << "  </linearGradient>\n";

    svg << "  <linearGradient id=\"intEventGrad\" x1=\"0%\" y1=\"0%\" x2=\"0%\" y2=\"100%\">\n";
    svg << "    <stop offset=\"0%\" style=\"stop-color:#f39c12\"/>\n";
    svg << "    <stop offset=\"100%\" style=\"stop-color:#d68910\"/>\n";
    svg << "  </linearGradient>\n";

    svg << "  <linearGradient id=\"basicEventGrad\" x1=\"0%\" y1=\"0%\" x2=\"0%\" y2=\"100%\">\n";
    svg << "    <stop offset=\"0%\" style=\"stop-color:#27ae60\"/>\n";
    svg << "    <stop offset=\"100%\" style=\"stop-color:#1e8449\"/>\n";
    svg << "  </linearGradient>\n";

    svg << "  <linearGradient id=\"andGateGrad\" x1=\"0%\" y1=\"0%\" x2=\"0%\" y2=\"100%\">\n";
    svg << "    <stop offset=\"0%\" style=\"stop-color:#3498db\"/>\n";
    svg << "    <stop offset=\"100%\" style=\"stop-color:#2980b9\"/>\n";
    svg << "  </linearGradient>\n";

    svg << "  <linearGradient id=\"orGateGrad\" x1=\"0%\" y1=\"0%\" x2=\"0%\" y2=\"100%\">\n";
    svg << "    <stop offset=\"0%\" style=\"stop-color:#9b59b6\"/>\n";
    svg << "    <stop offset=\"100%\" style=\"stop-color:#8e44ad\"/>\n";
    svg << "  </linearGradient>\n";

    svg << "  <filter id=\"dropShadow\" x=\"-20%\" y=\"-20%\" width=\"140%\" height=\"140%\">\n";
    svg << "    <feDropShadow dx=\"2\" dy=\"2\" stdDeviation=\"2\" flood-opacity=\"0.3\"/>\n";
    svg << "  </filter>\n";

    svg << "</defs>\n";

    svg << "<rect x=\"0\" y=\"0\" width=\"" << actual_width << "\" height=\"70\" fill=\"#2c3e50\"/>\n";
    svg << "<text x=\"" << actual_width / 2 << "\" y=\"30\" text-anchor=\"middle\" "
        << "font-family=\"Arial\" font-size=\"20\" font-weight=\"bold\" fill=\"white\">"
        << "Fault Tree Analysis (FTA)</text>\n";
    svg << "<text x=\"" << actual_width / 2 << "\" y=\"55\" text-anchor=\"middle\" "
        << "font-family=\"Arial\" font-size=\"14\" fill=\"#ecf0f1\">"
        << impl_->system_name_ << " | ARP4761 Compliant</text>\n";

    for (const auto& [event_id, gate] : impl_->gate_events_) {
        auto pos_it = positions.find(event_id);
        if (pos_it == positions.end()) continue;

        int parent_x = pos_it->second.first;
        int parent_y = pos_it->second.second;

        if (!gate.input_ids.empty()) {
            int gate_y = parent_y + node_height / 2 + 20;

            for (const auto& child_id : gate.input_ids) {
                auto child_it = positions.find(child_id);
                if (child_it == positions.end()) continue;

                int child_x = child_it->second.first;
                int child_y = child_it->second.second;

                svg << "<path d=\"M" << parent_x << "," << (parent_y + node_height / 2)
                    << " L" << parent_x << "," << gate_y
                    << " L" << child_x << "," << gate_y
                    << " L" << child_x << "," << (child_y - node_height / 2)
                    << "\" stroke=\"#333\" stroke-width=\"2\" fill=\"none\"/>\n";
            }
        }
    }

    for (const auto& [event_id, gate] : impl_->gate_events_) {
        if (gate.input_ids.empty()) continue;

        auto pos_it = positions.find(event_id);
        if (pos_it == positions.end()) continue;

        int gate_x = pos_it->second.first;
        int gate_y = pos_it->second.second + node_height / 2 + 20;

        std::string gate_gradient;
        std::string gate_label;

        switch (gate.gate_type) {
            case GateType::AND:
                gate_gradient = "url(#andGateGrad)";
                gate_label = "AND";
                svg << "<path d=\"M" << (gate_x - gate_size / 2) << "," << gate_y
                    << " L" << (gate_x - gate_size / 2) << "," << (gate_y + gate_size * 0.6)
                    << " L" << (gate_x + gate_size / 2) << "," << (gate_y + gate_size * 0.6)
                    << " L" << (gate_x + gate_size / 2) << "," << gate_y
                    << " A" << (gate_size / 2) << "," << (gate_size / 2) << " 0 0 0 "
                    << (gate_x - gate_size / 2) << "," << gate_y
                    << "\" fill=\"" << gate_gradient << "\" stroke=\"#333\" stroke-width=\"2\"/>\n";
                break;
            case GateType::OR:
                gate_gradient = "url(#orGateGrad)";
                gate_label = "OR";
                svg << "<path d=\"M" << (gate_x - gate_size / 2) << "," << (gate_y + gate_size * 0.6)
                    << " Q" << gate_x << "," << gate_y << " " << (gate_x + gate_size / 2) << "," << (gate_y + gate_size * 0.6)
                    << " Q" << gate_x << "," << (gate_y + gate_size * 0.9) << " "
                    << (gate_x - gate_size / 2) << "," << (gate_y + gate_size * 0.6)
                    << "\" fill=\"" << gate_gradient << "\" stroke=\"#333\" stroke-width=\"2\"/>\n";
                break;
            case GateType::VOTING:
                gate_gradient = "url(#andGateGrad)";
                gate_label = std::to_string(gate.voting_k) + "/" + std::to_string(gate.voting_n);
                svg << "<rect x=\"" << (gate_x - gate_size / 2) << "\" y=\"" << gate_y
                    << "\" width=\"" << gate_size << "\" height=\"" << (gate_size * 0.5)
                    << "\" rx=\"5\" fill=\"" << gate_gradient << "\" stroke=\"#333\" stroke-width=\"2\"/>\n";
                break;
            default:
                gate_gradient = "url(#andGateGrad)";
                gate_label = gateTypeToSymbol(gate.gate_type);
                svg << "<rect x=\"" << (gate_x - gate_size / 2) << "\" y=\"" << gate_y
                    << "\" width=\"" << gate_size << "\" height=\"" << (gate_size * 0.5)
                    << "\" rx=\"5\" fill=\"" << gate_gradient << "\" stroke=\"#333\" stroke-width=\"2\"/>\n";
                break;
        }

        svg << "<text x=\"" << gate_x << "\" y=\"" << (gate_y + gate_size * 0.35)
            << "\" text-anchor=\"middle\" font-family=\"Arial\" font-size=\"11\" "
            << "font-weight=\"bold\" fill=\"white\">" << gate_label << "</text>\n";
    }

    for (const auto& [event_id, gate] : impl_->gate_events_) {
        auto pos_it = positions.find(event_id);
        if (pos_it == positions.end()) continue;

        int x = pos_it->second.first;
        int y = pos_it->second.second;

        std::string fill_url = (gate.event_type == EventType::TOP) ? "url(#topEventGrad)" : "url(#intEventGrad)";

        svg << "<rect x=\"" << (x - node_width / 2) << "\" y=\"" << (y - node_height / 2)
            << "\" width=\"" << node_width << "\" height=\"" << node_height
            << "\" rx=\"5\" fill=\"" << fill_url << "\" stroke=\"#333\" stroke-width=\"2\" "
            << "filter=\"url(#dropShadow)\"/>\n";

        std::string display_name = gate.name;
        if (display_name.length() > 18) {
            display_name = display_name.substr(0, 15) + "...";
        }

        svg << "<text x=\"" << x << "\" y=\"" << (y - 10) << "\" text-anchor=\"middle\" "
            << "font-family=\"Arial\" font-size=\"10\" font-weight=\"bold\" fill=\"white\">"
            << display_name << "</text>\n";

        svg << "<text x=\"" << x << "\" y=\"" << (y + 10) << "\" text-anchor=\"middle\" "
            << "font-family=\"Arial\" font-size=\"9\" fill=\"#ecf0f1\">"
            << event_id << "</text>\n";
    }

    for (const auto& [event_id, basic] : impl_->basic_events_) {
        auto pos_it = positions.find(event_id);
        if (pos_it == positions.end()) continue;

        int x = pos_it->second.first;
        int y = pos_it->second.second;
        int radius = node_height / 2 - 5;

        svg << "<circle cx=\"" << x << "\" cy=\"" << y << "\" r=\"" << radius
            << "\" fill=\"url(#basicEventGrad)\" stroke=\"#333\" stroke-width=\"2\" "
            << "filter=\"url(#dropShadow)\"/>\n";

        std::string display_name = basic.name;
        if (display_name.length() > 12) {
            display_name = display_name.substr(0, 9) + "...";
        }

        svg << "<text x=\"" << x << "\" y=\"" << (y - 5) << "\" text-anchor=\"middle\" "
            << "font-family=\"Arial\" font-size=\"9\" font-weight=\"bold\" fill=\"white\">"
            << display_name << "</text>\n";

        svg << "<text x=\"" << x << "\" y=\"" << (y + 10) << "\" text-anchor=\"middle\" "
            << "font-family=\"Arial\" font-size=\"8\" fill=\"#ecf0f1\">"
            << formatProbability(basic.probability) << "</text>\n";
    }

    int legend_y = actual_height - 100;
    svg << "<rect x=\"20\" y=\"" << legend_y << "\" width=\"400\" height=\"90\" "
        << "fill=\"#f8f9fa\" stroke=\"#333\" stroke-width=\"1\" rx=\"5\"/>\n";
    svg << "<text x=\"30\" y=\"" << (legend_y + 20) << "\" font-family=\"Arial\" "
        << "font-size=\"12\" font-weight=\"bold\">Legend (SAE ARP4761 Symbols)</text>\n";

    svg << "<rect x=\"30\" y=\"" << (legend_y + 30) << "\" width=\"20\" height=\"15\" "
        << "fill=\"url(#topEventGrad)\"/>\n";
    svg << "<text x=\"55\" y=\"" << (legend_y + 42) << "\" font-family=\"Arial\" "
        << "font-size=\"10\">Top/Intermediate Event</text>\n";

    svg << "<circle cx=\"190\" cy=\"" << (legend_y + 37) << "\" r=\"8\" "
        << "fill=\"url(#basicEventGrad)\"/>\n";
    svg << "<text x=\"205\" y=\"" << (legend_y + 42) << "\" font-family=\"Arial\" "
        << "font-size=\"10\">Basic Event</text>\n";

    svg << "<path d=\"M30," << (legend_y + 55) << " L30," << (legend_y + 72)
        << " L50," << (legend_y + 72) << " L50," << (legend_y + 55)
        << " A10,10 0 0 0 30," << (legend_y + 55)
        << "\" fill=\"url(#andGateGrad)\" stroke=\"#333\"/>\n";
    svg << "<text x=\"55\" y=\"" << (legend_y + 67) << "\" font-family=\"Arial\" "
        << "font-size=\"10\">AND Gate</text>\n";

    svg << "<path d=\"M170," << (legend_y + 72) << " Q190," << (legend_y + 55)
        << " 210," << (legend_y + 72) << " Q190," << (legend_y + 80)
        << " 170," << (legend_y + 72)
        << "\" fill=\"url(#orGateGrad)\" stroke=\"#333\"/>\n";
    svg << "<text x=\"220\" y=\"" << (legend_y + 67) << "\" font-family=\"Arial\" "
        << "font-size=\"10\">OR Gate</text>\n";

    double top_prob = computeTopEventProbability();
    svg << "<text x=\"" << (actual_width - 30) << "\" y=\"" << (legend_y + 30) << "\" "
        << "text-anchor=\"end\" font-family=\"Arial\" font-size=\"11\" fill=\"#333\">"
        << "Top Event Probability: " << formatProbability(top_prob) << " /fh</text>\n";

    auto cut_sets = findMinimalCutSets(3);
    svg << "<text x=\"" << (actual_width - 30) << "\" y=\"" << (legend_y + 50) << "\" "
        << "text-anchor=\"end\" font-family=\"Arial\" font-size=\"11\" fill=\"#333\">"
        << "Minimal Cut Sets: " << cut_sets.size() << "</text>\n";

    uint64_t spf = 0;
    for (const auto& mcs : cut_sets) {
        if (mcs.is_single_point_failure) spf++;
    }
    svg << "<text x=\"" << (actual_width - 30) << "\" y=\"" << (legend_y + 70) << "\" "
        << "text-anchor=\"end\" font-family=\"Arial\" font-size=\"11\" fill=\""
        << (spf > 0 ? "#c0392b" : "#27ae60") << "\">"
        << "Single Point Failures: " << spf << "</text>\n";

    svg << "</svg>\n";

    return svg.str();
}

std::string FaultTreeAnalysisGenerator::generateFaultTreeDOT() const {
    std::stringstream dot;

    dot << "digraph FaultTree {\n";
    dot << "  graph [rankdir=TB, splines=ortho, nodesep=0.8, ranksep=1.0];\n";
    dot << "  node [shape=box, style=filled, fontname=\"Arial\", fontsize=10];\n";
    dot << "  edge [arrowhead=none];\n\n";

    dot << "  // Title\n";
    dot << "  labelloc=\"t\";\n";
    dot << "  label=\"Fault Tree Analysis: " << impl_->system_name_ << "\\nARP4761 Compliant\";\n";
    dot << "  fontname=\"Arial\";\n";
    dot << "  fontsize=16;\n\n";

    dot << "  // Gate Events\n";
    for (const auto& [event_id, gate] : impl_->gate_events_) {
        std::string color = (gate.event_type == EventType::TOP) ? "#c0392b" : "#f39c12";
        dot << "  " << event_id << " [label=\"" << gate.name << "\\n" << event_id
            << "\", fillcolor=\"" << color << "\", fontcolor=white];\n";

        if (!gate.input_ids.empty()) {
            std::string gate_node = event_id + "_gate";
            std::string gate_shape = (gate.gate_type == GateType::AND) ? "invhouse" :
                                     (gate.gate_type == GateType::OR) ? "invtriangle" : "diamond";
            std::string gate_label = gateTypeToSymbol(gate.gate_type);
            if (gate.gate_type == GateType::VOTING) {
                gate_label = std::to_string(gate.voting_k) + "/" + std::to_string(gate.voting_n);
            }
            dot << "  " << gate_node << " [label=\"" << gate_label
                << "\", shape=" << gate_shape << ", fillcolor=\"#3498db\", fontcolor=white, width=0.5, height=0.4];\n";

            dot << "  " << event_id << " -> " << gate_node << ";\n";
            for (const auto& input_id : gate.input_ids) {
                dot << "  " << gate_node << " -> " << input_id << ";\n";
            }
        }
    }

    dot << "\n  // Basic Events\n";
    for (const auto& [event_id, basic] : impl_->basic_events_) {
        dot << "  " << event_id << " [label=\"" << basic.name << "\\n"
            << formatProbability(basic.probability)
            << "\", shape=circle, fillcolor=\"#27ae60\", fontcolor=white, width=1.2];\n";
    }

    dot << "}\n";

    return dot.str();
}

bool FaultTreeAnalysisGenerator::exportFaultTreePNG(const std::string& filepath) const {
    std::string dot_content = generateFaultTreeDOT();
    std::string temp_dot = filepath + ".dot";

    std::ofstream dot_file(temp_dot);
    if (!dot_file) return false;
    dot_file << dot_content;
    dot_file.close();

    std::string cmd = "dot -Tpng " + temp_dot + " -o " + filepath + " 2>/dev/null";
    int result = std::system(cmd.c_str());

    std::remove(temp_dot.c_str());

    return (result == 0);
}

bool FaultTreeAnalysisGenerator::exportFaultTreePDF(const std::string& filepath) const {
    std::string dot_content = generateFaultTreeDOT();
    std::string temp_dot = filepath + ".dot";

    std::ofstream dot_file(temp_dot);
    if (!dot_file) return false;
    dot_file << dot_content;
    dot_file.close();

    std::string cmd = "dot -Tpdf " + temp_dot + " -o " + filepath + " 2>/dev/null";
    int result = std::system(cmd.c_str());

    std::remove(temp_dot.c_str());

    return (result == 0);
}

std::string FaultTreeAnalysisGenerator::generateARP4761Report(const FTAResults& results,
                                                               const FTAReportConfig& config) const {
    std::stringstream report;

    report << "================================================================================\n";
    report << "                    FAULT TREE ANALYSIS (FTA) REPORT\n";
    report << "                         ARP4761 / ARP4754A Compliant\n";
    report << "================================================================================\n\n";

    report << "Document Number: " << config.document_number << "\n";
    report << "Revision: " << config.revision << "\n";
    report << "Title: " << config.title << "\n";
    report << "Author: " << config.author << "\n";
    report << "Approver: " << config.approver << "\n";
    report << "Analysis Date: " << results.analysis_date << "\n";
    report << "System: " << results.system_name << "\n\n";

    report << "--------------------------------------------------------------------------------\n";
    report << "1. EXECUTIVE SUMMARY\n";
    report << "--------------------------------------------------------------------------------\n\n";

    report << "Top Event: " << results.top_event_id << "\n";
    report << "Description: " << results.top_event_description << "\n\n";

    report << "Severity Classification: " << severityToString(results.severity) << "\n";
    report << "Probability Requirement: " << formatProbability(results.probability_requirement)
           << " per flight hour\n";
    report << "Calculated Probability: " << formatProbability(results.top_event_probability)
           << " per flight hour\n\n";

    if (results.meets_requirement) {
        report << "COMPLIANCE STATUS: MEETS REQUIREMENT\n\n";
    } else {
        report << "*** COMPLIANCE STATUS: DOES NOT MEET REQUIREMENT ***\n";
        report << "*** MITIGATION ACTIONS REQUIRED ***\n\n";
    }

    report << results.compliance_statement << "\n\n";

    report << "Key Findings:\n";
    report << "  Total Minimal Cut Sets: " << results.total_cut_sets << "\n";
    report << "  Single Point Failures: " << results.single_point_failures << "\n";
    report << "  Common Cause Fraction: " << std::fixed << std::setprecision(2)
           << (results.common_cause_fraction * 100) << "%\n\n";

    report << "--------------------------------------------------------------------------------\n";
    report << "2. ANALYSIS METHODOLOGY\n";
    report << "--------------------------------------------------------------------------------\n\n";

    report << "This Fault Tree Analysis was conducted in accordance with:\n";
    report << "  SAE ARP4761: Guidelines and Methods for Conducting the Safety\n";
    report << "               Assessment Process on Civil Airborne Systems and Equipment\n";
    report << "  SAE ARP4754A: Guidelines for Development of Civil Aircraft and Systems\n\n";

    report << "Calculation Method: " << results.calculation_method << "\n";
    report << "Computation Time: " << std::fixed << std::setprecision(3)
           << results.computation_time_seconds << " seconds\n\n";

    report << "The analysis uses the Method of Obtaining Cut Sets (MOCUS) algorithm to\n";
    report << "determine minimal cut sets, followed by probability calculation using the\n";
    report << "rare event approximation for independent failure combinations.\n\n";

    if (config.include_cut_sets) {
        report << "--------------------------------------------------------------------------------\n";
        report << "3. MINIMAL CUT SET ANALYSIS\n";
        report << "--------------------------------------------------------------------------------\n\n";

        report << "Minimal cut sets represent the smallest combinations of basic events that,\n";
        report << "if all occur simultaneously, will cause the top event to occur.\n\n";

        uint32_t displayed = 0;
        for (const auto& mcs : results.minimal_cut_sets) {
            if (displayed >= config.max_cut_sets_displayed) {
                report << "... and " << (results.total_cut_sets - displayed) << " additional cut sets\n";
                break;
            }
            if (mcs.order > config.max_cut_set_order) continue;

            report << mcs.cut_set_id << " (Order " << mcs.order << "): "
                   << formatProbability(mcs.probability) << "\n";
            report << "  Events: ";
            for (size_t i = 0; i < mcs.basic_events.size(); ++i) {
                if (i > 0) report << " AND ";
                report << mcs.basic_events[i];
            }
            report << "\n";

            if (mcs.is_single_point_failure) {
                report << "  *** SINGLE POINT FAILURE ***\n";
            }
            if (mcs.contains_common_cause) {
                report << "  Contains common cause events from group(s): ";
                for (const auto& g : mcs.common_cause_groups) {
                    report << g << " ";
                }
                report << "\n";
            }
            report << "\n";
            displayed++;
        }
        report << "\n";

        report << "Cut Set Order Distribution:\n";
        std::map<uint32_t, uint64_t> order_dist;
        for (const auto& mcs : results.minimal_cut_sets) {
            order_dist[mcs.order]++;
        }
        for (const auto& [order, count] : order_dist) {
            report << "  Order " << order << ": " << count << " cut sets\n";
        }
        report << "\n";
    }

    if (config.include_importance) {
        report << "--------------------------------------------------------------------------------\n";
        report << "4. IMPORTANCE ANALYSIS\n";
        report << "--------------------------------------------------------------------------------\n\n";

        report << "Basic Event Ranking by Fussell Vesely Importance:\n\n";

        report << std::left << std::setw(20) << "Event ID"
               << std::setw(15) << "F-V Import"
               << std::setw(15) << "Birnbaum"
               << std::setw(12) << "RAW"
               << std::setw(12) << "RRW"
               << "Cut Sets\n";
        report << std::string(80, '-') << "\n";

        for (const auto& [event_id, fv] : results.ranked_basic_events) {
            auto it = results.importance_measures.find(event_id);
            if (it != results.importance_measures.end()) {
                const auto& im = it->second;
                report << std::left << std::setw(20) << event_id
                       << std::setw(15) << std::fixed << std::setprecision(4) << im.fussell_vesely
                       << std::setw(15) << std::scientific << std::setprecision(2) << im.birnbaum
                       << std::setw(12) << std::fixed << std::setprecision(2) << im.risk_achievement_worth
                       << std::setw(12) << im.risk_reduction_worth
                       << im.cut_set_count << "\n";
            }
        }
        report << "\n";

        report << "Importance Measure Definitions:\n";
        report << "  F-V (Fussell Vesely): Fraction of system failure probability due to cut sets\n";
        report << "                        containing this event\n";
        report << "  Birnbaum: Rate of change of system probability with respect to event probability\n";
        report << "  RAW (Risk Achievement Worth): Factor increase in system probability if event\n";
        report << "                                probability set to 1\n";
        report << "  RRW (Risk Reduction Worth): Factor decrease in system probability if event\n";
        report << "                              probability set to 0\n\n";
    }

    if (config.include_uncertainty && results.uncertainty.monte_carlo_samples > 0) {
        report << "--------------------------------------------------------------------------------\n";
        report << "5. UNCERTAINTY ANALYSIS\n";
        report << "--------------------------------------------------------------------------------\n\n";

        report << "Monte Carlo Simulation Results (" << results.uncertainty.monte_carlo_samples
               << " samples):\n\n";

        report << "  Mean Probability: " << formatProbability(results.uncertainty.mean_probability) << "\n";
        report << "  Median Probability: " << formatProbability(results.uncertainty.median_probability) << "\n";
        report << "  Standard Deviation: " << formatProbability(results.uncertainty.std_deviation) << "\n";
        report << "  5th Percentile: " << formatProbability(results.uncertainty.percentile_5) << "\n";
        report << "  95th Percentile: " << formatProbability(results.uncertainty.percentile_95) << "\n";
        report << "  Error Factor: " << std::fixed << std::setprecision(2)
               << results.uncertainty.error_factor << "\n\n";
    }

    if (config.include_traceability) {
        report << "--------------------------------------------------------------------------------\n";
        report << "6. TRACEABILITY\n";
        report << "--------------------------------------------------------------------------------\n\n";

        report << "Linked Hazards:\n";
        for (const auto& h : results.traced_hazards) {
            report << "  " << h << "\n";
        }
        if (results.traced_hazards.empty()) {
            report << "  (No hazards linked)\n";
        }
        report << "\n";

        report << "Linked Requirements:\n";
        for (const auto& r : results.traced_requirements) {
            report << "  " << r << "\n";
        }
        if (results.traced_requirements.empty()) {
            report << "  (No requirements linked)\n";
        }
        report << "\n";

        report << "Applicable Standards:\n";
        report << "  CR-SYS-04: Fault tree analyses for catastrophic and hazardous conditions\n";
        report << "  CR-SYS-03: System level hazard analyses per ARP4754A\n";
        report << "  CR-DEL-03: System Safety Assessment artifacts\n\n";
    }

    report << "--------------------------------------------------------------------------------\n";
    report << "7. CONCLUSIONS AND RECOMMENDATIONS\n";
    report << "--------------------------------------------------------------------------------\n\n";

    if (results.meets_requirement) {
        report << "The fault tree analysis demonstrates that the " << results.system_name << "\n";
        report << "meets the probability requirement for " << severityToString(results.severity)
               << " failure conditions.\n\n";
    } else {
        report << "The fault tree analysis indicates that the " << results.system_name << "\n";
        report << "does NOT meet the probability requirement for " << severityToString(results.severity)
               << " failure conditions.\n\n";
        report << "RECOMMENDED ACTIONS:\n";

        if (results.single_point_failures > 0) {
            report << "  1. Eliminate single point failures through redundancy\n";
        }

        report << "  2. Address high importance events:\n";
        int rec_num = 3;
        for (size_t i = 0; i < std::min(size_t(3), results.ranked_basic_events.size()); ++i) {
            report << "     " << (i + 1) << ". " << results.ranked_basic_events[i].first
                   << " (F-V=" << std::fixed << std::setprecision(4)
                   << results.ranked_basic_events[i].second << ")\n";
        }

        if (results.common_cause_fraction > 0.1) {
            report << "  " << rec_num++ << ". Implement common cause failure mitigations\n";
        }
        report << "\n";
    }

    report << "--------------------------------------------------------------------------------\n";
    report << "END OF REPORT\n";
    report << "================================================================================\n";

    return report.str();
}

std::string FaultTreeAnalysisGenerator::generateCutSetReport(
    const std::vector<MinimalCutSet>& cut_sets) const {

    std::stringstream report;

    report << "MINIMAL CUT SET REPORT\n";
    report << "======================\n\n";

    report << "Total Cut Sets: " << cut_sets.size() << "\n\n";

    for (const auto& mcs : cut_sets) {
        report << mcs.cut_set_id << ":\n";
        report << "  Order: " << mcs.order << "\n";
        report << "  Probability: " << formatProbability(mcs.probability) << "\n";
        report << "  Events: ";
        for (size_t i = 0; i < mcs.basic_events.size(); ++i) {
            if (i > 0) report << " * ";
            report << mcs.basic_events[i];
        }
        report << "\n";
        if (mcs.is_single_point_failure) {
            report << "  *** SINGLE POINT FAILURE ***\n";
        }
        report << "\n";
    }

    return report.str();
}

std::string FaultTreeAnalysisGenerator::generateImportanceReport(
    const std::map<std::string, ImportanceMeasures>& measures) const {

    std::stringstream report;

    report << "IMPORTANCE ANALYSIS REPORT\n";
    report << "==========================\n\n";

    std::vector<std::pair<std::string, const ImportanceMeasures*>> sorted;
    for (const auto& [id, im] : measures) {
        sorted.push_back({id, &im});
    }
    std::sort(sorted.begin(), sorted.end(),
              [](const auto& a, const auto& b) {
                  return a.second->fussell_vesely > b.second->fussell_vesely;
              });

    for (const auto& [id, im] : sorted) {
        report << id << ":\n";
        report << "  Fussell Vesely: " << std::fixed << std::setprecision(6) << im->fussell_vesely << "\n";
        report << "  Birnbaum: " << std::scientific << std::setprecision(3) << im->birnbaum << "\n";
        report << "  RAW: " << std::fixed << std::setprecision(2) << im->risk_achievement_worth << "\n";
        report << "  RRW: " << im->risk_reduction_worth << "\n";
        report << "  Criticality: " << std::scientific << im->criticality << "\n";
        report << "  Cut Set Count: " << im->cut_set_count << "\n\n";
    }

    return report.str();
}

std::string FaultTreeAnalysisGenerator::generateTraceabilityMatrix() const {
    std::stringstream matrix;

    matrix << "TRACEABILITY MATRIX\n";
    matrix << "===================\n\n";

    matrix << "Event to Hazard Mapping:\n";
    matrix << std::string(60, '-') << "\n";
    for (const auto& [event_id, hazards] : impl_->event_to_hazards_) {
        matrix << event_id << " -> ";
        for (size_t i = 0; i < hazards.size(); ++i) {
            if (i > 0) matrix << ", ";
            matrix << hazards[i];
        }
        matrix << "\n";
    }
    matrix << "\n";

    matrix << "Event to Requirement Mapping:\n";
    matrix << std::string(60, '-') << "\n";
    for (const auto& [event_id, reqs] : impl_->event_to_requirements_) {
        matrix << event_id << " -> ";
        for (size_t i = 0; i < reqs.size(); ++i) {
            if (i > 0) matrix << ", ";
            matrix << reqs[i];
        }
        matrix << "\n";
    }

    return matrix.str();
}

bool FaultTreeAnalysisGenerator::exportToJSON(const std::string& filepath) const {
    std::ofstream file(filepath);
    if (!file) return false;

    file << "{\n";
    file << "  \"system_name\": \"" << impl_->system_name_ << "\",\n";
    file << "  \"top_event_id\": \"" << impl_->top_event_id_ << "\",\n";
    file << "  \"severity\": \"" << severityToString(impl_->severity_) << "\",\n";
    file << "  \"mission_time_hours\": " << impl_->mission_time_ << ",\n";

    file << "  \"gate_events\": [\n";
    bool first = true;
    for (const auto& [id, gate] : impl_->gate_events_) {
        if (!first) file << ",\n";
        first = false;
        file << "    {\n";
        file << "      \"event_id\": \"" << gate.event_id << "\",\n";
        file << "      \"name\": \"" << gate.name << "\",\n";
        file << "      \"description\": \"" << gate.description << "\",\n";
        file << "      \"event_type\": \"" << eventTypeToString(gate.event_type) << "\",\n";
        file << "      \"gate_type\": \"" << gateTypeToString(gate.gate_type) << "\",\n";
        file << "      \"input_ids\": [";
        for (size_t i = 0; i < gate.input_ids.size(); ++i) {
            if (i > 0) file << ", ";
            file << "\"" << gate.input_ids[i] << "\"";
        }
        file << "]\n";
        file << "    }";
    }
    file << "\n  ],\n";

    file << "  \"basic_events\": [\n";
    first = true;
    for (const auto& [id, basic] : impl_->basic_events_) {
        if (!first) file << ",\n";
        first = false;
        file << "    {\n";
        file << "      \"event_id\": \"" << basic.event_id << "\",\n";
        file << "      \"name\": \"" << basic.name << "\",\n";
        file << "      \"description\": \"" << basic.description << "\",\n";
        file << "      \"probability\": " << std::scientific << basic.probability << ",\n";
        file << "      \"failure_rate\": " << basic.failure_rate << ",\n";
        file << "      \"data_source\": \"" << basic.data_source << "\"\n";
        file << "    }";
    }
    file << "\n  ]\n";

    file << "}\n";

    return true;
}

bool FaultTreeAnalysisGenerator::exportResultsToJSON(const std::string& filepath,
                                                      const FTAResults& results) const {
    std::ofstream file(filepath);
    if (!file) return false;

    file << "{\n";
    file << "  \"analysis_id\": \"" << results.analysis_id << "\",\n";
    file << "  \"analysis_date\": \"" << results.analysis_date << "\",\n";
    file << "  \"system_name\": \"" << results.system_name << "\",\n";
    file << "  \"top_event_id\": \"" << results.top_event_id << "\",\n";
    file << "  \"top_event_probability\": " << std::scientific << results.top_event_probability << ",\n";
    file << "  \"severity\": \"" << severityToString(results.severity) << "\",\n";
    file << "  \"probability_requirement\": " << results.probability_requirement << ",\n";
    file << "  \"meets_requirement\": " << (results.meets_requirement ? "true" : "false") << ",\n";
    file << "  \"total_cut_sets\": " << results.total_cut_sets << ",\n";
    file << "  \"single_point_failures\": " << results.single_point_failures << ",\n";
    file << "  \"computation_time_seconds\": " << std::fixed << std::setprecision(6)
         << results.computation_time_seconds << ",\n";
    file << "  \"calculation_method\": \"" << results.calculation_method << "\"\n";
    file << "}\n";

    return true;
}

bool FaultTreeAnalysisGenerator::importFromJSON(const std::string& filepath) {
    return false;
}

bool FaultTreeAnalysisGenerator::exportToHTML(const std::string& filepath,
                                               const FTAResults& results) const {
    std::ofstream file(filepath);
    if (!file) return false;

    file << "<!DOCTYPE html>\n";
    file << "<html lang=\"en\">\n";
    file << "<head>\n";
    file << "  <meta charset=\"UTF-8\">\n";
    file << "  <title>FTA Report: " << results.system_name << "</title>\n";
    file << "  <style>\n";
    file << "    body { font-family: Arial, sans-serif; margin: 40px; }\n";
    file << "    h1 { color: #2c3e50; }\n";
    file << "    h2 { color: #34495e; border-bottom: 2px solid #3498db; }\n";
    file << "    table { border-collapse: collapse; width: 100%; margin: 20px 0; }\n";
    file << "    th, td { border: 1px solid #ddd; padding: 8px; text-align: left; }\n";
    file << "    th { background-color: #3498db; color: white; }\n";
    file << "    .pass { color: #27ae60; font-weight: bold; }\n";
    file << "    .fail { color: #c0392b; font-weight: bold; }\n";
    file << "    .spf { background-color: #fff3cd; }\n";
    file << "    .svg-container { text-align: center; margin: 20px 0; }\n";
    file << "  </style>\n";
    file << "</head>\n";
    file << "<body>\n";

    file << "<h1>Fault Tree Analysis Report</h1>\n";
    file << "<p><strong>System:</strong> " << results.system_name << "</p>\n";
    file << "<p><strong>Analysis Date:</strong> " << results.analysis_date << "</p>\n";
    file << "<p><strong>Method:</strong> " << results.calculation_method << "</p>\n";

    file << "<h2>Summary</h2>\n";
    file << "<table>\n";
    file << "<tr><th>Parameter</th><th>Value</th></tr>\n";
    file << "<tr><td>Top Event</td><td>" << results.top_event_id << "</td></tr>\n";
    file << "<tr><td>Top Event Probability</td><td>"
         << formatProbability(results.top_event_probability) << " per flight hour</td></tr>\n";
    file << "<tr><td>Severity</td><td>" << severityToString(results.severity) << "</td></tr>\n";
    file << "<tr><td>Requirement</td><td>"
         << formatProbability(results.probability_requirement) << " per flight hour</td></tr>\n";
    file << "<tr><td>Compliance</td><td class=\"" << (results.meets_requirement ? "pass" : "fail")
         << "\">" << (results.meets_requirement ? "MEETS REQUIREMENT" : "DOES NOT MEET") << "</td></tr>\n";
    file << "<tr><td>Minimal Cut Sets</td><td>" << results.total_cut_sets << "</td></tr>\n";
    file << "<tr><td>Single Point Failures</td><td class=\""
         << (results.single_point_failures > 0 ? "fail" : "pass") << "\">"
         << results.single_point_failures << "</td></tr>\n";
    file << "</table>\n";

    file << "<h2>Fault Tree Diagram</h2>\n";
    file << "<div class=\"svg-container\">\n";
    file << generateFaultTreeSVG(1200, 800);
    file << "</div>\n";

    file << "<h2>Minimal Cut Sets</h2>\n";
    file << "<table>\n";
    file << "<tr><th>ID</th><th>Order</th><th>Probability</th><th>Basic Events</th><th>Notes</th></tr>\n";
    for (size_t i = 0; i < std::min(size_t(20), results.minimal_cut_sets.size()); ++i) {
        const auto& mcs = results.minimal_cut_sets[i];
        std::string row_class = mcs.is_single_point_failure ? " class=\"spf\"" : "";
        file << "<tr" << row_class << ">";
        file << "<td>" << mcs.cut_set_id << "</td>";
        file << "<td>" << mcs.order << "</td>";
        file << "<td>" << formatProbability(mcs.probability) << "</td>";
        file << "<td>";
        for (size_t j = 0; j < mcs.basic_events.size(); ++j) {
            if (j > 0) file << " AND ";
            file << mcs.basic_events[j];
        }
        file << "</td>";
        file << "<td>";
        if (mcs.is_single_point_failure) file << "SINGLE POINT FAILURE";
        if (mcs.contains_common_cause) file << "Common Cause";
        file << "</td></tr>\n";
    }
    file << "</table>\n";

    file << "<h2>Basic Event Importance</h2>\n";
    file << "<table>\n";
    file << "<tr><th>Event ID</th><th>Fussell Vesely</th><th>Birnbaum</th><th>RAW</th><th>RRW</th></tr>\n";
    for (const auto& [event_id, fv] : results.ranked_basic_events) {
        auto it = results.importance_measures.find(event_id);
        if (it != results.importance_measures.end()) {
            const auto& im = it->second;
            file << "<tr>";
            file << "<td>" << event_id << "</td>";
            file << "<td>" << std::fixed << std::setprecision(4) << im.fussell_vesely << "</td>";
            file << "<td>" << std::scientific << std::setprecision(2) << im.birnbaum << "</td>";
            file << "<td>" << std::fixed << std::setprecision(2) << im.risk_achievement_worth << "</td>";
            file << "<td>" << im.risk_reduction_worth << "</td>";
            file << "</tr>\n";
        }
    }
    file << "</table>\n";

    file << "<footer>\n";
    file << "<p>Generated per SAE ARP4761 / ARP4754A guidelines</p>\n";
    file << "<p>Addresses requirements: CR-SYS-04, CR-SYS-03, CR-DEL-03</p>\n";
    file << "</footer>\n";

    file << "</body>\n";
    file << "</html>\n";

    return true;
}

bool FaultTreeAnalysisGenerator::generateCertificationPackage(
    const std::string& output_directory) const {

    FTAResults results = const_cast<FaultTreeAnalysisGenerator*>(this)->analyze();

    std::string svg_path = output_directory + "/fta_diagram_" + impl_->system_name_ + ".svg";
    std::ofstream svg_file(svg_path);
    if (svg_file) {
        svg_file << generateFaultTreeSVG();
    }

    exportFaultTreePDF(output_directory + "/fta_diagram_" + impl_->system_name_ + ".pdf");

    FTAReportConfig config;
    config.title = "FTA Report for " + impl_->system_name_;
    config.document_number = "FTA-" + impl_->system_name_ + "-001";
    config.revision = "A";
    config.author = "FTA Generator";
    config.approver = "";
    config.include_diagram = true;
    config.include_cut_sets = true;
    config.include_importance = true;
    config.include_uncertainty = true;
    config.include_traceability = true;
    config.max_cut_sets_displayed = 50;
    config.max_cut_set_order = 5;

    std::string report_path = output_directory + "/fta_report_" + impl_->system_name_ + ".txt";
    std::ofstream report_file(report_path);
    if (report_file) {
        report_file << generateARP4761Report(results, config);
    }

    exportToHTML(output_directory + "/fta_report_" + impl_->system_name_ + ".html", results);

    exportToJSON(output_directory + "/fta_model_" + impl_->system_name_ + ".json");
    exportResultsToJSON(output_directory + "/fta_results_" + impl_->system_name_ + ".json", results);

    std::string trace_path = output_directory + "/fta_traceability_" + impl_->system_name_ + ".txt";
    std::ofstream trace_file(trace_path);
    if (trace_file) {
        trace_file << generateTraceabilityMatrix();
    }

    return true;
}

bool FaultTreeAnalysisGenerator::validateTree() const {
    return getValidationErrors().empty();
}

std::vector<std::string> FaultTreeAnalysisGenerator::getValidationErrors() const {
    std::vector<std::string> errors;

    if (impl_->top_event_id_.empty()) {
        errors.push_back("No top event defined");
    }

    if (impl_->gate_events_.empty() && impl_->basic_events_.empty()) {
        errors.push_back("No events defined in fault tree");
    }

    for (const auto& [gate_id, gate] : impl_->gate_events_) {
        for (const auto& input_id : gate.input_ids) {
            if (impl_->gate_events_.find(input_id) == impl_->gate_events_.end() &&
                impl_->basic_events_.find(input_id) == impl_->basic_events_.end()) {
                errors.push_back("Gate " + gate_id + " references unknown input: " + input_id);
            }
        }
    }

    for (const auto& [event_id, basic] : impl_->basic_events_) {
        if (basic.probability < 0 || basic.probability > 1) {
            errors.push_back("Basic event " + event_id + " has invalid probability: " +
                           std::to_string(basic.probability));
        }
    }

    for (const auto& [gate_id, gate] : impl_->gate_events_) {
        if (gate.gate_type == GateType::AND || gate.gate_type == GateType::OR) {
            if (gate.input_ids.size() < 2) {
                errors.push_back("Gate " + gate_id + " requires at least 2 inputs");
            }
        }
        if (gate.gate_type == GateType::VOTING) {
            if (gate.voting_k == 0 || gate.voting_k > gate.input_ids.size()) {
                errors.push_back("Voting gate " + gate_id + " has invalid k value");
            }
        }
    }

    return errors;
}

size_t FaultTreeAnalysisGenerator::getBasicEventCount() const {
    return impl_->basic_events_.size();
}

size_t FaultTreeAnalysisGenerator::getGateEventCount() const {
    return impl_->gate_events_.size();
}

std::vector<std::string> FaultTreeAnalysisGenerator::getBasicEventIds() const {
    std::vector<std::string> ids;
    for (const auto& [id, _] : impl_->basic_events_) {
        ids.push_back(id);
    }
    return ids;
}

std::vector<std::string> FaultTreeAnalysisGenerator::getGateEventIds() const {
    std::vector<std::string> ids;
    for (const auto& [id, _] : impl_->gate_events_) {
        ids.push_back(id);
    }
    return ids;
}

void FaultTreeAnalysisGenerator::clear() {
    impl_->top_event_id_.clear();
    impl_->gate_events_.clear();
    impl_->basic_events_.clear();
    impl_->common_cause_groups_.clear();
    impl_->common_cause_beta_factors_.clear();
    impl_->event_to_hazards_.clear();
    impl_->event_to_requirements_.clear();
    impl_->cached_cut_sets_.clear();
    impl_->cut_sets_valid_ = false;
}

std::string FaultTreeAnalysisGenerator::formatProbability(double prob) const {
    std::stringstream ss;
    ss << std::scientific << std::setprecision(2) << prob;
    return ss.str();
}

std::string FaultTreeAnalysisGenerator::severityToString(SeverityCategory severity) const {
    return severityCategoryToString(severity);
}

double FaultTreeAnalysisGenerator::severityToProbabilityRequirement(SeverityCategory severity) const {
    switch (severity) {
        case SeverityCategory::CATASTROPHIC: return 1e-9;
        case SeverityCategory::HAZARDOUS: return 1e-7;
        case SeverityCategory::MAJOR: return 1e-5;
        case SeverityCategory::MINOR: return 1e-3;
        case SeverityCategory::NO_SAFETY_EFFECT: return 1.0;
        default: return 1e-9;
    }
}

std::string FaultTreeAnalysisGenerator::gateTypeToSymbol(GateType type) const {
    return gateTypeToString(type);
}

std::string FaultTreeAnalysisGenerator::eventTypeToShape(EventType type) const {
    switch (type) {
        case EventType::TOP: return "rectangle";
        case EventType::INTERMEDIATE: return "rectangle";
        case EventType::BASIC: return "circle";
        case EventType::UNDEVELOPED: return "diamond";
        case EventType::HOUSE: return "pentagon";
        case EventType::CONDITIONING: return "oval";
        case EventType::EXTERNAL: return "triangle";
        default: return "rectangle";
    }
}

void FaultTreeAnalysisGenerator::buildAutopilotLossOfControlTree() {
    clear();
    impl_->system_name_ = "Autopilot";
    impl_->severity_ = SeverityCategory::CATASTROPHIC;

    setTopEvent("TOP_LOC", "Loss of Autopilot Control",
                "Complete loss of autopilot control capability leading to potential loss of aircraft",
                GateType::OR);

    GateEvent fcc_failure;
    fcc_failure.event_id = "INT_FCC";
    fcc_failure.name = "FCC Failure";
    fcc_failure.description = "Both FCC channels fail simultaneously";
    fcc_failure.event_type = EventType::INTERMEDIATE;
    fcc_failure.gate_type = GateType::AND;
    addGateEvent(fcc_failure);

    GateEvent sensor_failure;
    sensor_failure.event_id = "INT_SENSOR";
    sensor_failure.name = "Sensor System Failure";
    sensor_failure.description = "Loss of all redundant sensor inputs";
    sensor_failure.event_type = EventType::INTERMEDIATE;
    sensor_failure.gate_type = GateType::AND;
    addGateEvent(sensor_failure);

    GateEvent sw_failure;
    sw_failure.event_id = "INT_SW";
    sw_failure.name = "Software Common Mode Failure";
    sw_failure.description = "Software defect affecting all channels";
    sw_failure.event_type = EventType::INTERMEDIATE;
    sw_failure.gate_type = GateType::OR;
    addGateEvent(sw_failure);

    setGateInputs("TOP_LOC", {"INT_FCC", "INT_SENSOR", "INT_SW"});

    BasicEvent fcc_a;
    fcc_a.event_id = "BE_FCC_A";
    fcc_a.name = "FCC Channel A HW Failure";
    fcc_a.description = "Primary FCC channel hardware failure";
    fcc_a.probability = 1e-5;
    fcc_a.data_source = "Industry data";
    addBasicEvent(fcc_a);

    BasicEvent fcc_b;
    fcc_b.event_id = "BE_FCC_B";
    fcc_b.name = "FCC Channel B HW Failure";
    fcc_b.description = "Secondary FCC channel hardware failure";
    fcc_b.probability = 1e-5;
    fcc_b.data_source = "Industry data";
    addBasicEvent(fcc_b);

    setGateInputs("INT_FCC", {"BE_FCC_A", "BE_FCC_B"});

    BasicEvent aoa_1;
    aoa_1.event_id = "BE_AOA_1";
    aoa_1.name = "AoA Sensor 1 Failure";
    aoa_1.probability = 1e-5;
    addBasicEvent(aoa_1);

    BasicEvent aoa_2;
    aoa_2.event_id = "BE_AOA_2";
    aoa_2.name = "AoA Sensor 2 Failure";
    aoa_2.probability = 1e-5;
    addBasicEvent(aoa_2);

    BasicEvent aoa_3;
    aoa_3.event_id = "BE_AOA_3";
    aoa_3.name = "AoA Sensor 3 Failure";
    aoa_3.probability = 1e-5;
    addBasicEvent(aoa_3);

    setGateInputs("INT_SENSOR", {"BE_AOA_1", "BE_AOA_2", "BE_AOA_3"});

    BasicEvent sw_defect;
    sw_defect.event_id = "BE_SW_DEFECT";
    sw_defect.name = "Software Design Defect";
    sw_defect.description = "Latent software defect in control laws";
    sw_defect.probability = 1e-9;
    sw_defect.is_common_cause = true;
    addBasicEvent(sw_defect);

    BasicEvent sw_data;
    sw_data.event_id = "BE_SW_DATA";
    sw_data.name = "Data Corruption";
    sw_data.description = "Memory corruption affecting control outputs";
    sw_data.probability = 1e-8;
    addBasicEvent(sw_data);

    setGateInputs("INT_SW", {"BE_SW_DEFECT", "BE_SW_DATA"});

    linkEventToHazard("TOP_LOC", "HAZ-001: Loss of Aircraft Control");
    linkEventToRequirement("TOP_LOC", "SR-FCC-01");
    linkEventToRequirement("INT_FCC", "SR-FCC-05");
    linkEventToRequirement("INT_SENSOR", "FR-SIF-04");
}

void FaultTreeAnalysisGenerator::buildStallProtectionFailureTree() {
    clear();
    impl_->system_name_ = "Stall Protection";
    impl_->severity_ = SeverityCategory::CATASTROPHIC;

    setTopEvent("TOP_STALL", "Failure to Provide Stall Protection",
                "System fails to warn or protect against stall condition",
                GateType::OR);

    GateEvent warning_fail;
    warning_fail.event_id = "INT_WARN";
    warning_fail.name = "Stall Warning Failure";
    warning_fail.description = "Failure to provide timely stall warning";
    warning_fail.event_type = EventType::INTERMEDIATE;
    warning_fail.gate_type = GateType::AND;
    addGateEvent(warning_fail);

    GateEvent pusher_fail;
    pusher_fail.event_id = "INT_PUSH";
    pusher_fail.name = "Stick Pusher Failure";
    pusher_fail.description = "Failure of stick pusher mechanism";
    pusher_fail.event_type = EventType::INTERMEDIATE;
    pusher_fail.gate_type = GateType::OR;
    addGateEvent(pusher_fail);

    setGateInputs("TOP_STALL", {"INT_WARN", "INT_PUSH"});

    BasicEvent shaker_1;
    shaker_1.event_id = "BE_SHAKER_1";
    shaker_1.name = "Stick Shaker 1 Failure";
    shaker_1.probability = 1e-5;
    addBasicEvent(shaker_1);

    BasicEvent shaker_2;
    shaker_2.event_id = "BE_SHAKER_2";
    shaker_2.name = "Stick Shaker 2 Failure";
    shaker_2.probability = 1e-5;
    addBasicEvent(shaker_2);

    setGateInputs("INT_WARN", {"BE_SHAKER_1", "BE_SHAKER_2"});

    BasicEvent pusher_hw;
    pusher_hw.event_id = "BE_PUSH_HW";
    pusher_hw.name = "Pusher Hardware Failure";
    pusher_hw.probability = 1e-6;
    addBasicEvent(pusher_hw);

    BasicEvent pusher_logic;
    pusher_logic.event_id = "BE_PUSH_LOGIC";
    pusher_logic.name = "Pusher Logic Failure";
    pusher_logic.probability = 1e-8;
    addBasicEvent(pusher_logic);

    setGateInputs("INT_PUSH", {"BE_PUSH_HW", "BE_PUSH_LOGIC"});

    linkEventToRequirement("TOP_STALL", "SR-SP-01");
    linkEventToRequirement("INT_WARN", "FR-SP-04");
    linkEventToRequirement("INT_PUSH", "FR-SP-05");
}

void FaultTreeAnalysisGenerator::buildEnvelopeProtectionFailureTree() {
    clear();
    impl_->system_name_ = "Flight Envelope Protection";
    impl_->severity_ = SeverityCategory::CATASTROPHIC;

    setTopEvent("TOP_FEP", "Loss of Envelope Protection",
                "Flight envelope protection fails to prevent exceedance",
                GateType::OR);

    GateEvent detect_fail;
    detect_fail.event_id = "INT_DETECT";
    detect_fail.name = "Detection Failure";
    detect_fail.description = "Failure to detect envelope exceedance";
    detect_fail.event_type = EventType::INTERMEDIATE;
    detect_fail.gate_type = GateType::AND;
    addGateEvent(detect_fail);

    GateEvent protect_fail;
    protect_fail.event_id = "INT_PROTECT";
    protect_fail.name = "Protection Response Failure";
    protect_fail.description = "Failure to provide protective response";
    protect_fail.event_type = EventType::INTERMEDIATE;
    protect_fail.gate_type = GateType::OR;
    addGateEvent(protect_fail);

    setGateInputs("TOP_FEP", {"INT_DETECT", "INT_PROTECT"});

    BasicEvent speed_mon_1;
    speed_mon_1.event_id = "BE_SPEED_1";
    speed_mon_1.name = "Speed Monitor 1 Fail";
    speed_mon_1.probability = 1e-5;
    addBasicEvent(speed_mon_1);

    BasicEvent speed_mon_2;
    speed_mon_2.event_id = "BE_SPEED_2";
    speed_mon_2.name = "Speed Monitor 2 Fail";
    speed_mon_2.probability = 1e-5;
    addBasicEvent(speed_mon_2);

    setGateInputs("INT_DETECT", {"BE_SPEED_1", "BE_SPEED_2"});

    BasicEvent override_logic;
    override_logic.event_id = "BE_OVERRIDE";
    override_logic.name = "Override Logic Failure";
    override_logic.probability = 1e-7;
    addBasicEvent(override_logic);

    BasicEvent actuator;
    actuator.event_id = "BE_ACTUATOR";
    actuator.name = "Protective Actuator Fail";
    actuator.probability = 1e-6;
    addBasicEvent(actuator);

    setGateInputs("INT_PROTECT", {"BE_OVERRIDE", "BE_ACTUATOR"});

    linkEventToRequirement("TOP_FEP", "SR-FEP-01");
    linkEventToRequirement("INT_DETECT", "FR-FEP-01");
    linkEventToRequirement("INT_PROTECT", "FR-FEP-05");
}

void FaultTreeAnalysisGenerator::buildSensorFusionFailureTree() {
    clear();
    impl_->system_name_ = "Sensor Data Fusion";
    impl_->severity_ = SeverityCategory::HAZARDOUS;

    setTopEvent("TOP_FUSION", "Loss of Valid Sensor Data",
                "Sensor fusion fails to provide valid state estimates",
                GateType::OR);

    GateEvent air_data_fail;
    air_data_fail.event_id = "INT_AIRDATA";
    air_data_fail.name = "Air Data System Failure";
    air_data_fail.event_type = EventType::INTERMEDIATE;
    air_data_fail.gate_type = GateType::AND;
    addGateEvent(air_data_fail);

    GateEvent ins_fail;
    ins_fail.event_id = "INT_INS";
    ins_fail.name = "INS/GPS Failure";
    ins_fail.event_type = EventType::INTERMEDIATE;
    ins_fail.gate_type = GateType::AND;
    addGateEvent(ins_fail);

    GateEvent fusion_fail;
    fusion_fail.event_id = "INT_FUSION";
    fusion_fail.name = "Fusion Algorithm Failure";
    fusion_fail.event_type = EventType::INTERMEDIATE;
    fusion_fail.gate_type = GateType::OR;
    addGateEvent(fusion_fail);

    setGateInputs("TOP_FUSION", {"INT_AIRDATA", "INT_INS", "INT_FUSION"});

    BasicEvent pitot_1;
    pitot_1.event_id = "BE_PITOT_1";
    pitot_1.name = "Pitot 1 Failure";
    pitot_1.probability = 1e-4;
    addBasicEvent(pitot_1);

    BasicEvent pitot_2;
    pitot_2.event_id = "BE_PITOT_2";
    pitot_2.name = "Pitot 2 Failure";
    pitot_2.probability = 1e-4;
    addBasicEvent(pitot_2);

    BasicEvent pitot_3;
    pitot_3.event_id = "BE_PITOT_3";
    pitot_3.name = "Pitot 3 Failure";
    pitot_3.probability = 1e-4;
    addBasicEvent(pitot_3);

    setGateInputs("INT_AIRDATA", {"BE_PITOT_1", "BE_PITOT_2", "BE_PITOT_3"});

    BasicEvent ins_1;
    ins_1.event_id = "BE_INS_1";
    ins_1.name = "INS Unit 1 Failure";
    ins_1.probability = 1e-5;
    addBasicEvent(ins_1);

    BasicEvent ins_2;
    ins_2.event_id = "BE_INS_2";
    ins_2.name = "INS Unit 2 Failure";
    ins_2.probability = 1e-5;
    addBasicEvent(ins_2);

    setGateInputs("INT_INS", {"BE_INS_1", "BE_INS_2"});

    BasicEvent kalman_fail;
    kalman_fail.event_id = "BE_KALMAN";
    kalman_fail.name = "Kalman Filter Divergence";
    kalman_fail.probability = 1e-7;
    addBasicEvent(kalman_fail);

    BasicEvent validation_fail;
    validation_fail.event_id = "BE_VALIDATE";
    validation_fail.name = "Validation Logic Failure";
    validation_fail.probability = 1e-8;
    addBasicEvent(validation_fail);

    setGateInputs("INT_FUSION", {"BE_KALMAN", "BE_VALIDATE"});

    linkEventToRequirement("TOP_FUSION", "SR-SIF-01");
    linkEventToRequirement("INT_AIRDATA", "FR-SIF-01");
    linkEventToRequirement("INT_INS", "FR-SIF-02");
    linkEventToRequirement("INT_FUSION", "FR-SIF-05");
}

std::unique_ptr<FaultTreeAnalysisGenerator> AutopilotFTAFactory::createFCCFailureFTA() {
    auto fta = std::make_unique<FaultTreeAnalysisGenerator>("Flight Control Computer");
    fta->buildAutopilotLossOfControlTree();
    return fta;
}

std::unique_ptr<FaultTreeAnalysisGenerator> AutopilotFTAFactory::createSensorFusionFailureFTA() {
    auto fta = std::make_unique<FaultTreeAnalysisGenerator>("Sensor Fusion");
    fta->buildSensorFusionFailureTree();
    return fta;
}

std::unique_ptr<FaultTreeAnalysisGenerator> AutopilotFTAFactory::createEnvelopeProtectionFailureFTA() {
    auto fta = std::make_unique<FaultTreeAnalysisGenerator>("Flight Envelope Protection");
    fta->buildEnvelopeProtectionFailureTree();
    return fta;
}

std::unique_ptr<FaultTreeAnalysisGenerator> AutopilotFTAFactory::createStallProtectionFailureFTA() {
    auto fta = std::make_unique<FaultTreeAnalysisGenerator>("Stall Protection");
    fta->buildStallProtectionFailureTree();
    return fta;
}

std::unique_ptr<FaultTreeAnalysisGenerator> AutopilotFTAFactory::createModeManagerFailureFTA() {
    auto fta = std::make_unique<FaultTreeAnalysisGenerator>("Mode Manager");
    fta->setSeverityCategory(SeverityCategory::HAZARDOUS);

    fta->setTopEvent("TOP_MODE", "Mode Management Failure",
                     "Autopilot mode management fails causing incorrect mode",
                     GateType::OR);

    GateEvent mode_logic;
    mode_logic.event_id = "INT_LOGIC";
    mode_logic.name = "Mode Logic Failure";
    mode_logic.event_type = EventType::INTERMEDIATE;
    mode_logic.gate_type = GateType::OR;
    fta->addGateEvent(mode_logic);

    GateEvent annunciation;
    annunciation.event_id = "INT_ANNUN";
    annunciation.name = "Annunciation Failure";
    annunciation.event_type = EventType::INTERMEDIATE;
    annunciation.gate_type = GateType::AND;
    fta->addGateEvent(annunciation);

    fta->setGateInputs("TOP_MODE", {"INT_LOGIC", "INT_ANNUN"});

    BasicEvent state_machine;
    state_machine.event_id = "BE_STATE";
    state_machine.name = "State Machine Error";
    state_machine.probability = 1e-7;
    fta->addBasicEvent(state_machine);

    BasicEvent transition;
    transition.event_id = "BE_TRANS";
    transition.name = "Transition Logic Error";
    transition.probability = 1e-7;
    fta->addBasicEvent(transition);

    fta->setGateInputs("INT_LOGIC", {"BE_STATE", "BE_TRANS"});

    BasicEvent display;
    display.event_id = "BE_DISPLAY";
    display.name = "Display Failure";
    display.probability = 1e-5;
    fta->addBasicEvent(display);

    BasicEvent aural;
    aural.event_id = "BE_AURAL";
    aural.name = "Aural Warning Failure";
    aural.probability = 1e-5;
    fta->addBasicEvent(aural);

    fta->setGateInputs("INT_ANNUN", {"BE_DISPLAY", "BE_AURAL"});

    fta->linkEventToRequirement("TOP_MODE", "SR-AFDM-01");
    fta->linkEventToRequirement("INT_ANNUN", "SR-AFDM-04");

    return fta;
}

std::unique_ptr<FaultTreeAnalysisGenerator> AutopilotFTAFactory::createCompleteCatastrophicFTA() {
    auto fta = std::make_unique<FaultTreeAnalysisGenerator>("Autopilot System");
    fta->setSeverityCategory(SeverityCategory::CATASTROPHIC);

    fta->setTopEvent("TOP_CAT", "Catastrophic Autopilot Failure",
                     "Any catastrophic failure of autopilot system",
                     GateType::OR);

    GateEvent fcc_top;
    fcc_top.event_id = "INT_FCC_TOP";
    fcc_top.name = "FCC System Failure";
    fcc_top.event_type = EventType::INTERMEDIATE;
    fcc_top.gate_type = GateType::AND;
    fta->addGateEvent(fcc_top);

    GateEvent stall_top;
    stall_top.event_id = "INT_STALL_TOP";
    stall_top.name = "Stall Protection Failure";
    stall_top.event_type = EventType::INTERMEDIATE;
    stall_top.gate_type = GateType::AND;
    fta->addGateEvent(stall_top);

    GateEvent fep_top;
    fep_top.event_id = "INT_FEP_TOP";
    fep_top.name = "Envelope Protection Failure";
    fep_top.event_type = EventType::INTERMEDIATE;
    fep_top.gate_type = GateType::AND;
    fta->addGateEvent(fep_top);

    fta->setGateInputs("TOP_CAT", {"INT_FCC_TOP", "INT_STALL_TOP", "INT_FEP_TOP"});

    BasicEvent fcc_a;
    fcc_a.event_id = "BE_FCC_A";
    fcc_a.name = "FCC A Failure";
    fcc_a.probability = 1e-5;
    fta->addBasicEvent(fcc_a);

    BasicEvent fcc_b;
    fcc_b.event_id = "BE_FCC_B";
    fcc_b.name = "FCC B Failure";
    fcc_b.probability = 1e-5;
    fta->addBasicEvent(fcc_b);

    fta->setGateInputs("INT_FCC_TOP", {"BE_FCC_A", "BE_FCC_B"});

    BasicEvent stall_warn;
    stall_warn.event_id = "BE_STALL_WARN";
    stall_warn.name = "Stall Warning Failure";
    stall_warn.probability = 1e-6;
    fta->addBasicEvent(stall_warn);

    BasicEvent stall_push;
    stall_push.event_id = "BE_STALL_PUSH";
    stall_push.name = "Stick Pusher Failure";
    stall_push.probability = 1e-6;
    fta->addBasicEvent(stall_push);

    fta->setGateInputs("INT_STALL_TOP", {"BE_STALL_WARN", "BE_STALL_PUSH"});

    BasicEvent fep_detect;
    fep_detect.event_id = "BE_FEP_DETECT";
    fep_detect.name = "FEP Detection Failure";
    fep_detect.probability = 1e-6;
    fta->addBasicEvent(fep_detect);

    BasicEvent fep_respond;
    fep_respond.event_id = "BE_FEP_RESPOND";
    fep_respond.name = "FEP Response Failure";
    fep_respond.probability = 1e-6;
    fta->addBasicEvent(fep_respond);

    fta->setGateInputs("INT_FEP_TOP", {"BE_FEP_DETECT", "BE_FEP_RESPOND"});

    fta->linkEventToHazard("TOP_CAT", "HAZ-001: Loss of Aircraft Control");
    fta->linkEventToRequirement("TOP_CAT", "CR-SYS-04");
    fta->linkEventToRequirement("INT_FCC_TOP", "SR-FCC-01");
    fta->linkEventToRequirement("INT_STALL_TOP", "SR-SP-01");
    fta->linkEventToRequirement("INT_FEP_TOP", "SR-FEP-01");

    return fta;
}

std::string gateTypeToString(GateType type) {
    switch (type) {
        case GateType::AND: return "AND";
        case GateType::OR: return "OR";
        case GateType::XOR: return "XOR";
        case GateType::PRIORITY_AND: return "PAND";
        case GateType::INHIBIT: return "INHIBIT";
        case GateType::VOTING: return "VOTE";
        case GateType::NOT: return "NOT";
        case GateType::TRANSFER_IN: return "TRANSFER_IN";
        case GateType::TRANSFER_OUT: return "TRANSFER_OUT";
        default: return "UNKNOWN";
    }
}

std::string eventTypeToString(EventType type) {
    switch (type) {
        case EventType::TOP: return "TOP";
        case EventType::INTERMEDIATE: return "INTERMEDIATE";
        case EventType::BASIC: return "BASIC";
        case EventType::UNDEVELOPED: return "UNDEVELOPED";
        case EventType::HOUSE: return "HOUSE";
        case EventType::CONDITIONING: return "CONDITIONING";
        case EventType::EXTERNAL: return "EXTERNAL";
        default: return "UNKNOWN";
    }
}

std::string severityCategoryToString(SeverityCategory severity) {
    switch (severity) {
        case SeverityCategory::CATASTROPHIC: return "Catastrophic";
        case SeverityCategory::HAZARDOUS: return "Hazardous";
        case SeverityCategory::MAJOR: return "Major";
        case SeverityCategory::MINOR: return "Minor";
        case SeverityCategory::NO_SAFETY_EFFECT: return "No Safety Effect";
        default: return "Unknown";
    }
}

GateType stringToGateType(const std::string& str) {
    if (str == "AND") return GateType::AND;
    if (str == "OR") return GateType::OR;
    if (str == "XOR") return GateType::XOR;
    if (str == "PAND") return GateType::PRIORITY_AND;
    if (str == "INHIBIT") return GateType::INHIBIT;
    if (str == "VOTE") return GateType::VOTING;
    if (str == "NOT") return GateType::NOT;
    return GateType::OR;
}

EventType stringToEventType(const std::string& str) {
    if (str == "TOP") return EventType::TOP;
    if (str == "INTERMEDIATE") return EventType::INTERMEDIATE;
    if (str == "BASIC") return EventType::BASIC;
    if (str == "UNDEVELOPED") return EventType::UNDEVELOPED;
    if (str == "HOUSE") return EventType::HOUSE;
    if (str == "CONDITIONING") return EventType::CONDITIONING;
    if (str == "EXTERNAL") return EventType::EXTERNAL;
    return EventType::BASIC;
}

SeverityCategory stringToSeverityCategory(const std::string& str) {
    if (str == "Catastrophic") return SeverityCategory::CATASTROPHIC;
    if (str == "Hazardous") return SeverityCategory::HAZARDOUS;
    if (str == "Major") return SeverityCategory::MAJOR;
    if (str == "Minor") return SeverityCategory::MINOR;
    if (str == "No Safety Effect") return SeverityCategory::NO_SAFETY_EFFECT;
    return SeverityCategory::CATASTROPHIC;
}

}  // namespace fta
