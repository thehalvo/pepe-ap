/**
 * @file fmea_analysis_generator.cpp
 * @brief Implementation of Formal FMEA/FMECA Analysis Generator
 *
 * Implements FMEA/FMECA computational engine per ARP4761 and MIL-STD-1629A
 * requirements for DO-178C/ARP4754A certification.
 */

#include "fmea_analysis_generator.h"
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

namespace fmea {

struct FMEAAnalysisGenerator::Implementation {
    std::string system_name_;
    double operating_time_ = 1.0;
    uint32_t rpn_threshold_ = 100;

    std::map<std::string, FailureMode> failure_modes_;
    std::map<std::string, std::vector<std::string>> common_cause_groups_;

    std::map<std::string, std::vector<std::string>> mode_to_hazards_;
    std::map<std::string, std::vector<std::string>> mode_to_requirements_;
    std::map<std::string, std::vector<std::string>> mode_to_tests_;

    mutable std::vector<RPNResult> cached_rpn_results_;
    mutable bool rpn_cache_valid_ = false;
};

FMEAAnalysisGenerator::FMEAAnalysisGenerator()
    : impl_(std::make_unique<Implementation>()) {
}

FMEAAnalysisGenerator::FMEAAnalysisGenerator(const std::string& system_name)
    : impl_(std::make_unique<Implementation>()) {
    impl_->system_name_ = system_name;
}

FMEAAnalysisGenerator::~FMEAAnalysisGenerator() = default;

FMEAAnalysisGenerator::FMEAAnalysisGenerator(FMEAAnalysisGenerator&&) noexcept = default;
FMEAAnalysisGenerator& FMEAAnalysisGenerator::operator=(FMEAAnalysisGenerator&&) noexcept = default;

void FMEAAnalysisGenerator::setSystemName(const std::string& name) {
    impl_->system_name_ = name;
}

std::string FMEAAnalysisGenerator::getSystemName() const {
    return impl_->system_name_;
}

void FMEAAnalysisGenerator::setOperatingTime(double hours) {
    impl_->operating_time_ = hours;
}

void FMEAAnalysisGenerator::setRPNThreshold(uint32_t threshold) {
    impl_->rpn_threshold_ = threshold;
}

void FMEAAnalysisGenerator::addFailureMode(const FailureMode& mode) {
    impl_->failure_modes_[mode.failure_mode_id] = mode;
    impl_->rpn_cache_valid_ = false;

    for (const auto& hazard_id : mode.hazard_ids) {
        impl_->mode_to_hazards_[mode.failure_mode_id].push_back(hazard_id);
    }
    for (const auto& req_id : mode.requirement_ids) {
        impl_->mode_to_requirements_[mode.failure_mode_id].push_back(req_id);
    }
    for (const auto& test_id : mode.test_ids) {
        impl_->mode_to_tests_[mode.failure_mode_id].push_back(test_id);
    }
}

void FMEAAnalysisGenerator::updateFailureMode(const std::string& mode_id,
                                               const FailureMode& mode) {
    auto it = impl_->failure_modes_.find(mode_id);
    if (it != impl_->failure_modes_.end()) {
        it->second = mode;
        impl_->rpn_cache_valid_ = false;
    }
}

void FMEAAnalysisGenerator::removeFailureMode(const std::string& mode_id) {
    impl_->failure_modes_.erase(mode_id);
    impl_->mode_to_hazards_.erase(mode_id);
    impl_->mode_to_requirements_.erase(mode_id);
    impl_->mode_to_tests_.erase(mode_id);
    impl_->rpn_cache_valid_ = false;
}

void FMEAAnalysisGenerator::setFailureRate(const std::string& mode_id,
                                            double failure_rate) {
    auto it = impl_->failure_modes_.find(mode_id);
    if (it != impl_->failure_modes_.end()) {
        it->second.failure_rate = failure_rate;
        impl_->rpn_cache_valid_ = false;
    }
}

void FMEAAnalysisGenerator::setFailureRateBounds(const std::string& mode_id,
                                                  double lower_bound,
                                                  double upper_bound) {
    auto it = impl_->failure_modes_.find(mode_id);
    if (it != impl_->failure_modes_.end()) {
        it->second.failure_rate_lower_bound = lower_bound;
        it->second.failure_rate_upper_bound = upper_bound;
    }
}

void FMEAAnalysisGenerator::setModeFailureProbability(const std::string& mode_id,
                                                       double alpha) {
    auto it = impl_->failure_modes_.find(mode_id);
    if (it != impl_->failure_modes_.end()) {
        it->second.mode_failure_probability = alpha;
    }
}

void FMEAAnalysisGenerator::setConditionalProbability(const std::string& mode_id,
                                                       double beta) {
    auto it = impl_->failure_modes_.find(mode_id);
    if (it != impl_->failure_modes_.end()) {
        it->second.conditional_probability = beta;
    }
}

void FMEAAnalysisGenerator::setSeverityRating(const std::string& mode_id,
                                               SeverityRating rating) {
    auto it = impl_->failure_modes_.find(mode_id);
    if (it != impl_->failure_modes_.end()) {
        it->second.severity_rating = rating;
        impl_->rpn_cache_valid_ = false;
    }
}

void FMEAAnalysisGenerator::setOccurrenceRating(const std::string& mode_id,
                                                 OccurrenceRating rating) {
    auto it = impl_->failure_modes_.find(mode_id);
    if (it != impl_->failure_modes_.end()) {
        it->second.occurrence_rating = rating;
        impl_->rpn_cache_valid_ = false;
    }
}

void FMEAAnalysisGenerator::setDetectionRating(const std::string& mode_id,
                                                DetectionRating rating) {
    auto it = impl_->failure_modes_.find(mode_id);
    if (it != impl_->failure_modes_.end()) {
        it->second.detection_rating = rating;
        impl_->rpn_cache_valid_ = false;
    }
}

void FMEAAnalysisGenerator::setSeverityCategory(const std::string& mode_id,
                                                 SeverityCategory category) {
    auto it = impl_->failure_modes_.find(mode_id);
    if (it != impl_->failure_modes_.end()) {
        it->second.severity_category = category;
    }
}

void FMEAAnalysisGenerator::linkModeToHazard(const std::string& mode_id,
                                              const std::string& hazard_id) {
    impl_->mode_to_hazards_[mode_id].push_back(hazard_id);
}

void FMEAAnalysisGenerator::linkModeToRequirement(const std::string& mode_id,
                                                   const std::string& requirement_id) {
    impl_->mode_to_requirements_[mode_id].push_back(requirement_id);
}

void FMEAAnalysisGenerator::linkModeToTest(const std::string& mode_id,
                                            const std::string& test_id) {
    impl_->mode_to_tests_[mode_id].push_back(test_id);
}

void FMEAAnalysisGenerator::markAsSinglePointFailure(const std::string& mode_id,
                                                      bool is_spf) {
    auto it = impl_->failure_modes_.find(mode_id);
    if (it != impl_->failure_modes_.end()) {
        it->second.is_single_point_failure = is_spf;
    }
}

void FMEAAnalysisGenerator::markAsLatentFailure(const std::string& mode_id,
                                                 bool is_latent) {
    auto it = impl_->failure_modes_.find(mode_id);
    if (it != impl_->failure_modes_.end()) {
        it->second.is_latent_failure = is_latent;
    }
}

void FMEAAnalysisGenerator::addCommonCauseGroup(const std::string& group_id,
                                                 const std::vector<std::string>& mode_ids) {
    impl_->common_cause_groups_[group_id] = mode_ids;

    for (const auto& mode_id : mode_ids) {
        auto it = impl_->failure_modes_.find(mode_id);
        if (it != impl_->failure_modes_.end()) {
            it->second.is_common_cause = true;
            it->second.common_cause_group = group_id;
        }
    }
}

uint32_t FMEAAnalysisGenerator::severityRatingToValue(SeverityRating rating) const {
    return static_cast<uint32_t>(rating);
}

uint32_t FMEAAnalysisGenerator::occurrenceRatingToValue(OccurrenceRating rating) const {
    return static_cast<uint32_t>(rating);
}

uint32_t FMEAAnalysisGenerator::detectionRatingToValue(DetectionRating rating) const {
    return static_cast<uint32_t>(rating);
}

double FMEAAnalysisGenerator::occurrenceRatingToProbability(OccurrenceRating rating) const {
    switch (rating) {
        case OccurrenceRating::ALMOST_IMPOSSIBLE: return 1.0 / 1500000.0;
        case OccurrenceRating::REMOTE:            return 1.0 / 150000.0;
        case OccurrenceRating::VERY_LOW:          return 1.0 / 15000.0;
        case OccurrenceRating::LOW:               return 1.0 / 2000.0;
        case OccurrenceRating::MODERATELY_LOW:    return 1.0 / 400.0;
        case OccurrenceRating::MODERATE:          return 1.0 / 80.0;
        case OccurrenceRating::MODERATELY_HIGH:   return 1.0 / 20.0;
        case OccurrenceRating::HIGH:              return 1.0 / 8.0;
        case OccurrenceRating::VERY_HIGH:         return 1.0 / 3.0;
        case OccurrenceRating::ALMOST_CERTAIN:    return 1.0 / 2.0;
        default: return 1.0 / 1000.0;
    }
}

OccurrenceRating FMEAAnalysisGenerator::probabilityToOccurrenceRating(double probability) const {
    if (probability <= 1.0 / 1500000.0) return OccurrenceRating::ALMOST_IMPOSSIBLE;
    if (probability <= 1.0 / 150000.0)  return OccurrenceRating::REMOTE;
    if (probability <= 1.0 / 15000.0)   return OccurrenceRating::VERY_LOW;
    if (probability <= 1.0 / 2000.0)    return OccurrenceRating::LOW;
    if (probability <= 1.0 / 400.0)     return OccurrenceRating::MODERATELY_LOW;
    if (probability <= 1.0 / 80.0)      return OccurrenceRating::MODERATE;
    if (probability <= 1.0 / 20.0)      return OccurrenceRating::MODERATELY_HIGH;
    if (probability <= 1.0 / 8.0)       return OccurrenceRating::HIGH;
    if (probability <= 1.0 / 3.0)       return OccurrenceRating::VERY_HIGH;
    return OccurrenceRating::ALMOST_CERTAIN;
}

RiskLevel FMEAAnalysisGenerator::calculateRiskLevel(uint32_t rpn) const {
    if (rpn >= 500) return RiskLevel::CRITICAL;
    if (rpn >= 200) return RiskLevel::HIGH;
    if (rpn >= 50)  return RiskLevel::MEDIUM;
    return RiskLevel::LOW;
}

RiskLevel FMEAAnalysisGenerator::getRiskLevel(SeverityCategory severity,
                                               OccurrenceRating occurrence) const {
    int sev_val = static_cast<int>(severity);
    int occ_val = static_cast<int>(occurrence);

    if (severity == SeverityCategory::CATASTROPHIC) {
        if (occ_val >= 5) return RiskLevel::CRITICAL;
        if (occ_val >= 3) return RiskLevel::HIGH;
        return RiskLevel::MEDIUM;
    }

    if (severity == SeverityCategory::HAZARDOUS) {
        if (occ_val >= 7) return RiskLevel::CRITICAL;
        if (occ_val >= 4) return RiskLevel::HIGH;
        return RiskLevel::MEDIUM;
    }

    if (severity == SeverityCategory::MAJOR) {
        if (occ_val >= 8) return RiskLevel::HIGH;
        if (occ_val >= 5) return RiskLevel::MEDIUM;
        return RiskLevel::LOW;
    }

    if (severity == SeverityCategory::MINOR) {
        if (occ_val >= 9) return RiskLevel::MEDIUM;
        return RiskLevel::LOW;
    }

    return RiskLevel::LOW;
}

std::string FMEAAnalysisGenerator::riskLevelToColor(RiskLevel level) const {
    switch (level) {
        case RiskLevel::LOW:      return "#27ae60";
        case RiskLevel::MEDIUM:   return "#f39c12";
        case RiskLevel::HIGH:     return "#e74c3c";
        case RiskLevel::CRITICAL: return "#8e44ad";
        default: return "#95a5a6";
    }
}

std::string FMEAAnalysisGenerator::riskLevelToString(RiskLevel level) const {
    switch (level) {
        case RiskLevel::LOW:      return "Low";
        case RiskLevel::MEDIUM:   return "Medium";
        case RiskLevel::HIGH:     return "High";
        case RiskLevel::CRITICAL: return "Critical";
        default: return "Unknown";
    }
}

std::string FMEAAnalysisGenerator::severityCategoryToString(SeverityCategory category) const {
    switch (category) {
        case SeverityCategory::CATASTROPHIC:     return "Catastrophic";
        case SeverityCategory::HAZARDOUS:        return "Hazardous";
        case SeverityCategory::MAJOR:            return "Major";
        case SeverityCategory::MINOR:            return "Minor";
        case SeverityCategory::NO_SAFETY_EFFECT: return "No Safety Effect";
        default: return "Unknown";
    }
}

std::string FMEAAnalysisGenerator::severityRatingToString(SeverityRating rating) const {
    switch (rating) {
        case SeverityRating::NONE:                return "None";
        case SeverityRating::VERY_MINOR:          return "Very Minor";
        case SeverityRating::MINOR:               return "Minor";
        case SeverityRating::VERY_LOW:            return "Very Low";
        case SeverityRating::LOW:                 return "Low";
        case SeverityRating::MODERATE:            return "Moderate";
        case SeverityRating::HIGH:                return "High";
        case SeverityRating::VERY_HIGH:           return "Very High";
        case SeverityRating::HAZARDOUS_WARNING:   return "Hazardous with Warning";
        case SeverityRating::HAZARDOUS_NO_WARNING: return "Hazardous without Warning";
        default: return "Unknown";
    }
}

std::string FMEAAnalysisGenerator::occurrenceRatingToString(OccurrenceRating rating) const {
    switch (rating) {
        case OccurrenceRating::ALMOST_IMPOSSIBLE: return "Almost Impossible";
        case OccurrenceRating::REMOTE:            return "Remote";
        case OccurrenceRating::VERY_LOW:          return "Very Low";
        case OccurrenceRating::LOW:               return "Low";
        case OccurrenceRating::MODERATELY_LOW:    return "Moderately Low";
        case OccurrenceRating::MODERATE:          return "Moderate";
        case OccurrenceRating::MODERATELY_HIGH:   return "Moderately High";
        case OccurrenceRating::HIGH:              return "High";
        case OccurrenceRating::VERY_HIGH:         return "Very High";
        case OccurrenceRating::ALMOST_CERTAIN:    return "Almost Certain";
        default: return "Unknown";
    }
}

std::string FMEAAnalysisGenerator::detectionRatingToString(DetectionRating rating) const {
    switch (rating) {
        case DetectionRating::ALMOST_CERTAIN:    return "Almost Certain";
        case DetectionRating::VERY_HIGH:         return "Very High";
        case DetectionRating::HIGH:              return "High";
        case DetectionRating::MODERATELY_HIGH:   return "Moderately High";
        case DetectionRating::MODERATE:          return "Moderate";
        case DetectionRating::LOW:               return "Low";
        case DetectionRating::VERY_LOW:          return "Very Low";
        case DetectionRating::REMOTE:            return "Remote";
        case DetectionRating::VERY_REMOTE:       return "Very Remote";
        case DetectionRating::ALMOST_IMPOSSIBLE: return "Almost Impossible";
        default: return "Unknown";
    }
}

std::string FMEAAnalysisGenerator::failureModeCategoryToString(FailureModeCategory category) const {
    switch (category) {
        case FailureModeCategory::OPEN_CIRCUIT:       return "Open Circuit";
        case FailureModeCategory::SHORT_CIRCUIT:      return "Short Circuit";
        case FailureModeCategory::DRIFT:              return "Drift";
        case FailureModeCategory::INTERMITTENT:       return "Intermittent";
        case FailureModeCategory::STUCK:              return "Stuck";
        case FailureModeCategory::LEAKAGE:            return "Leakage";
        case FailureModeCategory::ERRATIC_OUTPUT:     return "Erratic Output";
        case FailureModeCategory::NO_OUTPUT:          return "No Output";
        case FailureModeCategory::FALSE_OUTPUT:       return "False Output";
        case FailureModeCategory::DEGRADED_OUTPUT:    return "Degraded Output";
        case FailureModeCategory::OUT_OF_TOLERANCE:   return "Out of Tolerance";
        case FailureModeCategory::STRUCTURAL_FAILURE: return "Structural Failure";
        case FailureModeCategory::SOFTWARE_ERROR:     return "Software Error";
        case FailureModeCategory::TIMING_FAILURE:     return "Timing Failure";
        case FailureModeCategory::DATA_CORRUPTION:    return "Data Corruption";
        case FailureModeCategory::OTHER:              return "Other";
        default: return "Unknown";
    }
}

double FMEAAnalysisGenerator::severityToProbabilityRequirement(SeverityCategory severity) const {
    switch (severity) {
        case SeverityCategory::CATASTROPHIC:     return 1e-9;
        case SeverityCategory::HAZARDOUS:        return 1e-7;
        case SeverityCategory::MAJOR:            return 1e-5;
        case SeverityCategory::MINOR:            return 1e-3;
        case SeverityCategory::NO_SAFETY_EFFECT: return 1.0;
        default: return 1e-9;
    }
}

std::string FMEAAnalysisGenerator::formatProbability(double prob) const {
    std::stringstream ss;
    if (prob == 0.0) {
        ss << "0";
    } else if (prob < 1e-10) {
        ss << "<1E-10";
    } else {
        ss << std::scientific << std::setprecision(2) << prob;
    }
    return ss.str();
}

std::string FMEAAnalysisGenerator::formatCriticality(double criticality) const {
    std::stringstream ss;
    ss << std::scientific << std::setprecision(3) << criticality;
    return ss.str();
}

RPNResult FMEAAnalysisGenerator::calculateRPN(const std::string& mode_id) const {
    RPNResult result;
    result.failure_mode_id = mode_id;

    auto it = impl_->failure_modes_.find(mode_id);
    if (it == impl_->failure_modes_.end()) {
        result.severity = 1;
        result.occurrence = 1;
        result.detection = 1;
        result.rpn = 1;
        result.risk_level = RiskLevel::LOW;
        result.requires_action = false;
        return result;
    }

    const FailureMode& mode = it->second;

    result.severity = severityRatingToValue(mode.severity_rating);
    result.occurrence = occurrenceRatingToValue(mode.occurrence_rating);
    result.detection = detectionRatingToValue(mode.detection_rating);

    result.rpn = result.severity * result.occurrence * result.detection;
    result.risk_level = calculateRiskLevel(result.rpn);
    if (mode.severity_rating == SeverityRating::HAZARDOUS_NO_WARNING) {
        result.risk_level = RiskLevel::CRITICAL;
    }
    result.requires_action = (result.rpn >= impl_->rpn_threshold_);

    if (result.requires_action) {
        std::stringstream ss;
        if (result.severity >= 8) {
            ss << "Reduce severity through design change or redundancy. ";
        }
        if (result.occurrence >= 6) {
            ss << "Improve reliability or add preventive controls. ";
        }
        if (result.detection >= 7) {
            ss << "Enhance detection methods or add monitoring. ";
        }
        result.action_recommendation = ss.str();
    }

    return result;
}

std::vector<RPNResult> FMEAAnalysisGenerator::calculateAllRPNs() const {
    if (impl_->rpn_cache_valid_) {
        return impl_->cached_rpn_results_;
    }

    std::vector<RPNResult> results;
    results.reserve(impl_->failure_modes_.size());

    for (const auto& [mode_id, mode] : impl_->failure_modes_) {
        results.push_back(calculateRPN(mode_id));
    }

    std::sort(results.begin(), results.end(),
              [](const RPNResult& a, const RPNResult& b) {
                  return a.rpn > b.rpn;
              });

    impl_->cached_rpn_results_ = results;
    impl_->rpn_cache_valid_ = true;

    return results;
}

ModeCriticalityNumber FMEAAnalysisGenerator::calculateModeCriticality(
    const std::string& mode_id) const {

    ModeCriticalityNumber result;
    result.failure_mode_id = mode_id;

    auto it = impl_->failure_modes_.find(mode_id);
    if (it == impl_->failure_modes_.end()) {
        result.alpha = 0.0;
        result.beta = 0.0;
        result.lambda = 0.0;
        result.operating_time = 0.0;
        result.criticality_number = 0.0;
        result.severity = SeverityCategory::NO_SAFETY_EFFECT;
        return result;
    }

    const FailureMode& mode = it->second;

    result.alpha = (mode.mode_failure_probability > 0)
                   ? mode.mode_failure_probability : 1.0;
    result.beta = (mode.conditional_probability > 0)
                  ? mode.conditional_probability : 1.0;
    result.lambda = mode.failure_rate;
    result.operating_time = (mode.exposure_time > 0)
                           ? mode.exposure_time : impl_->operating_time_;
    result.severity = mode.severity_category;

    result.criticality_number = result.alpha * result.beta *
                                result.lambda * result.operating_time;

    return result;
}

std::vector<ModeCriticalityNumber> FMEAAnalysisGenerator::calculateAllModeCriticalities() const {
    std::vector<ModeCriticalityNumber> results;
    results.reserve(impl_->failure_modes_.size());

    for (const auto& [mode_id, mode] : impl_->failure_modes_) {
        results.push_back(calculateModeCriticality(mode_id));
    }

    std::sort(results.begin(), results.end(),
              [](const ModeCriticalityNumber& a, const ModeCriticalityNumber& b) {
                  return a.criticality_number > b.criticality_number;
              });

    return results;
}

ItemCriticalityNumber FMEAAnalysisGenerator::calculateItemCriticality(
    const std::string& item_id) const {

    ItemCriticalityNumber result;
    result.item_id = item_id;
    result.total_criticality = 0.0;

    for (auto cat : {SeverityCategory::CATASTROPHIC, SeverityCategory::HAZARDOUS,
                     SeverityCategory::MAJOR, SeverityCategory::MINOR,
                     SeverityCategory::NO_SAFETY_EFFECT}) {
        result.criticality_by_severity[cat] = 0.0;
    }

    for (const auto& [mode_id, mode] : impl_->failure_modes_) {
        if (mode.component_id == item_id) {
            ModeCriticalityNumber mode_crit = calculateModeCriticality(mode_id);
            result.criticality_by_severity[mode_crit.severity] += mode_crit.criticality_number;
            result.total_criticality += mode_crit.criticality_number;
            result.contributing_modes.push_back(mode_id);
        }
    }

    return result;
}

std::vector<ItemCriticalityNumber> FMEAAnalysisGenerator::calculateAllItemCriticalities() const {
    std::set<std::string> item_ids;
    for (const auto& [mode_id, mode] : impl_->failure_modes_) {
        item_ids.insert(mode.component_id);
    }

    std::vector<ItemCriticalityNumber> results;
    results.reserve(item_ids.size());

    for (const auto& item_id : item_ids) {
        ItemCriticalityNumber item_crit = calculateItemCriticality(item_id);

        auto mode_it = std::find_if(impl_->failure_modes_.begin(), impl_->failure_modes_.end(),
                                    [&item_id](const auto& pair) {
                                        return pair.second.component_id == item_id;
                                    });
        if (mode_it != impl_->failure_modes_.end()) {
            item_crit.item_name = mode_it->second.component_name;
        }

        results.push_back(item_crit);
    }

    std::sort(results.begin(), results.end(),
              [](const ItemCriticalityNumber& a, const ItemCriticalityNumber& b) {
                  return a.total_criticality > b.total_criticality;
              });

    return results;
}

std::vector<FailureModeImportance> FMEAAnalysisGenerator::calculateImportanceMeasures() const {
    std::vector<FailureModeImportance> results;

    auto rpn_results = calculateAllRPNs();
    auto crit_results = calculateAllModeCriticalities();

    double total_rpn = 0.0;
    double total_crit = 0.0;

    for (const auto& rpn : rpn_results) {
        total_rpn += rpn.rpn;
    }
    for (const auto& crit : crit_results) {
        total_crit += crit.criticality_number;
    }

    std::map<std::string, uint32_t> rpn_map;
    std::map<std::string, double> crit_map;

    for (const auto& rpn : rpn_results) {
        rpn_map[rpn.failure_mode_id] = rpn.rpn;
    }
    for (const auto& crit : crit_results) {
        crit_map[crit.failure_mode_id] = crit.criticality_number;
    }

    results.reserve(impl_->failure_modes_.size());

    for (const auto& [mode_id, mode] : impl_->failure_modes_) {
        FailureModeImportance imp;
        imp.failure_mode_id = mode_id;

        uint32_t mode_rpn = rpn_map.count(mode_id) ? rpn_map[mode_id] : 0;
        double mode_crit = crit_map.count(mode_id) ? crit_map[mode_id] : 0.0;

        imp.rpn_contribution = (total_rpn > 0)
                               ? static_cast<double>(mode_rpn) / total_rpn : 0.0;
        imp.criticality_contribution = (total_crit > 0)
                                       ? mode_crit / total_crit : 0.0;

        imp.risk_contribution = 0.5 * imp.rpn_contribution + 0.5 * imp.criticality_contribution;

        results.push_back(imp);
    }

    std::sort(results.begin(), results.end(),
              [](const FailureModeImportance& a, const FailureModeImportance& b) {
                  return a.risk_contribution > b.risk_contribution;
              });

    double cumulative = 0.0;
    uint32_t rank = 1;
    size_t vital_threshold = static_cast<size_t>(results.size() * 0.2);

    for (auto& imp : results) {
        imp.pareto_rank = rank++;
        cumulative += imp.risk_contribution * 100.0;
        imp.cumulative_risk_percent = cumulative;
        imp.is_vital_few = (imp.pareto_rank <= vital_threshold);
    }

    return results;
}

std::vector<std::pair<std::string, uint32_t>> FMEAAnalysisGenerator::rankByRPN() const {
    auto rpn_results = calculateAllRPNs();
    std::vector<std::pair<std::string, uint32_t>> ranked;

    for (const auto& rpn : rpn_results) {
        ranked.push_back({rpn.failure_mode_id, rpn.rpn});
    }

    return ranked;
}

std::vector<std::pair<std::string, double>> FMEAAnalysisGenerator::rankByCriticality() const {
    auto crit_results = calculateAllModeCriticalities();
    std::vector<std::pair<std::string, double>> ranked;

    for (const auto& crit : crit_results) {
        ranked.push_back({crit.failure_mode_id, crit.criticality_number});
    }

    return ranked;
}

std::vector<std::pair<std::string, double>> FMEAAnalysisGenerator::performParetoAnalysis() const {
    auto importance = calculateImportanceMeasures();
    std::vector<std::pair<std::string, double>> pareto;

    for (const auto& imp : importance) {
        pareto.push_back({imp.failure_mode_id, imp.cumulative_risk_percent});
    }

    return pareto;
}

FMECAUncertaintyResults FMEAAnalysisGenerator::analyzeUncertainty(uint64_t num_samples) const {
    FMECAUncertaintyResults results;
    results.monte_carlo_samples = num_samples;

    std::random_device rd;
    std::mt19937 gen(rd());

    std::vector<double> samples;
    samples.reserve(num_samples);

    std::map<std::string, double> original_rates;
    for (const auto& [mode_id, mode] : impl_->failure_modes_) {
        original_rates[mode_id] = mode.failure_rate;
    }

    for (uint64_t i = 0; i < num_samples; ++i) {
        for (auto& [mode_id, mode] : impl_->failure_modes_) {
            double lower = mode.failure_rate_lower_bound;
            double upper = mode.failure_rate_upper_bound;

            if (lower <= 0 || upper <= 0) {
                lower = mode.failure_rate / 3.0;
                upper = mode.failure_rate * 3.0;
            }

            if (lower > 0 && upper > 0) {
                double mean_ln = std::log(mode.failure_rate);
                double sigma_ln = std::log(3.0) / 1.645;

                std::lognormal_distribution<> dist(mean_ln, sigma_ln);
                const_cast<FailureMode&>(mode).failure_rate = dist(gen);
            }
        }

        double total_crit = 0.0;
        for (const auto& [mode_id, mode] : impl_->failure_modes_) {
            double alpha = (mode.mode_failure_probability > 0)
                           ? mode.mode_failure_probability : 1.0;
            double beta = (mode.conditional_probability > 0)
                          ? mode.conditional_probability : 1.0;
            total_crit += alpha * beta * mode.failure_rate * impl_->operating_time_;
        }

        samples.push_back(total_crit);
    }

    for (auto& [mode_id, mode] : impl_->failure_modes_) {
        const_cast<FailureMode&>(mode).failure_rate = original_rates[mode_id];
    }

    std::sort(samples.begin(), samples.end());

    results.percentile_5 = samples[static_cast<size_t>(0.05 * num_samples)];
    results.median_criticality = samples[num_samples / 2];
    results.percentile_95 = samples[static_cast<size_t>(0.95 * num_samples)];

    results.mean_criticality = std::accumulate(samples.begin(), samples.end(), 0.0) / num_samples;

    double sq_sum = 0.0;
    for (double s : samples) {
        sq_sum += (s - results.mean_criticality) * (s - results.mean_criticality);
    }
    results.std_deviation = std::sqrt(sq_sum / num_samples);

    results.error_factor = (results.percentile_95 > 0 && results.percentile_5 > 0)
                           ? std::sqrt(results.percentile_95 / results.percentile_5)
                           : 3.0;

    size_t num_bins = 50;
    double min_val = samples.front();
    double max_val = samples.back();
    double bin_width = (max_val - min_val) / num_bins;

    results.criticality_distribution.resize(num_bins);
    for (size_t i = 0; i < num_bins; ++i) {
        double bin_center = min_val + (i + 0.5) * bin_width;
        size_t count = std::count_if(samples.begin(), samples.end(),
                                      [&](double s) {
                                          return s >= min_val + i * bin_width &&
                                                 s < min_val + (i + 1) * bin_width;
                                      });
        results.criticality_distribution[i] = {bin_center, static_cast<double>(count) / num_samples};
    }

    return results;
}

std::vector<std::vector<RiskMatrixCell>> FMEAAnalysisGenerator::generateRiskMatrix() const {
    std::vector<SeverityCategory> severities = {
        SeverityCategory::CATASTROPHIC,
        SeverityCategory::HAZARDOUS,
        SeverityCategory::MAJOR,
        SeverityCategory::MINOR,
        SeverityCategory::NO_SAFETY_EFFECT
    };

    std::vector<OccurrenceRating> occurrences = {
        OccurrenceRating::ALMOST_CERTAIN,
        OccurrenceRating::VERY_HIGH,
        OccurrenceRating::HIGH,
        OccurrenceRating::MODERATELY_HIGH,
        OccurrenceRating::MODERATE,
        OccurrenceRating::MODERATELY_LOW,
        OccurrenceRating::LOW,
        OccurrenceRating::VERY_LOW,
        OccurrenceRating::REMOTE,
        OccurrenceRating::ALMOST_IMPOSSIBLE
    };

    std::vector<std::vector<RiskMatrixCell>> matrix;
    matrix.resize(occurrences.size());

    for (size_t row = 0; row < occurrences.size(); ++row) {
        matrix[row].resize(severities.size());

        for (size_t col = 0; col < severities.size(); ++col) {
            RiskMatrixCell& cell = matrix[row][col];
            cell.severity = severities[col];
            cell.occurrence = occurrences[row];
            cell.risk_level = getRiskLevel(severities[col], occurrences[row]);
            cell.color_code = riskLevelToColor(cell.risk_level);
            cell.failure_mode_count = 0;
        }
    }

    for (const auto& [mode_id, mode] : impl_->failure_modes_) {
        size_t row = static_cast<size_t>(10 - static_cast<int>(mode.occurrence_rating));
        size_t col = static_cast<size_t>(mode.severity_category) - 1;

        if (row < matrix.size() && col < matrix[0].size()) {
            matrix[row][col].failure_mode_ids.push_back(mode_id);
            matrix[row][col].failure_mode_count++;
        }
    }

    return matrix;
}

std::vector<FailureMode> FMEAAnalysisGenerator::getSinglePointFailures() const {
    std::vector<FailureMode> spfs;
    for (const auto& [mode_id, mode] : impl_->failure_modes_) {
        if (mode.is_single_point_failure) {
            spfs.push_back(mode);
        }
    }
    return spfs;
}

std::vector<FailureMode> FMEAAnalysisGenerator::getLatentFailures() const {
    std::vector<FailureMode> latent;
    for (const auto& [mode_id, mode] : impl_->failure_modes_) {
        if (mode.is_latent_failure) {
            latent.push_back(mode);
        }
    }
    return latent;
}

std::vector<FailureMode> FMEAAnalysisGenerator::getCommonCauseFailures() const {
    std::vector<FailureMode> ccf;
    for (const auto& [mode_id, mode] : impl_->failure_modes_) {
        if (mode.is_common_cause) {
            ccf.push_back(mode);
        }
    }
    return ccf;
}

std::vector<FailureMode> FMEAAnalysisGenerator::getHighRiskModes() const {
    std::vector<FailureMode> high_risk;
    for (const auto& [mode_id, mode] : impl_->failure_modes_) {
        RPNResult rpn = calculateRPN(mode_id);
        if (rpn.risk_level == RiskLevel::HIGH || rpn.risk_level == RiskLevel::CRITICAL) {
            high_risk.push_back(mode);
        }
    }
    return high_risk;
}

std::vector<FailureMode> FMEAAnalysisGenerator::getModesAboveRPNThreshold() const {
    std::vector<FailureMode> above_threshold;
    for (const auto& [mode_id, mode] : impl_->failure_modes_) {
        RPNResult rpn = calculateRPN(mode_id);
        if (rpn.rpn >= impl_->rpn_threshold_) {
            above_threshold.push_back(mode);
        }
    }
    return above_threshold;
}

std::vector<FailureMode> FMEAAnalysisGenerator::getModesRequiringAction() const {
    std::vector<FailureMode> requiring_action;
    for (const auto& [mode_id, mode] : impl_->failure_modes_) {
        RPNResult rpn = calculateRPN(mode_id);
        if (rpn.requires_action && !mode.action_completed) {
            requiring_action.push_back(mode);
        }
    }
    return requiring_action;
}

FMEAResults FMEAAnalysisGenerator::analyze() {
    auto start_time = std::chrono::steady_clock::now();

    FMEAResults results;
    results.analysis_id = "FMEA_" + impl_->system_name_ + "_" +
                          std::to_string(std::chrono::system_clock::now().time_since_epoch().count());

    auto now = std::chrono::system_clock::now();
    auto time_t_now = std::chrono::system_clock::to_time_t(now);
    std::stringstream ss;
    ss << std::put_time(std::localtime(&time_t_now), "%Y-%m-%d %H:%M:%S");
    results.analysis_date = ss.str();

    results.system_name = impl_->system_name_;

    for (const auto& [mode_id, mode] : impl_->failure_modes_) {
        results.failure_modes.push_back(mode);
    }

    results.rpn_results = calculateAllRPNs();
    results.mode_criticalities = calculateAllModeCriticalities();
    results.item_criticalities = calculateAllItemCriticalities();
    results.importance_rankings = calculateImportanceMeasures();
    results.risk_matrix = generateRiskMatrix();

    results.total_failure_modes = impl_->failure_modes_.size();
    results.single_point_failures = getSinglePointFailures().size();
    results.latent_failures = getLatentFailures().size();
    results.common_cause_failures = getCommonCauseFailures().size();

    results.total_rpn = 0;
    results.max_rpn = 0;
    for (const auto& rpn : results.rpn_results) {
        results.total_rpn += rpn.rpn;
        if (rpn.rpn > results.max_rpn) {
            results.max_rpn = rpn.rpn;
        }
    }
    results.average_rpn = (results.total_failure_modes > 0)
                          ? results.total_rpn / results.total_failure_modes : 0;
    results.rpn_threshold = impl_->rpn_threshold_;

    results.modes_above_threshold = 0;
    for (const auto& rpn : results.rpn_results) {
        if (rpn.rpn >= impl_->rpn_threshold_) {
            results.modes_above_threshold++;
        }
    }

    results.total_criticality = 0.0;
    for (auto cat : {SeverityCategory::CATASTROPHIC, SeverityCategory::HAZARDOUS,
                     SeverityCategory::MAJOR, SeverityCategory::MINOR,
                     SeverityCategory::NO_SAFETY_EFFECT}) {
        results.criticality_by_severity[cat] = 0.0;
    }
    for (const auto& crit : results.mode_criticalities) {
        results.total_criticality += crit.criticality_number;
        results.criticality_by_severity[crit.severity] += crit.criticality_number;
    }

    results.high_risk_modes = 0;
    results.critical_risk_modes = 0;
    results.modes_requiring_action = 0;
    for (const auto& rpn : results.rpn_results) {
        if (rpn.risk_level == RiskLevel::HIGH) results.high_risk_modes++;
        if (rpn.risk_level == RiskLevel::CRITICAL) results.critical_risk_modes++;
        if (rpn.requires_action) results.modes_requiring_action++;
    }

    std::set<std::string> all_hazards;
    std::set<std::string> all_requirements;
    for (const auto& [mode_id, hazards] : impl_->mode_to_hazards_) {
        for (const auto& h : hazards) {
            all_hazards.insert(h);
        }
    }
    for (const auto& [mode_id, reqs] : impl_->mode_to_requirements_) {
        for (const auto& r : reqs) {
            all_requirements.insert(r);
        }
    }
    results.traced_hazards = std::vector<std::string>(all_hazards.begin(), all_hazards.end());
    results.traced_requirements = std::vector<std::string>(all_requirements.begin(), all_requirements.end());

    results.meets_safety_objectives = (results.single_point_failures == 0 &&
                                       results.critical_risk_modes == 0);

    if (results.meets_safety_objectives) {
        results.compliance_statement = "The FMEA demonstrates that all failure modes have been "
                                       "identified and mitigated to acceptable risk levels. "
                                       "No single point failures leading to catastrophic conditions exist.";
    } else {
        results.compliance_statement = "WARNING: The FMEA has identified issues requiring resolution. "
                                       "Single point failures: " + std::to_string(results.single_point_failures) +
                                       ", Critical risk modes: " + std::to_string(results.critical_risk_modes) +
                                       ". Mitigation actions required before certification.";
    }

    results.calculation_method = "RPN (Severity x Occurrence x Detection) with MIL-STD-1629A criticality analysis";

    auto end_time = std::chrono::steady_clock::now();
    results.computation_time_seconds =
        std::chrono::duration<double>(end_time - start_time).count();

    return results;
}

FMEAResults FMEAAnalysisGenerator::analyzeWithMonteCarlo(uint64_t num_samples) {
    FMEAResults results = analyze();
    results.uncertainty = analyzeUncertainty(num_samples);
    results.calculation_method = "RPN with MIL-STD-1629A criticality analysis and Monte Carlo uncertainty (" +
                                 std::to_string(num_samples) + " samples)";
    return results;
}

std::string FMEAAnalysisGenerator::generateRiskMatrixSVG(int width, int height) const {
    std::stringstream svg;

    auto matrix = generateRiskMatrix();

    const int margin = 80;
    const int cell_width = (width - 2 * margin) / 5;
    const int cell_height = (height - 2 * margin) / 10;

    svg << "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n";
    svg << "<svg xmlns=\"http://www.w3.org/2000/svg\" viewBox=\"0 0 " << width << " " << height << "\">\n";

    svg << "<defs>\n";
    svg << "  <filter id=\"dropShadow\" x=\"-20%\" y=\"-20%\" width=\"140%\" height=\"140%\">\n";
    svg << "    <feDropShadow dx=\"2\" dy=\"2\" stdDeviation=\"2\" flood-opacity=\"0.3\"/>\n";
    svg << "  </filter>\n";
    svg << "</defs>\n";

    svg << "<rect x=\"0\" y=\"0\" width=\"" << width << "\" height=\"" << height << "\" fill=\"#f8f9fa\"/>\n";

    svg << "<text x=\"" << width / 2 << "\" y=\"30\" text-anchor=\"middle\" "
        << "font-family=\"Arial\" font-size=\"18\" font-weight=\"bold\" fill=\"#2c3e50\">"
        << "FMEA Risk Matrix</text>\n";
    svg << "<text x=\"" << width / 2 << "\" y=\"50\" text-anchor=\"middle\" "
        << "font-family=\"Arial\" font-size=\"12\" fill=\"#7f8c8d\">"
        << impl_->system_name_ << " | ARP4761 Compliant</text>\n";

    std::vector<std::string> severity_labels = {"Catastrophic", "Hazardous", "Major", "Minor", "No Effect"};
    for (size_t col = 0; col < 5; ++col) {
        int x = margin + col * cell_width + cell_width / 2;
        svg << "<text x=\"" << x << "\" y=\"" << margin - 5 << "\" text-anchor=\"middle\" "
            << "font-family=\"Arial\" font-size=\"10\" font-weight=\"bold\" fill=\"#2c3e50\">"
            << severity_labels[col] << "</text>\n";
    }

    svg << "<text x=\"" << margin / 2 << "\" y=\"" << (margin + height / 2 - margin) / 2 + margin
        << "\" text-anchor=\"middle\" font-family=\"Arial\" font-size=\"12\" font-weight=\"bold\" "
        << "fill=\"#2c3e50\" transform=\"rotate(-90," << margin / 2 << ","
        << (margin + height / 2 - margin) / 2 + margin << ")\">Occurrence</text>\n";

    for (size_t row = 0; row < matrix.size(); ++row) {
        for (size_t col = 0; col < matrix[row].size(); ++col) {
            const RiskMatrixCell& cell = matrix[row][col];

            int x = margin + col * cell_width;
            int y = margin + row * cell_height;

            svg << "<rect x=\"" << x << "\" y=\"" << y << "\" width=\"" << cell_width
                << "\" height=\"" << cell_height << "\" fill=\"" << cell.color_code
                << "\" stroke=\"#333\" stroke-width=\"1\" opacity=\"0.8\"/>\n";

            if (cell.failure_mode_count > 0) {
                svg << "<circle cx=\"" << (x + cell_width / 2) << "\" cy=\"" << (y + cell_height / 2)
                    << "\" r=\"" << std::min(cell_width, cell_height) / 4
                    << "\" fill=\"white\" stroke=\"#333\" stroke-width=\"1\"/>\n";
                svg << "<text x=\"" << (x + cell_width / 2) << "\" y=\"" << (y + cell_height / 2 + 4)
                    << "\" text-anchor=\"middle\" font-family=\"Arial\" font-size=\"10\" "
                    << "font-weight=\"bold\" fill=\"#333\">" << cell.failure_mode_count << "</text>\n";
            }
        }
    }

    int legend_x = margin;
    int legend_y = height - 40;
    svg << "<rect x=\"" << legend_x << "\" y=\"" << legend_y << "\" width=\"20\" height=\"15\" "
        << "fill=\"" << riskLevelToColor(RiskLevel::LOW) << "\" stroke=\"#333\"/>\n";
    svg << "<text x=\"" << legend_x + 25 << "\" y=\"" << legend_y + 12 << "\" "
        << "font-family=\"Arial\" font-size=\"10\">Low</text>\n";

    svg << "<rect x=\"" << legend_x + 80 << "\" y=\"" << legend_y << "\" width=\"20\" height=\"15\" "
        << "fill=\"" << riskLevelToColor(RiskLevel::MEDIUM) << "\" stroke=\"#333\"/>\n";
    svg << "<text x=\"" << legend_x + 105 << "\" y=\"" << legend_y + 12 << "\" "
        << "font-family=\"Arial\" font-size=\"10\">Medium</text>\n";

    svg << "<rect x=\"" << legend_x + 180 << "\" y=\"" << legend_y << "\" width=\"20\" height=\"15\" "
        << "fill=\"" << riskLevelToColor(RiskLevel::HIGH) << "\" stroke=\"#333\"/>\n";
    svg << "<text x=\"" << legend_x + 205 << "\" y=\"" << legend_y + 12 << "\" "
        << "font-family=\"Arial\" font-size=\"10\">High</text>\n";

    svg << "<rect x=\"" << legend_x + 270 << "\" y=\"" << legend_y << "\" width=\"20\" height=\"15\" "
        << "fill=\"" << riskLevelToColor(RiskLevel::CRITICAL) << "\" stroke=\"#333\"/>\n";
    svg << "<text x=\"" << legend_x + 295 << "\" y=\"" << legend_y + 12 << "\" "
        << "font-family=\"Arial\" font-size=\"10\">Critical</text>\n";

    svg << "</svg>\n";

    return svg.str();
}

std::string FMEAAnalysisGenerator::generateParetoChartSVG(int width, int height) const {
    std::stringstream svg;

    auto importance = calculateImportanceMeasures();

    const int margin_left = 80;
    const int margin_right = 60;
    const int margin_top = 80;
    const int margin_bottom = 100;
    const int chart_width = width - margin_left - margin_right;
    const int chart_height = height - margin_top - margin_bottom;

    size_t max_bars = std::min(size_t(20), importance.size());

    svg << "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n";
    svg << "<svg xmlns=\"http://www.w3.org/2000/svg\" viewBox=\"0 0 " << width << " " << height << "\">\n";

    svg << "<rect x=\"0\" y=\"0\" width=\"" << width << "\" height=\"" << height << "\" fill=\"#f8f9fa\"/>\n";

    svg << "<text x=\"" << width / 2 << "\" y=\"30\" text-anchor=\"middle\" "
        << "font-family=\"Arial\" font-size=\"18\" font-weight=\"bold\" fill=\"#2c3e50\">"
        << "FMEA Pareto Analysis</text>\n";
    svg << "<text x=\"" << width / 2 << "\" y=\"50\" text-anchor=\"middle\" "
        << "font-family=\"Arial\" font-size=\"12\" fill=\"#7f8c8d\">"
        << "Failure Modes Ranked by Risk Contribution</text>\n";

    svg << "<line x1=\"" << margin_left << "\" y1=\"" << margin_top << "\" x2=\"" << margin_left
        << "\" y2=\"" << height - margin_bottom << "\" stroke=\"#333\" stroke-width=\"2\"/>\n";
    svg << "<line x1=\"" << margin_left << "\" y1=\"" << height - margin_bottom
        << "\" x2=\"" << width - margin_right << "\" y2=\"" << height - margin_bottom
        << "\" stroke=\"#333\" stroke-width=\"2\"/>\n";

    if (max_bars > 0) {
        double max_contribution = importance[0].risk_contribution * 100.0;
        int bar_width = chart_width / max_bars - 5;

        for (size_t i = 0; i < max_bars; ++i) {
            int x = margin_left + i * (bar_width + 5) + 5;
            double bar_height_percent = importance[i].risk_contribution * 100.0 / max_contribution;
            int bar_height = static_cast<int>(bar_height_percent * chart_height);
            int y = height - margin_bottom - bar_height;

            std::string color = importance[i].is_vital_few ? "#e74c3c" : "#3498db";

            svg << "<rect x=\"" << x << "\" y=\"" << y << "\" width=\"" << bar_width
                << "\" height=\"" << bar_height << "\" fill=\"" << color << "\" stroke=\"#333\"/>\n";
        }

        svg << "<polyline points=\"";
        for (size_t i = 0; i < max_bars; ++i) {
            int x = margin_left + i * (bar_width + 5) + bar_width / 2 + 5;
            int y = height - margin_bottom - static_cast<int>(importance[i].cumulative_risk_percent / 100.0 * chart_height);
            svg << x << "," << y << " ";
        }
        svg << "\" fill=\"none\" stroke=\"#27ae60\" stroke-width=\"3\"/>\n";

        for (size_t i = 0; i < max_bars; ++i) {
            int x = margin_left + i * (bar_width + 5) + bar_width / 2 + 5;
            int y = height - margin_bottom - static_cast<int>(importance[i].cumulative_risk_percent / 100.0 * chart_height);
            svg << "<circle cx=\"" << x << "\" cy=\"" << y << "\" r=\"4\" fill=\"#27ae60\" stroke=\"white\"/>\n";
        }
    }

    int line_y = height - margin_bottom - static_cast<int>(0.80 * chart_height);
    svg << "<line x1=\"" << margin_left << "\" y1=\"" << line_y << "\" x2=\"" << width - margin_right
        << "\" y2=\"" << line_y << "\" stroke=\"#e74c3c\" stroke-width=\"2\" stroke-dasharray=\"5,5\"/>\n";
    svg << "<text x=\"" << width - margin_right + 5 << "\" y=\"" << line_y + 4 << "\" "
        << "font-family=\"Arial\" font-size=\"10\" fill=\"#e74c3c\">80%</text>\n";

    int legend_y = height - 25;
    svg << "<rect x=\"" << margin_left << "\" y=\"" << legend_y << "\" width=\"15\" height=\"10\" fill=\"#e74c3c\"/>\n";
    svg << "<text x=\"" << margin_left + 20 << "\" y=\"" << legend_y + 9 << "\" "
        << "font-family=\"Arial\" font-size=\"10\">Vital Few (top 20%)</text>\n";

    svg << "<rect x=\"" << margin_left + 150 << "\" y=\"" << legend_y << "\" width=\"15\" height=\"10\" fill=\"#3498db\"/>\n";
    svg << "<text x=\"" << margin_left + 170 << "\" y=\"" << legend_y + 9 << "\" "
        << "font-family=\"Arial\" font-size=\"10\">Useful Many</text>\n";

    svg << "<line x1=\"" << margin_left + 300 << "\" y1=\"" << legend_y + 5 << "\" x2=\"" << margin_left + 330
        << "\" y2=\"" << legend_y + 5 << "\" stroke=\"#27ae60\" stroke-width=\"3\"/>\n";
    svg << "<text x=\"" << margin_left + 335 << "\" y=\"" << legend_y + 9 << "\" "
        << "font-family=\"Arial\" font-size=\"10\">Cumulative %</text>\n";

    svg << "</svg>\n";

    return svg.str();
}

std::string FMEAAnalysisGenerator::generateARP4761Report(const FMEAResults& results,
                                                          const FMEAReportConfig& config) const {
    std::stringstream report;

    report << "================================================================================\n";
    report << "              FAILURE MODES AND EFFECTS ANALYSIS (FMEA) REPORT\n";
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

    report << "Total Failure Modes Analyzed: " << results.total_failure_modes << "\n";
    report << "Single Point Failures: " << results.single_point_failures << "\n";
    report << "Latent Failures: " << results.latent_failures << "\n";
    report << "Common Cause Failures: " << results.common_cause_failures << "\n\n";

    report << "RPN Analysis:\n";
    report << "  Total RPN: " << results.total_rpn << "\n";
    report << "  Average RPN: " << std::fixed << std::setprecision(1) << results.average_rpn << "\n";
    report << "  Maximum RPN: " << results.max_rpn << "\n";
    report << "  RPN Threshold: " << results.rpn_threshold << "\n";
    report << "  Modes Above Threshold: " << results.modes_above_threshold << "\n\n";

    report << "Risk Summary:\n";
    report << "  High Risk Modes: " << results.high_risk_modes << "\n";
    report << "  Critical Risk Modes: " << results.critical_risk_modes << "\n";
    report << "  Modes Requiring Action: " << results.modes_requiring_action << "\n\n";

    if (results.meets_safety_objectives) {
        report << "COMPLIANCE STATUS: MEETS SAFETY OBJECTIVES\n\n";
    } else {
        report << "*** COMPLIANCE STATUS: REQUIRES CORRECTIVE ACTION ***\n\n";
    }

    report << results.compliance_statement << "\n\n";

    report << "--------------------------------------------------------------------------------\n";
    report << "2. ANALYSIS METHODOLOGY\n";
    report << "--------------------------------------------------------------------------------\n\n";

    report << "This FMEA was conducted in accordance with:\n";
    report << "  SAE ARP4761: Guidelines and Methods for Conducting the Safety\n";
    report << "               Assessment Process on Civil Airborne Systems and Equipment\n";
    report << "  MIL-STD-1629A: Procedures for Performing a Failure Mode, Effects and\n";
    report << "                 Criticality Analysis\n";
    report << "  SAE J1739: Potential Failure Mode and Effects Analysis\n\n";

    report << "Calculation Method: " << results.calculation_method << "\n";
    report << "Computation Time: " << std::fixed << std::setprecision(3)
           << results.computation_time_seconds << " seconds\n\n";

    report << "--------------------------------------------------------------------------------\n";
    report << "3. FAILURE MODE ANALYSIS\n";
    report << "--------------------------------------------------------------------------------\n\n";

    report << std::left << std::setw(15) << "Mode ID"
           << std::setw(20) << "Component"
           << std::setw(8) << "S" << std::setw(8) << "O" << std::setw(8) << "D"
           << std::setw(8) << "RPN" << std::setw(10) << "Risk"
           << "Notes\n";
    report << std::string(90, '-') << "\n";

    uint32_t displayed = 0;
    for (const auto& rpn : results.rpn_results) {
        if (displayed >= config.max_failure_modes_displayed) {
            report << "... and " << (results.total_failure_modes - displayed) << " additional failure modes\n";
            break;
        }

        auto mode_it = impl_->failure_modes_.find(rpn.failure_mode_id);
        std::string component_name = (mode_it != impl_->failure_modes_.end())
                                     ? mode_it->second.component_name : "";
        if (component_name.length() > 18) {
            component_name = component_name.substr(0, 15) + "...";
        }

        std::string notes;
        if (mode_it != impl_->failure_modes_.end()) {
            if (mode_it->second.is_single_point_failure) notes += "SPF ";
            if (mode_it->second.is_latent_failure) notes += "LAT ";
            if (mode_it->second.is_common_cause) notes += "CCF ";
        }

        report << std::left << std::setw(15) << rpn.failure_mode_id
               << std::setw(20) << component_name
               << std::setw(8) << rpn.severity
               << std::setw(8) << rpn.occurrence
               << std::setw(8) << rpn.detection
               << std::setw(8) << rpn.rpn
               << std::setw(10) << riskLevelToString(rpn.risk_level)
               << notes << "\n";

        displayed++;
    }
    report << "\n";

    report << "--------------------------------------------------------------------------------\n";
    report << "4. CRITICALITY ANALYSIS (MIL-STD-1629A)\n";
    report << "--------------------------------------------------------------------------------\n\n";

    report << "Criticality by Severity Category:\n";
    report << "  Catastrophic:     " << formatCriticality(results.criticality_by_severity.at(SeverityCategory::CATASTROPHIC)) << "\n";
    report << "  Hazardous:        " << formatCriticality(results.criticality_by_severity.at(SeverityCategory::HAZARDOUS)) << "\n";
    report << "  Major:            " << formatCriticality(results.criticality_by_severity.at(SeverityCategory::MAJOR)) << "\n";
    report << "  Minor:            " << formatCriticality(results.criticality_by_severity.at(SeverityCategory::MINOR)) << "\n";
    report << "  No Safety Effect: " << formatCriticality(results.criticality_by_severity.at(SeverityCategory::NO_SAFETY_EFFECT)) << "\n";
    report << "  Total:            " << formatCriticality(results.total_criticality) << "\n\n";

    if (config.include_uncertainty && results.uncertainty.monte_carlo_samples > 0) {
        report << "--------------------------------------------------------------------------------\n";
        report << "5. UNCERTAINTY ANALYSIS\n";
        report << "--------------------------------------------------------------------------------\n\n";

        report << "Monte Carlo Simulation Results (" << results.uncertainty.monte_carlo_samples
               << " samples):\n\n";

        report << "  Mean Criticality: " << formatCriticality(results.uncertainty.mean_criticality) << "\n";
        report << "  Median Criticality: " << formatCriticality(results.uncertainty.median_criticality) << "\n";
        report << "  Standard Deviation: " << formatCriticality(results.uncertainty.std_deviation) << "\n";
        report << "  5th Percentile: " << formatCriticality(results.uncertainty.percentile_5) << "\n";
        report << "  95th Percentile: " << formatCriticality(results.uncertainty.percentile_95) << "\n";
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
    }

    if (config.include_recommendations && results.modes_requiring_action > 0) {
        report << "--------------------------------------------------------------------------------\n";
        report << "7. RECOMMENDATIONS\n";
        report << "--------------------------------------------------------------------------------\n\n";

        for (const auto& rpn : results.rpn_results) {
            if (rpn.requires_action) {
                report << rpn.failure_mode_id << ": " << rpn.action_recommendation << "\n";
            }
        }
        report << "\n";
    }

    report << "--------------------------------------------------------------------------------\n";
    report << "END OF REPORT\n";
    report << "================================================================================\n";

    return report.str();
}

bool FMEAAnalysisGenerator::exportToHTML(const std::string& filepath,
                                          const FMEAResults& results) const {
    std::ofstream file(filepath);
    if (!file) return false;

    file << "<!DOCTYPE html>\n";
    file << "<html lang=\"en\">\n";
    file << "<head>\n";
    file << "  <meta charset=\"UTF-8\">\n";
    file << "  <title>FMEA Report: " << results.system_name << "</title>\n";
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
    file << "    .critical { background-color: #f8d7da; }\n";
    file << "    .high { background-color: #ffe5d0; }\n";
    file << "    .svg-container { text-align: center; margin: 20px 0; }\n";
    file << "  </style>\n";
    file << "</head>\n";
    file << "<body>\n";

    file << "<h1>Failure Modes and Effects Analysis Report</h1>\n";
    file << "<p><strong>System:</strong> " << results.system_name << "</p>\n";
    file << "<p><strong>Analysis Date:</strong> " << results.analysis_date << "</p>\n";
    file << "<p><strong>Method:</strong> " << results.calculation_method << "</p>\n";

    file << "<h2>Summary</h2>\n";
    file << "<table>\n";
    file << "<tr><th>Parameter</th><th>Value</th></tr>\n";
    file << "<tr><td>Total Failure Modes</td><td>" << results.total_failure_modes << "</td></tr>\n";
    file << "<tr><td>Single Point Failures</td><td class=\""
         << (results.single_point_failures > 0 ? "fail" : "pass") << "\">"
         << results.single_point_failures << "</td></tr>\n";
    file << "<tr><td>Average RPN</td><td>" << std::fixed << std::setprecision(1)
         << results.average_rpn << "</td></tr>\n";
    file << "<tr><td>Maximum RPN</td><td>" << results.max_rpn << "</td></tr>\n";
    file << "<tr><td>Critical Risk Modes</td><td class=\""
         << (results.critical_risk_modes > 0 ? "fail" : "pass") << "\">"
         << results.critical_risk_modes << "</td></tr>\n";
    file << "<tr><td>Compliance Status</td><td class=\""
         << (results.meets_safety_objectives ? "pass" : "fail") << "\">"
         << (results.meets_safety_objectives ? "MEETS OBJECTIVES" : "ACTION REQUIRED") << "</td></tr>\n";
    file << "</table>\n";

    file << "<h2>Risk Matrix</h2>\n";
    file << "<div class=\"svg-container\">\n";
    file << generateRiskMatrixSVG(800, 500);
    file << "</div>\n";

    file << "<h2>Pareto Analysis</h2>\n";
    file << "<div class=\"svg-container\">\n";
    file << generateParetoChartSVG(1000, 400);
    file << "</div>\n";

    file << "<h2>Failure Mode Details</h2>\n";
    file << "<table>\n";
    file << "<tr><th>Mode ID</th><th>Component</th><th>Failure Mode</th>"
         << "<th>S</th><th>O</th><th>D</th><th>RPN</th><th>Risk</th><th>Notes</th></tr>\n";

    for (size_t i = 0; i < std::min(size_t(30), results.rpn_results.size()); ++i) {
        const auto& rpn = results.rpn_results[i];
        auto mode_it = impl_->failure_modes_.find(rpn.failure_mode_id);

        std::string row_class;
        if (rpn.risk_level == RiskLevel::CRITICAL) row_class = " class=\"critical\"";
        else if (rpn.risk_level == RiskLevel::HIGH) row_class = " class=\"high\"";
        else if (mode_it != impl_->failure_modes_.end() && mode_it->second.is_single_point_failure)
            row_class = " class=\"spf\"";

        file << "<tr" << row_class << ">";
        file << "<td>" << rpn.failure_mode_id << "</td>";
        file << "<td>" << (mode_it != impl_->failure_modes_.end() ? mode_it->second.component_name : "") << "</td>";
        file << "<td>" << (mode_it != impl_->failure_modes_.end() ? mode_it->second.failure_mode_description : "") << "</td>";
        file << "<td>" << rpn.severity << "</td>";
        file << "<td>" << rpn.occurrence << "</td>";
        file << "<td>" << rpn.detection << "</td>";
        file << "<td>" << rpn.rpn << "</td>";
        file << "<td>" << riskLevelToString(rpn.risk_level) << "</td>";
        file << "<td>";
        if (mode_it != impl_->failure_modes_.end()) {
            if (mode_it->second.is_single_point_failure) file << "SPF ";
            if (mode_it->second.is_latent_failure) file << "Latent ";
            if (mode_it->second.is_common_cause) file << "CCF ";
        }
        file << "</td></tr>\n";
    }
    file << "</table>\n";

    file << "</body></html>\n";
    file.close();

    return true;
}

bool FMEAAnalysisGenerator::exportToJSON(const std::string& filepath) const {
    std::ofstream file(filepath);
    if (!file) return false;

    file << "{\n";
    file << "  \"system_name\": \"" << impl_->system_name_ << "\",\n";
    file << "  \"operating_time\": " << impl_->operating_time_ << ",\n";
    file << "  \"rpn_threshold\": " << impl_->rpn_threshold_ << ",\n";

    file << "  \"failure_modes\": [\n";
    bool first = true;
    for (const auto& [id, mode] : impl_->failure_modes_) {
        if (!first) file << ",\n";
        first = false;
        file << "    {\n";
        file << "      \"failure_mode_id\": \"" << mode.failure_mode_id << "\",\n";
        file << "      \"component_id\": \"" << mode.component_id << "\",\n";
        file << "      \"component_name\": \"" << mode.component_name << "\",\n";
        file << "      \"failure_mode_description\": \"" << mode.failure_mode_description << "\",\n";
        file << "      \"severity_rating\": " << static_cast<int>(mode.severity_rating) << ",\n";
        file << "      \"occurrence_rating\": " << static_cast<int>(mode.occurrence_rating) << ",\n";
        file << "      \"detection_rating\": " << static_cast<int>(mode.detection_rating) << ",\n";
        file << "      \"failure_rate\": " << std::scientific << mode.failure_rate << ",\n";
        file << "      \"is_single_point_failure\": " << (mode.is_single_point_failure ? "true" : "false") << ",\n";
        file << "      \"is_latent_failure\": " << (mode.is_latent_failure ? "true" : "false") << ",\n";
        file << "      \"is_common_cause\": " << (mode.is_common_cause ? "true" : "false") << "\n";
        file << "    }";
    }
    file << "\n  ]\n";
    file << "}\n";

    return true;
}

bool FMEAAnalysisGenerator::exportToCSV(const std::string& filepath) const {
    std::ofstream file(filepath);
    if (!file) return false;

    file << "Mode ID,Component ID,Component Name,Failure Mode,Severity Category,"
         << "S,O,D,RPN,Failure Rate,Alpha,Beta,Criticality,"
         << "Local Effect,End Effect,Detection Method,Mitigation,"
         << "SPF,Latent,CCF\n";

    for (const auto& [id, mode] : impl_->failure_modes_) {
        RPNResult rpn = calculateRPN(id);
        ModeCriticalityNumber crit = calculateModeCriticality(id);

        file << mode.failure_mode_id << ","
             << mode.component_id << ","
             << "\"" << mode.component_name << "\","
             << "\"" << mode.failure_mode_description << "\","
             << severityCategoryToString(mode.severity_category) << ","
             << rpn.severity << ","
             << rpn.occurrence << ","
             << rpn.detection << ","
             << rpn.rpn << ","
             << std::scientific << mode.failure_rate << ","
             << crit.alpha << ","
             << crit.beta << ","
             << crit.criticality_number << ","
             << "\"" << mode.local_effect << "\","
             << "\"" << mode.end_effect << "\","
             << "\"" << mode.detection_method << "\","
             << "\"" << mode.mitigation_actions << "\","
             << (mode.is_single_point_failure ? "Yes" : "No") << ","
             << (mode.is_latent_failure ? "Yes" : "No") << ","
             << (mode.is_common_cause ? "Yes" : "No") << "\n";
    }

    return true;
}

bool FMEAAnalysisGenerator::validateAnalysis() const {
    return getValidationErrors().empty();
}

std::vector<std::string> FMEAAnalysisGenerator::getValidationErrors() const {
    std::vector<std::string> errors;

    if (impl_->failure_modes_.empty()) {
        errors.push_back("No failure modes defined");
    }

    for (const auto& [mode_id, mode] : impl_->failure_modes_) {
        if (mode.component_id.empty()) {
            errors.push_back("Failure mode " + mode_id + " has no component ID");
        }
        if (mode.failure_mode_description.empty()) {
            errors.push_back("Failure mode " + mode_id + " has no description");
        }
        if (mode.failure_rate <= 0 && mode.severity_category != SeverityCategory::NO_SAFETY_EFFECT) {
            errors.push_back("Failure mode " + mode_id + " has invalid failure rate");
        }
        if (mode.end_effect.empty() && mode.severity_category <= SeverityCategory::MAJOR) {
            errors.push_back("Failure mode " + mode_id + " (severity " +
                           severityCategoryToString(mode.severity_category) +
                           ") has no end effect defined");
        }
    }

    return errors;
}

size_t FMEAAnalysisGenerator::getFailureModeCount() const {
    return impl_->failure_modes_.size();
}

std::vector<std::string> FMEAAnalysisGenerator::getFailureModeIds() const {
    std::vector<std::string> ids;
    ids.reserve(impl_->failure_modes_.size());
    for (const auto& [id, mode] : impl_->failure_modes_) {
        ids.push_back(id);
    }
    return ids;
}

std::vector<std::string> FMEAAnalysisGenerator::getItemIds() const {
    std::set<std::string> item_set;
    for (const auto& [id, mode] : impl_->failure_modes_) {
        item_set.insert(mode.component_id);
    }
    return std::vector<std::string>(item_set.begin(), item_set.end());
}

void FMEAAnalysisGenerator::clear() {
    impl_->failure_modes_.clear();
    impl_->common_cause_groups_.clear();
    impl_->mode_to_hazards_.clear();
    impl_->mode_to_requirements_.clear();
    impl_->mode_to_tests_.clear();
    impl_->cached_rpn_results_.clear();
    impl_->rpn_cache_valid_ = false;
}

void FMEAAnalysisGenerator::buildAutopilotFCCFMEA() {
    clear();
    setSystemName("Flight Control Computer (FCC)");
    setOperatingTime(1.0);
    setRPNThreshold(100);

    FailureMode fcc_processor_fail;
    fcc_processor_fail.failure_mode_id = "FCC-FM-001";
    fcc_processor_fail.component_id = "FCC-CPU";
    fcc_processor_fail.component_name = "FCC Processor Unit";
    fcc_processor_fail.function_description = "Execute flight control algorithms";
    fcc_processor_fail.failure_mode_description = "Processor halts or enters undefined state";
    fcc_processor_fail.category = FailureModeCategory::NO_OUTPUT;
    fcc_processor_fail.failure_cause = "Software lockup, hardware fault, power transient";
    fcc_processor_fail.local_effect = "No control law computation";
    fcc_processor_fail.next_higher_effect = "Channel loss of function";
    fcc_processor_fail.end_effect = "Reversion to backup FCC channel";
    fcc_processor_fail.severity_category = SeverityCategory::MAJOR;
    fcc_processor_fail.severity_rating = SeverityRating::HIGH;
    fcc_processor_fail.occurrence_rating = OccurrenceRating::VERY_LOW;
    fcc_processor_fail.detection_rating = DetectionRating::VERY_HIGH;
    fcc_processor_fail.failure_rate = 1e-6;
    fcc_processor_fail.mode_failure_probability = 0.3;
    fcc_processor_fail.conditional_probability = 0.1;
    fcc_processor_fail.detection_method = "Watchdog timeout, heartbeat monitoring";
    fcc_processor_fail.mitigation_actions = "Dual redundant FCC architecture with automatic failover";
    fcc_processor_fail.is_single_point_failure = false;
    fcc_processor_fail.requirement_ids = {"SR-FCC-05", "SR-FCC-06", "DR-FCC-01"};
    addFailureMode(fcc_processor_fail);

    FailureMode fcc_memory_fail;
    fcc_memory_fail.failure_mode_id = "FCC-FM-002";
    fcc_memory_fail.component_id = "FCC-MEM";
    fcc_memory_fail.component_name = "FCC Memory Subsystem";
    fcc_memory_fail.function_description = "Store flight control parameters and code";
    fcc_memory_fail.failure_mode_description = "Memory bit flip or corruption";
    fcc_memory_fail.category = FailureModeCategory::DATA_CORRUPTION;
    fcc_memory_fail.failure_cause = "Cosmic radiation, hardware degradation";
    fcc_memory_fail.local_effect = "Corrupted control parameters";
    fcc_memory_fail.next_higher_effect = "Erroneous control surface commands";
    fcc_memory_fail.end_effect = "Potential uncommanded control surface movement";
    fcc_memory_fail.severity_category = SeverityCategory::HAZARDOUS;
    fcc_memory_fail.severity_rating = SeverityRating::VERY_HIGH;
    fcc_memory_fail.occurrence_rating = OccurrenceRating::REMOTE;
    fcc_memory_fail.detection_rating = DetectionRating::HIGH;
    fcc_memory_fail.failure_rate = 1e-7;
    fcc_memory_fail.mode_failure_probability = 0.2;
    fcc_memory_fail.conditional_probability = 0.5;
    fcc_memory_fail.detection_method = "ECC memory with EDAC, CRC checks";
    fcc_memory_fail.mitigation_actions = "Triple modular redundancy for critical parameters";
    fcc_memory_fail.is_single_point_failure = false;
    fcc_memory_fail.requirement_ids = {"DR-FCC-05", "SR-FCC-07"};
    addFailureMode(fcc_memory_fail);

    FailureMode fcc_timing_fail;
    fcc_timing_fail.failure_mode_id = "FCC-FM-003";
    fcc_timing_fail.component_id = "FCC-CLK";
    fcc_timing_fail.component_name = "FCC Clock and Timing";
    fcc_timing_fail.function_description = "Provide timing for control law execution";
    fcc_timing_fail.failure_mode_description = "Timing drift or clock failure";
    fcc_timing_fail.category = FailureModeCategory::TIMING_FAILURE;
    fcc_timing_fail.failure_cause = "Oscillator failure, temperature effects";
    fcc_timing_fail.local_effect = "Control loop timing violation";
    fcc_timing_fail.next_higher_effect = "Missed control law deadline";
    fcc_timing_fail.end_effect = "Control law execution exceeds 20ms cycle time";
    fcc_timing_fail.severity_category = SeverityCategory::MAJOR;
    fcc_timing_fail.severity_rating = SeverityRating::MODERATE;
    fcc_timing_fail.occurrence_rating = OccurrenceRating::LOW;
    fcc_timing_fail.detection_rating = DetectionRating::VERY_HIGH;
    fcc_timing_fail.failure_rate = 5e-7;
    fcc_timing_fail.mode_failure_probability = 0.4;
    fcc_timing_fail.conditional_probability = 0.3;
    fcc_timing_fail.detection_method = "Watchdog timer, execution time monitoring";
    fcc_timing_fail.mitigation_actions = "Redundant clock sources with failover";
    fcc_timing_fail.is_single_point_failure = false;
    fcc_timing_fail.requirement_ids = {"PR-FCC-01", "PR-FCC-02", "DR-FCC-04"};
    addFailureMode(fcc_timing_fail);

    FailureMode fcc_bus_fail;
    fcc_bus_fail.failure_mode_id = "FCC-FM-004";
    fcc_bus_fail.component_id = "FCC-BUS";
    fcc_bus_fail.component_name = "FCC Data Bus Interface";
    fcc_bus_fail.function_description = "Receive sensor data and transmit actuator commands";
    fcc_bus_fail.failure_mode_description = "ARINC 429 bus interface failure";
    fcc_bus_fail.category = FailureModeCategory::NO_OUTPUT;
    fcc_bus_fail.failure_cause = "Transceiver failure, EMI interference";
    fcc_bus_fail.local_effect = "Loss of bus communication";
    fcc_bus_fail.next_higher_effect = "No sensor data or actuator commands";
    fcc_bus_fail.end_effect = "Channel isolation and failover to backup";
    fcc_bus_fail.severity_category = SeverityCategory::MAJOR;
    fcc_bus_fail.severity_rating = SeverityRating::HIGH;
    fcc_bus_fail.occurrence_rating = OccurrenceRating::VERY_LOW;
    fcc_bus_fail.detection_rating = DetectionRating::ALMOST_CERTAIN;
    fcc_bus_fail.failure_rate = 2e-6;
    fcc_bus_fail.mode_failure_probability = 0.5;
    fcc_bus_fail.conditional_probability = 0.1;
    fcc_bus_fail.detection_method = "Bus monitor, message timeout detection";
    fcc_bus_fail.mitigation_actions = "Dual redundant bus interfaces";
    fcc_bus_fail.is_single_point_failure = false;
    fcc_bus_fail.requirement_ids = {"IR-FCC-01", "IR-FCC-02"};
    addFailureMode(fcc_bus_fail);
}

void FMEAAnalysisGenerator::buildSensorInterfaceFMEA() {
    clear();
    setSystemName("Sensor Interface and Data Fusion");
    setOperatingTime(1.0);
    setRPNThreshold(100);

    FailureMode pitot_frozen;
    pitot_frozen.failure_mode_id = "SIF-FM-001";
    pitot_frozen.component_id = "SIF-PITOT";
    pitot_frozen.component_name = "Pitot Static System";
    pitot_frozen.function_description = "Provide airspeed and altitude data";
    pitot_frozen.failure_mode_description = "Pitot tube blockage or icing";
    pitot_frozen.category = FailureModeCategory::STUCK;
    pitot_frozen.failure_cause = "Ice accumulation, insect blockage, debris";
    pitot_frozen.local_effect = "Frozen or erratic airspeed indication";
    pitot_frozen.next_higher_effect = "Invalid sensor data to fusion algorithm";
    pitot_frozen.end_effect = "Erroneous airspeed input to autopilot";
    pitot_frozen.severity_category = SeverityCategory::HAZARDOUS;
    pitot_frozen.severity_rating = SeverityRating::VERY_HIGH;
    pitot_frozen.occurrence_rating = OccurrenceRating::LOW;
    pitot_frozen.detection_rating = DetectionRating::MODERATE;
    pitot_frozen.failure_rate = 1e-5;
    pitot_frozen.mode_failure_probability = 0.4;
    pitot_frozen.conditional_probability = 0.3;
    pitot_frozen.detection_method = "Cross comparison with redundant probes, reasonableness checks";
    pitot_frozen.mitigation_actions = "Probe heating, triple redundant probes, pilot alerts";
    pitot_frozen.is_single_point_failure = false;
    pitot_frozen.requirement_ids = {"FR-SIF-01", "FR-SIF-06", "SR-SIF-04"};
    addFailureMode(pitot_frozen);

    FailureMode aoa_drift;
    aoa_drift.failure_mode_id = "SIF-FM-002";
    aoa_drift.component_id = "SIF-AOA";
    aoa_drift.component_name = "Angle of Attack Sensor";
    aoa_drift.function_description = "Provide angle of attack data for stall protection";
    aoa_drift.failure_mode_description = "AoA sensor calibration drift";
    aoa_drift.category = FailureModeCategory::DRIFT;
    aoa_drift.failure_cause = "Mechanical wear, temperature effects, aging";
    aoa_drift.local_effect = "Incorrect AoA reading";
    aoa_drift.next_higher_effect = "False stall warning or missed stall condition";
    aoa_drift.end_effect = "Nuisance warnings or late stall protection activation";
    aoa_drift.severity_category = SeverityCategory::HAZARDOUS;
    aoa_drift.severity_rating = SeverityRating::HAZARDOUS_WARNING;
    aoa_drift.occurrence_rating = OccurrenceRating::MODERATELY_LOW;
    aoa_drift.detection_rating = DetectionRating::MODERATE;
    aoa_drift.failure_rate = 5e-6;
    aoa_drift.mode_failure_probability = 0.3;
    aoa_drift.conditional_probability = 0.4;
    aoa_drift.detection_method = "Cross comparison, periodic calibration check";
    aoa_drift.mitigation_actions = "Dual redundant AoA sensors with voting";
    aoa_drift.is_single_point_failure = false;
    aoa_drift.requirement_ids = {"FR-SIF-03", "FR-SP-01", "PR-SP-06"};
    addFailureMode(aoa_drift);

    FailureMode gps_loss;
    gps_loss.failure_mode_id = "SIF-FM-003";
    gps_loss.component_id = "SIF-GPS";
    gps_loss.component_name = "GPS Receiver";
    gps_loss.function_description = "Provide position and velocity data";
    gps_loss.failure_mode_description = "GPS signal loss";
    gps_loss.category = FailureModeCategory::NO_OUTPUT;
    gps_loss.failure_cause = "Signal jamming, receiver failure, antenna blockage";
    gps_loss.local_effect = "No GPS position updates";
    gps_loss.next_higher_effect = "Degraded navigation accuracy";
    gps_loss.end_effect = "INS only navigation with position drift";
    gps_loss.severity_category = SeverityCategory::MAJOR;
    gps_loss.severity_rating = SeverityRating::MODERATE;
    gps_loss.occurrence_rating = OccurrenceRating::MODERATE;
    gps_loss.detection_rating = DetectionRating::ALMOST_CERTAIN;
    gps_loss.failure_rate = 1e-4;
    gps_loss.mode_failure_probability = 0.5;
    gps_loss.conditional_probability = 0.2;
    gps_loss.detection_method = "GPS validity flag, signal strength monitoring";
    gps_loss.mitigation_actions = "INS backup, dual GPS receivers";
    gps_loss.is_single_point_failure = false;
    gps_loss.requirement_ids = {"FR-SIF-02", "VR-SIF-04"};
    addFailureMode(gps_loss);

    addCommonCauseGroup("CCG-EMI", {"SIF-FM-001", "SIF-FM-003"});
}

void FMEAAnalysisGenerator::buildFlightEnvelopeProtectionFMEA() {
    clear();
    setSystemName("Flight Envelope Protection (FEP)");
    setOperatingTime(1.0);
    setRPNThreshold(100);

    FailureMode fep_no_protect;
    fep_no_protect.failure_mode_id = "FEP-FM-001";
    fep_no_protect.component_id = "FEP-CORE";
    fep_no_protect.component_name = "FEP Core Logic";
    fep_no_protect.function_description = "Monitor and enforce flight envelope limits";
    fep_no_protect.failure_mode_description = "Loss of envelope protection function";
    fep_no_protect.category = FailureModeCategory::NO_OUTPUT;
    fep_no_protect.failure_cause = "Software fault, processor failure";
    fep_no_protect.local_effect = "No envelope monitoring";
    fep_no_protect.next_higher_effect = "No automatic limit protection";
    fep_no_protect.end_effect = "Potential envelope exceedance without protection";
    fep_no_protect.severity_category = SeverityCategory::HAZARDOUS;
    fep_no_protect.severity_rating = SeverityRating::HAZARDOUS_WARNING;
    fep_no_protect.occurrence_rating = OccurrenceRating::REMOTE;
    fep_no_protect.detection_rating = DetectionRating::VERY_HIGH;
    fep_no_protect.failure_rate = 1e-7;
    fep_no_protect.mode_failure_probability = 0.3;
    fep_no_protect.conditional_probability = 0.5;
    fep_no_protect.detection_method = "FEP status monitoring, BIT";
    fep_no_protect.mitigation_actions = "Redundant FEP channels, pilot warning";
    fep_no_protect.is_single_point_failure = false;
    fep_no_protect.requirement_ids = {"FR-FEP-05", "SR-FEP-01", "SR-FEP-04"};
    addFailureMode(fep_no_protect);

    FailureMode fep_false_limit;
    fep_false_limit.failure_mode_id = "FEP-FM-002";
    fep_false_limit.component_id = "FEP-CORE";
    fep_false_limit.component_name = "FEP Core Logic";
    fep_false_limit.function_description = "Monitor and enforce flight envelope limits";
    fep_false_limit.failure_mode_description = "False envelope protection activation";
    fep_false_limit.category = FailureModeCategory::FALSE_OUTPUT;
    fep_false_limit.failure_cause = "Erroneous sensor input, threshold misconfiguration";
    fep_false_limit.local_effect = "Unnecessary protection activation";
    fep_false_limit.next_higher_effect = "Uncommanded pitch or roll limitation";
    fep_false_limit.end_effect = "Pilot fighting false protection, reduced control authority";
    fep_no_protect.severity_category = SeverityCategory::HAZARDOUS;
    fep_false_limit.severity_rating = SeverityRating::VERY_HIGH;
    fep_false_limit.occurrence_rating = OccurrenceRating::VERY_LOW;
    fep_false_limit.detection_rating = DetectionRating::LOW;
    fep_false_limit.failure_rate = 5e-8;
    fep_false_limit.mode_failure_probability = 0.2;
    fep_false_limit.conditional_probability = 0.6;
    fep_false_limit.detection_method = "Pilot override capability, cross channel comparison";
    fep_false_limit.mitigation_actions = "Hysteresis in protection logic, pilot override";
    fep_false_limit.is_single_point_failure = false;
    fep_false_limit.requirement_ids = {"SR-FEP-05", "DR-FEP-02"};
    addFailureMode(fep_false_limit);

    FailureMode fep_late_response;
    fep_late_response.failure_mode_id = "FEP-FM-003";
    fep_late_response.component_id = "FEP-CORE";
    fep_late_response.component_name = "FEP Core Logic";
    fep_late_response.function_description = "Detect and respond to envelope exceedance";
    fep_late_response.failure_mode_description = "Delayed protection response";
    fep_late_response.category = FailureModeCategory::TIMING_FAILURE;
    fep_late_response.failure_cause = "Processing delay, priority inversion";
    fep_late_response.local_effect = "Protection response exceeds 200ms requirement";
    fep_late_response.next_higher_effect = "Envelope limit briefly exceeded";
    fep_late_response.end_effect = "Temporary overspeed or AoA exceedance before correction";
    fep_late_response.severity_category = SeverityCategory::MAJOR;
    fep_late_response.severity_rating = SeverityRating::HIGH;
    fep_late_response.occurrence_rating = OccurrenceRating::VERY_LOW;
    fep_late_response.detection_rating = DetectionRating::HIGH;
    fep_late_response.failure_rate = 2e-7;
    fep_late_response.mode_failure_probability = 0.25;
    fep_late_response.conditional_probability = 0.3;
    fep_late_response.detection_method = "Response time monitoring, WCET analysis";
    fep_late_response.mitigation_actions = "Priority scheduling, WCET budgeting";
    fep_late_response.is_single_point_failure = false;
    fep_late_response.requirement_ids = {"PR-FEP-01", "VR-FEP-04"};
    addFailureMode(fep_late_response);
}

void FMEAAnalysisGenerator::buildStallProtectionFMEA() {
    clear();
    setSystemName("Stall Protection System (SPS)");
    setOperatingTime(1.0);
    setRPNThreshold(100);

    FailureMode sp_no_warning;
    sp_no_warning.failure_mode_id = "SP-FM-001";
    sp_no_warning.component_id = "SP-WARN";
    sp_no_warning.component_name = "Stall Warning System";
    sp_no_warning.function_description = "Provide stall warning to flight crew";
    sp_no_warning.failure_mode_description = "Loss of stall warning capability";
    sp_no_warning.category = FailureModeCategory::NO_OUTPUT;
    sp_no_warning.failure_cause = "System failure, stick shaker motor failure";
    sp_no_warning.local_effect = "No stick shaker activation";
    sp_no_warning.next_higher_effect = "No tactile stall warning to pilot";
    sp_no_warning.end_effect = "Pilot unaware of impending stall condition";
    sp_no_warning.severity_category = SeverityCategory::CATASTROPHIC;
    sp_no_warning.severity_rating = SeverityRating::HAZARDOUS_NO_WARNING;
    sp_no_warning.occurrence_rating = OccurrenceRating::REMOTE;
    sp_no_warning.detection_rating = DetectionRating::MODERATELY_HIGH;
    sp_no_warning.failure_rate = 1e-7;
    sp_no_warning.mode_failure_probability = 0.4;
    sp_no_warning.conditional_probability = 0.8;
    sp_no_warning.detection_method = "BIT, aural warning backup, visual annunciation";
    sp_no_warning.mitigation_actions = "Redundant stick shaker, aural and visual backup warnings";
    sp_no_warning.is_single_point_failure = false;
    sp_no_warning.requirement_ids = {"FR-SP-04", "SR-SP-06", "IR-SP-03"};
    addFailureMode(sp_no_warning);

    FailureMode sp_false_pusher;
    sp_false_pusher.failure_mode_id = "SP-FM-002";
    sp_false_pusher.component_id = "SP-PUSH";
    sp_false_pusher.component_name = "Stick Pusher System";
    sp_false_pusher.function_description = "Apply pitch down command during stall";
    sp_false_pusher.failure_mode_description = "Spurious stick pusher activation";
    sp_false_pusher.category = FailureModeCategory::FALSE_OUTPUT;
    sp_false_pusher.failure_cause = "Sensor error, software fault, false AoA reading";
    sp_false_pusher.local_effect = "Uncommanded nose down pitch command";
    sp_false_pusher.next_higher_effect = "Unexpected aircraft pitch down";
    sp_false_pusher.end_effect = "Potential loss of control at low altitude";
    sp_false_pusher.severity_category = SeverityCategory::CATASTROPHIC;
    sp_false_pusher.severity_rating = SeverityRating::HAZARDOUS_NO_WARNING;
    sp_false_pusher.occurrence_rating = OccurrenceRating::REMOTE;
    sp_false_pusher.detection_rating = DetectionRating::LOW;
    sp_false_pusher.failure_rate = 5e-8;
    sp_false_pusher.mode_failure_probability = 0.15;
    sp_false_pusher.conditional_probability = 0.9;
    sp_false_pusher.detection_method = "Dual channel AoA comparison, pilot override";
    sp_false_pusher.mitigation_actions = "Dual AoA sensors with voting, pilot override capability";
    sp_false_pusher.is_single_point_failure = false;
    sp_false_pusher.requirement_ids = {"SR-SP-07", "PR-SP-05", "VR-SP-02"};
    addFailureMode(sp_false_pusher);

    FailureMode sp_late_warning;
    sp_late_warning.failure_mode_id = "SP-FM-003";
    sp_late_warning.component_id = "SP-WARN";
    sp_late_warning.component_name = "Stall Warning System";
    sp_late_warning.function_description = "Provide timely stall warning";
    sp_late_warning.failure_mode_description = "Late stall warning activation";
    sp_late_warning.category = FailureModeCategory::TIMING_FAILURE;
    sp_late_warning.failure_cause = "AoA threshold error, processing delay";
    sp_late_warning.local_effect = "Warning margin less than required";
    sp_late_warning.next_higher_effect = "Less than 3 seconds warning before stall";
    sp_late_warning.end_effect = "Insufficient pilot reaction time";
    sp_late_warning.severity_category = SeverityCategory::HAZARDOUS;
    sp_late_warning.severity_rating = SeverityRating::VERY_HIGH;
    sp_late_warning.occurrence_rating = OccurrenceRating::VERY_LOW;
    sp_late_warning.detection_rating = DetectionRating::MODERATE;
    sp_late_warning.failure_rate = 2e-7;
    sp_late_warning.mode_failure_probability = 0.3;
    sp_late_warning.conditional_probability = 0.5;
    sp_late_warning.detection_method = "Flight test validation, AoA threshold verification";
    sp_late_warning.mitigation_actions = "Conservative warning margin, periodic calibration";
    sp_late_warning.is_single_point_failure = false;
    sp_late_warning.requirement_ids = {"PR-SP-01", "PR-SP-02", "VR-SP-03"};
    addFailureMode(sp_late_warning);
}

void FMEAAnalysisGenerator::buildModeManagerFMEA() {
    clear();
    setSystemName("Autopilot Mode Manager (AFDM)");
    setOperatingTime(1.0);
    setRPNThreshold(100);

    FailureMode mm_wrong_mode;
    mm_wrong_mode.failure_mode_id = "MM-FM-001";
    mm_wrong_mode.component_id = "MM-CORE";
    mm_wrong_mode.component_name = "Mode Manager Core";
    mm_wrong_mode.function_description = "Manage autopilot mode selection and transitions";
    mm_wrong_mode.failure_mode_description = "Incorrect mode engagement";
    mm_wrong_mode.category = FailureModeCategory::FALSE_OUTPUT;
    mm_wrong_mode.failure_cause = "State machine error, software bug";
    mm_wrong_mode.local_effect = "Wrong autopilot mode active";
    mm_wrong_mode.next_higher_effect = "Aircraft following wrong control law";
    mm_wrong_mode.end_effect = "Unexpected aircraft behavior";
    mm_wrong_mode.severity_category = SeverityCategory::MAJOR;
    mm_wrong_mode.severity_rating = SeverityRating::HIGH;
    mm_wrong_mode.occurrence_rating = OccurrenceRating::VERY_LOW;
    mm_wrong_mode.detection_rating = DetectionRating::VERY_HIGH;
    mm_wrong_mode.failure_rate = 1e-6;
    mm_wrong_mode.mode_failure_probability = 0.2;
    mm_wrong_mode.conditional_probability = 0.3;
    mm_wrong_mode.detection_method = "Mode annunciation, PFD display, aural alert";
    mm_wrong_mode.mitigation_actions = "Clear mode annunciation, pilot monitoring";
    mm_wrong_mode.is_single_point_failure = false;
    mm_wrong_mode.requirement_ids = {"FR-AFDM-01", "SR-AFDM-05", "PR-AFDM-03"};
    addFailureMode(mm_wrong_mode);

    FailureMode mm_no_disengage;
    mm_no_disengage.failure_mode_id = "MM-FM-002";
    mm_no_disengage.component_id = "MM-CORE";
    mm_no_disengage.component_name = "Mode Manager Core";
    mm_no_disengage.function_description = "Respond to pilot override inputs";
    mm_no_disengage.failure_mode_description = "Failure to disengage on pilot input";
    mm_no_disengage.category = FailureModeCategory::STUCK;
    mm_no_disengage.failure_cause = "Input path failure, software error";
    mm_no_disengage.local_effect = "Mode remains engaged despite pilot input";
    mm_no_disengage.next_higher_effect = "Autopilot continues against pilot intent";
    mm_no_disengage.end_effect = "Pilot fighting autopilot for control";
    mm_no_disengage.severity_category = SeverityCategory::HAZARDOUS;
    mm_no_disengage.severity_rating = SeverityRating::HAZARDOUS_WARNING;
    mm_no_disengage.occurrence_rating = OccurrenceRating::REMOTE;
    mm_no_disengage.detection_rating = DetectionRating::MODERATELY_HIGH;
    mm_no_disengage.failure_rate = 5e-8;
    mm_no_disengage.mode_failure_probability = 0.1;
    mm_no_disengage.conditional_probability = 0.7;
    mm_no_disengage.detection_method = "Quick disconnect switch, force override";
    mm_no_disengage.mitigation_actions = "Multiple disengage paths, force override capability";
    mm_no_disengage.is_single_point_failure = false;
    mm_no_disengage.requirement_ids = {"FR-AFDM-06", "PR-AFDM-05"};
    addFailureMode(mm_no_disengage);

    FailureMode mm_late_annunciation;
    mm_late_annunciation.failure_mode_id = "MM-FM-003";
    mm_late_annunciation.component_id = "MM-DISP";
    mm_late_annunciation.component_name = "Mode Annunciation System";
    mm_late_annunciation.function_description = "Display mode status to crew";
    mm_late_annunciation.failure_mode_description = "Delayed or missing mode annunciation";
    mm_late_annunciation.category = FailureModeCategory::TIMING_FAILURE;
    mm_late_annunciation.failure_cause = "Display bus delay, processing latency";
    mm_late_annunciation.local_effect = "Mode display update delayed";
    mm_late_annunciation.next_higher_effect = "Pilot confused about active mode";
    mm_late_annunciation.end_effect = "Mode confusion, potential inappropriate action";
    mm_late_annunciation.severity_category = SeverityCategory::MAJOR;
    mm_late_annunciation.severity_rating = SeverityRating::MODERATE;
    mm_late_annunciation.occurrence_rating = OccurrenceRating::LOW;
    mm_late_annunciation.detection_rating = DetectionRating::VERY_HIGH;
    mm_late_annunciation.failure_rate = 2e-6;
    mm_late_annunciation.mode_failure_probability = 0.3;
    mm_late_annunciation.conditional_probability = 0.2;
    mm_late_annunciation.detection_method = "Aural alert backup, display health monitoring";
    mm_late_annunciation.mitigation_actions = "0.5 second update requirement, aural backup";
    mm_late_annunciation.is_single_point_failure = false;
    mm_late_annunciation.requirement_ids = {"PR-AFDM-03", "SR-AFDM-04"};
    addFailureMode(mm_late_annunciation);
}

std::string severityCategoryToString(SeverityCategory category) {
    switch (category) {
        case SeverityCategory::CATASTROPHIC:     return "Catastrophic";
        case SeverityCategory::HAZARDOUS:        return "Hazardous";
        case SeverityCategory::MAJOR:            return "Major";
        case SeverityCategory::MINOR:            return "Minor";
        case SeverityCategory::NO_SAFETY_EFFECT: return "No Safety Effect";
        default: return "Unknown";
    }
}

std::string severityRatingToString(SeverityRating rating) {
    switch (rating) {
        case SeverityRating::NONE:                return "None";
        case SeverityRating::VERY_MINOR:          return "Very Minor";
        case SeverityRating::MINOR:               return "Minor";
        case SeverityRating::VERY_LOW:            return "Very Low";
        case SeverityRating::LOW:                 return "Low";
        case SeverityRating::MODERATE:            return "Moderate";
        case SeverityRating::HIGH:                return "High";
        case SeverityRating::VERY_HIGH:           return "Very High";
        case SeverityRating::HAZARDOUS_WARNING:   return "Hazardous with Warning";
        case SeverityRating::HAZARDOUS_NO_WARNING: return "Hazardous without Warning";
        default: return "Unknown";
    }
}

std::string occurrenceRatingToString(OccurrenceRating rating) {
    switch (rating) {
        case OccurrenceRating::ALMOST_IMPOSSIBLE: return "Almost Impossible";
        case OccurrenceRating::REMOTE:            return "Remote";
        case OccurrenceRating::VERY_LOW:          return "Very Low";
        case OccurrenceRating::LOW:               return "Low";
        case OccurrenceRating::MODERATELY_LOW:    return "Moderately Low";
        case OccurrenceRating::MODERATE:          return "Moderate";
        case OccurrenceRating::MODERATELY_HIGH:   return "Moderately High";
        case OccurrenceRating::HIGH:              return "High";
        case OccurrenceRating::VERY_HIGH:         return "Very High";
        case OccurrenceRating::ALMOST_CERTAIN:    return "Almost Certain";
        default: return "Unknown";
    }
}

std::string detectionRatingToString(DetectionRating rating) {
    switch (rating) {
        case DetectionRating::ALMOST_CERTAIN:    return "Almost Certain";
        case DetectionRating::VERY_HIGH:         return "Very High";
        case DetectionRating::HIGH:              return "High";
        case DetectionRating::MODERATELY_HIGH:   return "Moderately High";
        case DetectionRating::MODERATE:          return "Moderate";
        case DetectionRating::LOW:               return "Low";
        case DetectionRating::VERY_LOW:          return "Very Low";
        case DetectionRating::REMOTE:            return "Remote";
        case DetectionRating::VERY_REMOTE:       return "Very Remote";
        case DetectionRating::ALMOST_IMPOSSIBLE: return "Almost Impossible";
        default: return "Unknown";
    }
}

std::string riskLevelToString(RiskLevel level) {
    switch (level) {
        case RiskLevel::LOW:      return "Low";
        case RiskLevel::MEDIUM:   return "Medium";
        case RiskLevel::HIGH:     return "High";
        case RiskLevel::CRITICAL: return "Critical";
        default: return "Unknown";
    }
}

std::string failureModeCategoryToString(FailureModeCategory category) {
    switch (category) {
        case FailureModeCategory::OPEN_CIRCUIT:       return "Open Circuit";
        case FailureModeCategory::SHORT_CIRCUIT:      return "Short Circuit";
        case FailureModeCategory::DRIFT:              return "Drift";
        case FailureModeCategory::INTERMITTENT:       return "Intermittent";
        case FailureModeCategory::STUCK:              return "Stuck";
        case FailureModeCategory::LEAKAGE:            return "Leakage";
        case FailureModeCategory::ERRATIC_OUTPUT:     return "Erratic Output";
        case FailureModeCategory::NO_OUTPUT:          return "No Output";
        case FailureModeCategory::FALSE_OUTPUT:       return "False Output";
        case FailureModeCategory::DEGRADED_OUTPUT:    return "Degraded Output";
        case FailureModeCategory::OUT_OF_TOLERANCE:   return "Out of Tolerance";
        case FailureModeCategory::STRUCTURAL_FAILURE: return "Structural Failure";
        case FailureModeCategory::SOFTWARE_ERROR:     return "Software Error";
        case FailureModeCategory::TIMING_FAILURE:     return "Timing Failure";
        case FailureModeCategory::DATA_CORRUPTION:    return "Data Corruption";
        case FailureModeCategory::OTHER:              return "Other";
        default: return "Unknown";
    }
}

}  // namespace fmea
