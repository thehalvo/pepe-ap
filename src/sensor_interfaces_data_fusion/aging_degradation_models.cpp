#include "aging_degradation_models.h"
#include <algorithm>
#include <numeric>
#include <cmath>
#include <stdexcept>
#include <sstream>
#include <iomanip>
#include <random>

namespace autopilot {

namespace {
    constexpr double EPSILON = 1e-15;
    constexpr double PI = 3.14159265358979323846;
    constexpr double EULER_GAMMA = 0.5772156649015329;
    constexpr double KELVIN_OFFSET = 273.15;
}

AgingDegradationModels::AgingDegradationModels()
    : AgingDegradationModels(Config{}) {
}

AgingDegradationModels::AgingDegradationModels(const Config& config)
    : config_(config) {
}

DegradationModelResult AgingDegradationModels::computeExponentialDegradation(
    double initial_health,
    double operational_hours,
    double degradation_rate_per_hour) const {

    DegradationModelResult result;
    result.model_used = "EXPONENTIAL";

    if (operational_hours < 0 || degradation_rate_per_hour < 0) {
        result.current_health = initial_health;
        return result;
    }

    result.current_health = initial_health * std::exp(-degradation_rate_per_hour * operational_hours);
    result.current_health = std::max(0.0, std::min(1.0, result.current_health));

    result.degradation_rate = degradation_rate_per_hour * result.current_health;

    if (degradation_rate_per_hour > EPSILON) {
        double time_to_failure = -std::log(config_.failure_threshold / initial_health)
                                 / degradation_rate_per_hour;
        result.remaining_useful_life_hours = std::max(0.0, time_to_failure - operational_hours);

        double variance_factor = 0.2;
        result.rul_lower_bound = result.remaining_useful_life_hours * (1.0 - variance_factor);
        result.rul_upper_bound = result.remaining_useful_life_hours * (1.0 + variance_factor);
    } else {
        result.remaining_useful_life_hours = 1e6;
        result.rul_lower_bound = 1e6;
        result.rul_upper_bound = 1e6;
    }

    double prob_24h = 1.0 - std::exp(-degradation_rate_per_hour * 24.0);
    double prob_168h = 1.0 - std::exp(-degradation_rate_per_hour * 168.0);

    result.failure_probability_24h = (result.current_health <= config_.failure_threshold)
                                     ? 1.0 : prob_24h;
    result.failure_probability_168h = (result.current_health <= config_.failure_threshold)
                                      ? 1.0 : prob_168h;

    result.requires_maintenance = (result.current_health < config_.maintenance_threshold) ||
                                  (result.remaining_useful_life_hours < 168.0);

    if (result.current_health < config_.failure_threshold) {
        result.maintenance_urgency = "CRITICAL";
    } else if (result.current_health < config_.maintenance_threshold) {
        result.maintenance_urgency = "URGENT";
    } else if (result.current_health < config_.warning_threshold) {
        result.maintenance_urgency = "SOON";
    } else {
        result.maintenance_urgency = "ROUTINE";
    }

    return result;
}

DegradationModelResult AgingDegradationModels::computeLinearDegradation(
    double initial_health,
    double operational_hours,
    double wear_rate_per_hour) const {

    DegradationModelResult result;
    result.model_used = "LINEAR";

    if (operational_hours < 0 || wear_rate_per_hour < 0) {
        result.current_health = initial_health;
        return result;
    }

    result.current_health = initial_health - wear_rate_per_hour * operational_hours;
    result.current_health = std::max(0.0, std::min(1.0, result.current_health));

    result.degradation_rate = wear_rate_per_hour;

    if (wear_rate_per_hour > EPSILON) {
        double time_to_failure = (initial_health - config_.failure_threshold) / wear_rate_per_hour;
        result.remaining_useful_life_hours = std::max(0.0, time_to_failure - operational_hours);

        double variance_factor = 0.15;
        result.rul_lower_bound = result.remaining_useful_life_hours * (1.0 - variance_factor);
        result.rul_upper_bound = result.remaining_useful_life_hours * (1.0 + variance_factor);
    } else {
        result.remaining_useful_life_hours = 1e6;
        result.rul_lower_bound = 1e6;
        result.rul_upper_bound = 1e6;
    }

    if (result.remaining_useful_life_hours > 24.0) {
        result.failure_probability_24h = 24.0 / result.remaining_useful_life_hours;
    } else {
        result.failure_probability_24h = 1.0;
    }

    if (result.remaining_useful_life_hours > 168.0) {
        result.failure_probability_168h = 168.0 / result.remaining_useful_life_hours;
    } else {
        result.failure_probability_168h = 1.0;
    }

    result.requires_maintenance = (result.current_health < config_.maintenance_threshold) ||
                                  (result.remaining_useful_life_hours < 168.0);

    if (result.current_health < config_.failure_threshold) {
        result.maintenance_urgency = "CRITICAL";
    } else if (result.current_health < config_.maintenance_threshold) {
        result.maintenance_urgency = "URGENT";
    } else if (result.current_health < config_.warning_threshold) {
        result.maintenance_urgency = "SOON";
    } else {
        result.maintenance_urgency = "ROUTINE";
    }

    return result;
}

DegradationModelResult AgingDegradationModels::computePowerLawDegradation(
    double initial_health,
    double operational_hours,
    double design_life_hours,
    double power_exponent) const {

    DegradationModelResult result;
    result.model_used = "POWER_LAW";

    if (operational_hours < 0 || design_life_hours <= 0 || power_exponent <= 0) {
        result.current_health = initial_health;
        return result;
    }

    double t_normalized = operational_hours / design_life_hours;
    result.current_health = initial_health * (1.0 - std::pow(t_normalized, power_exponent));
    result.current_health = std::max(0.0, std::min(1.0, result.current_health));

    if (operational_hours > 0 && design_life_hours > 0) {
        result.degradation_rate = (initial_health * power_exponent / design_life_hours) *
                                  std::pow(t_normalized, power_exponent - 1.0);
    }

    double health_ratio = (initial_health - config_.failure_threshold) / initial_health;
    double normalized_failure_time = std::pow(1.0 - health_ratio, 1.0 / power_exponent);
    double time_to_failure = normalized_failure_time * design_life_hours;
    result.remaining_useful_life_hours = std::max(0.0, time_to_failure - operational_hours);

    double variance_factor = 0.2;
    result.rul_lower_bound = result.remaining_useful_life_hours * (1.0 - variance_factor);
    result.rul_upper_bound = result.remaining_useful_life_hours * (1.0 + variance_factor);

    result.failure_probability_24h = std::min(1.0, 24.0 /
                                     (result.remaining_useful_life_hours + 24.0));
    result.failure_probability_168h = std::min(1.0, 168.0 /
                                      (result.remaining_useful_life_hours + 168.0));

    result.requires_maintenance = (result.current_health < config_.maintenance_threshold) ||
                                  (result.remaining_useful_life_hours < 168.0);

    if (result.current_health < config_.failure_threshold) {
        result.maintenance_urgency = "CRITICAL";
    } else if (result.current_health < config_.maintenance_threshold) {
        result.maintenance_urgency = "URGENT";
    } else if (result.current_health < config_.warning_threshold) {
        result.maintenance_urgency = "SOON";
    } else {
        result.maintenance_urgency = "ROUTINE";
    }

    return result;
}

DegradationModelResult AgingDegradationModels::computeLogarithmicDegradation(
    double initial_health,
    double operational_hours,
    double degradation_constant) const {

    DegradationModelResult result;
    result.model_used = "LOGARITHMIC";

    if (operational_hours < 0 || degradation_constant < 0) {
        result.current_health = initial_health;
        return result;
    }

    result.current_health = initial_health - degradation_constant * std::log1p(operational_hours);
    result.current_health = std::max(0.0, std::min(1.0, result.current_health));

    if (operational_hours > 0) {
        result.degradation_rate = degradation_constant / (1.0 + operational_hours);
    }

    if (degradation_constant > EPSILON) {
        double health_loss = initial_health - config_.failure_threshold;
        double time_to_failure = std::expm1(health_loss / degradation_constant);
        result.remaining_useful_life_hours = std::max(0.0, time_to_failure - operational_hours);

        double variance_factor = 0.25;
        result.rul_lower_bound = result.remaining_useful_life_hours * (1.0 - variance_factor);
        result.rul_upper_bound = result.remaining_useful_life_hours * (1.0 + variance_factor);
    } else {
        result.remaining_useful_life_hours = 1e6;
        result.rul_lower_bound = 1e6;
        result.rul_upper_bound = 1e6;
    }

    result.failure_probability_24h = std::min(1.0, 24.0 /
                                     (result.remaining_useful_life_hours + 24.0));
    result.failure_probability_168h = std::min(1.0, 168.0 /
                                      (result.remaining_useful_life_hours + 168.0));

    result.requires_maintenance = (result.current_health < config_.maintenance_threshold) ||
                                  (result.remaining_useful_life_hours < 168.0);

    if (result.current_health < config_.failure_threshold) {
        result.maintenance_urgency = "CRITICAL";
    } else if (result.current_health < config_.maintenance_threshold) {
        result.maintenance_urgency = "URGENT";
    } else if (result.current_health < config_.warning_threshold) {
        result.maintenance_urgency = "SOON";
    } else {
        result.maintenance_urgency = "ROUTINE";
    }

    return result;
}

LifetimePredictionResult AgingDegradationModels::computeWeibullLifetime(
    const WeibullParameters& params,
    double current_age_hours,
    double target_life_hours) const {

    LifetimePredictionResult result;
    result.weibull_fit = params;

    double beta = params.shape;
    double eta = params.scale;
    double gamma = params.location;

    result.mean_time_to_failure_hours = gamma + eta * gammaFunction(1.0 + 1.0 / beta);

    result.median_time_to_failure_hours = gamma + eta * std::pow(std::log(2.0), 1.0 / beta);

    result.b10_life_hours = gamma + eta * std::pow(-std::log(0.90), 1.0 / beta);
    result.b50_life_hours = result.median_time_to_failure_hours;

    result.reliability_at_current_age = computeReliability(current_age_hours, params);

    if (target_life_hours > 0) {
        result.reliability_at_target_life = computeReliability(target_life_hours, params);
    } else {
        result.reliability_at_target_life = computeReliability(
            result.mean_time_to_failure_hours, params);
    }

    result.hazard_rate = computeHazardRate(current_age_hours, params);

    auto [rul_mean, rul_ci] = computeRemainingLifeDistribution(
        current_age_hours, params, config_.confidence_level);

    auto survival_data = generateSurvivalCurve(params, eta * 3.0, 100);
    for (const auto& point : survival_data) {
        result.survival_curve_times.push_back(point.first);
        result.survival_curve_values.push_back(point.second);
    }

    return result;
}

LifetimePredictionResult AgingDegradationModels::computeExponentialLifetime(
    double failure_rate_per_hour,
    double current_age_hours) const {

    WeibullParameters params;
    params.shape = 1.0;
    params.scale = 1.0 / failure_rate_per_hour;
    params.location = 0.0;

    return computeWeibullLifetime(params, current_age_hours);
}

LifetimePredictionResult AgingDegradationModels::computeLognormalLifetime(
    double median_life_hours,
    double shape_parameter,
    double current_age_hours) const {

    LifetimePredictionResult result;

    double mu = std::log(median_life_hours);
    double sigma = shape_parameter;

    result.median_time_to_failure_hours = median_life_hours;
    result.mean_time_to_failure_hours = std::exp(mu + sigma * sigma / 2.0);

    result.b10_life_hours = std::exp(mu + sigma * inverseNormalCDF(0.10));
    result.b50_life_hours = median_life_hours;

    if (current_age_hours > 0) {
        double z = (std::log(current_age_hours) - mu) / sigma;
        result.reliability_at_current_age = 1.0 - normalCDF(z);
        result.hazard_rate = normalPDF(z) / (sigma * current_age_hours *
                             (1.0 - normalCDF(z)));
    } else {
        result.reliability_at_current_age = 1.0;
        result.hazard_rate = 0.0;
    }

    return result;
}

WeibullParameters AgingDegradationModels::fitWeibullDistribution(
    const std::vector<double>& failure_times_hours,
    const std::vector<bool>& censored) const {

    if (failure_times_hours.size() < config_.min_data_points_weibull) {
        WeibullParameters default_params;
        default_params.shape = 2.0;
        default_params.scale = 10000.0;
        return default_params;
    }

    if (config_.use_mle_estimation && !censored.empty()) {
        return fitWeibullMLE(failure_times_hours, censored);
    } else {
        return fitWeibullMedianRank(failure_times_hours);
    }
}

WeibullParameters AgingDegradationModels::fitWeibullMLE(
    const std::vector<double>& failure_times_hours,
    const std::vector<bool>& censored) const {

    WeibullParameters result;

    size_t n = failure_times_hours.size();
    std::vector<bool> censor_flags = censored;
    if (censor_flags.empty()) {
        censor_flags.resize(n, false);
    }

    size_t num_failures = 0;
    for (size_t i = 0; i < n; ++i) {
        if (!censor_flags[i]) num_failures++;
    }

    if (num_failures < 2) {
        result.shape = 1.0;
        double sum = std::accumulate(failure_times_hours.begin(),
                                      failure_times_hours.end(), 0.0);
        result.scale = sum / n;
        return result;
    }

    double initial_beta = 2.0;
    auto [beta, eta] = newtonRaphsonWeibull(failure_times_hours, censor_flags, initial_beta);

    result.shape = beta;
    result.scale = eta;
    result.location = 0.0;

    double variance = (PI * PI / 6.0) / (num_failures * beta * beta);
    double z = inverseNormalCDF((1.0 + config_.confidence_level) / 2.0);
    result.confidence_lower = beta * std::exp(-z * std::sqrt(variance));
    result.confidence_upper = beta * std::exp(z * std::sqrt(variance));

    return result;
}

WeibullParameters AgingDegradationModels::fitWeibullMedianRank(
    const std::vector<double>& failure_times_hours) const {

    WeibullParameters result;

    std::vector<double> sorted_times = failure_times_hours;
    std::sort(sorted_times.begin(), sorted_times.end());

    size_t n = sorted_times.size();
    std::vector<double> x_vals;
    std::vector<double> y_vals;

    for (size_t i = 0; i < n; ++i) {
        double median_rank = (i + 0.3) / (n + 0.4);
        double y = std::log(-std::log(1.0 - median_rank));
        double x = std::log(sorted_times[i]);

        x_vals.push_back(x);
        y_vals.push_back(y);
    }

    double sum_x = 0, sum_y = 0, sum_xy = 0, sum_x2 = 0;
    for (size_t i = 0; i < n; ++i) {
        sum_x += x_vals[i];
        sum_y += y_vals[i];
        sum_xy += x_vals[i] * y_vals[i];
        sum_x2 += x_vals[i] * x_vals[i];
    }

    double beta = (n * sum_xy - sum_x * sum_y) / (n * sum_x2 - sum_x * sum_x);
    double intercept = (sum_y - beta * sum_x) / n;
    double eta = std::exp(-intercept / beta);

    result.shape = beta;
    result.scale = eta;
    result.location = 0.0;

    return result;
}

std::pair<double, double> AgingDegradationModels::newtonRaphsonWeibull(
    const std::vector<double>& times,
    const std::vector<bool>& censored,
    double initial_beta) const {

    double beta = initial_beta;
    const int max_iterations = 100;
    const double tolerance = 1e-8;

    size_t n = times.size();
    size_t r = 0;
    for (size_t i = 0; i < n; ++i) {
        if (!censored[i]) r++;
    }

    for (int iter = 0; iter < max_iterations; ++iter) {
        double sum_tb = 0, sum_tb_lnt = 0, sum_lnt = 0;

        for (size_t i = 0; i < n; ++i) {
            double tb = std::pow(times[i], beta);
            double lnt = std::log(times[i]);
            sum_tb += tb;
            sum_tb_lnt += tb * lnt;
            if (!censored[i]) {
                sum_lnt += lnt;
            }
        }

        double f = (1.0 / beta) + (sum_lnt / r) - (sum_tb_lnt / sum_tb);

        double sum_tb_lnt2 = 0;
        for (size_t i = 0; i < n; ++i) {
            double tb = std::pow(times[i], beta);
            double lnt = std::log(times[i]);
            sum_tb_lnt2 += tb * lnt * lnt;
        }

        double df = -(1.0 / (beta * beta)) -
                    (sum_tb_lnt2 / sum_tb) +
                    (sum_tb_lnt * sum_tb_lnt) / (sum_tb * sum_tb);

        double delta = f / df;
        beta = beta - delta;

        if (beta <= 0) beta = 0.1;

        if (std::abs(delta) < tolerance) break;
    }

    double sum_tb = 0;
    for (size_t i = 0; i < n; ++i) {
        sum_tb += std::pow(times[i], beta);
    }
    double eta = std::pow(sum_tb / r, 1.0 / beta);

    return {beta, eta};
}

double AgingDegradationModels::computeArrheniusAccelerationFactor(
    double test_temperature_celsius,
    double use_temperature_celsius,
    double activation_energy_ev) const {

    double t_test_k = test_temperature_celsius + KELVIN_OFFSET;
    double t_use_k = use_temperature_celsius + KELVIN_OFFSET;
    double k = config_.boltzmann_constant_ev_k;

    double af = std::exp((activation_energy_ev / k) *
                         (1.0 / t_use_k - 1.0 / t_test_k));

    return af;
}

double AgingDegradationModels::computePeckAccelerationFactor(
    double test_humidity_percent,
    double use_humidity_percent,
    double test_temperature_celsius,
    double use_temperature_celsius,
    double humidity_exponent,
    double activation_energy_ev) const {

    double humidity_factor = std::pow(test_humidity_percent / use_humidity_percent,
                                       humidity_exponent);

    double arrhenius_factor = computeArrheniusAccelerationFactor(
        test_temperature_celsius, use_temperature_celsius, activation_energy_ev);

    return humidity_factor * arrhenius_factor;
}

double AgingDegradationModels::computeCoffinMansonCycles(
    double thermal_range_celsius,
    double reference_range_celsius,
    double reference_cycles,
    double exponent) const {

    if (thermal_range_celsius <= 0 || reference_range_celsius <= 0) {
        return reference_cycles;
    }

    return reference_cycles * std::pow(reference_range_celsius / thermal_range_celsius,
                                       exponent);
}

double AgingDegradationModels::computeVibrationAccelerationFactor(
    double test_grms,
    double use_grms,
    double exponent) const {

    if (use_grms <= 0 || test_grms <= 0) {
        return 1.0;
    }

    return std::pow(test_grms / use_grms, exponent);
}

double AgingDegradationModels::computeCombinedAccelerationFactor(
    const EnvironmentalStressFactors& stress) const {

    double combined_af = 1.0;

    combined_af *= computeArrheniusAccelerationFactor(
        stress.temperature_celsius,
        stress.reference_temperature_celsius,
        stress.activation_energy_ev);

    if (stress.humidity_percent > 0 && stress.reference_humidity_percent > 0) {
        double humidity_factor = std::pow(
            stress.humidity_percent / stress.reference_humidity_percent,
            stress.humidity_exponent);
        combined_af *= humidity_factor;
    }

    if (stress.vibration_grms > 0 && stress.reference_vibration_grms > 0) {
        combined_af *= computeVibrationAccelerationFactor(
            stress.vibration_grms,
            stress.reference_vibration_grms,
            stress.vibration_exponent);
    }

    if (stress.voltage_ratio > 0) {
        combined_af *= std::pow(stress.voltage_ratio, stress.voltage_exponent);
    }

    return combined_af;
}

ComponentWearState AgingDegradationModels::updateWearState(
    const ComponentWearState& current_state,
    double delta_hours,
    const EnvironmentalStressFactors& environmental_stress,
    DegradationModelType model) const {

    ComponentWearState updated = current_state;

    double acceleration_factor = computeCombinedAccelerationFactor(environmental_stress);
    double effective_hours = delta_hours * acceleration_factor;

    updated.operational_hours += delta_hours;

    double degradation_rate = updated.degradation_rate_per_hour;

    DegradationModelResult result;
    switch (model) {
        case DegradationModelType::EXPONENTIAL:
            result = computeExponentialDegradation(
                1.0, updated.operational_hours, degradation_rate);
            break;
        case DegradationModelType::LINEAR:
            result = computeLinearDegradation(
                1.0, updated.operational_hours, degradation_rate);
            break;
        case DegradationModelType::ARRHENIUS:
            degradation_rate *= acceleration_factor;
            result = computeExponentialDegradation(
                1.0, updated.operational_hours, degradation_rate);
            break;
        default:
            result = computeExponentialDegradation(
                1.0, updated.operational_hours, degradation_rate);
    }

    updated.current_health = result.current_health;
    updated.predicted_remaining_life_hours = result.remaining_useful_life_hours;
    updated.remaining_life_confidence_interval =
        (result.rul_upper_bound - result.rul_lower_bound) / 2.0;

    updated.accumulated_damage += delta_hours * degradation_rate * acceleration_factor;

    updated.last_assessment_time = std::chrono::system_clock::now();

    return updated;
}

double AgingDegradationModels::computePalmgrenMinerDamage(
    const std::vector<double>& stress_levels,
    const std::vector<uint64_t>& cycles_at_level,
    const std::vector<double>& cycles_to_failure_at_level) const {

    if (stress_levels.size() != cycles_at_level.size() ||
        stress_levels.size() != cycles_to_failure_at_level.size()) {
        return 0.0;
    }

    double total_damage = 0.0;
    for (size_t i = 0; i < stress_levels.size(); ++i) {
        if (cycles_to_failure_at_level[i] > 0) {
            total_damage += static_cast<double>(cycles_at_level[i]) /
                           cycles_to_failure_at_level[i];
        }
    }

    return total_damage;
}

BathtubRegion AgingDegradationModels::determineBathtubRegion(
    double operational_hours,
    const WeibullParameters& component_weibull) const {

    double infant_mortality_end = component_weibull.scale * 0.1;
    double wear_out_start = component_weibull.scale * 0.7;

    if (operational_hours < infant_mortality_end && component_weibull.shape < 1.0) {
        return BathtubRegion::INFANT_MORTALITY;
    } else if (operational_hours > wear_out_start && component_weibull.shape > 1.0) {
        return BathtubRegion::WEAR_OUT;
    } else {
        return BathtubRegion::RANDOM_FAILURE;
    }
}

double AgingDegradationModels::computeHazardRate(
    double time_hours,
    const WeibullParameters& params) const {

    double beta = params.shape;
    double eta = params.scale;
    double gamma = params.location;

    double t = time_hours - gamma;
    if (t <= 0) return 0.0;

    return (beta / eta) * std::pow(t / eta, beta - 1.0);
}

double AgingDegradationModels::computeReliability(
    double time_hours,
    const WeibullParameters& params) const {

    double beta = params.shape;
    double eta = params.scale;
    double gamma = params.location;

    double t = time_hours - gamma;
    if (t <= 0) return 1.0;

    return std::exp(-std::pow(t / eta, beta));
}

double AgingDegradationModels::computeUnreliability(
    double time_hours,
    const WeibullParameters& params) const {

    return 1.0 - computeReliability(time_hours, params);
}

double AgingDegradationModels::computeConditionalReliability(
    double current_age_hours,
    double additional_time_hours,
    const WeibullParameters& params) const {

    double r_current = computeReliability(current_age_hours, params);
    double r_future = computeReliability(current_age_hours + additional_time_hours, params);

    if (r_current <= 0) return 0.0;

    return r_future / r_current;
}

std::pair<double, double> AgingDegradationModels::computeRemainingLifeDistribution(
    double current_age_hours,
    const WeibullParameters& params,
    double confidence_level) const {

    double r_current = computeReliability(current_age_hours, params);
    if (r_current <= 0) {
        return {0.0, 0.0};
    }

    double beta = params.shape;
    double eta = params.scale;
    double gamma = params.location;

    double conditional_mttf = eta * gammaFunction(1.0 + 1.0 / beta);
    double mean_rul = conditional_mttf *
                      computeConditionalReliability(current_age_hours, conditional_mttf, params);

    double alpha = (1.0 - confidence_level) / 2.0;
    double t_upper = eta * std::pow(-std::log(alpha), 1.0 / beta) - current_age_hours;
    double t_lower = eta * std::pow(-std::log(1.0 - alpha), 1.0 / beta) - current_age_hours;

    t_lower = std::max(0.0, t_lower);
    t_upper = std::max(0.0, t_upper);

    double ci_width = (t_upper - t_lower) / 2.0;

    return {mean_rul, ci_width};
}

std::vector<std::pair<double, double>> AgingDegradationModels::generateSurvivalCurve(
    const WeibullParameters& params,
    double max_time_hours,
    size_t num_points) const {

    std::vector<std::pair<double, double>> curve;

    for (size_t i = 0; i <= num_points; ++i) {
        double t = (static_cast<double>(i) / num_points) * max_time_hours;
        double r = computeReliability(t, params);
        curve.push_back({t, r});
    }

    return curve;
}

std::vector<std::pair<double, double>> AgingDegradationModels::generateHazardCurve(
    const WeibullParameters& params,
    double max_time_hours,
    size_t num_points) const {

    std::vector<std::pair<double, double>> curve;

    for (size_t i = 1; i <= num_points; ++i) {
        double t = (static_cast<double>(i) / num_points) * max_time_hours;
        double h = computeHazardRate(t, params);
        curve.push_back({t, h});
    }

    return curve;
}

double AgingDegradationModels::computeMTTF(const WeibullParameters& params) const {
    return params.location + params.scale * gammaFunction(1.0 + 1.0 / params.shape);
}

double AgingDegradationModels::computeMedianLife(const WeibullParameters& params) const {
    return params.location + params.scale * std::pow(std::log(2.0), 1.0 / params.shape);
}

double AgingDegradationModels::computeBXLife(const WeibullParameters& params, double x_percent) const {
    double reliability = 1.0 - (x_percent / 100.0);
    return params.location + params.scale * std::pow(-std::log(reliability), 1.0 / params.shape);
}

double AgingDegradationModels::gammaFunction(double z) const {
    return std::tgamma(z);
}

double AgingDegradationModels::gammaLn(double z) const {
    return std::lgamma(z);
}

double AgingDegradationModels::incompleteGamma(double a, double x) const {
    if (x < 0 || a <= 0) return 0.0;

    if (x < a + 1.0) {
        double sum = 1.0 / a;
        double term = sum;
        for (int n = 1; n < 100; ++n) {
            term *= x / (a + n);
            sum += term;
            if (std::abs(term) < EPSILON * std::abs(sum)) break;
        }
        return sum * std::exp(-x + a * std::log(x) - gammaLn(a));
    } else {
        double b = x + 1.0 - a;
        double c = 1e30;
        double d = 1.0 / b;
        double h = d;

        for (int n = 1; n < 100; ++n) {
            double an = -n * (n - a);
            b += 2.0;
            d = an * d + b;
            if (std::abs(d) < EPSILON) d = EPSILON;
            c = b + an / c;
            if (std::abs(c) < EPSILON) c = EPSILON;
            d = 1.0 / d;
            double delta = d * c;
            h *= delta;
            if (std::abs(delta - 1.0) < EPSILON) break;
        }

        return 1.0 - std::exp(-x + a * std::log(x) - gammaLn(a)) * h;
    }
}

double AgingDegradationModels::normalCDF(double x) const {
    return 0.5 * std::erfc(-x / std::sqrt(2.0));
}

double AgingDegradationModels::normalPDF(double x) const {
    return std::exp(-0.5 * x * x) / std::sqrt(2.0 * PI);
}

double AgingDegradationModels::inverseNormalCDF(double p) const {
    if (p <= 0.0) return -1e10;
    if (p >= 1.0) return 1e10;

    double t = std::sqrt(-2.0 * std::log(p < 0.5 ? p : 1.0 - p));

    double c0 = 2.515517;
    double c1 = 0.802853;
    double c2 = 0.010328;
    double d1 = 1.432788;
    double d2 = 0.189269;
    double d3 = 0.001308;

    double x = t - (c0 + c1 * t + c2 * t * t) /
                   (1.0 + d1 * t + d2 * t * t + d3 * t * t * t);

    if (p < 0.5) x = -x;

    return x;
}

ComponentAgingTracker::ComponentAgingTracker(
    std::shared_ptr<AgingDegradationModels> models)
    : models_(models ? models : std::make_shared<AgingDegradationModels>()) {
}

void ComponentAgingTracker::registerComponentType(const ComponentTypeProfile& profile) {
    type_profiles_[profile.type_name] = profile;
}

void ComponentAgingTracker::registerComponent(
    const std::string& component_id,
    const std::string& type_name,
    double initial_health,
    double initial_operational_hours) {

    ComponentWearState state;
    state.component_id = component_id;
    state.component_type = type_name;
    state.current_health = initial_health;
    state.operational_hours = initial_operational_hours;
    state.installation_time = std::chrono::system_clock::now();
    state.last_assessment_time = state.installation_time;

    auto it = type_profiles_.find(type_name);
    if (it != type_profiles_.end()) {
        state.degradation_rate_per_hour = it->second.nominal_degradation_rate;
        state.fitted_weibull = it->second.baseline_weibull;
    } else {
        state.degradation_rate_per_hour = 1e-5;
        state.fitted_weibull.shape = 2.0;
        state.fitted_weibull.scale = 10000.0;
    }

    component_states_[component_id] = state;
    component_types_[component_id] = type_name;
}

void ComponentAgingTracker::updateOperationalTime(
    const std::string& component_id,
    double delta_hours,
    bool is_flight_time,
    const EnvironmentalStressFactors& stress) {

    auto it = component_states_.find(component_id);
    if (it == component_states_.end()) return;

    auto type_it = type_profiles_.find(it->second.component_type);
    DegradationModelType model = DegradationModelType::EXPONENTIAL;
    if (type_it != type_profiles_.end()) {
        model = type_it->second.preferred_model;
    }

    it->second = models_->updateWearState(it->second, delta_hours, stress, model);

    if (is_flight_time) {
        it->second.flight_hours += delta_hours;
    }
}

void ComponentAgingTracker::recordThermalCycle(
    const std::string& component_id,
    double temperature_range_celsius) {

    auto it = component_states_.find(component_id);
    if (it == component_states_.end()) return;

    it->second.thermal_cycles++;

    auto type_it = type_profiles_.find(it->second.component_type);
    if (type_it != type_profiles_.end()) {
        double reference_cycles = 10000.0;
        double equivalent_hours = models_->computeCoffinMansonCycles(
            temperature_range_celsius, 20.0, 1.0,
            type_it->second.vibration_exponent);
        it->second.accumulated_damage += 1.0 / (reference_cycles * equivalent_hours);
    }
}

void ComponentAgingTracker::recordPowerCycle(const std::string& component_id) {
    auto it = component_states_.find(component_id);
    if (it == component_states_.end()) return;

    it->second.power_cycles++;
    it->second.accumulated_damage += 1e-6;
}

DegradationModelResult ComponentAgingTracker::assessComponent(
    const std::string& component_id) const {

    auto it = component_states_.find(component_id);
    if (it == component_states_.end()) {
        DegradationModelResult empty;
        empty.model_used = "NONE";
        return empty;
    }

    const auto& state = it->second;

    auto type_it = type_profiles_.find(state.component_type);
    DegradationModelType model = DegradationModelType::EXPONENTIAL;
    if (type_it != type_profiles_.end()) {
        model = type_it->second.preferred_model;
    }

    DegradationModelResult result;
    switch (model) {
        case DegradationModelType::LINEAR:
            result = models_->computeLinearDegradation(
                1.0, state.operational_hours, state.degradation_rate_per_hour);
            break;
        case DegradationModelType::POWER_LAW:
            if (type_it != type_profiles_.end()) {
                result = models_->computePowerLawDegradation(
                    1.0, state.operational_hours,
                    type_it->second.design_life_hours, 2.0);
            }
            break;
        default:
            result = models_->computeExponentialDegradation(
                1.0, state.operational_hours, state.degradation_rate_per_hour);
    }

    result.current_health = std::min(result.current_health, state.current_health);
    const auto& config = models_->getConfig();
    result.requires_maintenance =
        result.current_health < config.maintenance_threshold ||
        result.remaining_useful_life_hours < 168.0;
    if (result.current_health < config.failure_threshold) {
        result.maintenance_urgency = "CRITICAL";
    } else if (result.current_health < config.maintenance_threshold) {
        result.maintenance_urgency = "URGENT";
    } else if (result.current_health < config.warning_threshold) {
        result.maintenance_urgency = "SOON";
    } else {
        result.maintenance_urgency = "ROUTINE";
    }

    return result;
}

LifetimePredictionResult ComponentAgingTracker::predictLifetime(
    const std::string& component_id) const {

    auto it = component_states_.find(component_id);
    if (it == component_states_.end()) {
        return LifetimePredictionResult();
    }

    const auto& state = it->second;
    return models_->computeWeibullLifetime(
        state.fitted_weibull, state.operational_hours);
}

std::optional<ComponentWearState> ComponentAgingTracker::getWearState(
    const std::string& component_id) const {

    auto it = component_states_.find(component_id);
    if (it == component_states_.end()) {
        return std::nullopt;
    }
    return it->second;
}

std::vector<std::string> ComponentAgingTracker::getComponentsRequiringMaintenance() const {
    std::vector<std::string> result;

    for (const auto& [id, state] : component_states_) {
        auto assessment = assessComponent(id);
        if (assessment.requires_maintenance) {
            result.push_back(id);
        }
    }

    return result;
}

std::vector<std::string> ComponentAgingTracker::getComponentsApproachingEndOfLife(
    double threshold_hours) const {

    std::vector<std::string> result;

    for (const auto& [id, state] : component_states_) {
        auto assessment = assessComponent(id);
        if (assessment.remaining_useful_life_hours < threshold_hours) {
            result.push_back(id);
        }
    }

    return result;
}

void ComponentAgingTracker::updateFromFleetData(
    const std::string& component_type,
    const std::vector<double>& fleet_failure_times,
    const std::vector<bool>& censored) {

    if (fleet_failure_times.empty()) return;

    auto fitted = models_->fitWeibullDistribution(fleet_failure_times, censored);

    auto type_it = type_profiles_.find(component_type);
    if (type_it != type_profiles_.end()) {
        type_it->second.baseline_weibull = fitted;
    }

    for (auto& [id, state] : component_states_) {
        if (state.component_type == component_type) {
            state.fitted_weibull = fitted;
        }
    }
}

std::string ComponentAgingTracker::generateAgingReport() const {
    std::stringstream report;
    report << std::fixed << std::setprecision(2);

    report << "=== Component Aging and Degradation Report ===" << std::endl;
    report << "Generated: " << std::chrono::system_clock::now().time_since_epoch().count()
           << std::endl << std::endl;

    for (const auto& [id, state] : component_states_) {
        auto assessment = assessComponent(id);
        auto lifetime = predictLifetime(id);

        report << "Component: " << id << std::endl;
        report << "  Type: " << state.component_type << std::endl;
        report << "  Operational Hours: " << state.operational_hours << std::endl;
        report << "  Flight Hours: " << state.flight_hours << std::endl;
        report << "  Power Cycles: " << state.power_cycles << std::endl;
        report << "  Thermal Cycles: " << state.thermal_cycles << std::endl;
        report << "  Current Health: " << assessment.current_health * 100 << "%" << std::endl;
        report << "  Degradation Model: " << assessment.model_used << std::endl;
        report << "  Degradation Rate: " << assessment.degradation_rate * 1e6
               << " ppm/hour" << std::endl;
        report << "  RUL: " << assessment.remaining_useful_life_hours
               << " hours [" << assessment.rul_lower_bound << ", "
               << assessment.rul_upper_bound << "]" << std::endl;
        report << "  Failure Probability (24h): "
               << assessment.failure_probability_24h * 100 << "%" << std::endl;
        report << "  Failure Probability (7d): "
               << assessment.failure_probability_168h * 100 << "%" << std::endl;
        report << "  Maintenance: " << assessment.maintenance_urgency << std::endl;
        report << "  Weibull Shape (beta): " << state.fitted_weibull.shape << std::endl;
        report << "  Weibull Scale (eta): " << state.fitted_weibull.scale << " hours" << std::endl;
        report << "  MTTF: " << lifetime.mean_time_to_failure_hours << " hours" << std::endl;
        report << "  B10 Life: " << lifetime.b10_life_hours << " hours" << std::endl;
        report << std::endl;
    }

    report << "DO-178C Compliance: DAL A" << std::endl;
    report << "Requirements: SR-FCC-01, SR-FCC-02, SR-SIF-04, SR-SIF-05, DR-FCC-06" << std::endl;
    report << "=== End of Report ===" << std::endl;

    return report.str();
}

namespace sensor_aging_profiles {

ComponentAgingTracker::ComponentTypeProfile createAirspeedSensorProfile() {
    ComponentAgingTracker::ComponentTypeProfile profile;
    profile.type_name = "AIRSPEED_SENSOR";
    profile.baseline_weibull.shape = 2.5;
    profile.baseline_weibull.scale = 8760.0;
    profile.nominal_degradation_rate = 1.0e-5;
    profile.preferred_model = DegradationModelType::EXPONENTIAL;
    profile.design_life_hours = 15000.0;
    profile.maintenance_interval_hours = 2000.0;
    profile.temperature_activation_energy = 0.7;
    profile.humidity_exponent = 2.66;
    profile.vibration_exponent = 2.0;
    profile.failure_modes = {"DRIFT", "CALIBRATION_LOSS", "BLOCKAGE", "HEATER_FAILURE"};
    profile.failure_mode_proportions = {
        {"DRIFT", 0.35}, {"CALIBRATION_LOSS", 0.25},
        {"BLOCKAGE", 0.25}, {"HEATER_FAILURE", 0.15}
    };
    return profile;
}

ComponentAgingTracker::ComponentTypeProfile createAltitudeSensorProfile() {
    ComponentAgingTracker::ComponentTypeProfile profile;
    profile.type_name = "ALTITUDE_SENSOR";
    profile.baseline_weibull.shape = 3.0;
    profile.baseline_weibull.scale = 17520.0;
    profile.nominal_degradation_rate = 5.0e-6;
    profile.preferred_model = DegradationModelType::EXPONENTIAL;
    profile.design_life_hours = 25000.0;
    profile.maintenance_interval_hours = 4000.0;
    profile.temperature_activation_energy = 0.65;
    profile.failure_modes = {"DRIFT", "CALIBRATION_LOSS", "MEMBRANE_FATIGUE"};
    profile.failure_mode_proportions = {
        {"DRIFT", 0.40}, {"CALIBRATION_LOSS", 0.35}, {"MEMBRANE_FATIGUE", 0.25}
    };
    return profile;
}

ComponentAgingTracker::ComponentTypeProfile createAttitudeSensorProfile() {
    ComponentAgingTracker::ComponentTypeProfile profile;
    profile.type_name = "ATTITUDE_SENSOR";
    profile.baseline_weibull.shape = 2.8;
    profile.baseline_weibull.scale = 26280.0;
    profile.nominal_degradation_rate = 3.0e-6;
    profile.preferred_model = DegradationModelType::EXPONENTIAL;
    profile.design_life_hours = 35000.0;
    profile.maintenance_interval_hours = 5000.0;
    profile.temperature_activation_energy = 0.75;
    profile.failure_modes = {"GYRO_DRIFT", "ACCELEROMETER_BIAS", "ELECTRONICS_FAILURE"};
    profile.failure_mode_proportions = {
        {"GYRO_DRIFT", 0.45}, {"ACCELEROMETER_BIAS", 0.30}, {"ELECTRONICS_FAILURE", 0.25}
    };
    return profile;
}

ComponentAgingTracker::ComponentTypeProfile createAoASensorProfile() {
    ComponentAgingTracker::ComponentTypeProfile profile;
    profile.type_name = "AOA_SENSOR";
    profile.baseline_weibull.shape = 2.2;
    profile.baseline_weibull.scale = 7000.0;
    profile.nominal_degradation_rate = 2.0e-5;
    profile.preferred_model = DegradationModelType::LINEAR;
    profile.design_life_hours = 12000.0;
    profile.maintenance_interval_hours = 1500.0;
    profile.temperature_activation_energy = 0.6;
    profile.vibration_exponent = 2.5;
    profile.failure_modes = {"VANE_WEAR", "BEARING_WEAR", "HEATER_FAILURE", "CALIBRATION_LOSS"};
    profile.failure_mode_proportions = {
        {"VANE_WEAR", 0.30}, {"BEARING_WEAR", 0.30},
        {"HEATER_FAILURE", 0.20}, {"CALIBRATION_LOSS", 0.20}
    };
    return profile;
}

ComponentAgingTracker::ComponentTypeProfile createGPSReceiverProfile() {
    ComponentAgingTracker::ComponentTypeProfile profile;
    profile.type_name = "GPS_RECEIVER";
    profile.baseline_weibull.shape = 1.8;
    profile.baseline_weibull.scale = 35000.0;
    profile.nominal_degradation_rate = 2.0e-6;
    profile.preferred_model = DegradationModelType::EXPONENTIAL;
    profile.design_life_hours = 50000.0;
    profile.maintenance_interval_hours = 10000.0;
    profile.temperature_activation_energy = 0.8;
    profile.failure_modes = {"OSCILLATOR_DRIFT", "ANTENNA_DEGRADATION", "ELECTRONICS_FAILURE"};
    profile.failure_mode_proportions = {
        {"OSCILLATOR_DRIFT", 0.35}, {"ANTENNA_DEGRADATION", 0.30},
        {"ELECTRONICS_FAILURE", 0.35}
    };
    return profile;
}

ComponentAgingTracker::ComponentTypeProfile createINSProfile() {
    ComponentAgingTracker::ComponentTypeProfile profile;
    profile.type_name = "INS";
    profile.baseline_weibull.shape = 2.5;
    profile.baseline_weibull.scale = 30000.0;
    profile.nominal_degradation_rate = 2.5e-6;
    profile.preferred_model = DegradationModelType::EXPONENTIAL;
    profile.design_life_hours = 45000.0;
    profile.maintenance_interval_hours = 8000.0;
    profile.temperature_activation_energy = 0.72;
    profile.failure_modes = {"GYRO_DRIFT", "ACCELEROMETER_SCALE_FACTOR", "ALIGNMENT_ERROR"};
    profile.failure_mode_proportions = {
        {"GYRO_DRIFT", 0.40}, {"ACCELEROMETER_SCALE_FACTOR", 0.35},
        {"ALIGNMENT_ERROR", 0.25}
    };
    return profile;
}

ComponentAgingTracker::ComponentTypeProfile createTemperatureSensorProfile() {
    ComponentAgingTracker::ComponentTypeProfile profile;
    profile.type_name = "TEMPERATURE_SENSOR";
    profile.baseline_weibull.shape = 2.2;
    profile.baseline_weibull.scale = 43800.0;
    profile.nominal_degradation_rate = 1.5e-6;
    profile.preferred_model = DegradationModelType::LINEAR;
    profile.design_life_hours = 60000.0;
    profile.maintenance_interval_hours = 15000.0;
    profile.temperature_activation_energy = 0.5;
    profile.failure_modes = {"DRIFT", "OPEN_CIRCUIT", "SHORT_CIRCUIT"};
    profile.failure_mode_proportions = {
        {"DRIFT", 0.50}, {"OPEN_CIRCUIT", 0.30}, {"SHORT_CIRCUIT", 0.20}
    };
    return profile;
}

ComponentAgingTracker::ComponentTypeProfile createPressureSensorProfile() {
    ComponentAgingTracker::ComponentTypeProfile profile;
    profile.type_name = "PRESSURE_SENSOR";
    profile.baseline_weibull.shape = 2.6;
    profile.baseline_weibull.scale = 35040.0;
    profile.nominal_degradation_rate = 8.0e-6;
    profile.preferred_model = DegradationModelType::EXPONENTIAL;
    profile.design_life_hours = 40000.0;
    profile.maintenance_interval_hours = 6000.0;
    profile.temperature_activation_energy = 0.65;
    profile.failure_modes = {"DIAPHRAGM_FATIGUE", "DRIFT", "CALIBRATION_LOSS"};
    profile.failure_mode_proportions = {
        {"DIAPHRAGM_FATIGUE", 0.40}, {"DRIFT", 0.35}, {"CALIBRATION_LOSS", 0.25}
    };
    return profile;
}

ComponentAgingTracker::ComponentTypeProfile createServoActuatorProfile() {
    ComponentAgingTracker::ComponentTypeProfile profile;
    profile.type_name = "SERVO_ACTUATOR";
    profile.baseline_weibull.shape = 3.0;
    profile.baseline_weibull.scale = 20000.0;
    profile.nominal_degradation_rate = 1.0e-5;
    profile.preferred_model = DegradationModelType::POWER_LAW;
    profile.design_life_hours = 30000.0;
    profile.maintenance_interval_hours = 3000.0;
    profile.temperature_activation_energy = 0.55;
    profile.vibration_exponent = 2.5;
    profile.failure_modes = {"GEAR_WEAR", "MOTOR_BRUSH_WEAR", "BEARING_FAILURE", "POTENTIOMETER_WEAR"};
    profile.failure_mode_proportions = {
        {"GEAR_WEAR", 0.30}, {"MOTOR_BRUSH_WEAR", 0.25},
        {"BEARING_FAILURE", 0.25}, {"POTENTIOMETER_WEAR", 0.20}
    };
    return profile;
}

ComponentAgingTracker::ComponentTypeProfile createFCCProfile() {
    ComponentAgingTracker::ComponentTypeProfile profile;
    profile.type_name = "FCC";
    profile.baseline_weibull.shape = 1.5;
    profile.baseline_weibull.scale = 50000.0;
    profile.nominal_degradation_rate = 1.5e-6;
    profile.preferred_model = DegradationModelType::ARRHENIUS;
    profile.design_life_hours = 75000.0;
    profile.maintenance_interval_hours = 20000.0;
    profile.temperature_activation_energy = 0.85;
    profile.failure_modes = {"PROCESSOR_FAILURE", "MEMORY_DEGRADATION", "POWER_SUPPLY_FAILURE"};
    profile.failure_mode_proportions = {
        {"PROCESSOR_FAILURE", 0.35}, {"MEMORY_DEGRADATION", 0.30},
        {"POWER_SUPPLY_FAILURE", 0.35}
    };
    return profile;
}

}  // namespace sensor_aging_profiles

}  // namespace autopilot
