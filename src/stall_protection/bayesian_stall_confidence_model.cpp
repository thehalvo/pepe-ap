#include "bayesian_stall_confidence_model.h"
#include "logger.h"
#include "subsystem_errors.h"
#include <algorithm>
#include <cmath>
#include <numeric>
#include <sstream>
#include <iomanip>

namespace ap {

namespace {

std::uint32_t resolveRandomSeed(std::uint32_t configured_seed) {
    return configured_seed == 0 ? std::random_device{}() : configured_seed;
}

}

BayesianStallConfidenceModel::BayesianStallConfidenceModel(
    const AircraftConfiguration& config,
    const BayesianModelHyperparams& hyperparams)
    : aircraft_config_(config),
      hyperparams_(hyperparams),
      initialized_(false),
      learning_enabled_(true),
      state_estimate_valid_(false),
      last_update_time_(std::chrono::steady_clock::now()),
      dt_(0.02),  // 50 Hz default
      rng_(resolveRandomSeed(hyperparams_.random_seed)),
      normal_dist_(0.0, 1.0),
      uniform_dist_(0.0, 1.0) {

    learned_stall_aoa_mean_ = hyperparams_.prior_stall_aoa_mean;
    learned_stall_aoa_variance_ = hyperparams_.prior_stall_aoa_variance;
    learned_stall_speed_mean_ = hyperparams_.prior_stall_speed_mean;
    learned_stall_speed_variance_ = hyperparams_.prior_stall_speed_variance;

    particles_.reserve(hyperparams_.num_particles);
    resampled_particles_.reserve(hyperparams_.num_particles);
    stall_history_.reserve(MAX_STALL_HISTORY);
}

BayesianStallConfidenceModel::~BayesianStallConfidenceModel() = default;

StatusCode BayesianStallConfidenceModel::initialize() {
    std::lock_guard<std::mutex> lock(mutex_);

    if (initialized_) {
        return StatusCode::ALREADY_INITIALIZED;
    }

    initializeParticles();
    computeStateEstimates();

    initialized_ = true;
    state_estimate_valid_ = false;
    last_update_time_ = std::chrono::steady_clock::now();

    AP_LOG_INFO(Subsystem::STALL_PROTECTION,
                "Bayesian stall confidence model initialized with " +
                std::to_string(hyperparams_.num_particles) + " particles");

    return StatusCode::SUCCESS;
}

void BayesianStallConfidenceModel::initializeParticles() {
    particles_.clear();
    particles_.resize(hyperparams_.num_particles);

    double uniform_weight = 1.0 / hyperparams_.num_particles;

    for (auto& particle : particles_) {
        particle.aoa = learned_stall_aoa_mean_ / 2.0 +
                       std::sqrt(learned_stall_aoa_variance_) * normal_dist_(rng_) * 0.5;
        particle.aoa_rate = normal_dist_(rng_) * 0.5;
        particle.airspeed = learned_stall_speed_mean_ +
                            std::sqrt(learned_stall_speed_variance_) * normal_dist_(rng_);
        particle.airspeed_rate = normal_dist_(rng_) * 0.5;
        particle.pitch_rate = normal_dist_(rng_) * 0.5;

        particle.stall_aoa = learned_stall_aoa_mean_ +
                             std::sqrt(learned_stall_aoa_variance_) * normal_dist_(rng_);
        particle.stall_speed = learned_stall_speed_mean_ +
                               std::sqrt(learned_stall_speed_variance_) * normal_dist_(rng_);

        particle.weight = uniform_weight;
        particle.log_weight = std::log(uniform_weight);
    }
}

StatusCode BayesianStallConfidenceModel::update(const AircraftState& state,
                                                  const SPSFusedSensorData& fused_data) {
    SensorUncertaintyParams sensor_params = extractSensorUncertainty(fused_data);
    return updateWithUncertainty(state, sensor_params);
}

StatusCode BayesianStallConfidenceModel::updateWithUncertainty(
    const AircraftState& state,
    const SensorUncertaintyParams& sensor_params) {

    std::lock_guard<std::mutex> lock(mutex_);

    if (!initialized_) {
        return StatusCode::NOT_INITIALIZED;
    }

    auto now = std::chrono::steady_clock::now();
    dt_ = std::chrono::duration<double>(now - last_update_time_).count();
    last_update_time_ = now;

    if (dt_ <= 0.0 || dt_ > 1.0) {
        dt_ = 0.02;
    }

    current_sensor_uncertainty_ = sensor_params;

    if (!state_estimate_valid_) {
        const auto [expected_stall_aoa, expected_stall_speed] = computeStallParameters(state);
        const double aoa_noise = std::sqrt(std::max(0.0, sensor_params.aoa_measurement_variance));
        const double airspeed_noise = std::sqrt(std::max(0.0, sensor_params.airspeed_measurement_variance));
        const double pitch_rate_noise = std::sqrt(std::max(0.0, sensor_params.pitch_rate_variance));
        const double measured_aoa_rate = std::abs(state.aoa_rate_deg_per_sec) > 1.0e-9
            ? state.aoa_rate_deg_per_sec
            : state.pitch_rate;

        for (auto& particle : particles_) {
            particle.aoa = state.angle_of_attack + aoa_noise * normal_dist_(rng_);
            particle.aoa_rate = measured_aoa_rate +
                                std::sqrt(std::max(0.0, hyperparams_.process_noise_rate)) *
                                normal_dist_(rng_);
            particle.airspeed = state.airspeed + airspeed_noise * normal_dist_(rng_);
            particle.airspeed_rate = 0.0;
            particle.pitch_rate = state.pitch_rate + pitch_rate_noise * normal_dist_(rng_);
            particle.stall_aoa = expected_stall_aoa +
                                 std::sqrt(std::max(0.0, learned_stall_aoa_variance_)) *
                                 normal_dist_(rng_);
            particle.stall_speed = expected_stall_speed +
                                   std::sqrt(std::max(0.0, learned_stall_speed_variance_)) *
                                   normal_dist_(rng_);
            particle.aoa = std::clamp(particle.aoa, -10.0, 30.0);
            particle.airspeed = std::max(particle.airspeed, 50.0);
            particle.stall_aoa = std::clamp(particle.stall_aoa, 8.0, 25.0);
            particle.stall_speed = std::clamp(particle.stall_speed, 60.0, 200.0);
        }
        state_estimate_valid_ = true;
    }

    propagateParticles(state, dt_);
    updateParticleWeights(state, sensor_params);
    normalizeWeights();

    double ess = computeEffectiveSampleSize();
    metrics_.effective_sample_size_mean = 0.95 * metrics_.effective_sample_size_mean + 0.05 * ess;

    if (ess < hyperparams_.effective_sample_size_threshold * hyperparams_.num_particles) {
        resampleParticles();
        addProcessNoise();
        metrics_.resampling_frequency += 1.0;
    }

    computeStateEstimates();
    computeStochasticPrediction(hyperparams_.prediction_horizon_sec);

    notifyCallbacks();

    return StatusCode::SUCCESS;
}

void BayesianStallConfidenceModel::propagateParticles(const AircraftState& state, double dt) {
    double turbulence_factor = 1.0 + flight_condition_prior_.turbulence_variance_factor * 0.5;

    for (auto& particle : particles_) {
        double process_noise_aoa = hyperparams_.process_noise_aoa * turbulence_factor;
        double process_noise_airspeed = hyperparams_.process_noise_airspeed * turbulence_factor;

        particle.aoa += particle.aoa_rate * dt +
                        std::sqrt(process_noise_aoa * dt) * normal_dist_(rng_);

        particle.aoa_rate += std::sqrt(hyperparams_.process_noise_rate * dt) * normal_dist_(rng_);

        particle.airspeed += particle.airspeed_rate * dt +
                             std::sqrt(process_noise_airspeed * dt) * normal_dist_(rng_);

        particle.airspeed_rate += std::sqrt(hyperparams_.process_noise_rate * dt) * normal_dist_(rng_);

        particle.pitch_rate = state.pitch_rate +
                              std::sqrt(hyperparams_.process_noise_rate) * normal_dist_(rng_);

        particle.stall_aoa += std::sqrt(hyperparams_.process_noise_stall_params * dt) * normal_dist_(rng_);
        particle.stall_speed += std::sqrt(hyperparams_.process_noise_stall_params * dt * 100) * normal_dist_(rng_);

        particle.aoa = std::clamp(particle.aoa, -10.0, 30.0);
        particle.airspeed = std::max(particle.airspeed, 50.0);
        particle.stall_aoa = std::clamp(particle.stall_aoa, 8.0, 25.0);
        particle.stall_speed = std::clamp(particle.stall_speed, 60.0, 200.0);
    }
}

void BayesianStallConfidenceModel::updateParticleWeights(
    const AircraftState& state,
    const SensorUncertaintyParams& sensor_params) {

    for (auto& particle : particles_) {
        double log_likelihood = computeLogLikelihood(particle, state, sensor_params);
        particle.log_weight += log_likelihood;
    }
}

double BayesianStallConfidenceModel::computeLogLikelihood(
    const StallStateParticle& particle,
    const AircraftState& state,
    const SensorUncertaintyParams& sensor_params) const {

    double log_likelihood = 0.0;

    double aoa_diff = state.angle_of_attack - particle.aoa;
    double aoa_var = sensor_params.aoa_measurement_variance *
                     (1.0 + (1.0 - sensor_params.fusion_confidence) * 2.0);
    log_likelihood -= 0.5 * (aoa_diff * aoa_diff) / aoa_var;
    log_likelihood -= 0.5 * std::log(2.0 * M_PI * aoa_var);

    double airspeed_diff = state.airspeed - particle.airspeed;
    double airspeed_var = sensor_params.airspeed_measurement_variance *
                          (1.0 + (1.0 - sensor_params.fusion_confidence) * 2.0);
    log_likelihood -= 0.5 * (airspeed_diff * airspeed_diff) / airspeed_var;
    log_likelihood -= 0.5 * std::log(2.0 * M_PI * airspeed_var);

    double pitch_rate_diff = state.pitch_rate - particle.pitch_rate;
    double pitch_rate_var = sensor_params.pitch_rate_variance * 4.0;
    log_likelihood -= 0.5 * (pitch_rate_diff * pitch_rate_diff) / pitch_rate_var;

    auto [expected_stall_aoa, expected_stall_speed] = computeStallParameters(state);

    double stall_aoa_diff = expected_stall_aoa - particle.stall_aoa;
    double stall_aoa_var = learned_stall_aoa_variance_ + flight_condition_prior_.configuration_uncertainty;
    log_likelihood -= 0.5 * (stall_aoa_diff * stall_aoa_diff) / stall_aoa_var * hyperparams_.prior_weight;

    double stall_speed_diff = expected_stall_speed - particle.stall_speed;
    double stall_speed_var = learned_stall_speed_variance_ +
                             flight_condition_prior_.weight_uncertainty * 100;
    log_likelihood -= 0.5 * (stall_speed_diff * stall_speed_diff) / stall_speed_var * hyperparams_.prior_weight;

    return log_likelihood;
}

void BayesianStallConfidenceModel::normalizeWeights() {
    double max_log_weight = -std::numeric_limits<double>::infinity();
    for (const auto& particle : particles_) {
        max_log_weight = std::max(max_log_weight, particle.log_weight);
    }

    double sum_weights = 0.0;
    for (auto& particle : particles_) {
        particle.weight = std::exp(particle.log_weight - max_log_weight);
        sum_weights += particle.weight;
    }

    if (sum_weights > 0.0) {
        for (auto& particle : particles_) {
            particle.weight /= sum_weights;
            particle.log_weight = std::log(particle.weight);
        }
    } else {
        double uniform = 1.0 / particles_.size();
        for (auto& particle : particles_) {
            particle.weight = uniform;
            particle.log_weight = std::log(uniform);
        }
    }
}

double BayesianStallConfidenceModel::computeEffectiveSampleSize() const {
    double sum_weights_squared = 0.0;
    for (const auto& particle : particles_) {
        sum_weights_squared += particle.weight * particle.weight;
    }

    if (sum_weights_squared > 0.0) {
        return std::min(static_cast<double>(particles_.size()), 1.0 / sum_weights_squared);
    }
    return 0.0;
}

void BayesianStallConfidenceModel::resampleParticles() {
    resampled_particles_.clear();
    resampled_particles_.resize(particles_.size());

    int n = static_cast<int>(particles_.size());
    double step = 1.0 / n;
    double u = uniform_dist_(rng_) * step;

    std::vector<double> cumulative_weights(n);
    cumulative_weights[0] = particles_[0].weight;
    for (int i = 1; i < n; ++i) {
        cumulative_weights[i] = cumulative_weights[i - 1] + particles_[i].weight;
    }

    int idx = 0;
    for (int i = 0; i < n; ++i) {
        double target = u + i * step;
        while (idx < n - 1 && cumulative_weights[idx] < target) {
            ++idx;
        }
        resampled_particles_[i] = particles_[idx];
        resampled_particles_[i].weight = step;
        resampled_particles_[i].log_weight = std::log(step);
    }

    particles_ = resampled_particles_;
}

void BayesianStallConfidenceModel::addProcessNoise() {
    double noise_scale = 0.1;

    for (auto& particle : particles_) {
        particle.aoa += noise_scale * std::sqrt(hyperparams_.process_noise_aoa) * normal_dist_(rng_);
        particle.aoa_rate += noise_scale * std::sqrt(hyperparams_.process_noise_rate) * normal_dist_(rng_);
        particle.airspeed += noise_scale * std::sqrt(hyperparams_.process_noise_airspeed) * normal_dist_(rng_);
        particle.airspeed_rate += noise_scale * std::sqrt(hyperparams_.process_noise_rate) * normal_dist_(rng_);
    }
}

void BayesianStallConfidenceModel::computeStateEstimates() {
    current_state_ = BayesianStallState();
    current_state_.aoa_mean = 0.0;
    current_state_.aoa_variance = 0.0;
    current_state_.aoa_rate_mean = 0.0;
    current_state_.aoa_rate_variance = 0.0;
    current_state_.airspeed_mean = 0.0;
    current_state_.airspeed_variance = 0.0;
    current_state_.airspeed_rate_mean = 0.0;
    current_state_.airspeed_rate_variance = 0.0;
    current_state_.stall_aoa_mean = 0.0;
    current_state_.stall_aoa_variance = 0.0;
    current_state_.stall_speed_mean = 0.0;
    current_state_.stall_speed_variance = 0.0;
    current_state_.timestamp = std::chrono::steady_clock::now();

    for (const auto& particle : particles_) {
        current_state_.aoa_mean += particle.weight * particle.aoa;
        current_state_.aoa_rate_mean += particle.weight * particle.aoa_rate;
        current_state_.airspeed_mean += particle.weight * particle.airspeed;
        current_state_.airspeed_rate_mean += particle.weight * particle.airspeed_rate;
        current_state_.stall_aoa_mean += particle.weight * particle.stall_aoa;
        current_state_.stall_speed_mean += particle.weight * particle.stall_speed;
    }

    for (const auto& particle : particles_) {
        double aoa_diff = particle.aoa - current_state_.aoa_mean;
        current_state_.aoa_variance += particle.weight * aoa_diff * aoa_diff;

        double aoa_rate_diff = particle.aoa_rate - current_state_.aoa_rate_mean;
        current_state_.aoa_rate_variance += particle.weight * aoa_rate_diff * aoa_rate_diff;

        double airspeed_diff = particle.airspeed - current_state_.airspeed_mean;
        current_state_.airspeed_variance += particle.weight * airspeed_diff * airspeed_diff;

        double airspeed_rate_diff = particle.airspeed_rate - current_state_.airspeed_rate_mean;
        current_state_.airspeed_rate_variance += particle.weight * airspeed_rate_diff * airspeed_rate_diff;

        double stall_aoa_diff = particle.stall_aoa - current_state_.stall_aoa_mean;
        current_state_.stall_aoa_variance += particle.weight * stall_aoa_diff * stall_aoa_diff;

        double stall_speed_diff = particle.stall_speed - current_state_.stall_speed_mean;
        current_state_.stall_speed_variance += particle.weight * stall_speed_diff * stall_speed_diff;
    }

    current_state_.margin_mean = current_state_.stall_aoa_mean - current_state_.aoa_mean;
    current_state_.margin_variance = current_state_.aoa_variance + current_state_.stall_aoa_variance;
    current_state_.margin_variance = applyFlightConditionVariance(current_state_.margin_variance);

    double approaching_probability = 0.0;
    double stall_probability = 0.0;

    for (const auto& particle : particles_) {
        double margin = particle.stall_aoa - particle.aoa;
        const double particle_weight = std::max(0.0, particle.weight);
        if (margin < 5.0) {
            approaching_probability += particle_weight;
        }
        if (margin < 0.0) {
            stall_probability += particle_weight;
        }
    }

    current_state_.approaching_stall_probability = std::clamp(approaching_probability, 0.0, 1.0);
    current_state_.stall_probability = std::clamp(stall_probability, 0.0, 1.0);
}

void BayesianStallConfidenceModel::computeStochasticPrediction(double horizon_sec) {
    auto start_time = std::chrono::steady_clock::now();

    current_prediction_ = StochasticStallPrediction();
    current_prediction_.prediction_time = start_time;

    std::vector<double> time_to_stall_samples;
    std::vector<double> aoa_at_stall_samples;
    std::vector<double> speed_at_stall_samples;
    std::vector<double> margin_samples;

    time_to_stall_samples.reserve(hyperparams_.monte_carlo_samples);
    aoa_at_stall_samples.reserve(hyperparams_.monte_carlo_samples);
    speed_at_stall_samples.reserve(hyperparams_.monte_carlo_samples);
    margin_samples.reserve(hyperparams_.monte_carlo_samples);

    int stall_predictions = 0;
    double dt_sim = 0.1;
    int max_steps = static_cast<int>(horizon_sec / dt_sim);

    double turbulence_noise = flight_condition_prior_.turbulence_intensity *
                              std::sqrt(std::max(0.0, flight_condition_prior_.turbulence_variance_factor)) *
                              2.0;

    // Keep prediction sampling local to this translation unit. Other components can
    // otherwise replace the optimized distribution with their Debug instantiation.
    struct PredictionEngine {
        using result_type = std::mt19937::result_type;
        static constexpr result_type min() { return std::mt19937::min(); }
        static constexpr result_type max() { return std::mt19937::max(); }
        result_type operator()() { return engine(); }
        std::mt19937& engine;
    } prediction_rng{rng_};

    for (int sample = 0; sample < hyperparams_.monte_carlo_samples; ++sample) {
        int particle_idx = static_cast<int>(uniform_dist_(prediction_rng) * particles_.size());
        particle_idx = std::clamp(particle_idx, 0, static_cast<int>(particles_.size()) - 1);

        StallStateParticle sim_particle = particles_[particle_idx];

        double initial_margin = sim_particle.stall_aoa - sim_particle.aoa;
        if (turbulence_noise > 0.0) {
            initial_margin += turbulence_noise * normal_dist_(prediction_rng);
        }
        margin_samples.push_back(initial_margin);

        bool stall_occurred = false;
        double time_to_stall = horizon_sec;

        for (int step = 0; step < max_steps; ++step) {
            double aoa_noise = std::sqrt(hyperparams_.process_noise_aoa * dt_sim) * normal_dist_(prediction_rng);
            double rate_persistence = 0.95;

            sim_particle.aoa += sim_particle.aoa_rate * dt_sim + aoa_noise + turbulence_noise * normal_dist_(prediction_rng) * 0.1;
            sim_particle.aoa_rate = rate_persistence * sim_particle.aoa_rate +
                                    std::sqrt(hyperparams_.process_noise_rate * dt_sim) * normal_dist_(prediction_rng);

            double airspeed_noise = std::sqrt(hyperparams_.process_noise_airspeed * dt_sim) * normal_dist_(prediction_rng);
            sim_particle.airspeed += sim_particle.airspeed_rate * dt_sim + airspeed_noise;
            sim_particle.airspeed_rate = rate_persistence * sim_particle.airspeed_rate +
                                         std::sqrt(hyperparams_.process_noise_rate * dt_sim) * normal_dist_(prediction_rng);

            double margin = sim_particle.stall_aoa - sim_particle.aoa;
            if (margin <= 0.0) {
                stall_occurred = true;
                time_to_stall = (step + 1) * dt_sim;
                aoa_at_stall_samples.push_back(sim_particle.aoa);
                speed_at_stall_samples.push_back(sim_particle.airspeed);
                break;
            }
        }

        if (stall_occurred) {
            ++stall_predictions;
            time_to_stall_samples.push_back(time_to_stall);
        }
    }

    current_prediction_.stall_probability =
        static_cast<double>(stall_predictions) / hyperparams_.monte_carlo_samples;

    double p = current_prediction_.stall_probability;
    double n = static_cast<double>(hyperparams_.monte_carlo_samples);
    current_prediction_.stall_probability_variance = p * (1.0 - p) / n;

    current_prediction_.stall_predicted = (current_prediction_.stall_probability > 0.1);

    if (!time_to_stall_samples.empty()) {
        current_prediction_.time_to_stall = computeCredibleInterval(time_to_stall_samples);
    } else {
        current_prediction_.time_to_stall.point_estimate = horizon_sec;
        current_prediction_.time_to_stall.mean = horizon_sec;
        current_prediction_.time_to_stall.median = horizon_sec;
        current_prediction_.time_to_stall.lower_95 = horizon_sec;
        current_prediction_.time_to_stall.upper_95 = horizon_sec;
    }

    if (!aoa_at_stall_samples.empty()) {
        current_prediction_.aoa_at_stall = computeCredibleInterval(aoa_at_stall_samples);
    }

    if (!speed_at_stall_samples.empty()) {
        current_prediction_.speed_at_stall = computeCredibleInterval(speed_at_stall_samples);
    }

    current_prediction_.margin_to_stall = computeCredibleInterval(margin_samples);

    const double turbulence_variance = turbulence_noise * turbulence_noise;
    const double margin_variance = std::max(0.0, current_state_.margin_variance) +
                                   turbulence_variance;
    const double margin_standard_deviation = std::sqrt(margin_variance);

    if (margin_standard_deviation > 1.0e-9) {
        const double warning_z = (5.0 - current_state_.margin_mean) /
                                 margin_standard_deviation;
        const double protection_z = (2.0 - current_state_.margin_mean) /
                                    margin_standard_deviation;
        current_prediction_.warning_activation_probability = std::clamp(
            0.5 * (1.0 + std::erf(warning_z / std::sqrt(2.0))), 0.0, 1.0);
        current_prediction_.protection_activation_probability = std::clamp(
            0.5 * (1.0 + std::erf(protection_z / std::sqrt(2.0))), 0.0, 1.0);
    } else {
        current_prediction_.warning_activation_probability =
            current_state_.margin_mean < 5.0 ? 1.0 : 0.0;
        current_prediction_.protection_activation_probability =
            current_state_.margin_mean < 2.0 ? 1.0 : 0.0;
    }

    double ess = computeEffectiveSampleSize();
    double ess_factor = std::min(1.0, ess / (hyperparams_.num_particles * 0.5));

    double sensor_quality = current_sensor_uncertainty_.fusion_confidence *
                            (current_sensor_uncertainty_.valid_sensor_count / 3.0);

    current_prediction_.data_quality_factor = sensor_quality;
    current_prediction_.model_confidence = ess_factor * (1.0 - flight_condition_prior_.turbulence_intensity * 0.3);

    current_prediction_.prediction_reliability =
        current_prediction_.model_confidence * current_prediction_.data_quality_factor;

    if (flight_condition_prior_.turbulence_intensity > 0.3) {
        current_prediction_.uncertainty_sources.push_back("Moderate to severe turbulence");
    }
    if (current_sensor_uncertainty_.valid_sensor_count < 3) {
        current_prediction_.uncertainty_sources.push_back("Degraded sensor redundancy");
    }
    if (current_sensor_uncertainty_.fusion_confidence < 0.8) {
        current_prediction_.uncertainty_sources.push_back("Reduced sensor fusion confidence");
    }
    if (flight_condition_prior_.icing_factor > 0.1) {
        current_prediction_.uncertainty_sources.push_back("Ice contamination effects");
    }

    if (current_state_.aoa_rate_mean > 2.0) {
        current_prediction_.contributing_factors.push_back("Rapid AoA increase");
    }
    if (current_state_.airspeed_rate_mean < -3.0) {
        current_prediction_.contributing_factors.push_back("Rapid airspeed decrease");
    }
    if (current_state_.margin_mean < 5.0) {
        current_prediction_.contributing_factors.push_back("Low stall margin");
    }
    if (flight_condition_prior_.maneuver_intensity > 0.5) {
        current_prediction_.contributing_factors.push_back("Aggressive maneuvering");
    }

    auto end_time = std::chrono::steady_clock::now();
    current_prediction_.computation_time_ms =
        std::chrono::duration<double, std::milli>(end_time - start_time).count();
}

CredibleInterval BayesianStallConfidenceModel::computeCredibleInterval(
    const std::vector<double>& samples) const {

    CredibleInterval ci;

    if (samples.empty()) {
        return ci;
    }

    std::vector<double> sorted_samples = samples;
    std::sort(sorted_samples.begin(), sorted_samples.end());

    size_t n = sorted_samples.size();

    ci.mean = std::accumulate(sorted_samples.begin(), sorted_samples.end(), 0.0) / n;

    if (n % 2 == 0) {
        ci.median = (sorted_samples[n / 2 - 1] + sorted_samples[n / 2]) / 2.0;
    } else {
        ci.median = sorted_samples[n / 2];
    }

    double max_weight = 0.0;
    double map_estimate = ci.mean;
    int num_bins = std::min(static_cast<int>(std::sqrt(n)), 50);
    double bin_width = (sorted_samples.back() - sorted_samples.front()) / num_bins;

    if (bin_width > 0.0) {
        std::vector<int> histogram(num_bins, 0);
        for (double sample : sorted_samples) {
            int bin = std::min(static_cast<int>((sample - sorted_samples.front()) / bin_width), num_bins - 1);
            histogram[bin]++;
        }
        for (int i = 0; i < num_bins; ++i) {
            if (histogram[i] > max_weight) {
                max_weight = histogram[i];
                map_estimate = sorted_samples.front() + (i + 0.5) * bin_width;
            }
        }
    }
    ci.point_estimate = map_estimate;

    double variance = 0.0;
    for (double sample : sorted_samples) {
        double diff = sample - ci.mean;
        variance += diff * diff;
    }
    variance /= n;
    ci.standard_deviation = std::sqrt(variance);

    size_t idx_16 = static_cast<size_t>(0.16 * n);
    size_t idx_84 = static_cast<size_t>(0.84 * n);
    ci.lower_68 = sorted_samples[std::min(idx_16, n - 1)];
    ci.upper_68 = sorted_samples[std::min(idx_84, n - 1)];

    size_t idx_025 = static_cast<size_t>(0.025 * n);
    size_t idx_975 = static_cast<size_t>(0.975 * n);
    ci.lower_95 = sorted_samples[std::min(idx_025, n - 1)];
    ci.upper_95 = sorted_samples[std::min(idx_975, n - 1)];

    size_t idx_005 = static_cast<size_t>(0.005 * n);
    size_t idx_995 = static_cast<size_t>(0.995 * n);
    ci.lower_99 = sorted_samples[std::min(idx_005, n - 1)];
    ci.upper_99 = sorted_samples[std::min(idx_995, n - 1)];

    if (n > 2 && ci.standard_deviation > 0.0) {
        double sum_cubed = 0.0;
        double sum_fourth = 0.0;
        for (double sample : sorted_samples) {
            double z = (sample - ci.mean) / ci.standard_deviation;
            sum_cubed += z * z * z;
            sum_fourth += z * z * z * z;
        }
        ci.skewness = sum_cubed / n;
        ci.kurtosis = sum_fourth / n - 3.0;
    }

    return ci;
}

std::pair<double, double> BayesianStallConfidenceModel::computeStallParameters(
    const AircraftState& state) const {

    double base_stall_aoa = learned_stall_aoa_mean_;
    double base_stall_speed = learned_stall_speed_mean_;

    if (state.flap_position > 0.0) {
        double flap_effect = state.flap_position / 40.0;
        base_stall_aoa += 3.0 * flap_effect;
        base_stall_speed *= (1.0 - 0.15 * flap_effect);
    }

    if (state.gear_extended) {
        base_stall_speed *= 1.02;
    }

    double weight_factor = 1.0;
    if (state.weight_kg > 0.0 && aircraft_config_.mtow_kg > 0.0) {
        weight_factor = std::sqrt(state.weight_kg / aircraft_config_.mtow_kg);
    }
    base_stall_speed *= weight_factor;

    if (std::abs(state.attitude.roll) > 5.0) {
        double bank_rad = state.attitude.roll * M_PI / 180.0;
        double load_factor = 1.0 / std::cos(bank_rad);
        base_stall_speed *= std::sqrt(load_factor);
        base_stall_aoa *= (1.0 / std::sqrt(load_factor));
    }

    if (flight_condition_prior_.icing_factor > 0.0) {
        base_stall_aoa -= flight_condition_prior_.icing_aoa_reduction;
        base_stall_speed *= (1.0 + flight_condition_prior_.icing_speed_increase / 100.0);
    }

    return {base_stall_aoa, base_stall_speed};
}

double BayesianStallConfidenceModel::applyFlightConditionVariance(double base_variance) const {
    double adjusted = base_variance;

    adjusted *= (1.0 + flight_condition_prior_.turbulence_variance_factor);
    adjusted += flight_condition_prior_.configuration_uncertainty;
    adjusted += flight_condition_prior_.weight_uncertainty * 10.0;
    adjusted += flight_condition_prior_.icing_factor * 2.0;
    adjusted *= (1.0 + flight_condition_prior_.maneuver_intensity);

    return adjusted;
}

SensorUncertaintyParams BayesianStallConfidenceModel::extractSensorUncertainty(
    const SPSFusedSensorData& fused_data) const {

    SensorUncertaintyParams params;

    params.aoa_measurement_variance = fused_data.aoa_uncertainty_deg * fused_data.aoa_uncertainty_deg;
    params.airspeed_measurement_variance = fused_data.airspeed_uncertainty_kts * fused_data.airspeed_uncertainty_kts;
    params.pitch_rate_variance = fused_data.pitch_rate_uncertainty_deg_s * fused_data.pitch_rate_uncertainty_deg_s;

    params.fusion_confidence = fused_data.overall_confidence;
    params.valid_sensor_count = fused_data.valid_aoa_sensor_count;

    if (fused_data.degraded_mode) {
        params.fusion_confidence *= 0.7;
    }

    return params;
}

void BayesianStallConfidenceModel::updateFlightConditionPrior(const FlightConditionPrior& prior) {
    std::lock_guard<std::mutex> lock(mutex_);
    flight_condition_prior_ = prior;
}

void BayesianStallConfidenceModel::updateWithStallEvent(const HistoricalStallEvent& event) {
    std::lock_guard<std::mutex> lock(mutex_);

    stall_history_.push_back(event);
    if (stall_history_.size() > MAX_STALL_HISTORY) {
        stall_history_.erase(stall_history_.begin());
    }

    if (learning_enabled_) {
        updateLearnedPriors();
    }

    if (event.was_predicted) {
        ++metrics_.true_positives;
    } else {
        ++metrics_.false_negatives;
    }
    ++metrics_.total_predictions;
}

void BayesianStallConfidenceModel::updateLearnedPriors() {
    if (stall_history_.empty()) {
        return;
    }

    double sum_aoa = 0.0;
    double sum_speed = 0.0;
    double total_weight = 0.0;

    for (const auto& event : stall_history_) {
        auto age = std::chrono::steady_clock::now() - event.event_time;
        double age_hours = std::chrono::duration<double, std::ratio<3600>>(age).count();
        double decay_weight = std::exp(-age_hours / 720.0);

        sum_aoa += event.aoa_at_stall * decay_weight;
        sum_speed += event.airspeed_at_stall * decay_weight;
        total_weight += decay_weight;
    }

    if (total_weight > 0.0) {
        double observed_aoa = sum_aoa / total_weight;
        double observed_speed = sum_speed / total_weight;

        learned_stall_aoa_mean_ = hyperparams_.learning_rate * observed_aoa +
                                   (1.0 - hyperparams_.learning_rate) * learned_stall_aoa_mean_;
        learned_stall_speed_mean_ = hyperparams_.learning_rate * observed_speed +
                                     (1.0 - hyperparams_.learning_rate) * learned_stall_speed_mean_;

        double var_aoa = 0.0;
        double var_speed = 0.0;
        double total_var_weight = 0.0;

        for (const auto& event : stall_history_) {
            auto age = std::chrono::steady_clock::now() - event.event_time;
            double age_hours = std::chrono::duration<double, std::ratio<3600>>(age).count();
            double decay_weight = std::exp(-age_hours / 720.0);

            var_aoa += decay_weight * (event.aoa_at_stall - learned_stall_aoa_mean_) *
                       (event.aoa_at_stall - learned_stall_aoa_mean_);
            var_speed += decay_weight * (event.airspeed_at_stall - learned_stall_speed_mean_) *
                         (event.airspeed_at_stall - learned_stall_speed_mean_);
            total_var_weight += decay_weight;
        }

        if (total_var_weight > 0.0) {
            double observed_var_aoa = var_aoa / total_var_weight;
            double observed_var_speed = var_speed / total_var_weight;

            learned_stall_aoa_variance_ = hyperparams_.learning_rate * observed_var_aoa +
                                           (1.0 - hyperparams_.learning_rate) * learned_stall_aoa_variance_;
            learned_stall_speed_variance_ = hyperparams_.learning_rate * observed_var_speed +
                                             (1.0 - hyperparams_.learning_rate) * learned_stall_speed_variance_;
        }
    }
}

StochasticStallPrediction BayesianStallConfidenceModel::getStochasticPrediction() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return current_prediction_;
}

StochasticStallPrediction BayesianStallConfidenceModel::getStochasticPrediction(double horizon_sec) const {
    std::lock_guard<std::mutex> lock(mutex_);

    BayesianStallConfidenceModel* mutable_this = const_cast<BayesianStallConfidenceModel*>(this);
    mutable_this->computeStochasticPrediction(horizon_sec);
    return current_prediction_;
}

BayesianStallState BayesianStallConfidenceModel::getBayesianState() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return current_state_;
}

CredibleInterval BayesianStallConfidenceModel::getTimeToStallInterval(double confidence_level) const {
    std::lock_guard<std::mutex> lock(mutex_);
    return current_prediction_.time_to_stall;
}

CredibleInterval BayesianStallConfidenceModel::getStallMarginInterval(double confidence_level) const {
    std::lock_guard<std::mutex> lock(mutex_);
    return current_prediction_.margin_to_stall;
}

double BayesianStallConfidenceModel::getStallProbability(double time_window_sec) const {
    std::lock_guard<std::mutex> lock(mutex_);

    if (time_window_sec == hyperparams_.prediction_horizon_sec) {
        return current_prediction_.stall_probability;
    }

    double ratio = time_window_sec / hyperparams_.prediction_horizon_sec;
    return 1.0 - std::pow(1.0 - current_prediction_.stall_probability, ratio);
}

double BayesianStallConfidenceModel::getWarningActivationProbability() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return current_prediction_.warning_activation_probability;
}

void BayesianStallConfidenceModel::setHyperparameters(const BayesianModelHyperparams& hyperparams) {
    std::lock_guard<std::mutex> lock(mutex_);

    bool resize_needed = (hyperparams.num_particles != hyperparams_.num_particles);
    hyperparams_ = hyperparams;

    if (resize_needed && initialized_) {
        initializeParticles();
    }
}

BayesianModelHyperparams BayesianStallConfidenceModel::getHyperparameters() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return hyperparams_;
}

BayesianModelMetrics BayesianStallConfidenceModel::getMetrics() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return metrics_;
}

StatusCode BayesianStallConfidenceModel::registerPredictionCallback(StochasticPredictionCallback callback) {
    std::lock_guard<std::mutex> lock(mutex_);
    prediction_callbacks_.push_back(callback);
    return StatusCode::SUCCESS;
}

void BayesianStallConfidenceModel::setLearningEnabled(bool enabled) {
    std::lock_guard<std::mutex> lock(mutex_);
    learning_enabled_ = enabled;
}

bool BayesianStallConfidenceModel::isLearningEnabled() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return learning_enabled_;
}

void BayesianStallConfidenceModel::resetParticleFilter() {
    std::lock_guard<std::mutex> lock(mutex_);
    initializeParticles();
    state_estimate_valid_ = false;
    computeStateEstimates();
}

double BayesianStallConfidenceModel::getEffectiveSampleSize() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return computeEffectiveSampleSize();
}

std::vector<double> BayesianStallConfidenceModel::getParticleWeights() const {
    std::lock_guard<std::mutex> lock(mutex_);
    std::vector<double> weights;
    weights.reserve(particles_.size());
    for (const auto& particle : particles_) {
        weights.push_back(particle.weight);
    }
    return weights;
}

void BayesianStallConfidenceModel::notifyCallbacks() {
    for (const auto& callback : prediction_callbacks_) {
        callback(current_prediction_);
    }
}

std::string BayesianStallConfidenceModel::generateCertificationReport() const {
    std::lock_guard<std::mutex> lock(mutex_);

    std::ostringstream report;
    report << std::fixed << std::setprecision(4);

    report << "=================================================================\n";
    report << "BAYESIAN STALL CONFIDENCE MODEL CERTIFICATION REPORT\n";
    report << "=================================================================\n\n";

    report << "MODEL CONFIGURATION\n";
    report << "-------------------\n";
    report << "Number of particles: " << hyperparams_.num_particles << "\n";
    report << "Monte Carlo samples: " << hyperparams_.monte_carlo_samples << "\n";
    report << "Prediction horizon: " << hyperparams_.prediction_horizon_sec << " sec\n";
    report << "ESS threshold: " << hyperparams_.effective_sample_size_threshold << "\n";
    report << "Learning rate: " << hyperparams_.learning_rate << "\n";
    report << "Prior weight: " << hyperparams_.prior_weight << "\n\n";

    report << "PROCESS NOISE PARAMETERS\n";
    report << "------------------------\n";
    report << "AoA process noise: " << hyperparams_.process_noise_aoa << " deg^2\n";
    report << "Airspeed process noise: " << hyperparams_.process_noise_airspeed << " kts^2\n";
    report << "Rate process noise: " << hyperparams_.process_noise_rate << "\n";
    report << "Stall param noise: " << hyperparams_.process_noise_stall_params << "\n\n";

    report << "LEARNED PRIORS\n";
    report << "--------------\n";
    report << "Stall AoA mean: " << learned_stall_aoa_mean_ << " deg\n";
    report << "Stall AoA variance: " << learned_stall_aoa_variance_ << " deg^2\n";
    report << "Stall speed mean: " << learned_stall_speed_mean_ << " kts\n";
    report << "Stall speed variance: " << learned_stall_speed_variance_ << " kts^2\n";
    report << "Historical events: " << stall_history_.size() << "\n\n";

    report << "PERFORMANCE METRICS\n";
    report << "-------------------\n";
    report << "Total predictions: " << metrics_.total_predictions << "\n";
    report << "True positives: " << metrics_.true_positives << "\n";
    report << "False positives: " << metrics_.false_positives << "\n";
    report << "True negatives: " << metrics_.true_negatives << "\n";
    report << "False negatives: " << metrics_.false_negatives << "\n";
    report << "Accuracy: " << metrics_.getAccuracy() << "\n";
    report << "Precision: " << metrics_.getPrecision() << "\n";
    report << "Recall: " << metrics_.getRecall() << "\n";
    report << "F1 Score: " << metrics_.getF1Score() << "\n";
    report << "Mean ESS: " << metrics_.effective_sample_size_mean << "\n";
    report << "Resampling frequency: " << metrics_.resampling_frequency << "\n\n";

    report << "CURRENT STATE ESTIMATES\n";
    report << "-----------------------\n";
    report << "AoA mean: " << current_state_.aoa_mean << " +/- "
           << std::sqrt(current_state_.aoa_variance) << " deg\n";
    report << "AoA rate mean: " << current_state_.aoa_rate_mean << " +/- "
           << std::sqrt(current_state_.aoa_rate_variance) << " deg/s\n";
    report << "Airspeed mean: " << current_state_.airspeed_mean << " +/- "
           << std::sqrt(current_state_.airspeed_variance) << " kts\n";
    report << "Stall AoA mean: " << current_state_.stall_aoa_mean << " +/- "
           << std::sqrt(current_state_.stall_aoa_variance) << " deg\n";
    report << "Margin mean: " << current_state_.margin_mean << " +/- "
           << std::sqrt(current_state_.margin_variance) << " deg\n";
    report << "Stall probability: " << current_state_.stall_probability << "\n";
    report << "Approaching stall probability: " << current_state_.approaching_stall_probability << "\n\n";

    report << "CURRENT PREDICTION\n";
    report << "------------------\n";
    report << "Stall predicted: " << (current_prediction_.stall_predicted ? "YES" : "NO") << "\n";
    report << "Stall probability: " << current_prediction_.stall_probability
           << " +/- " << std::sqrt(current_prediction_.stall_probability_variance) << "\n";
    report << "Time to stall: " << current_prediction_.time_to_stall.mean << " sec\n";
    report << "  95% CI: [" << current_prediction_.time_to_stall.lower_95 << ", "
           << current_prediction_.time_to_stall.upper_95 << "]\n";
    report << "Margin to stall: " << current_prediction_.margin_to_stall.mean << " deg\n";
    report << "  95% CI: [" << current_prediction_.margin_to_stall.lower_95 << ", "
           << current_prediction_.margin_to_stall.upper_95 << "]\n";
    report << "Warning activation probability: " << current_prediction_.warning_activation_probability << "\n";
    report << "Protection activation probability: " << current_prediction_.protection_activation_probability << "\n";
    report << "Prediction reliability: " << current_prediction_.prediction_reliability << "\n";
    report << "Model confidence: " << current_prediction_.model_confidence << "\n";
    report << "Data quality factor: " << current_prediction_.data_quality_factor << "\n";
    report << "Computation time: " << current_prediction_.computation_time_ms << " ms\n\n";

    if (!current_prediction_.uncertainty_sources.empty()) {
        report << "UNCERTAINTY SOURCES\n";
        report << "-------------------\n";
        for (const auto& source : current_prediction_.uncertainty_sources) {
            report << "  * " << source << "\n";
        }
        report << "\n";
    }

    report << "FLIGHT CONDITION PRIOR\n";
    report << "----------------------\n";
    report << "Turbulence intensity: " << flight_condition_prior_.turbulence_intensity << "\n";
    report << "Turbulence variance factor: " << flight_condition_prior_.turbulence_variance_factor << "\n";
    report << "Configuration uncertainty: " << flight_condition_prior_.configuration_uncertainty << "\n";
    report << "Icing factor: " << flight_condition_prior_.icing_factor << "\n";
    report << "Maneuver intensity: " << flight_condition_prior_.maneuver_intensity << "\n\n";

    report << "REQUIREMENT COMPLIANCE\n";
    report << "----------------------\n";
    report << "[FR-SP-01] AoA monitoring: IMPLEMENTED (particle filter tracking)\n";
    report << "[FR-SP-02] Airspeed monitoring: IMPLEMENTED (particle filter tracking)\n";
    report << "[FR-SP-03] Pitch rate monitoring: IMPLEMENTED (state propagation)\n";
    report << "[SR-SP-05] Redundant AoA sensing: INTEGRATED (via sensor fusion interface)\n";
    report << "[PR-SP-06] Threshold accuracy +/- 1 deg: SUPPORTED (uncertainty quantification)\n\n";

    report << "=================================================================\n";
    report << "END OF CERTIFICATION REPORT\n";
    report << "=================================================================\n";

    return report.str();
}

SPSContractValidationResult BayesianStallConfidenceModel::validateModel() const {
    std::lock_guard<std::mutex> lock(mutex_);

    SPSContractValidationResult result;
    result.validation_time = std::chrono::steady_clock::now();
    result.contract_satisfied = true;
    result.compliance_score = 1.0;

    if (!initialized_) {
        result.contract_satisfied = false;
        result.violations.push_back("Model not initialized");
        result.compliance_score = 0.0;
        return result;
    }

    double ess = computeEffectiveSampleSize();
    double ess_ratio = ess / hyperparams_.num_particles;
    if (ess_ratio < 0.1) {
        result.violations.push_back("Effective sample size critically low: " + std::to_string(ess));
        result.contract_satisfied = false;
        result.compliance_score -= 0.3;
    } else if (ess_ratio < 0.3) {
        result.warnings.push_back("Effective sample size low: " + std::to_string(ess));
        result.compliance_score -= 0.1;
    }

    if (current_prediction_.prediction_reliability < 0.5) {
        result.warnings.push_back("Prediction reliability below 0.5: " +
                                   std::to_string(current_prediction_.prediction_reliability));
        result.compliance_score -= 0.1;
    }

    if (current_prediction_.data_quality_factor < 0.7) {
        result.warnings.push_back("Data quality factor below 0.7: " +
                                   std::to_string(current_prediction_.data_quality_factor));
        result.compliance_score -= 0.1;
    }

    double margin_ci_width = current_prediction_.margin_to_stall.upper_95 -
                             current_prediction_.margin_to_stall.lower_95;
    if (margin_ci_width > 10.0) {
        result.warnings.push_back("Large stall margin uncertainty: " + std::to_string(margin_ci_width) + " deg");
        result.compliance_score -= 0.1;
    }

    if (current_sensor_uncertainty_.valid_sensor_count < 2) {
        result.violations.push_back("Insufficient sensor redundancy: " +
                                     std::to_string(current_sensor_uncertainty_.valid_sensor_count) + " sensors");
        result.contract_satisfied = false;
        result.compliance_score -= 0.2;
    }

    result.compliance_score = std::max(0.0, result.compliance_score);

    return result;
}

std::unique_ptr<BayesianStallConfidenceModel> createBayesianStallConfidenceModel(
    const AircraftConfiguration& config) {
    return std::make_unique<BayesianStallConfidenceModel>(config);
}

std::unique_ptr<BayesianStallConfidenceModel> createBayesianStallConfidenceModel(
    const AircraftConfiguration& config,
    const BayesianModelHyperparams& hyperparams) {
    return std::make_unique<BayesianStallConfidenceModel>(config, hyperparams);
}

} // namespace ap
