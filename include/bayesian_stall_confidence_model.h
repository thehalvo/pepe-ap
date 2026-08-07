#ifndef BAYESIAN_STALL_CONFIDENCE_MODEL_H
#define BAYESIAN_STALL_CONFIDENCE_MODEL_H

#include "ap_types.h"
#include "aircraft_configuration.h"
#include "sps_sensor_fusion_interface.h"
#include "sensor_voting_algorithms.h"
#include <chrono>
#include <cstdint>
#include <memory>
#include <mutex>
#include <random>
#include <string>
#include <vector>
#include <array>
#include <functional>
#include <Eigen/Dense>

namespace ap {

/**
 * @brief Bayesian/Stochastic Predictive Stall Detection Confidence Modeling
 *
 * This module provides probabilistic confidence modeling for stall predictions
 * using Bayesian inference and stochastic methods. Unlike deterministic threshold
 * based detection, this system:
 *
 * 1. Maintains probability distributions over stall parameters
 * 2. Propagates sensor uncertainties through to stall predictions
 * 3. Provides credible intervals for time to stall estimates
 * 4. Integrates historical prior data for improved reliability
 * 5. Models flight condition variability (turbulence, configuration changes)
 * 6. Uses particle filtering for nonlinear state propagation
 *
 * @requirement [FR-SP-01] Monitor angle of attack to identify approach to stall
 * @requirement [FR-SP-02] Monitor airspeed trends to identify approach to stall
 * @requirement [SR-SP-05] Redundant AoA sensing for stall detection
 * @requirement [PR-SP-06] Stall warning threshold accuracy of plus or minus 1 degree AoA
 *
 * DAL: A (catastrophic failure condition)
 */

/**
 * @brief Probabilistic state representation for stall parameters
 *
 * Represents the belief state over key stall parameters as probability
 * distributions rather than point estimates.
 */
struct BayesianStallState {
    double aoa_mean;                    // Mean AoA estimate (degrees)
    double aoa_variance;                // AoA variance (degrees^2)
    double aoa_rate_mean;               // Mean AoA rate (deg/sec)
    double aoa_rate_variance;           // AoA rate variance

    double airspeed_mean;               // Mean airspeed (knots)
    double airspeed_variance;           // Airspeed variance (knots^2)
    double airspeed_rate_mean;          // Mean airspeed rate (kts/sec)
    double airspeed_rate_variance;      // Airspeed rate variance

    double stall_aoa_mean;              // Mean stall AoA estimate (degrees)
    double stall_aoa_variance;          // Uncertainty in stall AoA

    double stall_speed_mean;            // Mean stall speed (knots)
    double stall_speed_variance;        // Uncertainty in stall speed

    double margin_mean;                 // Mean margin to stall (degrees or knots)
    double margin_variance;             // Margin uncertainty

    double stall_probability;           // Posterior probability of stall condition
    double approaching_stall_probability; // Probability of approaching stall

    std::chrono::steady_clock::time_point timestamp;

    BayesianStallState()
        : aoa_mean(0.0), aoa_variance(1.0),
          aoa_rate_mean(0.0), aoa_rate_variance(0.1),
          airspeed_mean(200.0), airspeed_variance(9.0),
          airspeed_rate_mean(0.0), airspeed_rate_variance(0.1),
          stall_aoa_mean(16.0), stall_aoa_variance(1.0),
          stall_speed_mean(120.0), stall_speed_variance(25.0),
          margin_mean(10.0), margin_variance(2.0),
          stall_probability(0.0), approaching_stall_probability(0.0),
          timestamp(std::chrono::steady_clock::now()) {}
};

/**
 * @brief Credible interval for stochastic predictions
 *
 * Represents the uncertainty bounds for a predicted value using
 * Bayesian credible intervals rather than frequentist confidence intervals.
 */
struct CredibleInterval {
    double point_estimate;              // Maximum a posteriori (MAP) estimate
    double mean;                        // Posterior mean
    double median;                      // Posterior median
    double lower_68;                    // 68% credible interval lower bound (1 sigma)
    double upper_68;                    // 68% credible interval upper bound
    double lower_95;                    // 95% credible interval lower bound (2 sigma)
    double upper_95;                    // 95% credible interval upper bound
    double lower_99;                    // 99% credible interval lower bound
    double upper_99;                    // 99% credible interval upper bound
    double standard_deviation;          // Posterior standard deviation
    double skewness;                    // Distribution skewness (asymmetry indicator)
    double kurtosis;                    // Distribution kurtosis (tail heaviness)

    CredibleInterval()
        : point_estimate(0.0), mean(0.0), median(0.0),
          lower_68(0.0), upper_68(0.0),
          lower_95(0.0), upper_95(0.0),
          lower_99(0.0), upper_99(0.0),
          standard_deviation(0.0), skewness(0.0), kurtosis(0.0) {}

    double getIntervalWidth(double confidence_level) const {
        if (confidence_level >= 0.99) return upper_99 - lower_99;
        if (confidence_level >= 0.95) return upper_95 - lower_95;
        return upper_68 - lower_68;
    }

    bool containsValue(double value, double confidence_level) const {
        if (confidence_level >= 0.99) return value >= lower_99 && value <= upper_99;
        if (confidence_level >= 0.95) return value >= lower_95 && value <= upper_95;
        return value >= lower_68 && value <= upper_68;
    }
};

/**
 * @brief Stochastic stall prediction result with full uncertainty quantification
 *
 * Contains the complete probabilistic prediction including credible intervals
 * for all key parameters and probability distributions.
 */
struct StochasticStallPrediction {
    bool stall_predicted;               // Whether stall is predicted within window
    double stall_probability;           // Posterior probability of stall
    double stall_probability_variance;  // Uncertainty in probability estimate

    CredibleInterval time_to_stall;     // Distribution over time to stall (seconds)
    CredibleInterval aoa_at_stall;      // Distribution over AoA at stall
    CredibleInterval speed_at_stall;    // Distribution over speed at stall
    CredibleInterval margin_to_stall;   // Distribution over current margin

    double warning_activation_probability;  // Probability warning should activate
    double protection_activation_probability; // Probability protection should activate

    double prediction_reliability;      // Overall prediction reliability score
    double model_confidence;            // Confidence in the underlying model
    double data_quality_factor;         // Quality of input sensor data

    std::vector<std::string> uncertainty_sources; // Sources of uncertainty
    std::vector<std::string> contributing_factors; // Factors contributing to prediction

    std::chrono::steady_clock::time_point prediction_time;
    double computation_time_ms;         // Time to compute prediction

    StochasticStallPrediction()
        : stall_predicted(false),
          stall_probability(0.0), stall_probability_variance(0.0),
          warning_activation_probability(0.0),
          protection_activation_probability(0.0),
          prediction_reliability(0.0), model_confidence(0.0),
          data_quality_factor(1.0),
          prediction_time(std::chrono::steady_clock::now()),
          computation_time_ms(0.0) {}
};

/**
 * @brief Particle for particle filter based state estimation
 *
 * Each particle represents a possible state of the aircraft with
 * associated weight representing likelihood given observations.
 */
struct StallStateParticle {
    double aoa;                         // Angle of attack (degrees)
    double aoa_rate;                    // AoA rate of change (deg/sec)
    double airspeed;                    // Indicated airspeed (knots)
    double airspeed_rate;               // Airspeed rate of change (kts/sec)
    double pitch_rate;                  // Pitch rate (deg/sec)
    double stall_aoa;                   // Configuration dependent stall AoA
    double stall_speed;                 // Configuration dependent stall speed
    double weight;                      // Particle weight (normalized)
    double log_weight;                  // Log weight for numerical stability

    StallStateParticle()
        : aoa(5.0), aoa_rate(0.0), airspeed(200.0), airspeed_rate(0.0),
          pitch_rate(0.0), stall_aoa(16.0), stall_speed(120.0),
          weight(1.0), log_weight(0.0) {}
};

/**
 * @brief Flight condition prior parameters
 *
 * Encapsulates prior knowledge about flight conditions that affect
 * stall prediction uncertainty.
 */
struct FlightConditionPrior {
    double turbulence_intensity;        // 0.0 to 1.0 (calm to severe)
    double turbulence_variance_factor;  // Multiplier for state variance

    double configuration_uncertainty;   // Uncertainty due to flap/gear state
    double weight_uncertainty;          // Uncertainty in aircraft weight
    double cg_uncertainty;              // Uncertainty in CG position

    double icing_factor;                // Ice contamination severity
    double icing_aoa_reduction;         // Expected AoA reduction from icing
    double icing_speed_increase;        // Expected stall speed increase from icing

    double altitude_density_factor;     // Density altitude effect
    double temperature_deviation;       // ISA deviation

    double maneuver_intensity;          // Current maneuver severity
    double load_factor_variance;        // Load factor uncertainty

    FlightConditionPrior()
        : turbulence_intensity(0.0), turbulence_variance_factor(1.0),
          configuration_uncertainty(0.5), weight_uncertainty(0.02),
          cg_uncertainty(0.01), icing_factor(0.0), icing_aoa_reduction(0.0),
          icing_speed_increase(0.0), altitude_density_factor(1.0),
          temperature_deviation(0.0), maneuver_intensity(0.0),
          load_factor_variance(0.01) {}
};

/**
 * @brief Historical stall event for prior learning
 *
 * Records actual stall events for updating Bayesian priors.
 */
struct HistoricalStallEvent {
    double aoa_at_stall;                // Actual AoA when stall occurred
    double airspeed_at_stall;           // Actual airspeed when stall occurred
    double flap_position;               // Flap position at stall
    bool gear_extended;                 // Gear state at stall
    double weight_fraction;             // Weight as fraction of MTOW
    double altitude_ft;                 // Altitude at stall
    double bank_angle;                  // Bank angle at stall
    double load_factor;                 // Load factor at stall
    double ice_contamination;           // Ice contamination level
    bool was_predicted;                 // Whether this stall was predicted
    double prediction_lead_time_sec;    // How far in advance stall was predicted
    double prediction_confidence;       // Confidence of prediction
    std::chrono::steady_clock::time_point event_time;
};

/**
 * @brief Sensor uncertainty propagation parameters
 *
 * Parameters for propagating sensor measurement uncertainties through
 * the stall prediction model.
 */
struct SensorUncertaintyParams {
    double aoa_measurement_variance;    // AoA sensor variance (deg^2)
    double airspeed_measurement_variance; // Airspeed sensor variance (kts^2)
    double pitch_rate_variance;         // Pitch rate gyro variance

    double aoa_cross_correlation;       // Correlation between AoA sensors
    double airspeed_cross_correlation;  // Correlation between airspeed sensors

    double sensor_bias_variance;        // Variance of potential sensor bias
    double sensor_drift_rate;           // Sensor drift rate

    double fusion_confidence;           // Confidence in fused values
    int valid_sensor_count;             // Number of valid sensors

    SensorUncertaintyParams()
        : aoa_measurement_variance(0.25), airspeed_measurement_variance(4.0),
          pitch_rate_variance(0.01), aoa_cross_correlation(0.1),
          airspeed_cross_correlation(0.1), sensor_bias_variance(0.1),
          sensor_drift_rate(0.01), fusion_confidence(1.0),
          valid_sensor_count(3) {}
};

/**
 * @brief Bayesian model hyperparameters
 *
 * Hyperparameters controlling the Bayesian inference process.
 */
struct BayesianModelHyperparams {
    int num_particles;                  // Number of particles for particle filter
    double effective_sample_size_threshold; // ESS threshold for resampling

    double process_noise_aoa;           // Process noise for AoA state
    double process_noise_airspeed;      // Process noise for airspeed state
    double process_noise_rate;          // Process noise for rate states
    double process_noise_stall_params;  // Process noise for stall parameters

    double prior_stall_aoa_mean;        // Prior mean for stall AoA
    double prior_stall_aoa_variance;    // Prior variance for stall AoA
    double prior_stall_speed_mean;      // Prior mean for stall speed
    double prior_stall_speed_variance;  // Prior variance for stall speed

    double learning_rate;               // Rate for updating priors
    double prior_weight;                // Weight given to prior vs likelihood

    double prediction_horizon_sec;      // How far ahead to predict
    int monte_carlo_samples;            // Number of MC samples for prediction
    std::uint32_t random_seed;

    BayesianModelHyperparams()
        : num_particles(500), effective_sample_size_threshold(0.5),
          process_noise_aoa(0.01), process_noise_airspeed(0.1),
          process_noise_rate(0.001), process_noise_stall_params(0.0001),
          prior_stall_aoa_mean(16.0), prior_stall_aoa_variance(4.0),
          prior_stall_speed_mean(120.0), prior_stall_speed_variance(100.0),
          learning_rate(0.1), prior_weight(0.3),
          prediction_horizon_sec(5.0), monte_carlo_samples(1000),
          random_seed(0) {}
};

/**
 * @brief Bayesian confidence model metrics for certification
 *
 * Tracks performance metrics for the Bayesian model to support
 * certification evidence.
 */
struct BayesianModelMetrics {
    size_t total_predictions;           // Total predictions made
    size_t true_positives;              // Correctly predicted stalls
    size_t false_positives;             // Incorrectly predicted stalls
    size_t true_negatives;              // Correctly predicted non stalls
    size_t false_negatives;             // Missed stalls

    double mean_prediction_error_sec;   // Mean time to stall prediction error
    double prediction_error_variance;   // Variance of prediction errors
    double calibration_score;           // How well calibrated probabilities are

    double mean_credible_interval_width; // Average CI width
    double credible_interval_coverage;  // Actual coverage of 95% CIs

    double effective_sample_size_mean;  // Mean ESS of particle filter
    double resampling_frequency;        // How often resampling occurs

    std::chrono::steady_clock::time_point last_update;

    BayesianModelMetrics()
        : total_predictions(0), true_positives(0), false_positives(0),
          true_negatives(0), false_negatives(0),
          mean_prediction_error_sec(0.0), prediction_error_variance(0.0),
          calibration_score(0.0), mean_credible_interval_width(0.0),
          credible_interval_coverage(0.0), effective_sample_size_mean(0.0),
          resampling_frequency(0.0),
          last_update(std::chrono::steady_clock::now()) {}

    double getAccuracy() const {
        if (total_predictions == 0) return 0.0;
        return static_cast<double>(true_positives + true_negatives) / total_predictions;
    }

    double getPrecision() const {
        if (true_positives + false_positives == 0) return 0.0;
        return static_cast<double>(true_positives) / (true_positives + false_positives);
    }

    double getRecall() const {
        if (true_positives + false_negatives == 0) return 0.0;
        return static_cast<double>(true_positives) / (true_positives + false_negatives);
    }

    double getF1Score() const {
        double p = getPrecision();
        double r = getRecall();
        if (p + r == 0.0) return 0.0;
        return 2.0 * p * r / (p + r);
    }
};

/**
 * @brief Callback type for stochastic prediction notifications
 */
using StochasticPredictionCallback = std::function<void(const StochasticStallPrediction&)>;

/**
 * @brief Bayesian Stall Confidence Model
 *
 * Main class implementing Bayesian/stochastic predictive stall detection
 * confidence modeling. Uses particle filtering for nonlinear state estimation
 * and Monte Carlo methods for uncertainty propagation.
 *
 * @requirement [FR-SP-01] Monitor angle of attack to identify approach to stall
 * @requirement [FR-SP-02] Monitor airspeed trends to identify approach to stall
 * @requirement [FR-SP-03] Monitor pitch rates to identify approach to stall
 * @requirement [SR-SP-05] Redundant AoA sensing for stall detection
 * @requirement [PR-SP-06] Stall warning threshold accuracy of plus or minus 1 degree AoA
 *
 * DAL: A (catastrophic failure condition)
 */
class BayesianStallConfidenceModel {
public:
    /**
     * @brief Constructor
     * @param config Aircraft configuration
     * @param hyperparams Optional hyperparameter configuration
     */
    explicit BayesianStallConfidenceModel(
        const AircraftConfiguration& config,
        const BayesianModelHyperparams& hyperparams = BayesianModelHyperparams());

    ~BayesianStallConfidenceModel();

    /**
     * @brief Initialize the Bayesian model
     * @return Status code indicating success or failure
     */
    StatusCode initialize();

    /**
     * @brief Update the model with new sensor data
     * @param state Current aircraft state
     * @param fused_data Fused sensor data with uncertainties
     * @return Status code indicating success or failure
     */
    StatusCode update(const AircraftState& state, const SPSFusedSensorData& fused_data);

    /**
     * @brief Update with explicit sensor uncertainty parameters
     * @param state Current aircraft state
     * @param sensor_params Sensor uncertainty parameters
     * @return Status code indicating success or failure
     */
    StatusCode updateWithUncertainty(const AircraftState& state,
                                      const SensorUncertaintyParams& sensor_params);

    /**
     * @brief Get stochastic stall prediction with full uncertainty quantification
     * @return Stochastic prediction with credible intervals
     */
    StochasticStallPrediction getStochasticPrediction() const;

    /**
     * @brief Get stochastic prediction for specific time horizon
     * @param horizon_sec Prediction horizon in seconds
     * @return Stochastic prediction for specified horizon
     */
    StochasticStallPrediction getStochasticPrediction(double horizon_sec) const;

    /**
     * @brief Get current Bayesian state estimate
     * @return Current Bayesian state with distributions
     */
    BayesianStallState getBayesianState() const;

    /**
     * @brief Get credible interval for time to stall
     * @param confidence_level Confidence level (0.68, 0.95, or 0.99)
     * @return Credible interval for time to stall
     */
    CredibleInterval getTimeToStallInterval(double confidence_level = 0.95) const;

    /**
     * @brief Get credible interval for stall margin
     * @param confidence_level Confidence level
     * @return Credible interval for margin to stall
     */
    CredibleInterval getStallMarginInterval(double confidence_level = 0.95) const;

    /**
     * @brief Get posterior probability of stall within time window
     * @param time_window_sec Time window in seconds
     * @return Probability of stall occurring within window
     */
    double getStallProbability(double time_window_sec) const;

    /**
     * @brief Get posterior probability of stall warning activation
     * @return Probability that warning should currently be active
     */
    double getWarningActivationProbability() const;

    /**
     * @brief Update flight condition prior
     * @param prior New flight condition prior
     */
    void updateFlightConditionPrior(const FlightConditionPrior& prior);

    /**
     * @brief Update with actual stall event for learning
     * @param event Historical stall event data
     */
    void updateWithStallEvent(const HistoricalStallEvent& event);

    /**
     * @brief Set hyperparameters
     * @param hyperparams New hyperparameters
     */
    void setHyperparameters(const BayesianModelHyperparams& hyperparams);

    /**
     * @brief Get current hyperparameters
     * @return Current hyperparameters
     */
    BayesianModelHyperparams getHyperparameters() const;

    /**
     * @brief Get model performance metrics
     * @return Current model metrics
     */
    BayesianModelMetrics getMetrics() const;

    /**
     * @brief Register callback for stochastic predictions
     * @param callback Function to call with predictions
     * @return Status code indicating success or failure
     */
    StatusCode registerPredictionCallback(StochasticPredictionCallback callback);

    /**
     * @brief Enable or disable adaptive learning
     * @param enabled Whether to enable learning
     */
    void setLearningEnabled(bool enabled);

    /**
     * @brief Check if learning is enabled
     * @return true if learning is enabled
     */
    bool isLearningEnabled() const;

    /**
     * @brief Reset the particle filter
     */
    void resetParticleFilter();

    /**
     * @brief Get effective sample size of particle filter
     * @return Current ESS
     */
    double getEffectiveSampleSize() const;

    /**
     * @brief Get particle weights for diagnostics
     * @return Vector of particle weights
     */
    std::vector<double> getParticleWeights() const;

    /**
     * @brief Generate certification compliance report
     * @return Formatted certification report
     */
    std::string generateCertificationReport() const;

    /**
     * @brief Validate model against requirements
     * @return Validation result with any violations
     */
    SPSContractValidationResult validateModel() const;

private:
    // Particle filter state
    std::vector<StallStateParticle> particles_;
    std::vector<StallStateParticle> resampled_particles_;

    // Current state estimates
    BayesianStallState current_state_;
    StochasticStallPrediction current_prediction_;

    // Flight condition prior
    FlightConditionPrior flight_condition_prior_;

    // Historical stall events for learning
    std::vector<HistoricalStallEvent> stall_history_;
    static constexpr size_t MAX_STALL_HISTORY = 100;

    // Learned priors (updated from historical data)
    double learned_stall_aoa_mean_;
    double learned_stall_aoa_variance_;
    double learned_stall_speed_mean_;
    double learned_stall_speed_variance_;

    // Configuration
    AircraftConfiguration aircraft_config_;
    BayesianModelHyperparams hyperparams_;

    // Sensor uncertainty tracking
    SensorUncertaintyParams current_sensor_uncertainty_;

    // Model state
    bool initialized_;
    bool learning_enabled_;
    bool state_estimate_valid_;
    std::chrono::steady_clock::time_point last_update_time_;
    double dt_;  // Time step

    // Metrics
    BayesianModelMetrics metrics_;

    // Callbacks
    std::vector<StochasticPredictionCallback> prediction_callbacks_;

    // Random number generation
    mutable std::mt19937 rng_;
    mutable std::normal_distribution<double> normal_dist_;
    mutable std::uniform_real_distribution<double> uniform_dist_;

    // Thread safety
    mutable std::mutex mutex_;

    // Private methods

    /**
     * @brief Initialize particles from prior distributions
     */
    void initializeParticles();

    /**
     * @brief Propagate particles through dynamics model
     * @param state Current aircraft state
     * @param dt Time step
     */
    void propagateParticles(const AircraftState& state, double dt);

    /**
     * @brief Update particle weights based on observations
     * @param state Current aircraft state
     * @param sensor_params Sensor uncertainty parameters
     */
    void updateParticleWeights(const AircraftState& state,
                                const SensorUncertaintyParams& sensor_params);

    /**
     * @brief Compute likelihood of observation given particle state
     * @param particle Current particle state
     * @param state Observed aircraft state
     * @param sensor_params Sensor uncertainty parameters
     * @return Log likelihood
     */
    double computeLogLikelihood(const StallStateParticle& particle,
                                 const AircraftState& state,
                                 const SensorUncertaintyParams& sensor_params) const;

    /**
     * @brief Normalize particle weights
     */
    void normalizeWeights();

    /**
     * @brief Compute effective sample size
     * @return Current ESS
     */
    double computeEffectiveSampleSize() const;

    /**
     * @brief Resample particles using systematic resampling
     */
    void resampleParticles();

    /**
     * @brief Add process noise to particles
     */
    void addProcessNoise();

    /**
     * @brief Compute state estimates from particle distribution
     */
    void computeStateEstimates();

    /**
     * @brief Compute stochastic prediction using Monte Carlo
     * @param horizon_sec Prediction horizon
     */
    void computeStochasticPrediction(double horizon_sec);

    /**
     * @brief Compute credible interval from samples
     * @param samples Vector of samples
     * @return Credible interval
     */
    CredibleInterval computeCredibleInterval(const std::vector<double>& samples) const;

    /**
     * @brief Compute configuration dependent stall parameters
     * @param state Current aircraft state
     * @return Pair of stall AoA and stall speed
     */
    std::pair<double, double> computeStallParameters(const AircraftState& state) const;

    /**
     * @brief Apply flight condition adjustments to variance
     * @param base_variance Base variance
     * @return Adjusted variance
     */
    double applyFlightConditionVariance(double base_variance) const;

    /**
     * @brief Update learned priors from historical data
     */
    void updateLearnedPriors();

    /**
     * @brief Extract sensor uncertainty from fused data
     * @param fused_data Fused sensor data
     * @return Sensor uncertainty parameters
     */
    SensorUncertaintyParams extractSensorUncertainty(const SPSFusedSensorData& fused_data) const;

    /**
     * @brief Notify registered callbacks
     */
    void notifyCallbacks();

    /**
     * @brief Update performance metrics
     * @param prediction Current prediction
     * @param actual_stall Whether stall actually occurred
     */
    void updateMetrics(const StochasticStallPrediction& prediction, bool actual_stall);
};

/**
 * @brief Factory function to create Bayesian stall confidence model
 * @param config Aircraft configuration
 * @return Unique pointer to model instance
 */
std::unique_ptr<BayesianStallConfidenceModel> createBayesianStallConfidenceModel(
    const AircraftConfiguration& config);

/**
 * @brief Factory function with custom hyperparameters
 * @param config Aircraft configuration
 * @param hyperparams Model hyperparameters
 * @return Unique pointer to model instance
 */
std::unique_ptr<BayesianStallConfidenceModel> createBayesianStallConfidenceModel(
    const AircraftConfiguration& config,
    const BayesianModelHyperparams& hyperparams);

} // namespace ap

#endif // BAYESIAN_STALL_CONFIDENCE_MODEL_H
