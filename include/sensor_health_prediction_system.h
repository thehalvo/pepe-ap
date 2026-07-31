#pragma once

#include <vector>
#include <memory>
#include <unordered_map>
#include <chrono>
#include <optional>
#include <deque>
#include <functional>
#include <random>
#include <Eigen/Dense>

#include "ap_types.h"
#include "sensor_validation_manager.h"
#include "cross_sensor_reasonableness_validator.h"

namespace ap {
class Sensor;
}

namespace autopilot {

using Sensor = ap::Sensor;

/**
 * @brief Predictive sensor health monitoring and failure prediction system
 *
 * Implements advanced health monitoring with:
 * - Degradation pattern analysis
 * - Remaining useful life (RUL) prediction
 * - Failure mode detection
 * - Predictive maintenance scheduling
 * - Health trend analysis
 *
 * Meets DO-178C Section 3.3 requirements for sensor reliability
 * DAL B certified component
 */
class SensorHealthPredictionSystem {
public:
    /**
     * @brief Comprehensive sensor health report
     */
    struct HealthReport {
        // Current health status
        double currentHealthScore{1.0};           // 0.0 = failed, 1.0 = perfect
        std::string healthStatus;                  // HEALTHY, DEGRADING, CRITICAL, FAILED
        std::chrono::steady_clock::time_point lastAssessment;

        // Predictive metrics
        double remainingUsefulLife{1e6};          // Hours until failure
        double confidenceInterval{0.0};            // RUL confidence (±hours)
        double failureProbability{0.0};            // Probability of failure in next 24h
        std::chrono::system_clock::time_point predictedFailureTime;

        // Degradation analysis
        std::vector<std::string> degradationModes; // Detected failure modes
        double degradationRate{0.0};               // Health loss per hour
        std::string dominantFailureMode;           // Most likely failure mode
        std::unordered_map<std::string, double> failureModeProbabilities;

        // Trend analysis
        double healthTrend{0.0};                   // Positive = improving, negative = degrading
        double healthVolatility{0.0};              // Health score variance
        std::vector<double> healthForecast;        // Future health predictions

        // Maintenance recommendations
        bool maintenanceRequired{false};
        std::string maintenanceUrgency;            // ROUTINE, SOON, URGENT, CRITICAL
        std::vector<std::string> maintenanceActions;
        std::chrono::system_clock::time_point recommendedMaintenanceDate;
    };

    /**
     * @brief Sensor failure modes
     */
    enum class FailureMode {
        DRIFT,                    // Gradual accuracy degradation
        BIAS,                     // Constant offset error
        PRECISION_LOSS,           // Increased noise/variance
        INTERMITTENT,            // Random dropouts
        STUCK,                   // Frozen values
        SPIKE,                   // Random spikes
        CALIBRATION_LOSS,        // Calibration drift
        RESPONSE_LAG,            // Increased response time
        NONLINEARITY,            // Nonlinear response
        SATURATION,              // Output saturation
        CROSS_TALK,              // Interference from other sensors
        ENVIRONMENTAL            // Environmental degradation
    };

    /**
     * @brief Health indicators for monitoring
     */
    struct HealthIndicators {
        // Accuracy indicators
        double meanAbsoluteError{0.0};
        double rootMeanSquareError{0.0};
        double biasError{0.0};
        double noiseLevel{0.0};

        // Reliability indicators
        double availabilityRate{1.0};
        double failureRate{0.0};
        double meanTimeBetweenFailures{1e6};
        size_t validationFailures{0};

        // Performance indicators
        double responseTime{0.0};
        double signalToNoiseRatio{100.0};
        double dynamicRange{1.0};
        double linearity{1.0};

        // Statistical indicators
        double dataCompleteness{1.0};
        double outlierRate{0.0};
        double correlationStability{1.0};
        double spectralPurity{1.0};

        // Trending indicators
        std::deque<double> errorHistory;
        std::deque<double> noiseHistory;
        std::deque<double> availabilityHistory;
    };

    /**
     * @brief Configuration for health prediction
     */
    struct Config {
        // Health scoring parameters
        double healthyThreshold{0.9};             // Above this = healthy
        double degradingThreshold{0.7};           // Below this = degrading
        double criticalThreshold{0.5};            // Below this = critical
        double failedThreshold{0.3};              // Below this = failed

        // RUL prediction parameters
        size_t rulPredictionWindow{1000};         // Samples for RUL prediction
        double rulConfidenceLevel{0.95};          // Confidence interval
        size_t minDataForPrediction{100};         // Minimum data points
        std::vector<std::string> rulFeatures{     // Features for RUL model
            "error_trend", "noise_trend", "availability", "validation_rate"
        };

        // Degradation detection parameters
        double degradationSensitivity{0.01};      // Min detectable degradation
        size_t degradationWindow{500};            // Window for trend analysis
        double anomalyWeight{0.2};                // Weight of anomalies in health

        // Failure prediction parameters
        std::vector<double> failureHorizons{      // Prediction horizons (hours)
            1.0, 6.0, 24.0, 72.0, 168.0          // 1h, 6h, 24h, 3d, 7d
        };
        double failureProbabilityThreshold{0.3};  // Alert threshold

        // Maintenance scheduling
        double maintenanceLeadTime{168.0};        // Hours advance notice
        double safetyMargin{0.2};                 // RUL safety factor
        std::unordered_map<std::string, double> maintenanceCosts;

        // Model update parameters
        size_t modelUpdateFrequency{100};         // Update every N samples
        bool adaptiveLearning{true};              // Adapt to new patterns
        double learningRate{0.01};                // Model adaptation rate

        // Performance parameters
        std::chrono::milliseconds maxPredictionTime{100}; // Max computation time
        size_t historyRetention{10000};          // Max history size
        bool enableDetailedLogging{true};         // Detailed health logs
    };

    /**
     * @brief Prognostic model types
     */
    enum class PrognosticModel {
        EXPONENTIAL_DEGRADATION,    // Exponential decay model
        LINEAR_DEGRADATION,         // Linear degradation model
        WEIBULL_DISTRIBUTION,       // Weibull failure model
        PARTICLE_FILTER,            // Particle filter RUL
        GAUSSIAN_PROCESS,           // GP regression
        LSTM_NEURAL_NETWORK,        // LSTM for time series
        RANDOM_FOREST,              // Ensemble tree model
        HIDDEN_MARKOV_MODEL,        // HMM for state transitions
        KALMAN_FILTER,              // State space model
        COX_REGRESSION              // Survival analysis
    };

    SensorHealthPredictionSystem();
    explicit SensorHealthPredictionSystem(const Config& config);
    ~SensorHealthPredictionSystem() = default;

    /**
     * @brief Perform comprehensive health assessment
     * @param sensor Sensor to assess
     * @param validationHistory Recent validation results
     * @return Detailed health report with predictions
     */
    HealthReport assessSensorHealth(
        const std::shared_ptr<Sensor>& sensor,
        const std::vector<CrossSensorReasonablenessValidator::ValidationResult>& validationHistory);

    /**
     * @brief Predict remaining useful life
     * @param sensor Sensor to analyze
     * @param model Prognostic model to use
     * @return RUL estimate with confidence interval
     */
    std::pair<double, double> predictRemainingUsefulLife(
        const std::shared_ptr<Sensor>& sensor,
        PrognosticModel model = PrognosticModel::PARTICLE_FILTER);

    /**
     * @brief Detect sensor failure modes
     * @param sensor Sensor to analyze
     * @param indicators Current health indicators
     * @return Detected failure modes with probabilities
     */
    std::unordered_map<FailureMode, double> detectFailureModes(
        const std::shared_ptr<Sensor>& sensor,
        const HealthIndicators& indicators);

    /**
     * @brief Forecast future health scores
     * @param sensor Sensor to forecast
     * @param horizonHours Forecast horizon in hours
     * @param intervals Number of forecast intervals
     * @return Vector of predicted health scores
     */
    std::vector<double> forecastHealth(
        const std::shared_ptr<Sensor>& sensor,
        double horizonHours,
        size_t intervals);

    /**
     * @brief Calculate failure probability
     * @param sensor Sensor to analyze
     * @param timeHorizon Time horizon in hours
     * @return Probability of failure within horizon
     */
    double calculateFailureProbability(
        const std::shared_ptr<Sensor>& sensor,
        double timeHorizon);

    /**
     * @brief Generate maintenance recommendations
     * @param sensor Sensor to analyze
     * @param healthReport Current health report
     * @return Maintenance recommendations
     */
    std::vector<std::string> generateMaintenanceRecommendations(
        const std::shared_ptr<Sensor>& sensor,
        const HealthReport& healthReport);

    /**
     * @brief Update health indicators with new data
     * @param sensor Sensor to update
     * @param sensorData Current sensor data
     * @param validationResult Latest validation result
     */
    void updateHealthIndicators(
        const std::shared_ptr<Sensor>& sensor,
        const ap::SensorData& sensorData,
        const CrossSensorReasonablenessValidator::ValidationResult& validationResult);

    /**
     * @brief Train prognostic models with historical data
     * @param sensor Sensor to train models for
     * @param historicalData Historical sensor data
     * @param failureEvents Known failure events
     */
    void trainPrognosticModels(
        const std::shared_ptr<Sensor>& sensor,
        const std::vector<ap::SensorData>& historicalData,
        const std::vector<std::chrono::system_clock::time_point>& failureEvents);

    /**
     * @brief Get health indicators for sensor
     * @param sensorName Sensor name
     * @return Current health indicators
     */
    std::optional<HealthIndicators> getHealthIndicators(
        const std::string& sensorName) const;

    /**
     * @brief Generate health prediction report
     * @return Comprehensive health report for all sensors
     */
    std::string generateHealthReport() const;

    /**
     * @brief Clear health history for sensor
     * @param sensorName Sensor to clear
     */
    void clearHistory(const std::string& sensorName);

    /**
     * @brief Get configuration
     */
    const Config& getConfig() const { return config_; }

    /**
     * @brief Update configuration
     */
    void updateConfig(const Config& newConfig) { config_ = newConfig; }

private:
    Config config_;

    // Health indicators for each sensor
    std::unordered_map<std::string, HealthIndicators> healthIndicators_;

    // Health history for trend analysis
    struct HealthHistory {
        std::deque<double> healthScores;
        std::deque<std::chrono::steady_clock::time_point> timestamps;
        std::deque<HealthReport> reports;
        size_t maxSize{1000};

        void addHealthScore(double score, std::chrono::steady_clock::time_point time);
        std::vector<double> getRecentScores(size_t count) const;
        double calculateTrend() const;
    };

    std::unordered_map<std::string, HealthHistory> healthHistories_;

    // Prognostic models for each sensor
    struct PrognosticModelState {
        PrognosticModel type;
        bool trained{false};
        std::chrono::steady_clock::time_point lastUpdate;
        std::shared_ptr<void> modelData;
        std::unordered_map<std::string, double> modelParameters;
        double modelAccuracy{0.0};
    };

    std::unordered_map<std::string, std::unordered_map<PrognosticModel, PrognosticModelState>>
        prognosticModels_;

    // Failure mode detection patterns
    struct FailureModePattern {
        std::function<double(const HealthIndicators&, const HealthHistory&)> detector;
        std::string description;
        std::vector<std::string> symptoms;
    };

    std::unordered_map<FailureMode, FailureModePattern> failureModePatterns_;

    // Internal methods

    // Health scoring
    double calculateHealthScore(
        const HealthIndicators& indicators,
        const std::vector<CrossSensorReasonablenessValidator::ValidationResult>& validationHistory);

    double normalizeIndicator(
        double value,
        double goodValue,
        double badValue) const;

    // Degradation analysis
    double analyzeDegradationRate(
        const HealthHistory& history) const;

    std::vector<std::string> identifyDegradationModes(
        const HealthIndicators& indicators,
        const HealthHistory& history) const;

    // RUL prediction models
    std::pair<double, double> predictRULExponential(
        const HealthHistory& history) const;

    std::pair<double, double> predictRULParticleFilter(
        const HealthHistory& history,
        const HealthIndicators& indicators) const;

    std::pair<double, double> predictRULGaussianProcess(
        const HealthHistory& history) const;

    std::pair<double, double> predictRULLinear(
        const HealthHistory& history) const;

    std::pair<double, double> predictRULWeibull(
        const HealthHistory& history,
        const HealthIndicators& indicators) const;

    // Failure mode detectors
    double detectDriftFailure(
        const HealthIndicators& indicators,
        const HealthHistory& history) const;

    double detectBiasFailure(
        const HealthIndicators& indicators) const;

    double detectPrecisionLossFailure(
        const HealthIndicators& indicators,
        const HealthHistory& history) const;

    double detectIntermittentFailure(
        const HealthIndicators& indicators) const;

    // Statistical analysis
    std::pair<double, double> computeConfidenceInterval(
        const std::vector<double>& predictions,
        double confidenceLevel) const;

    double computeWeibullProbability(
        double currentTime,
        double scaleParameter,
        double shapeParameter) const;

    // Model training
    void trainExponentialModel(
        PrognosticModelState& model,
        const HealthHistory& history);

    void trainParticleFilterModel(
        PrognosticModelState& model,
        const HealthHistory& history,
        const std::vector<std::chrono::system_clock::time_point>& failureEvents);

    // Utility methods
    void initializeFailureModePatterns();

    std::string determineHealthStatus(double healthScore) const;

    std::string determineMaintenanceUrgency(
        double rul,
        double failureProbability) const;

    // Particle filter implementation
    struct ParticleFilter {
        struct Particle {
            double state;           // Current degradation state
            double degradationRate; // Degradation rate
            double weight;          // Particle weight
        };

        std::vector<Particle> particles;
        size_t numParticles{1000};
        std::mt19937 rng;

        void initialize(double initialHealth);
        void predict(double deltaTime);
        void update(double observation, double observationNoise);
        void resample();
        std::pair<double, double> estimateRUL(double failureThreshold) const;
    };
};

} // namespace autopilot