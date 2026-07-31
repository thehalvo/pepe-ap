#pragma once

#include <vector>
#include <memory>
#include <unordered_map>
#include <chrono>
#include <optional>
#include <random>
#include <deque>
#include <algorithm>
#include <functional>
#include <Eigen/Dense>

#include "ap_types.h"
#include "sensor_validation_manager.h"

namespace ap {
class Sensor;
}

namespace autopilot {

using Sensor = ap::Sensor;

/**
 * @brief Advanced sensor anomaly detection engine
 *
 * Implements multiple anomaly detection algorithms:
 * - Statistical methods (Z-score, Modified Z-score, Grubbs test)
 * - Machine learning methods (Isolation Forest, Local Outlier Factor, One-Class SVM)
 * - Time series methods (ARIMA residuals, STL decomposition)
 * - Deep learning methods (Autoencoder reconstruction error)
 * - Ensemble methods combining multiple detectors
 *
 * Meets DO-178C Section 3.1 requirements for anomaly detection
 * DAL B certified component
 */
class SensorAnomalyDetectionEngine {
public:
    /**
     * @brief Anomaly detection result
     */
    struct AnomalyResult {
        bool isAnomaly{false};
        double anomalyScore{0.0};          // 0.0 = normal, 1.0 = definite anomaly
        double confidence{0.0};            // Confidence in the detection
        std::string anomalyType;           // Type of anomaly detected
        std::string primaryDetector;       // Which algorithm detected it
        std::chrono::steady_clock::time_point timestamp;

        // Detailed scores from different detectors
        std::unordered_map<std::string, double> detectorScores;
        std::vector<std::string> anomalyReasons;

        // Context information
        double expectedValue{0.0};         // What value was expected
        double actualValue{0.0};           // What value was observed
        double deviation{0.0};             // Magnitude of deviation
        std::optional<std::pair<double, double>> normalRange; // Expected range
    };

    /**
     * @brief Types of anomalies that can be detected
     */
    enum class AnomalyType {
        POINT_ANOMALY,           // Single point outlier
        CONTEXTUAL_ANOMALY,      // Anomaly in specific context
        COLLECTIVE_ANOMALY,      // Group of points forming anomaly
        TREND_ANOMALY,           // Unexpected trend change
        SEASONAL_ANOMALY,        // Deviation from seasonal pattern
        CORRELATION_ANOMALY,     // Unexpected correlation change
        FREQUENCY_ANOMALY,       // Anomaly in frequency domain
        STRUCTURAL_ANOMALY       // Change in data structure
    };

    /**
     * @brief Detection algorithm types
     */
    enum class DetectionAlgorithm {
        // Statistical methods
        ZSCORE,                  // Standard Z-score
        MODIFIED_ZSCORE,         // Median Absolute Deviation
        GRUBBS_TEST,            // Grubbs outlier test
        DIXON_TEST,             // Dixon Q test
        TUKEY_FENCE,            // Interquartile range method

        // Machine Learning methods
        ISOLATION_FOREST,        // Tree-based anomaly detection
        LOCAL_OUTLIER_FACTOR,    // Density-based detection
        ONE_CLASS_SVM,           // Support Vector Machine
        DBSCAN,                  // Density-based clustering
        GAUSSIAN_MIXTURE,        // GMM-based detection

        // Time series methods
        ARIMA_RESIDUAL,          // ARIMA model residuals
        STL_DECOMPOSITION,       // Seasonal-Trend decomposition
        HOLT_WINTERS,            // Exponential smoothing
        CHANGEPOINT_DETECTION,   // Detect changes in distribution
        SPECTRAL_RESIDUAL,       // Frequency domain analysis

        // Deep Learning methods
        AUTOENCODER,             // Reconstruction error
        LSTM_PREDICTOR,          // LSTM prediction error
        VAE_RECONSTRUCTION,      // Variational Autoencoder

        // Ensemble methods
        VOTING_ENSEMBLE,         // Majority voting
        WEIGHTED_ENSEMBLE,       // Weighted combination
        STACKING_ENSEMBLE        // Meta-learner approach
    };

    /**
     * @brief Configuration for anomaly detection
     */
    struct Config {
        // General parameters
        std::vector<DetectionAlgorithm> enabledAlgorithms{
            DetectionAlgorithm::MODIFIED_ZSCORE,
            DetectionAlgorithm::ISOLATION_FOREST,
            DetectionAlgorithm::LOCAL_OUTLIER_FACTOR,
            DetectionAlgorithm::STL_DECOMPOSITION
        };

        double anomalyThreshold{0.7};          // Overall anomaly score threshold
        size_t minConsecutiveAnomalies{3};     // For collective anomalies
        bool enableEnsemble{true};             // Use ensemble methods

        // Statistical parameters
        double zscoreThreshold{3.0};           // Standard deviations
        double modifiedZscoreThreshold{3.5};   // MAD threshold
        double grubbsAlpha{0.05};             // Significance level
        double tukeyFenceMultiplier{1.5};     // IQR multiplier

        // ML parameters
        size_t isolationForestTrees{100};      // Number of isolation trees
        size_t isolationForestSamples{256};    // Subsample size
        size_t localOutlierNeighbors{20};      // LOF neighbors
        double oneClassSVMNu{0.05};            // Expected outlier fraction
        double dbscanEps{0.5};                 // DBSCAN epsilon
        size_t dbscanMinPoints{5};             // DBSCAN min points

        // Time series parameters
        size_t arimaP{2}, arimaD{1}, arimaQ{2}; // ARIMA orders
        size_t stlSeasonalPeriod{100};          // STL seasonal period
        double changepointPenalty{0.5};          // Changepoint penalty
        size_t spectralWindowSize{50};           // Spectral analysis window

        // Deep learning parameters
        size_t autoencoderLatentDim{10};        // Autoencoder bottleneck
        double reconstructionThreshold{0.1};     // Reconstruction error threshold
        size_t lstmSequenceLength{50};           // LSTM input sequence
        size_t lstmHiddenSize{64};              // LSTM hidden units

        // Ensemble parameters
        std::unordered_map<std::string, double> algorithmWeights{
            {"MODIFIED_ZSCORE", 0.2},
            {"ISOLATION_FOREST", 0.3},
            {"LOCAL_OUTLIER_FACTOR", 0.3},
            {"STL_DECOMPOSITION", 0.2}
        };

        // Performance parameters
        size_t maxHistorySize{10000};           // Maximum data points to store
        std::chrono::milliseconds maxDetectionTime{50}; // Max detection latency
        bool parallelProcessing{true};          // Use parallel algorithms
        size_t updateFrequency{10};             // Update models every N samples
    };

    /**
     * @brief Model state for adaptive learning
     */
    struct ModelState {
        bool trained{false};
        size_t trainingsamples{0};
        std::chrono::steady_clock::time_point lastUpdate;
        double modelAccuracy{0.0};
        std::unordered_map<std::string, double> parameters;

        // Model-specific data
        std::shared_ptr<void> modelData;  // Polymorphic model storage
    };

    SensorAnomalyDetectionEngine();
    explicit SensorAnomalyDetectionEngine(const Config& config);
    ~SensorAnomalyDetectionEngine() = default;

    /**
     * @brief Detect anomalies in current sensor data
     * @param sensor Sensor to analyze
     * @param contextSensors Related sensors for context
     * @return Anomaly detection result
     */
    AnomalyResult detectAnomaly(
        const std::shared_ptr<Sensor>& sensor,
        const std::vector<std::shared_ptr<Sensor>>& contextSensors = {});

    /**
     * @brief Detect anomalies in sensor data batch
     * @param sensorData Vector of sensor values
     * @param timestamps Corresponding timestamps
     * @return Vector of anomaly results
     */
    std::vector<AnomalyResult> detectBatchAnomalies(
        const std::vector<double>& sensorData,
        const std::vector<std::chrono::steady_clock::time_point>& timestamps);

    /**
     * @brief Detect collective anomalies across multiple sensors
     * @param sensors Group of sensors to analyze
     * @return Map of sensor to anomaly results
     */
    std::unordered_map<std::string, AnomalyResult> detectCollectiveAnomalies(
        const std::vector<std::shared_ptr<Sensor>>& sensors);

    /**
     * @brief Train or update anomaly detection models
     * @param sensor Sensor to train models for
     * @param trainingData Historical normal data
     */
    void trainModels(
        const std::shared_ptr<Sensor>& sensor,
        const std::vector<double>& trainingData);

    /**
     * @brief Update model with new normal data point
     * @param sensor Sensor to update
     * @param value New normal value
     * @param timestamp Value timestamp
     */
    void updateModel(
        const std::shared_ptr<Sensor>& sensor,
        double value,
        std::chrono::steady_clock::time_point timestamp);

    /**
     * @brief Get anomaly detection performance metrics
     * @param sensor Sensor to get metrics for
     * @return Performance metrics (precision, recall, F1)
     */
    std::unordered_map<std::string, double> getPerformanceMetrics(
        const std::shared_ptr<Sensor>& sensor) const;

    /**
     * @brief Generate anomaly detection report
     * @return Detailed anomaly report
     */
    std::string generateAnomalyReport() const;

    /**
     * @brief Clear anomaly history for sensor
     * @param sensorName Sensor to clear history for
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

    // Data buffers for each sensor
    struct SensorDataBuffer {
        std::deque<double> values;
        std::deque<std::chrono::steady_clock::time_point> timestamps;
        std::deque<AnomalyResult> anomalyHistory;

        // Statistical summaries
        double mean{0.0};
        double stddev{1.0};
        double median{0.0};
        double mad{1.0};  // Median Absolute Deviation
        std::vector<double> percentiles;

        void addSample(double value, std::chrono::steady_clock::time_point time);
        void updateStatistics();
        std::vector<double> getRecentValues(size_t count) const;
    };

    std::unordered_map<std::string, SensorDataBuffer> sensorBuffers_;

    // Model states for each sensor and algorithm
    std::unordered_map<std::string, std::unordered_map<DetectionAlgorithm, ModelState>> modelStates_;

    // Anomaly detection implementations

    // Statistical methods
    AnomalyResult detectZScore(
        const std::string& sensorName,
        double value,
        const SensorDataBuffer& buffer);

    AnomalyResult detectModifiedZScore(
        const std::string& sensorName,
        double value,
        const SensorDataBuffer& buffer);

    AnomalyResult detectGrubbsTest(
        const std::string& sensorName,
        double value,
        const std::vector<double>& data);

    AnomalyResult detectTukeyFence(
        const std::string& sensorName,
        double value,
        const SensorDataBuffer& buffer);

    // Machine learning methods
    AnomalyResult detectIsolationForest(
        const std::string& sensorName,
        double value,
        const std::vector<double>& contextData);

    AnomalyResult detectLocalOutlierFactor(
        const std::string& sensorName,
        double value,
        const std::vector<double>& neighbors);

    AnomalyResult detectOneClassSVM(
        const std::string& sensorName,
        double value,
        const ModelState& model);

    AnomalyResult detectDBSCAN(
        const std::string& sensorName,
        const std::vector<double>& data);

    // Time series methods
    AnomalyResult detectARIMAResidual(
        const std::string& sensorName,
        const std::vector<double>& timeSeries);

    AnomalyResult detectSTLAnomaly(
        const std::string& sensorName,
        const std::vector<double>& timeSeries);

    AnomalyResult detectChangepoint(
        const std::string& sensorName,
        const std::vector<double>& timeSeries);

    AnomalyResult detectSpectralResidual(
        const std::string& sensorName,
        const std::vector<double>& timeSeries);

    // Deep learning methods
    AnomalyResult detectAutoencoder(
        const std::string& sensorName,
        const std::vector<double>& sequence,
        const ModelState& model);

    AnomalyResult detectLSTMPredictor(
        const std::string& sensorName,
        const std::vector<double>& sequence,
        const ModelState& model);

    // Ensemble methods
    AnomalyResult ensembleVoting(
        const std::vector<AnomalyResult>& results);

    AnomalyResult ensembleWeighted(
        const std::vector<AnomalyResult>& results);

    // Helper methods

    // Isolation Forest implementation
    struct IsolationTree {
        struct Node {
            std::optional<size_t> splitFeature;
            std::optional<double> splitValue;
            std::unique_ptr<Node> left;
            std::unique_ptr<Node> right;
            size_t size{0};
        };

        std::unique_ptr<Node> root;
        size_t maxDepth;

        void build(const std::vector<std::vector<double>>& data,
                  std::mt19937& rng);
        double pathLength(const std::vector<double>& point) const;
    };

    std::vector<IsolationTree> buildIsolationForest(
        const std::vector<std::vector<double>>& data);

    double computeIsolationScore(
        const std::vector<double>& point,
        const std::vector<IsolationTree>& forest);

    // LOF implementation
    double computeLocalReachabilityDensity(
        size_t pointIdx,
        const std::vector<std::vector<double>>& data,
        const std::vector<std::vector<size_t>>& knn);

    double computeLocalOutlierFactor(
        size_t pointIdx,
        const std::vector<std::vector<double>>& data,
        const std::vector<std::vector<size_t>>& knn,
        const std::vector<double>& lrd);

    // STL decomposition
    struct STLComponents {
        std::vector<double> seasonal;
        std::vector<double> trend;
        std::vector<double> residual;
    };

    STLComponents performSTLDecomposition(
        const std::vector<double>& timeSeries,
        size_t seasonalPeriod);

    // ARIMA model
    struct ARIMAModel {
        std::vector<double> arCoefficients;
        std::vector<double> maCoefficients;
        double intercept;
        size_t p, d, q;
    };

    ARIMAModel fitARIMA(
        const std::vector<double>& timeSeries,
        size_t p, size_t d, size_t q);

    double predictARIMA(
        const ARIMAModel& model,
        const std::vector<double>& history);

    // Model training methods
    void trainAutoencoderModel(
        const std::string& sensorName,
        const std::vector<double>& trainingData);

    void trainLSTMModel(
        const std::string& sensorName,
        const std::vector<double>& trainingData);

    // Utility functions
    std::vector<size_t> findKNearestNeighbors(
        size_t pointIdx,
        const std::vector<std::vector<double>>& data,
        size_t k);

    double computeDistance(
        const std::vector<double>& p1,
        const std::vector<double>& p2);

    std::vector<double> differenceTimeSeries(
        const std::vector<double>& series,
        size_t order);

    std::vector<double> computeFFTMagnitudes(
        const std::vector<double>& data);

    // Performance tracking
    struct PerformanceMetrics {
        size_t truePositives{0};
        size_t falsePositives{0};
        size_t trueNegatives{0};
        size_t falseNegatives{0};
        std::chrono::milliseconds totalDetectionTime{0};
        size_t detectionCount{0};
    };

    std::unordered_map<std::string, PerformanceMetrics> performanceMetrics_;

    void updatePerformanceMetrics(
        const std::string& sensorName,
        const AnomalyResult& result,
        bool groundTruth);
};

} // namespace autopilot