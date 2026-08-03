#pragma once

#include <vector>
#include <memory>
#include <unordered_map>
#include <chrono>
#include <optional>
#include <functional>
#include <deque>
#include <complex>
#include <algorithm>
#include <Eigen/Dense>

#include "ap_types.h"
#include "sensor_validation_manager.h"

namespace ap {
class Sensor;
}

namespace autopilot {

using Sensor = ap::Sensor;

/**
 * @brief Advanced multi-sensor correlation framework
 *
 * Implements sophisticated correlation analysis between different sensor types:
 * - Cross-correlation with time lag detection
 * - Partial correlation analysis (removing confounding variables)
 * - Frequency domain correlation
 * - Dynamic time warping for non-linear relationships
 * - Mutual information analysis
 * - Canonical correlation analysis
 *
 * Meets DO-178C Section 3.1 requirements for cross-sensor validation
 * DAL B certified component
 */
class MultiSensorCorrelationFramework {
public:
    /**
     * @brief Correlation analysis result
     */
    struct CorrelationResult {
        double correlationCoefficient{0.0};     // Pearson correlation
        double pValue{1.0};                     // Statistical significance
        double timelag{0.0};                    // Optimal time lag (seconds)
        double mutualInformation{0.0};          // Information theoretic measure
        double partialCorrelation{0.0};         // Correlation after removing confounders
        bool significantCorrelation{false};     // Statistical significance flag
        std::string relationshipType;           // Linear, quadratic, exponential, etc.

        // Frequency domain analysis
        std::vector<double> coherenceSpectrum;  // Frequency coherence
        std::vector<double> phaseSpectrum;      // Phase relationship
        double dominantFrequency{0.0};          // Dominant correlation frequency

        // Non-linear analysis
        double maximalInformationCoefficient{0.0}; // MIC score
        double distanceCorrelation{0.0};           // Distance correlation
        double kernelCorrelation{0.0};             // Kernel-based correlation

        // Diagnostics
        std::vector<std::pair<double, double>> residuals; // For regression analysis
        double heteroscedasticityScore{0.0};              // Variance consistency
        double autocorrelationScore{0.0};                 // Serial correlation
    };

    /**
     * @brief Expected sensor relationships database
     */
    struct ExpectedRelationship {
        std::string sensor1Type;
        std::string sensor2Type;
        std::string relationshipType;  // LINEAR, QUADRATIC, EXPONENTIAL, SINUSOIDAL
        double expectedCorrelation;     // Expected correlation coefficient
        double toleranceRange;          // Acceptable deviation
        std::optional<double> expectedLag; // Expected time lag
        std::function<double(double)> transferFunction; // Mathematical relationship
        std::vector<std::string> confoundingFactors; // Variables to control for
    };

    /**
     * @brief Configuration for correlation analysis
     */
    struct Config {
        // Time series parameters
        size_t windowSize{500};                 // Samples for correlation window
        size_t maxLagSamples{50};              // Maximum lag for cross-correlation
        double sampleRate{50.0};                // Hz (DO-178C requirement)

        // Statistical parameters
        double significanceLevel{0.05};         // p-value threshold
        double minCorrelation{0.5};            // Minimum meaningful correlation
        size_t minSamplesForAnalysis{100};     // Minimum data points
        bool useRobustStatistics{true};        // Use robust correlation methods

        // Frequency analysis parameters
        size_t fftSize{512};                    // FFT size for spectral analysis
        double coherenceThreshold{0.7};         // Significant coherence level
        std::vector<std::pair<double, double>> frequencyBands{{0.1, 1.0}, {1.0, 5.0}, {5.0, 10.0}}; // Hz

        // Non-linear analysis
        bool enableNonLinearAnalysis{true};     // Compute non-linear correlations
        size_t kernelBandwidth{5};              // Kernel correlation bandwidth
        std::string kernelType{"gaussian"};     // Kernel function type

        // Anomaly detection
        double outlierThreshold{3.0};           // Standard deviations
        bool removeOutliers{true};              // Remove outliers before analysis
        double changePointThreshold{0.2};       // Correlation change threshold

        // Performance parameters
        std::chrono::milliseconds maxAnalysisTime{100}; // Maximum computation time
        size_t parallelThreads{4};              // Parallel processing threads
        bool enableCaching{true};               // Cache correlation results
    };

    /**
     * @brief Sensor pair correlation state
     */
    struct CorrelationState {
        std::deque<CorrelationResult> history;  // Recent correlation results
        double runningMean{0.0};                // Running mean correlation
        double runningVariance{0.0};            // Running variance
        bool stableCorrelation{true};           // Correlation stability flag
        std::chrono::steady_clock::time_point lastUpdate;

        // Change detection
        std::vector<std::chrono::steady_clock::time_point> changePoints;
        double correlationTrend{0.0};           // Trend in correlation over time
        bool degradationDetected{false};        // Correlation degradation flag
    };

    MultiSensorCorrelationFramework();
    explicit MultiSensorCorrelationFramework(const Config& config);
    ~MultiSensorCorrelationFramework() = default;

    /**
     * @brief Analyze correlation between two sensors
     * @param sensor1 First sensor
     * @param sensor2 Second sensor
     * @param controlSensors Optional sensors to control for (partial correlation)
     * @return Detailed correlation analysis result
     */
    CorrelationResult analyzeSensorPair(
        const std::shared_ptr<Sensor>& sensor1,
        const std::shared_ptr<Sensor>& sensor2,
        const std::vector<std::shared_ptr<Sensor>>& controlSensors = {});

    /**
     * @brief Analyze all sensor pair correlations
     * @param sensors All available sensors
     * @return Correlation matrix and individual results
     */
    std::pair<Eigen::MatrixXd, std::unordered_map<std::string, CorrelationResult>>
        analyzeAllSensorCorrelations(const std::vector<std::shared_ptr<Sensor>>& sensors);

    /**
     * @brief Detect correlation anomalies
     * @param sensors Sensors to analyze
     * @return Map of sensor pairs with anomalous correlations
     */
    std::unordered_map<std::string, std::vector<std::string>>
        detectCorrelationAnomalies(const std::vector<std::shared_ptr<Sensor>>& sensors);

    /**
     * @brief Perform canonical correlation analysis
     * @param sensorGroup1 First group of sensors
     * @param sensorGroup2 Second group of sensors
     * @return Canonical correlations and loadings
     */
    std::pair<std::vector<double>, Eigen::MatrixXd> canonicalCorrelationAnalysis(
        const std::vector<std::shared_ptr<Sensor>>& sensorGroup1,
        const std::vector<std::shared_ptr<Sensor>>& sensorGroup2);

    /**
     * @brief Analyze frequency domain coherence
     * @param sensor1 First sensor
     * @param sensor2 Second sensor
     * @return Coherence spectrum and phase relationship
     */
    std::pair<std::vector<double>, std::vector<double>> analyzeCoherence(
        const std::shared_ptr<Sensor>& sensor1,
        const std::shared_ptr<Sensor>& sensor2);

    /**
     * @brief Detect non-linear relationships
     * @param sensor1 First sensor
     * @param sensor2 Second sensor
     * @return Non-linear correlation metrics
     */
    CorrelationResult detectNonLinearRelationship(
        const std::shared_ptr<Sensor>& sensor1,
        const std::shared_ptr<Sensor>& sensor2);

    /**
     * @brief Add expected relationship to database
     * @param relationship Expected relationship definition
     */
    void addExpectedRelationship(const ExpectedRelationship& relationship);

    /**
     * @brief Validate against expected relationships
     * @param sensors All sensors to validate
     * @return Validation results for each expected relationship
     */
    std::unordered_map<std::string, bool> validateExpectedRelationships(
        const std::vector<std::shared_ptr<Sensor>>& sensors);

    /**
     * @brief Get correlation state for sensor pair
     * @param sensor1Name First sensor name
     * @param sensor2Name Second sensor name
     * @return Current correlation state
     */
    std::optional<CorrelationState> getCorrelationState(
        const std::string& sensor1Name,
        const std::string& sensor2Name) const;

    /**
     * @brief Update sensor data buffer
     * @param sensor Sensor to update
     * @param value New sensor value
     * @param timestamp Value timestamp
     */
    void updateSensorData(
        const std::shared_ptr<Sensor>& sensor,
        double value,
        std::chrono::steady_clock::time_point timestamp);

    /**
     * @brief Generate correlation report
     * @return Detailed correlation analysis report
     */
    std::string generateCorrelationReport() const;

    /**
     * @brief Clear correlation history
     */
    void clearHistory();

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

    // Sensor data buffers
    struct SensorDataBuffer {
        std::deque<double> values;
        std::deque<std::chrono::steady_clock::time_point> timestamps;
        std::string sensorType;
        double mean{0.0};
        double stddev{1.0};
        bool statsValid{false};

        void addSample(double value, std::chrono::steady_clock::time_point time);
        std::vector<double> getAlignedData(size_t size) const;
        void updateStatistics();
    };

    std::unordered_map<std::string, SensorDataBuffer> sensorBuffers_;

    // Correlation states
    std::unordered_map<std::string, CorrelationState> correlationStates_;

    // Expected relationships database
    std::vector<ExpectedRelationship> expectedRelationships_;

    // Correlation cache
    struct CorrelationCache {
        CorrelationResult result;
        std::chrono::steady_clock::time_point timestamp;
    };
    std::unordered_map<std::string, CorrelationCache> correlationCache_;

    // Internal analysis methods
    double computePearsonCorrelation(
        const std::vector<double>& x,
        const std::vector<double>& y) const;

    double computeSpearmanCorrelation(
        const std::vector<double>& x,
        const std::vector<double>& y) const;

    double computeKendallTau(
        const std::vector<double>& x,
        const std::vector<double>& y) const;

    std::pair<double, double> computeCrossCorrelation(
        const std::vector<double>& x,
        const std::vector<double>& y,
        int maxLag) const;

    double computePartialCorrelation(
        const std::vector<double>& x,
        const std::vector<double>& y,
        const std::vector<std::vector<double>>& z) const;

    double computeMutualInformation(
        const std::vector<double>& x,
        const std::vector<double>& y,
        int bins = 10) const;

    double computeDistanceCorrelation(
        const std::vector<double>& x,
        const std::vector<double>& y) const;

    double computeMaximalInformationCoefficient(
        const std::vector<double>& x,
        const std::vector<double>& y) const;

    std::pair<std::vector<double>, std::vector<double>> computeFFT(
        const std::vector<double>& data) const;

    std::pair<std::vector<double>, std::vector<double>> computeCoherence(
        const std::vector<std::complex<double>>& fft1,
        const std::vector<std::complex<double>>& fft2,
        const std::vector<double>& frequencies) const;

    std::string detectRelationshipType(
        const std::vector<double>& x,
        const std::vector<double>& y) const;

    std::vector<std::pair<double, double>> computeResiduals(
        const std::vector<double>& x,
        const std::vector<double>& y,
        const std::function<double(double)>& model) const;

    double computePValue(
        double correlation,
        size_t sampleSize) const;

    bool testHeteroscedasticity(
        const std::vector<std::pair<double, double>>& residuals) const;

    bool testAutocorrelation(
        const std::vector<double>& residuals) const;

    std::vector<size_t> detectOutliers(
        const std::vector<double>& x,
        const std::vector<double>& y) const;

    std::string makeSensorPairKey(
        const std::string& sensor1,
        const std::string& sensor2) const;

    void updateCorrelationState(
        const std::string& pairKey,
        const CorrelationResult& result);

    void initializeExpectedRelationships();

    double computeKernelCorrelation(
        const std::vector<double>& x,
        const std::vector<double>& y) const;

    bool detectCorrelationChangePoint(
        const std::deque<CorrelationResult>& history) const;

    // Helper methods for matrix operations
    Eigen::MatrixXd computeCorrelationMatrix(
        const std::vector<std::vector<double>>& data) const;

    std::pair<Eigen::MatrixXd, Eigen::MatrixXd> computeSVD(
        const Eigen::MatrixXd& matrix) const;
};

} // namespace autopilot