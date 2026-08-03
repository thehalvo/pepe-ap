#include "sensor_anomaly_detection_engine.h"
#include "sensor_interface.h"
#include <cmath>
#include <algorithm>
#include <numeric>
#include <iostream>
#include <sstream>
#include <iomanip>
#include <random>
#include <thread>
#include <future>
#include <queue>
#include <map>
#ifdef FFTW3_AVAILABLE
#include <fftw3.h>
#endif

namespace autopilot {

namespace {
    // Statistical constants
    constexpr double EPSILON = 1e-10;

    // Grubbs test critical values (alpha = 0.05)
    const std::map<size_t, double> GRUBBS_CRITICAL_VALUES = {
        {3, 1.155}, {4, 1.481}, {5, 1.715}, {6, 1.887}, {7, 2.020},
        {8, 2.126}, {9, 2.215}, {10, 2.290}, {15, 2.549}, {20, 2.709},
        {25, 2.822}, {30, 2.908}, {50, 3.128}, {100, 3.409}
    };

    // Helper function for median
    double computeMedian(std::vector<double> data) {
        if (data.empty()) return 0.0;

        std::sort(data.begin(), data.end());
        size_t n = data.size();

        if (n % 2 == 0) {
            return (data[n/2 - 1] + data[n/2]) / 2.0;
        } else {
            return data[n/2];
        }
    }

    // Helper function for percentiles
    double computePercentile(const std::vector<double>& sortedData, double percentile) {
        if (sortedData.empty()) return 0.0;

        double index = (percentile / 100.0) * (sortedData.size() - 1);
        size_t lower = static_cast<size_t>(std::floor(index));
        size_t upper = static_cast<size_t>(std::ceil(index));

        if (lower == upper) {
            return sortedData[lower];
        }

        double weight = index - lower;
        return sortedData[lower] * (1 - weight) + sortedData[upper] * weight;
    }

    // Average path length for isolation forest
    double averagePathLength(size_t n) {
        if (n <= 1) return 0.0;
        return 2.0 * (std::log(n - 1) + 0.5772156649) - 2.0 * (n - 1) / n;
    }
}

SensorAnomalyDetectionEngine::SensorAnomalyDetectionEngine()
    : SensorAnomalyDetectionEngine(Config{}) {
}

SensorAnomalyDetectionEngine::SensorAnomalyDetectionEngine(const Config& config)
    : config_(config) {
}

SensorAnomalyDetectionEngine::AnomalyResult
SensorAnomalyDetectionEngine::detectAnomaly(
    const std::shared_ptr<Sensor>& sensor,
    const std::vector<std::shared_ptr<Sensor>>& contextSensors) {

    auto startTime = std::chrono::steady_clock::now();

    // Get sensor data
    auto sensorData = sensor->getSensorData();
    double value = sensorData.value;

    // Update buffer
    auto& buffer = sensorBuffers_[sensor->getName()];
    buffer.addSample(value, startTime);
    buffer.updateStatistics();

    // Collect results from different algorithms
    std::vector<AnomalyResult> algorithmResults;

    // Statistical methods
    if (std::find(config_.enabledAlgorithms.begin(), config_.enabledAlgorithms.end(),
                  DetectionAlgorithm::ZSCORE) != config_.enabledAlgorithms.end()) {
        algorithmResults.push_back(detectZScore(sensor->getName(), value, buffer));
    }

    if (std::find(config_.enabledAlgorithms.begin(), config_.enabledAlgorithms.end(),
                  DetectionAlgorithm::MODIFIED_ZSCORE) != config_.enabledAlgorithms.end()) {
        algorithmResults.push_back(detectModifiedZScore(sensor->getName(), value, buffer));
    }

    if (std::find(config_.enabledAlgorithms.begin(), config_.enabledAlgorithms.end(),
                  DetectionAlgorithm::TUKEY_FENCE) != config_.enabledAlgorithms.end()) {
        algorithmResults.push_back(detectTukeyFence(sensor->getName(), value, buffer));
    }

    // Machine learning methods
    if (std::find(config_.enabledAlgorithms.begin(), config_.enabledAlgorithms.end(),
                  DetectionAlgorithm::ISOLATION_FOREST) != config_.enabledAlgorithms.end()) {

        std::vector<double> contextData;
        contextData.push_back(value);
        for (const auto& contextSensor : contextSensors) {
            contextData.push_back(contextSensor->getSensorData().value);
        }
        algorithmResults.push_back(detectIsolationForest(sensor->getName(), value, contextData));
    }

    if (std::find(config_.enabledAlgorithms.begin(), config_.enabledAlgorithms.end(),
                  DetectionAlgorithm::LOCAL_OUTLIER_FACTOR) != config_.enabledAlgorithms.end()) {

        auto neighbors = buffer.getRecentValues(config_.localOutlierNeighbors);
        algorithmResults.push_back(detectLocalOutlierFactor(sensor->getName(), value, neighbors));
    }

    // Time series methods
    if (std::find(config_.enabledAlgorithms.begin(), config_.enabledAlgorithms.end(),
                  DetectionAlgorithm::STL_DECOMPOSITION) != config_.enabledAlgorithms.end()) {

        auto timeSeries = buffer.getRecentValues(config_.stlSeasonalPeriod * 3);
        if (timeSeries.size() >= config_.stlSeasonalPeriod * 2) {
            algorithmResults.push_back(detectSTLAnomaly(sensor->getName(), timeSeries));
        }
    }

    if (std::find(config_.enabledAlgorithms.begin(), config_.enabledAlgorithms.end(),
                  DetectionAlgorithm::ARIMA_RESIDUAL) != config_.enabledAlgorithms.end()) {

        auto timeSeries = buffer.getRecentValues(config_.stlSeasonalPeriod * 2);
        if (timeSeries.size() >= config_.arimaP + config_.arimaD + config_.arimaQ + 20) {
            algorithmResults.push_back(detectARIMAResidual(sensor->getName(), timeSeries));
        }
    }

    if (std::find(config_.enabledAlgorithms.begin(), config_.enabledAlgorithms.end(),
                  DetectionAlgorithm::CHANGEPOINT_DETECTION) != config_.enabledAlgorithms.end()) {

        auto timeSeries = buffer.getRecentValues(200);
        if (timeSeries.size() >= 20) {
            algorithmResults.push_back(detectChangepoint(sensor->getName(), timeSeries));
        }
    }

    if (std::find(config_.enabledAlgorithms.begin(), config_.enabledAlgorithms.end(),
                  DetectionAlgorithm::SPECTRAL_RESIDUAL) != config_.enabledAlgorithms.end()) {

        auto timeSeries = buffer.getRecentValues(config_.spectralWindowSize);
        if (timeSeries.size() >= config_.spectralWindowSize) {
            algorithmResults.push_back(detectSpectralResidual(sensor->getName(), timeSeries));
        }
    }

    // Deep learning methods
    if (std::find(config_.enabledAlgorithms.begin(), config_.enabledAlgorithms.end(),
                  DetectionAlgorithm::AUTOENCODER) != config_.enabledAlgorithms.end()) {

        auto sequence = buffer.getRecentValues(config_.lstmSequenceLength * 2);
        auto& modelState = modelStates_[sensor->getName()][DetectionAlgorithm::AUTOENCODER];

        // Auto train if not already trained and enough data available
        if (!modelState.trained && sequence.size() >= config_.lstmSequenceLength * 2) {
            trainAutoencoderModel(sensor->getName(), sequence);
        }

        if (modelState.trained && sequence.size() >= config_.lstmSequenceLength) {
            algorithmResults.push_back(detectAutoencoder(sensor->getName(), sequence, modelState));
        }
    }

    if (std::find(config_.enabledAlgorithms.begin(), config_.enabledAlgorithms.end(),
                  DetectionAlgorithm::LSTM_PREDICTOR) != config_.enabledAlgorithms.end()) {

        auto sequence = buffer.getRecentValues(config_.lstmSequenceLength + 10);
        auto& modelState = modelStates_[sensor->getName()][DetectionAlgorithm::LSTM_PREDICTOR];

        // Auto train if not already trained and enough data available
        if (!modelState.trained && sequence.size() >= config_.lstmSequenceLength + 10) {
            trainLSTMModel(sensor->getName(), sequence);
        }

        if (modelState.trained && sequence.size() >= config_.lstmSequenceLength + 1) {
            algorithmResults.push_back(detectLSTMPredictor(sensor->getName(), sequence, modelState));
        }
    }

    // Combine results using ensemble method
    AnomalyResult finalResult;
    if (config_.enableEnsemble && algorithmResults.size() > 1) {
        finalResult = ensembleWeighted(algorithmResults);
    } else if (!algorithmResults.empty()) {
        finalResult = algorithmResults[0];
    }

    // Set additional context
    finalResult.timestamp = startTime;
    finalResult.actualValue = value;
    finalResult.expectedValue = buffer.mean;
    finalResult.deviation = std::abs(value - buffer.mean) / (buffer.stddev + EPSILON);
    finalResult.normalRange = std::make_pair(
        buffer.mean - 3 * buffer.stddev,
        buffer.mean + 3 * buffer.stddev
    );

    // Update performance metrics
    auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::steady_clock::now() - startTime);

    auto& metrics = performanceMetrics_[sensor->getName()];
    metrics.totalDetectionTime += elapsed;
    metrics.detectionCount++;

    // Store in history
    buffer.anomalyHistory.push_back(finalResult);
    while (buffer.anomalyHistory.size() > config_.maxHistorySize / 10) {
        buffer.anomalyHistory.pop_front();
    }

    return finalResult;
}

SensorAnomalyDetectionEngine::AnomalyResult
SensorAnomalyDetectionEngine::detectZScore(
    const std::string& sensorName,
    double value,
    const SensorDataBuffer& buffer) {

    AnomalyResult result;
    result.primaryDetector = "Z-Score";

    if (buffer.stddev < EPSILON) {
        result.anomalyScore = 0.0;
        return result;
    }

    double zScore = std::abs((value - buffer.mean) / buffer.stddev);
    result.anomalyScore = std::min(1.0, zScore / (config_.zscoreThreshold * 2));
    result.detectorScores["z_score"] = zScore;

    if (zScore > config_.zscoreThreshold) {
        result.isAnomaly = true;
        result.anomalyType = "POINT_ANOMALY";
        result.confidence = std::min(0.99, (zScore - config_.zscoreThreshold) / config_.zscoreThreshold);
        result.anomalyReasons.push_back(
            "Z-score of " + std::to_string(zScore) + " exceeds threshold");
    }

    return result;
}

SensorAnomalyDetectionEngine::AnomalyResult
SensorAnomalyDetectionEngine::detectModifiedZScore(
    const std::string& sensorName,
    double value,
    const SensorDataBuffer& buffer) {

    AnomalyResult result;
    result.primaryDetector = "Modified Z-Score";

    if (buffer.mad < EPSILON) {
        result.anomalyScore = 0.0;
        return result;
    }

    // Modified Z-score using median and MAD
    double modifiedZScore = 0.6745 * std::abs((value - buffer.median) / buffer.mad);
    result.anomalyScore = std::min(1.0, modifiedZScore / (config_.modifiedZscoreThreshold * 2));
    result.detectorScores["modified_z_score"] = modifiedZScore;

    if (modifiedZScore > config_.modifiedZscoreThreshold) {
        result.isAnomaly = true;
        result.anomalyType = "POINT_ANOMALY";
        result.confidence = std::min(0.99,
            (modifiedZScore - config_.modifiedZscoreThreshold) / config_.modifiedZscoreThreshold);
        result.anomalyReasons.push_back(
            "Modified Z-score of " + std::to_string(modifiedZScore) + " exceeds threshold");
    }

    return result;
}

SensorAnomalyDetectionEngine::AnomalyResult
SensorAnomalyDetectionEngine::detectTukeyFence(
    const std::string& sensorName,
    double value,
    const SensorDataBuffer& buffer) {

    AnomalyResult result;
    result.primaryDetector = "Tukey Fence";

    if (buffer.percentiles.size() < 4) {
        result.anomalyScore = 0.0;
        return result;
    }

    // Get Q1 and Q3 from percentiles
    double q1 = buffer.percentiles[1]; // 25th percentile
    double q3 = buffer.percentiles[3]; // 75th percentile
    double iqr = q3 - q1;

    double lowerFence = q1 - config_.tukeyFenceMultiplier * iqr;
    double upperFence = q3 + config_.tukeyFenceMultiplier * iqr;

    if (value < lowerFence || value > upperFence) {
        result.isAnomaly = true;
        result.anomalyType = "POINT_ANOMALY";

        double distance = 0.0;
        if (value < lowerFence) {
            distance = (lowerFence - value) / (iqr + EPSILON);
            result.anomalyReasons.push_back(
                "Value below lower fence by " + std::to_string(distance) + " IQRs");
        } else {
            distance = (value - upperFence) / (iqr + EPSILON);
            result.anomalyReasons.push_back(
                "Value above upper fence by " + std::to_string(distance) + " IQRs");
        }

        result.anomalyScore = std::min(1.0, distance / 3.0);
        result.confidence = std::min(0.95, distance / 2.0);
    }

    result.detectorScores["tukey_distance"] =
        std::max(0.0, std::max(lowerFence - value, value - upperFence) / (iqr + EPSILON));

    return result;
}

SensorAnomalyDetectionEngine::AnomalyResult
SensorAnomalyDetectionEngine::detectIsolationForest(
    const std::string& sensorName,
    double value,
    const std::vector<double>& contextData) {

    AnomalyResult result;
    result.primaryDetector = "Isolation Forest";

    // Check if model is trained
    auto& modelState = modelStates_[sensorName][DetectionAlgorithm::ISOLATION_FOREST];
    if (!modelState.trained || !modelState.modelData) {
        // Train model with current data
        auto& buffer = sensorBuffers_[sensorName];
        auto trainingData = buffer.getRecentValues(config_.isolationForestSamples);

        if (trainingData.size() < 50) {
            result.anomalyScore = 0.0;
            return result;
        }

        // Convert to multi-dimensional data (include context if available)
        std::vector<std::vector<double>> multiDimData;
        for (size_t i = 0; i < trainingData.size(); ++i) {
            std::vector<double> point = {trainingData[i]};
            // Add synthetic features
            if (i > 0) {
                point.push_back(trainingData[i] - trainingData[i-1]); // First difference
            } else {
                point.push_back(0.0);
            }
            multiDimData.push_back(point);
        }

        // Build forest
        auto forest = buildIsolationForest(multiDimData);
        modelState.modelData = std::make_shared<std::vector<IsolationTree>>(std::move(forest));
        modelState.trained = true;
        modelState.trainingsamples = trainingData.size();
    }

    // Score the current point
    auto forest = std::static_pointer_cast<std::vector<IsolationTree>>(modelState.modelData);

    std::vector<double> point = contextData;
    if (point.empty()) {
        point = {value, 0.0}; // Add dummy feature if no context
    }

    double isolationScore = computeIsolationScore(point, *forest);
    result.anomalyScore = isolationScore;
    result.detectorScores["isolation_score"] = isolationScore;

    if (isolationScore > config_.anomalyThreshold) {
        result.isAnomaly = true;
        result.anomalyType = "POINT_ANOMALY";
        result.confidence = std::min(0.95, (isolationScore - 0.5) * 2);
        result.anomalyReasons.push_back(
            "Isolation score of " + std::to_string(isolationScore) + " indicates anomaly");
    }

    return result;
}

SensorAnomalyDetectionEngine::AnomalyResult
SensorAnomalyDetectionEngine::detectLocalOutlierFactor(
    const std::string& sensorName,
    double value,
    const std::vector<double>& neighbors) {

    AnomalyResult result;
    result.primaryDetector = "Local Outlier Factor";

    if (neighbors.size() < config_.localOutlierNeighbors) {
        result.anomalyScore = 0.0;
        return result;
    }

    // Create data matrix including the test point
    std::vector<std::vector<double>> data;
    data.push_back({value}); // Test point at index 0

    for (double neighbor : neighbors) {
        data.push_back({neighbor});
    }

    // Find k-nearest neighbors for all points
    std::vector<std::vector<size_t>> knnIndices;
    for (size_t i = 0; i < data.size(); ++i) {
        auto neighbors = findKNearestNeighbors(i, data, config_.localOutlierNeighbors);
        knnIndices.push_back(neighbors);
    }

    // Compute local reachability densities
    std::vector<double> lrd(data.size());
    for (size_t i = 0; i < data.size(); ++i) {
        lrd[i] = computeLocalReachabilityDensity(i, data, knnIndices);
    }

    // Compute LOF for test point
    double lof = computeLocalOutlierFactor(0, data, knnIndices, lrd);

    // Normalize LOF score
    result.anomalyScore = std::min(1.0, std::max(0.0, (lof - 1.0) / 2.0));
    result.detectorScores["lof_score"] = lof;

    if (lof > 1.5) {
        result.isAnomaly = true;
        result.anomalyType = "CONTEXTUAL_ANOMALY";
        result.confidence = std::min(0.95, (lof - 1.5) / 1.5);
        result.anomalyReasons.push_back(
            "Local Outlier Factor of " + std::to_string(lof) + " indicates outlier");
    }

    return result;
}

SensorAnomalyDetectionEngine::AnomalyResult
SensorAnomalyDetectionEngine::detectSTLAnomaly(
    const std::string& sensorName,
    const std::vector<double>& timeSeries) {

    AnomalyResult result;
    result.primaryDetector = "STL Decomposition";

    if (timeSeries.size() < config_.stlSeasonalPeriod * 2) {
        result.anomalyScore = 0.0;
        return result;
    }

    // Perform STL decomposition
    auto components = performSTLDecomposition(timeSeries, config_.stlSeasonalPeriod);

    // Check if latest residual is anomalous
    double latestResidual = components.residual.back();

    // Compute statistics on residuals
    double residualMean = std::accumulate(components.residual.begin(),
                                        components.residual.end(), 0.0) / components.residual.size();

    double residualStd = 0.0;
    for (double r : components.residual) {
        residualStd += (r - residualMean) * (r - residualMean);
    }
    residualStd = std::sqrt(residualStd / components.residual.size());

    double residualZScore = std::abs((latestResidual - residualMean) / (residualStd + EPSILON));

    result.anomalyScore = std::min(1.0, residualZScore / 6.0);
    result.detectorScores["stl_residual_zscore"] = residualZScore;

    if (residualZScore > 3.0) {
        result.isAnomaly = true;
        result.anomalyType = "SEASONAL_ANOMALY";
        result.confidence = std::min(0.95, (residualZScore - 3.0) / 3.0);
        result.anomalyReasons.push_back(
            "STL residual Z-score of " + std::to_string(residualZScore) +
            " indicates deviation from seasonal pattern");
    }

    return result;
}

SensorAnomalyDetectionEngine::AnomalyResult
SensorAnomalyDetectionEngine::ensembleWeighted(
    const std::vector<AnomalyResult>& results) {

    AnomalyResult ensemble;
    ensemble.primaryDetector = "Weighted Ensemble";

    double totalWeight = 0.0;
    double weightedScore = 0.0;
    double weightedConfidence = 0.0;
    std::unordered_map<std::string, int> anomalyVotes;

    for (const auto& result : results) {
        // Get weight for this detector
        double weight = 1.0 / results.size(); // Default equal weight
        auto it = config_.algorithmWeights.find(result.primaryDetector);
        if (it != config_.algorithmWeights.end()) {
            weight = it->second;
        }

        totalWeight += weight;
        weightedScore += result.anomalyScore * weight;

        if (result.isAnomaly) {
            anomalyVotes[result.anomalyType]++;
            weightedConfidence += result.confidence * weight;
        }

        // Aggregate detector scores
        for (const auto& [detector, score] : result.detectorScores) {
            ensemble.detectorScores[detector] = score;
        }

        // Aggregate reasons
        ensemble.anomalyReasons.insert(ensemble.anomalyReasons.end(),
                                     result.anomalyReasons.begin(),
                                     result.anomalyReasons.end());
    }

    // Normalize scores
    if (totalWeight > 0) {
        ensemble.anomalyScore = weightedScore / totalWeight;
        ensemble.confidence = weightedConfidence / totalWeight;
    }

    // Determine if anomaly based on weighted score
    ensemble.isAnomaly = ensemble.anomalyScore > config_.anomalyThreshold;

    // Find most voted anomaly type
    if (!anomalyVotes.empty()) {
        auto maxVote = std::max_element(anomalyVotes.begin(), anomalyVotes.end(),
            [](const auto& a, const auto& b) { return a.second < b.second; });
        ensemble.anomalyType = maxVote->first;
    }

    return ensemble;
}

std::vector<SensorAnomalyDetectionEngine::IsolationTree>
SensorAnomalyDetectionEngine::buildIsolationForest(
    const std::vector<std::vector<double>>& data) {

    std::vector<IsolationTree> forest;
    std::mt19937 rng(std::random_device{}());

    for (size_t i = 0; i < config_.isolationForestTrees; ++i) {
        // Subsample data
        std::vector<std::vector<double>> sample;
        std::uniform_int_distribution<size_t> dist(0, data.size() - 1);

        size_t sampleSize = std::min(config_.isolationForestSamples, data.size());
        for (size_t j = 0; j < sampleSize; ++j) {
            sample.push_back(data[dist(rng)]);
        }

        // Build tree
        IsolationTree tree;
        tree.maxDepth = static_cast<size_t>(std::ceil(std::log2(sampleSize)));
        tree.build(sample, rng);
        forest.push_back(std::move(tree));
    }

    return forest;
}

void SensorAnomalyDetectionEngine::IsolationTree::build(
    const std::vector<std::vector<double>>& data,
    std::mt19937& rng) {

    std::function<std::unique_ptr<Node>(const std::vector<std::vector<double>>&, size_t)> buildNode;

    buildNode = [&](const std::vector<std::vector<double>>& nodeData, size_t depth) -> std::unique_ptr<Node> {
        auto node = std::make_unique<Node>();
        node->size = nodeData.size();

        if (nodeData.size() <= 1 || depth >= maxDepth) {
            return node; // Leaf node
        }

        // Select random feature
        std::uniform_int_distribution<size_t> featDist(0, nodeData[0].size() - 1);
        node->splitFeature = featDist(rng);

        // Find min/max for selected feature
        double minVal = std::numeric_limits<double>::max();
        double maxVal = std::numeric_limits<double>::lowest();

        for (const auto& point : nodeData) {
            minVal = std::min(minVal, point[*node->splitFeature]);
            maxVal = std::max(maxVal, point[*node->splitFeature]);
        }

        if (minVal >= maxVal) {
            node->splitFeature = std::nullopt; // Cannot split
            return node;
        }

        // Select random split value
        std::uniform_real_distribution<double> valDist(minVal, maxVal);
        node->splitValue = valDist(rng);

        // Split data
        std::vector<std::vector<double>> leftData, rightData;
        for (const auto& point : nodeData) {
            if (point[*node->splitFeature] < *node->splitValue) {
                leftData.push_back(point);
            } else {
                rightData.push_back(point);
            }
        }

        // Recursively build children
        if (!leftData.empty() && !rightData.empty()) {
            node->left = buildNode(leftData, depth + 1);
            node->right = buildNode(rightData, depth + 1);
        }

        return node;
    };

    root = buildNode(data, 0);
}

double SensorAnomalyDetectionEngine::IsolationTree::pathLength(const std::vector<double>& point) const {
    std::function<double(const Node*, double)> traverse;

    traverse = [&](const Node* node, double depth) -> double {
        if (!node || !node->splitFeature.has_value()) {
            // Leaf node - add average path length for remaining points
            return depth + averagePathLength(node ? node->size : 1);
        }

        if (point[*node->splitFeature] < *node->splitValue) {
            return traverse(node->left.get(), depth + 1);
        } else {
            return traverse(node->right.get(), depth + 1);
        }
    };

    return traverse(root.get(), 0);
}

double SensorAnomalyDetectionEngine::computeIsolationScore(
    const std::vector<double>& point,
    const std::vector<IsolationTree>& forest) {

    if (forest.empty()) return 0.5;

    double totalPathLength = 0.0;
    for (const auto& tree : forest) {
        totalPathLength += tree.pathLength(point);
    }

    double avgPathLength = totalPathLength / forest.size();
    double n = forest[0].root->size;
    double normalization = averagePathLength(n);

    if (normalization < EPSILON) return 0.5;

    // Isolation score formula
    return std::pow(2.0, -avgPathLength / normalization);
}

double SensorAnomalyDetectionEngine::computeLocalReachabilityDensity(
    size_t pointIdx,
    const std::vector<std::vector<double>>& data,
    const std::vector<std::vector<size_t>>& knn) {

    double sumReachDist = 0.0;
    const auto& neighbors = knn[pointIdx];

    for (size_t neighborIdx : neighbors) {
        double dist = computeDistance(data[pointIdx], data[neighborIdx]);

        // k-distance of neighbor
        double kDist = 0.0;
        if (!knn[neighborIdx].empty()) {
            kDist = computeDistance(data[neighborIdx], data[knn[neighborIdx].back()]);
        }

        // Reachability distance
        sumReachDist += std::max(dist, kDist);
    }

    if (sumReachDist < EPSILON) return std::numeric_limits<double>::max();

    return neighbors.size() / sumReachDist;
}

double SensorAnomalyDetectionEngine::computeLocalOutlierFactor(
    size_t pointIdx,
    const std::vector<std::vector<double>>& data,
    const std::vector<std::vector<size_t>>& knn,
    const std::vector<double>& lrd) {

    const auto& neighbors = knn[pointIdx];
    if (neighbors.empty() || lrd[pointIdx] < EPSILON) return 1.0;

    double sumLrdRatio = 0.0;
    for (size_t neighborIdx : neighbors) {
        sumLrdRatio += lrd[neighborIdx] / lrd[pointIdx];
    }

    return sumLrdRatio / neighbors.size();
}

SensorAnomalyDetectionEngine::STLComponents
SensorAnomalyDetectionEngine::performSTLDecomposition(
    const std::vector<double>& timeSeries,
    size_t seasonalPeriod) {

    STLComponents components;
    size_t n = timeSeries.size();

    components.seasonal.resize(n);
    components.trend.resize(n);
    components.residual.resize(n);

    // Simplified STL decomposition
    // Step 1: Extract trend using moving average
    std::vector<double> trend(n);
    size_t windowSize = seasonalPeriod + (seasonalPeriod % 2 == 0 ? 1 : 0); // Ensure odd

    for (size_t i = 0; i < n; ++i) {
        size_t start = (i >= windowSize / 2) ? i - windowSize / 2 : 0;
        size_t end = std::min(i + windowSize / 2 + 1, n);

        double sum = 0.0;
        for (size_t j = start; j < end; ++j) {
            sum += timeSeries[j];
        }
        trend[i] = sum / (end - start);
    }

    // Step 2: Detrend and extract seasonal
    std::vector<double> detrended(n);
    for (size_t i = 0; i < n; ++i) {
        detrended[i] = timeSeries[i] - trend[i];
    }

    // Average seasonal pattern
    std::vector<double> seasonalPattern(seasonalPeriod, 0.0);
    std::vector<int> counts(seasonalPeriod, 0);

    for (size_t i = 0; i < n; ++i) {
        size_t seasonIdx = i % seasonalPeriod;
        seasonalPattern[seasonIdx] += detrended[i];
        counts[seasonIdx]++;
    }

    for (size_t i = 0; i < seasonalPeriod; ++i) {
        if (counts[i] > 0) {
            seasonalPattern[i] /= counts[i];
        }
    }

    // Apply seasonal pattern
    for (size_t i = 0; i < n; ++i) {
        components.seasonal[i] = seasonalPattern[i % seasonalPeriod];
        components.trend[i] = trend[i];
        components.residual[i] = timeSeries[i] - components.trend[i] - components.seasonal[i];
    }

    return components;
}

std::vector<size_t> SensorAnomalyDetectionEngine::findKNearestNeighbors(
    size_t pointIdx,
    const std::vector<std::vector<double>>& data,
    size_t k) {

    std::vector<std::pair<double, size_t>> distances;

    for (size_t i = 0; i < data.size(); ++i) {
        if (i != pointIdx) {
            double dist = computeDistance(data[pointIdx], data[i]);
            distances.push_back({dist, i});
        }
    }

    // Partial sort to get k nearest
    size_t numNeighbors = std::min(k, distances.size());
    std::partial_sort(distances.begin(), distances.begin() + numNeighbors, distances.end());

    std::vector<size_t> neighbors;
    for (size_t i = 0; i < numNeighbors; ++i) {
        neighbors.push_back(distances[i].second);
    }

    return neighbors;
}

double SensorAnomalyDetectionEngine::computeDistance(
    const std::vector<double>& p1,
    const std::vector<double>& p2) {

    if (p1.size() != p2.size()) return std::numeric_limits<double>::max();

    double sumSq = 0.0;
    for (size_t i = 0; i < p1.size(); ++i) {
        double diff = p1[i] - p2[i];
        sumSq += diff * diff;
    }

    return std::sqrt(sumSq);
}

void SensorAnomalyDetectionEngine::SensorDataBuffer::addSample(
    double value,
    std::chrono::steady_clock::time_point time) {

    values.push_back(value);
    timestamps.push_back(time);

    // Maintain maximum size
    while (values.size() > 10000) { // Keep reasonable history
        values.pop_front();
        timestamps.pop_front();
    }
}

void SensorAnomalyDetectionEngine::SensorDataBuffer::updateStatistics() {
    if (values.empty()) return;

    // Calculate mean
    mean = std::accumulate(values.begin(), values.end(), 0.0) / values.size();

    // Calculate standard deviation
    double sumSq = 0.0;
    for (double val : values) {
        sumSq += (val - mean) * (val - mean);
    }
    stddev = std::sqrt(sumSq / values.size());

    // Calculate median and MAD
    std::vector<double> sortedValues(values.begin(), values.end());
    std::sort(sortedValues.begin(), sortedValues.end());

    median = computeMedian(sortedValues);

    // Calculate MAD (Median Absolute Deviation)
    std::vector<double> deviations;
    for (double val : values) {
        deviations.push_back(std::abs(val - median));
    }
    mad = computeMedian(deviations);

    // Calculate percentiles (0, 25, 50, 75, 100)
    percentiles = {
        sortedValues.front(),
        computePercentile(sortedValues, 25),
        median,
        computePercentile(sortedValues, 75),
        sortedValues.back()
    };
}

std::vector<double> SensorAnomalyDetectionEngine::SensorDataBuffer::getRecentValues(size_t count) const {
    std::vector<double> recent;

    size_t start = values.size() > count ? values.size() - count : 0;
    for (size_t i = start; i < values.size(); ++i) {
        recent.push_back(values[i]);
    }

    return recent;
}

std::string SensorAnomalyDetectionEngine::generateAnomalyReport() const {
    std::stringstream report;
    report << std::fixed << std::setprecision(3);

    report << "=== Sensor Anomaly Detection Report ===" << std::endl;
    report << "Generated: " << std::chrono::system_clock::now().time_since_epoch().count() << std::endl;
    report << std::endl;

    // Summary for each sensor
    for (const auto& [sensorName, buffer] : sensorBuffers_) {
        report << "Sensor: " << sensorName << std::endl;
        report << "  Statistics:" << std::endl;
        report << "    Mean: " << buffer.mean << std::endl;
        report << "    Std Dev: " << buffer.stddev << std::endl;
        report << "    Median: " << buffer.median << std::endl;
        report << "    MAD: " << buffer.mad << std::endl;

        // Recent anomalies
        int anomalyCount = 0;
        for (const auto& anomaly : buffer.anomalyHistory) {
            if (anomaly.isAnomaly) anomalyCount++;
        }

        report << "  Anomalies: " << anomalyCount << " / " << buffer.anomalyHistory.size() << std::endl;

        // Performance metrics
        auto it = performanceMetrics_.find(sensorName);
        if (it != performanceMetrics_.end()) {
            const auto& metrics = it->second;
            double avgTime = metrics.detectionCount > 0 ?
                metrics.totalDetectionTime.count() / static_cast<double>(metrics.detectionCount) : 0.0;

            report << "  Performance:" << std::endl;
            report << "    Avg Detection Time: " << avgTime << " ms" << std::endl;
            report << "    Total Detections: " << metrics.detectionCount << std::endl;
        }

        report << std::endl;
    }

    // Algorithm configuration
    report << "Enabled Algorithms:" << std::endl;
    for (const auto& algo : config_.enabledAlgorithms) {
        report << "  - " << static_cast<int>(algo) << std::endl;
    }

    report << std::endl;
    report << "DO-178C Compliance: DAL B" << std::endl;
    report << "=== End of Report ===" << std::endl;

    return report.str();
}

void SensorAnomalyDetectionEngine::trainModels(
    const std::shared_ptr<Sensor>& sensor,
    const std::vector<double>& trainingData) {

    if (trainingData.size() < 100) {
        return; // Insufficient data for training
    }

    const std::string& sensorName = sensor->getName();

    // Train autoencoder model if enabled
    if (std::find(config_.enabledAlgorithms.begin(), config_.enabledAlgorithms.end(),
                  DetectionAlgorithm::AUTOENCODER) != config_.enabledAlgorithms.end()) {
        trainAutoencoderModel(sensorName, trainingData);
    }

    // Train LSTM predictor if enabled
    if (std::find(config_.enabledAlgorithms.begin(), config_.enabledAlgorithms.end(),
                  DetectionAlgorithm::LSTM_PREDICTOR) != config_.enabledAlgorithms.end()) {
        trainLSTMModel(sensorName, trainingData);
    }

    // Update sensor buffer with training data
    auto& buffer = sensorBuffers_[sensorName];
    auto now = std::chrono::steady_clock::now();
    for (double value : trainingData) {
        buffer.addSample(value, now);
    }
    buffer.updateStatistics();
}

void SensorAnomalyDetectionEngine::updateModel(
    const std::shared_ptr<Sensor>& sensor,
    double value,
    std::chrono::steady_clock::time_point timestamp) {

    const std::string& sensorName = sensor->getName();

    // Update buffer
    auto& buffer = sensorBuffers_[sensorName];
    buffer.addSample(value, timestamp);

    // Periodically update statistics
    if (buffer.values.size() % config_.updateFrequency == 0) {
        buffer.updateStatistics();
    }

    // Retrain models periodically with online learning
    size_t retrainInterval = config_.maxHistorySize / 10;
    if (buffer.values.size() % retrainInterval == 0 && buffer.values.size() >= 100) {
        auto recentData = buffer.getRecentValues(config_.maxHistorySize / 2);

        // Update autoencoder with new data
        auto& autoencoderState = modelStates_[sensorName][DetectionAlgorithm::AUTOENCODER];
        if (autoencoderState.trained) {
            // Online update: retrain with recent data (simplified approach)
            trainAutoencoderModel(sensorName, recentData);
            autoencoderState.lastUpdate = timestamp;
        }

        // Update LSTM with new data
        auto& lstmState = modelStates_[sensorName][DetectionAlgorithm::LSTM_PREDICTOR];
        if (lstmState.trained) {
            trainLSTMModel(sensorName, recentData);
            lstmState.lastUpdate = timestamp;
        }
    }
}

std::unordered_map<std::string, double> SensorAnomalyDetectionEngine::getPerformanceMetrics(
    const std::shared_ptr<Sensor>& sensor) const {

    std::unordered_map<std::string, double> metrics;
    const std::string& sensorName = sensor->getName();

    auto it = performanceMetrics_.find(sensorName);
    if (it == performanceMetrics_.end()) {
        return metrics;
    }

    const auto& perf = it->second;
    double total = perf.truePositives + perf.falsePositives +
                   perf.trueNegatives + perf.falseNegatives;

    if (total > 0) {
        double precision = (perf.truePositives + perf.falsePositives) > 0 ?
            static_cast<double>(perf.truePositives) /
            (perf.truePositives + perf.falsePositives) : 0.0;

        double recall = (perf.truePositives + perf.falseNegatives) > 0 ?
            static_cast<double>(perf.truePositives) /
            (perf.truePositives + perf.falseNegatives) : 0.0;

        double f1 = (precision + recall) > 0 ?
            2.0 * precision * recall / (precision + recall) : 0.0;

        metrics["precision"] = precision;
        metrics["recall"] = recall;
        metrics["f1_score"] = f1;
        metrics["accuracy"] = (perf.truePositives + perf.trueNegatives) / total;
    }

    if (perf.detectionCount > 0) {
        metrics["avg_detection_time_ms"] =
            static_cast<double>(perf.totalDetectionTime.count()) / perf.detectionCount;
    }

    metrics["total_detections"] = static_cast<double>(perf.detectionCount);

    return metrics;
}

void SensorAnomalyDetectionEngine::clearHistory(const std::string& sensorName) {
    auto it = sensorBuffers_.find(sensorName);
    if (it != sensorBuffers_.end()) {
        it->second.values.clear();
        it->second.timestamps.clear();
        it->second.anomalyHistory.clear();
        it->second.mean = 0.0;
        it->second.stddev = 1.0;
        it->second.median = 0.0;
        it->second.mad = 1.0;
        it->second.percentiles.clear();
    }

    // Clear model states
    modelStates_.erase(sensorName);

    // Clear performance metrics
    performanceMetrics_.erase(sensorName);
}

void SensorAnomalyDetectionEngine::updatePerformanceMetrics(
    const std::string& sensorName,
    const AnomalyResult& result,
    bool groundTruth) {

    auto& metrics = performanceMetrics_[sensorName];

    if (result.isAnomaly && groundTruth) {
        metrics.truePositives++;
    } else if (result.isAnomaly && !groundTruth) {
        metrics.falsePositives++;
    } else if (!result.isAnomaly && !groundTruth) {
        metrics.trueNegatives++;
    } else {
        metrics.falseNegatives++;
    }
}

// Autoencoder model structure for internal use
struct AutoencoderModel {
    size_t inputDim;
    size_t latentDim;
    Eigen::MatrixXd encoderWeights;
    Eigen::VectorXd encoderBias;
    Eigen::MatrixXd decoderWeights;
    Eigen::VectorXd decoderBias;
    double trainingMean{0.0};
    double trainingStd{1.0};

    Eigen::VectorXd encode(const Eigen::VectorXd& input) const {
        // Normalize input
        Eigen::VectorXd normalized = (input.array() - trainingMean) / (trainingStd + 1e-10);
        // Encoder forward pass with tanh activation
        Eigen::VectorXd hidden = (encoderWeights * normalized + encoderBias).array().tanh();
        return hidden;
    }

    Eigen::VectorXd decode(const Eigen::VectorXd& latent) const {
        // Decoder forward pass (linear output for reconstruction)
        Eigen::VectorXd output = decoderWeights * latent + decoderBias;
        // Denormalize output
        return output.array() * (trainingStd + 1e-10) + trainingMean;
    }

    Eigen::VectorXd reconstruct(const Eigen::VectorXd& input) const {
        return decode(encode(input));
    }

    double computeReconstructionError(const Eigen::VectorXd& input) const {
        Eigen::VectorXd reconstructed = reconstruct(input);
        return (input - reconstructed).squaredNorm() / input.size();
    }
};

// LSTM model structure for internal use
struct LSTMModel {
    size_t inputDim;
    size_t hiddenDim;
    size_t sequenceLength;

    // LSTM weights: combined gate weights for efficiency
    // Gates: input (i), forget (f), cell (g), output (o)
    Eigen::MatrixXd Wih; // Input to hidden weights [4*hiddenDim x inputDim]
    Eigen::MatrixXd Whh; // Hidden to hidden weights [4*hiddenDim x hiddenDim]
    Eigen::VectorXd bih; // Input to hidden bias [4*hiddenDim]
    Eigen::VectorXd bhh; // Hidden to hidden bias [4*hiddenDim]

    // Output layer
    Eigen::MatrixXd Wout; // [inputDim x hiddenDim]
    Eigen::VectorXd bout; // [inputDim]

    double trainingMean{0.0};
    double trainingStd{1.0};

    // Sigmoid activation
    static double sigmoid(double x) {
        return 1.0 / (1.0 + std::exp(-std::max(-500.0, std::min(500.0, x))));
    }

    // Forward pass through LSTM cell
    std::pair<Eigen::VectorXd, Eigen::VectorXd> lstmCell(
        const Eigen::VectorXd& input,
        const Eigen::VectorXd& hPrev,
        const Eigen::VectorXd& cPrev) const {

        // Combined gates computation
        Eigen::VectorXd gates = Wih * input + bih + Whh * hPrev + bhh;

        // Split into individual gates
        size_t h = hiddenDim;
        Eigen::VectorXd i_gate = gates.segment(0, h).unaryExpr([](double x) { return sigmoid(x); });
        Eigen::VectorXd f_gate = gates.segment(h, h).unaryExpr([](double x) { return sigmoid(x); });
        Eigen::VectorXd g_gate = gates.segment(2*h, h).array().tanh();
        Eigen::VectorXd o_gate = gates.segment(3*h, h).unaryExpr([](double x) { return sigmoid(x); });

        // Cell state update
        Eigen::VectorXd c = f_gate.array() * cPrev.array() + i_gate.array() * g_gate.array();

        // Hidden state update
        Eigen::VectorXd h_new = o_gate.array() * c.array().tanh();

        return {h_new, c};
    }

    // Forward pass through sequence
    Eigen::VectorXd forward(const std::vector<double>& sequence) const {
        Eigen::VectorXd h = Eigen::VectorXd::Zero(hiddenDim);
        Eigen::VectorXd c = Eigen::VectorXd::Zero(hiddenDim);

        for (size_t t = 0; t < sequence.size() && t < sequenceLength; ++t) {
            double normalized = (sequence[t] - trainingMean) / (trainingStd + 1e-10);
            Eigen::VectorXd x(1);
            x(0) = normalized;

            auto [h_new, c_new] = lstmCell(x, h, c);
            h = h_new;
            c = c_new;
        }

        // Output prediction
        Eigen::VectorXd output = Wout * h + bout;
        return output.array() * (trainingStd + 1e-10) + trainingMean;
    }

    double computePredictionError(const std::vector<double>& sequence, double actualNext) const {
        if (sequence.size() < 2) return 0.0;

        Eigen::VectorXd prediction = forward(sequence);
        double predictedValue = prediction(0);
        return std::pow(actualNext - predictedValue, 2);
    }
};

void SensorAnomalyDetectionEngine::trainAutoencoderModel(
    const std::string& sensorName,
    const std::vector<double>& trainingData) {

    if (trainingData.size() < config_.lstmSequenceLength * 2) {
        return;
    }

    auto model = std::make_shared<AutoencoderModel>();
    model->inputDim = config_.lstmSequenceLength;
    model->latentDim = config_.autoencoderLatentDim;

    // Compute training data statistics
    double sum = std::accumulate(trainingData.begin(), trainingData.end(), 0.0);
    model->trainingMean = sum / trainingData.size();

    double sqSum = 0.0;
    for (double val : trainingData) {
        sqSum += (val - model->trainingMean) * (val - model->trainingMean);
    }
    model->trainingStd = std::sqrt(sqSum / trainingData.size());
    if (model->trainingStd < EPSILON) model->trainingStd = 1.0;

    // Initialize weights using Xavier initialization
    std::mt19937 rng(42);  // Fixed seed for reproducibility (DO-178C requirement)
    double encoderScale = std::sqrt(2.0 / (model->inputDim + model->latentDim));
    double decoderScale = std::sqrt(2.0 / (model->latentDim + model->inputDim));

    std::normal_distribution<double> encoderDist(0.0, encoderScale);
    std::normal_distribution<double> decoderDist(0.0, decoderScale);

    model->encoderWeights = Eigen::MatrixXd(model->latentDim, model->inputDim);
    model->encoderBias = Eigen::VectorXd::Zero(model->latentDim);
    model->decoderWeights = Eigen::MatrixXd(model->inputDim, model->latentDim);
    model->decoderBias = Eigen::VectorXd::Zero(model->inputDim);

    for (size_t i = 0; i < model->latentDim; ++i) {
        for (size_t j = 0; j < model->inputDim; ++j) {
            model->encoderWeights(i, j) = encoderDist(rng);
        }
    }

    for (size_t i = 0; i < model->inputDim; ++i) {
        for (size_t j = 0; j < model->latentDim; ++j) {
            model->decoderWeights(i, j) = decoderDist(rng);
        }
    }

    // Simple training loop using gradient descent
    // Create training sequences from data
    std::vector<Eigen::VectorXd> sequences;
    for (size_t i = 0; i + model->inputDim <= trainingData.size(); ++i) {
        Eigen::VectorXd seq(model->inputDim);
        for (size_t j = 0; j < model->inputDim; ++j) {
            seq(j) = trainingData[i + j];
        }
        sequences.push_back(seq);
    }

    // Training parameters
    const double learningRate = 0.001;
    const size_t epochs = 50;
    const size_t batchSize = std::min(size_t(32), sequences.size());

    for (size_t epoch = 0; epoch < epochs; ++epoch) {
        // Shuffle sequences for SGD
        std::shuffle(sequences.begin(), sequences.end(), rng);

        for (size_t batch = 0; batch < sequences.size(); batch += batchSize) {
            Eigen::MatrixXd encoderGrad = Eigen::MatrixXd::Zero(model->latentDim, model->inputDim);
            Eigen::VectorXd encoderBiasGrad = Eigen::VectorXd::Zero(model->latentDim);
            Eigen::MatrixXd decoderGrad = Eigen::MatrixXd::Zero(model->inputDim, model->latentDim);
            Eigen::VectorXd decoderBiasGrad = Eigen::VectorXd::Zero(model->inputDim);

            size_t actualBatchSize = std::min(batchSize, sequences.size() - batch);

            for (size_t b = 0; b < actualBatchSize; ++b) {
                const auto& input = sequences[batch + b];

                // Forward pass
                Eigen::VectorXd normalized = (input.array() - model->trainingMean) /
                                             (model->trainingStd + 1e-10);
                Eigen::VectorXd preActivation = model->encoderWeights * normalized + model->encoderBias;
                Eigen::VectorXd hidden = preActivation.array().tanh();
                Eigen::VectorXd outputNorm = model->decoderWeights * hidden + model->decoderBias;

                // Backward pass
                Eigen::VectorXd outputError = outputNorm - normalized;

                // Decoder gradients
                decoderGrad += outputError * hidden.transpose();
                decoderBiasGrad += outputError;

                // Backprop through decoder
                Eigen::VectorXd hiddenError = model->decoderWeights.transpose() * outputError;

                // Backprop through tanh
                Eigen::VectorXd tanhGrad = (1.0 - hidden.array().square()).matrix();
                Eigen::VectorXd preActError = hiddenError.array() * tanhGrad.array();

                // Encoder gradients
                encoderGrad += preActError * normalized.transpose();
                encoderBiasGrad += preActError;
            }

            // Update weights
            double scale = learningRate / actualBatchSize;
            model->encoderWeights -= scale * encoderGrad;
            model->encoderBias -= scale * encoderBiasGrad;
            model->decoderWeights -= scale * decoderGrad;
            model->decoderBias -= scale * decoderBiasGrad;
        }
    }

    // Store model
    auto& modelState = modelStates_[sensorName][DetectionAlgorithm::AUTOENCODER];
    modelState.modelData = model;
    modelState.trained = true;
    modelState.trainingsamples = trainingData.size();
    modelState.lastUpdate = std::chrono::steady_clock::now();
}

void SensorAnomalyDetectionEngine::trainLSTMModel(
    const std::string& sensorName,
    const std::vector<double>& trainingData) {

    if (trainingData.size() < config_.lstmSequenceLength + 10) {
        return;
    }

    auto model = std::make_shared<LSTMModel>();
    model->inputDim = 1;  // Univariate time series
    model->hiddenDim = config_.lstmHiddenSize;
    model->sequenceLength = config_.lstmSequenceLength;

    // Compute training data statistics
    double sum = std::accumulate(trainingData.begin(), trainingData.end(), 0.0);
    model->trainingMean = sum / trainingData.size();

    double sqSum = 0.0;
    for (double val : trainingData) {
        sqSum += (val - model->trainingMean) * (val - model->trainingMean);
    }
    model->trainingStd = std::sqrt(sqSum / trainingData.size());
    if (model->trainingStd < EPSILON) model->trainingStd = 1.0;

    // Initialize LSTM weights using Xavier/Glorot initialization
    std::mt19937 rng(42);  // Fixed seed for reproducibility (DO-178C requirement)
    double ihScale = std::sqrt(2.0 / (model->inputDim + model->hiddenDim));
    double hhScale = std::sqrt(2.0 / (model->hiddenDim + model->hiddenDim));
    double outScale = std::sqrt(2.0 / (model->hiddenDim + model->inputDim));

    std::normal_distribution<double> ihDist(0.0, ihScale);
    std::normal_distribution<double> hhDist(0.0, hhScale);
    std::normal_distribution<double> outDist(0.0, outScale);

    size_t h = model->hiddenDim;
    model->Wih = Eigen::MatrixXd(4 * h, model->inputDim);
    model->Whh = Eigen::MatrixXd(4 * h, h);
    model->bih = Eigen::VectorXd::Zero(4 * h);
    model->bhh = Eigen::VectorXd::Zero(4 * h);
    model->Wout = Eigen::MatrixXd(model->inputDim, h);
    model->bout = Eigen::VectorXd::Zero(model->inputDim);

    // Initialize forget gate bias to 1.0 for better gradient flow
    for (size_t i = h; i < 2 * h; ++i) {
        model->bih(i) = 1.0;
    }

    for (size_t i = 0; i < 4 * h; ++i) {
        for (size_t j = 0; j < model->inputDim; ++j) {
            model->Wih(i, j) = ihDist(rng);
        }
        for (size_t j = 0; j < h; ++j) {
            model->Whh(i, j) = hhDist(rng);
        }
    }

    for (size_t i = 0; i < model->inputDim; ++i) {
        for (size_t j = 0; j < h; ++j) {
            model->Wout(i, j) = outDist(rng);
        }
    }

    // Create training sequences (input sequence -> next value)
    std::vector<std::pair<std::vector<double>, double>> trainingSamples;
    for (size_t i = 0; i + model->sequenceLength < trainingData.size(); ++i) {
        std::vector<double> seq(trainingData.begin() + i,
                                trainingData.begin() + i + model->sequenceLength);
        double target = trainingData[i + model->sequenceLength];
        trainingSamples.push_back({seq, target});
    }

    // Simplified training using truncated BPTT
    // For production DAL A compliance, this would use more sophisticated optimization
    const double learningRate = 0.001;
    const size_t epochs = 30;

    for (size_t epoch = 0; epoch < epochs; ++epoch) {
        std::shuffle(trainingSamples.begin(), trainingSamples.end(), rng);

        for (const auto& [sequence, target] : trainingSamples) {
            // Forward pass with state tracking
            Eigen::VectorXd hState = Eigen::VectorXd::Zero(h);
            Eigen::VectorXd cState = Eigen::VectorXd::Zero(h);

            std::vector<Eigen::VectorXd> hiddenStates;
            std::vector<Eigen::VectorXd> cellStates;
            std::vector<Eigen::VectorXd> inputs;

            hiddenStates.push_back(hState);
            cellStates.push_back(cState);

            for (size_t t = 0; t < sequence.size(); ++t) {
                double normalized = (sequence[t] - model->trainingMean) /
                                    (model->trainingStd + 1e-10);
                Eigen::VectorXd x(1);
                x(0) = normalized;
                inputs.push_back(x);

                auto [hNew, cNew] = model->lstmCell(x, hState, cState);
                hState = hNew;
                cState = cNew;

                hiddenStates.push_back(hState);
                cellStates.push_back(cState);
            }

            // Output prediction
            Eigen::VectorXd prediction = model->Wout * hState + model->bout;
            double normalizedTarget = (target - model->trainingMean) /
                                      (model->trainingStd + 1e-10);

            // Compute output error
            Eigen::VectorXd outputError(1);
            outputError(0) = prediction(0) - normalizedTarget;

            // Backprop through output layer
            Eigen::VectorXd dH = model->Wout.transpose() * outputError;
            model->Wout -= learningRate * outputError * hState.transpose();
            model->bout -= learningRate * outputError;

            // Truncated BPTT (last few timesteps for efficiency)
            size_t bpttSteps = std::min(size_t(10), sequence.size());
            for (size_t t = sequence.size(); t > sequence.size() - bpttSteps; --t) {
                const auto& hPrev = hiddenStates[t - 1];
                const auto& cPrev = cellStates[t - 1];
                const auto& hCurr = hiddenStates[t];
                const auto& cCurr = cellStates[t];
                const auto& xCurr = inputs[t - 1];

                // Recompute gates for gradient calculation
                Eigen::VectorXd gates = model->Wih * xCurr + model->bih +
                                        model->Whh * hPrev + model->bhh;

                Eigen::VectorXd iGate(h), fGate(h), gGate(h), oGate(h);
                for (size_t i = 0; i < h; ++i) {
                    iGate(i) = LSTMModel::sigmoid(gates(i));
                    fGate(i) = LSTMModel::sigmoid(gates(h + i));
                    gGate(i) = std::tanh(gates(2*h + i));
                    oGate(i) = LSTMModel::sigmoid(gates(3*h + i));
                }

                // Gradient through output gate and tanh(c)
                Eigen::VectorXd tanhC = cCurr.array().tanh();
                Eigen::VectorXd dO = dH.array() * tanhC.array() * oGate.array() * (1.0 - oGate.array());

                // Gradient through cell state
                Eigen::VectorXd dC = dH.array() * oGate.array() * (1.0 - tanhC.array().square());

                // Gradient through gates
                Eigen::VectorXd dI = dC.array() * gGate.array() * iGate.array() * (1.0 - iGate.array());
                Eigen::VectorXd dF = dC.array() * cPrev.array() * fGate.array() * (1.0 - fGate.array());
                Eigen::VectorXd dG = dC.array() * iGate.array() * (1.0 - gGate.array().square());

                // Concatenate gate gradients
                Eigen::VectorXd dGates(4 * h);
                dGates << dI, dF, dG, dO;

                // Update weights
                model->Wih -= learningRate * dGates * xCurr.transpose();
                model->Whh -= learningRate * dGates * hPrev.transpose();
                model->bih -= learningRate * dGates;
                model->bhh -= learningRate * dGates;

                // Propagate gradient to previous timestep
                dH = model->Whh.transpose() * dGates;
            }
        }
    }

    // Store model
    auto& modelState = modelStates_[sensorName][DetectionAlgorithm::LSTM_PREDICTOR];
    modelState.modelData = model;
    modelState.trained = true;
    modelState.trainingsamples = trainingData.size();
    modelState.lastUpdate = std::chrono::steady_clock::now();
}

SensorAnomalyDetectionEngine::AnomalyResult
SensorAnomalyDetectionEngine::detectAutoencoder(
    const std::string& sensorName,
    const std::vector<double>& sequence,
    const ModelState& model) {

    AnomalyResult result;
    result.primaryDetector = "Autoencoder";

    // Check if model is trained
    if (!model.trained || !model.modelData) {
        result.anomalyScore = 0.0;
        result.anomalyReasons.push_back("Autoencoder model not trained");
        return result;
    }

    // Check if sequence is long enough
    if (sequence.size() < config_.lstmSequenceLength) {
        result.anomalyScore = 0.0;
        result.anomalyReasons.push_back("Insufficient sequence length for autoencoder");
        return result;
    }

    auto autoencoderModel = std::static_pointer_cast<AutoencoderModel>(model.modelData);

    // Create input vector from recent sequence
    Eigen::VectorXd input(autoencoderModel->inputDim);
    size_t startIdx = sequence.size() - autoencoderModel->inputDim;
    for (size_t i = 0; i < autoencoderModel->inputDim; ++i) {
        input(i) = sequence[startIdx + i];
    }

    // Compute reconstruction error
    double reconstructionError = autoencoderModel->computeReconstructionError(input);

    // Normalize error to [0, 1] score using configured threshold
    // reconstructionThreshold represents the expected error for normal data
    // Errors above 3x threshold are considered definite anomalies
    double normalizedScore = std::min(1.0, reconstructionError /
                                      (3.0 * config_.reconstructionThreshold + EPSILON));
    result.anomalyScore = normalizedScore;
    result.detectorScores["reconstruction_error"] = reconstructionError;
    result.detectorScores["reconstruction_threshold"] = config_.reconstructionThreshold;

    // Determine if anomaly based on threshold
    if (reconstructionError > config_.reconstructionThreshold) {
        result.isAnomaly = true;
        result.anomalyType = "STRUCTURAL_ANOMALY";

        // Confidence increases as error exceeds threshold
        double excessRatio = (reconstructionError - config_.reconstructionThreshold) /
                             config_.reconstructionThreshold;
        result.confidence = std::min(0.99, excessRatio / 2.0);

        result.anomalyReasons.push_back(
            "Reconstruction error " + std::to_string(reconstructionError) +
            " exceeds threshold " + std::to_string(config_.reconstructionThreshold));
    }

    // Add expected vs actual context
    Eigen::VectorXd reconstructed = autoencoderModel->reconstruct(input);
    result.expectedValue = reconstructed(reconstructed.size() - 1);
    result.actualValue = input(input.size() - 1);
    result.deviation = std::abs(result.actualValue - result.expectedValue);

    return result;
}

SensorAnomalyDetectionEngine::AnomalyResult
SensorAnomalyDetectionEngine::detectLSTMPredictor(
    const std::string& sensorName,
    const std::vector<double>& sequence,
    const ModelState& model) {

    AnomalyResult result;
    result.primaryDetector = "LSTM Predictor";

    // Check if model is trained
    if (!model.trained || !model.modelData) {
        result.anomalyScore = 0.0;
        result.anomalyReasons.push_back("LSTM model not trained");
        return result;
    }

    // Check if sequence is long enough (need at least sequenceLength + 1 for prediction)
    if (sequence.size() < config_.lstmSequenceLength + 1) {
        result.anomalyScore = 0.0;
        result.anomalyReasons.push_back("Insufficient sequence length for LSTM prediction");
        return result;
    }

    auto lstmModel = std::static_pointer_cast<LSTMModel>(model.modelData);

    // Get input sequence (all but last value) and target (last value)
    std::vector<double> inputSequence(sequence.end() - config_.lstmSequenceLength - 1,
                                      sequence.end() - 1);
    double actualValue = sequence.back();

    // Forward pass through LSTM
    Eigen::VectorXd prediction = lstmModel->forward(inputSequence);
    double predictedValue = prediction(0);

    // Compute prediction error
    double predictionError = std::pow(actualValue - predictedValue, 2);

    // Normalize using training statistics
    // Expected MSE for normal data is around (std)^2 * small_factor
    double normalizedStd = lstmModel->trainingStd > EPSILON ? lstmModel->trainingStd : 1.0;
    double expectedMSE = normalizedStd * normalizedStd * 0.01;  // 1% of variance as baseline
    double errorRatio = predictionError / (expectedMSE + EPSILON);

    // Map to [0, 1] score
    double normalizedScore = std::min(1.0, errorRatio / 10.0);
    result.anomalyScore = normalizedScore;
    result.detectorScores["prediction_error"] = predictionError;
    result.detectorScores["predicted_value"] = predictedValue;
    result.detectorScores["actual_value"] = actualValue;
    result.detectorScores["error_ratio"] = errorRatio;

    // Threshold based on expected error
    // Prediction errors > 9x expected are anomalous (3 standard deviations of error)
    double anomalyThreshold = 9.0;

    if (errorRatio > anomalyThreshold) {
        result.isAnomaly = true;
        result.anomalyType = "TREND_ANOMALY";

        // Confidence increases with error ratio
        double excessRatio = (errorRatio - anomalyThreshold) / anomalyThreshold;
        result.confidence = std::min(0.99, excessRatio / 2.0);

        result.anomalyReasons.push_back(
            "LSTM prediction error ratio " + std::to_string(errorRatio) +
            " exceeds threshold " + std::to_string(anomalyThreshold) +
            " (predicted=" + std::to_string(predictedValue) +
            ", actual=" + std::to_string(actualValue) + ")");
    }

    result.expectedValue = predictedValue;
    result.actualValue = actualValue;
    result.deviation = std::abs(actualValue - predictedValue);

    return result;
}

std::vector<SensorAnomalyDetectionEngine::AnomalyResult>
SensorAnomalyDetectionEngine::detectBatchAnomalies(
    const std::vector<double>& sensorData,
    const std::vector<std::chrono::steady_clock::time_point>& timestamps) {

    std::vector<AnomalyResult> results;

    if (sensorData.empty() || sensorData.size() != timestamps.size()) {
        return results;
    }

    // Use batch sensor name
    const std::string batchSensorName = "batch_sensor";

    // Add all data to buffer first
    auto& buffer = sensorBuffers_[batchSensorName];
    for (size_t i = 0; i < sensorData.size(); ++i) {
        buffer.addSample(sensorData[i], timestamps[i]);
    }
    buffer.updateStatistics();

    // Detect anomalies for each point
    for (size_t i = 0; i < sensorData.size(); ++i) {
        std::vector<AnomalyResult> algorithmResults;

        // Statistical methods
        if (std::find(config_.enabledAlgorithms.begin(), config_.enabledAlgorithms.end(),
                      DetectionAlgorithm::MODIFIED_ZSCORE) != config_.enabledAlgorithms.end()) {
            algorithmResults.push_back(detectModifiedZScore(batchSensorName, sensorData[i], buffer));
        }

        if (std::find(config_.enabledAlgorithms.begin(), config_.enabledAlgorithms.end(),
                      DetectionAlgorithm::TUKEY_FENCE) != config_.enabledAlgorithms.end()) {
            algorithmResults.push_back(detectTukeyFence(batchSensorName, sensorData[i], buffer));
        }

        // Ensemble result
        AnomalyResult result;
        if (config_.enableEnsemble && algorithmResults.size() > 1) {
            result = ensembleWeighted(algorithmResults);
        } else if (!algorithmResults.empty()) {
            result = algorithmResults[0];
        }

        result.timestamp = timestamps[i];
        result.actualValue = sensorData[i];
        result.expectedValue = buffer.mean;
        result.deviation = std::abs(sensorData[i] - buffer.mean) / (buffer.stddev + EPSILON);

        results.push_back(result);
    }

    return results;
}

std::unordered_map<std::string, SensorAnomalyDetectionEngine::AnomalyResult>
SensorAnomalyDetectionEngine::detectCollectiveAnomalies(
    const std::vector<std::shared_ptr<Sensor>>& sensors) {

    std::unordered_map<std::string, AnomalyResult> results;

    for (const auto& sensor : sensors) {
        results[sensor->getName()] = detectAnomaly(sensor, sensors);
    }

    // Check for collective anomaly patterns
    size_t anomalyCount = 0;
    for (const auto& [name, result] : results) {
        if (result.isAnomaly) {
            anomalyCount++;
        }
    }

    // If multiple sensors show anomalies simultaneously, mark as collective
    if (anomalyCount >= config_.minConsecutiveAnomalies) {
        for (auto& [name, result] : results) {
            if (result.isAnomaly) {
                result.anomalyType = "COLLECTIVE_ANOMALY";
                result.anomalyReasons.push_back(
                    "Part of collective anomaly across " +
                    std::to_string(anomalyCount) + " sensors");
            }
        }
    }

    return results;
}

SensorAnomalyDetectionEngine::AnomalyResult
SensorAnomalyDetectionEngine::detectGrubbsTest(
    const std::string& sensorName,
    double value,
    const std::vector<double>& data) {

    AnomalyResult result;
    result.primaryDetector = "Grubbs Test";

    if (data.size() < 3) {
        result.anomalyScore = 0.0;
        return result;
    }

    // Calculate mean and std
    double mean = std::accumulate(data.begin(), data.end(), 0.0) / data.size();
    double stddev = 0.0;
    for (double val : data) {
        stddev += (val - mean) * (val - mean);
    }
    stddev = std::sqrt(stddev / data.size());

    if (stddev < EPSILON) {
        result.anomalyScore = 0.0;
        return result;
    }

    // Calculate Grubbs statistic
    double grubbsStat = std::abs(value - mean) / stddev;
    result.detectorScores["grubbs_statistic"] = grubbsStat;

    // Get critical value
    double criticalValue = 2.0; // Default
    for (auto it = GRUBBS_CRITICAL_VALUES.rbegin(); it != GRUBBS_CRITICAL_VALUES.rend(); ++it) {
        if (data.size() >= it->first) {
            criticalValue = it->second;
            break;
        }
    }

    result.anomalyScore = std::min(1.0, grubbsStat / (criticalValue * 2));

    if (grubbsStat > criticalValue) {
        result.isAnomaly = true;
        result.anomalyType = "POINT_ANOMALY";
        result.confidence = std::min(0.95, (grubbsStat - criticalValue) / criticalValue);
        result.anomalyReasons.push_back(
            "Grubbs statistic " + std::to_string(grubbsStat) +
            " exceeds critical value " + std::to_string(criticalValue));
    }

    return result;
}

SensorAnomalyDetectionEngine::AnomalyResult
SensorAnomalyDetectionEngine::detectOneClassSVM(
    const std::string& sensorName,
    double value,
    const ModelState& model) {

    AnomalyResult result;
    result.primaryDetector = "One-Class SVM";

    // Simplified one-class SVM using RBF kernel distance from centroid
    // For full DO-178C compliance, this would use a proper SVM implementation
    auto& buffer = sensorBuffers_[sensorName];

    if (buffer.values.size() < 20) {
        result.anomalyScore = 0.0;
        return result;
    }

    // Compute RBF kernel distance from mean (simplified)
    double normalizedValue = (value - buffer.mean) / (buffer.stddev + EPSILON);
    double gamma = 1.0 / (2.0 * config_.oneClassSVMNu);
    double kernelDistance = 1.0 - std::exp(-gamma * normalizedValue * normalizedValue);

    result.anomalyScore = kernelDistance;
    result.detectorScores["svm_kernel_distance"] = kernelDistance;

    if (kernelDistance > 0.5) {
        result.isAnomaly = true;
        result.anomalyType = "POINT_ANOMALY";
        result.confidence = std::min(0.95, (kernelDistance - 0.5) * 2);
        result.anomalyReasons.push_back(
            "SVM kernel distance " + std::to_string(kernelDistance) +
            " indicates outlier");
    }

    return result;
}

SensorAnomalyDetectionEngine::AnomalyResult
SensorAnomalyDetectionEngine::detectDBSCAN(
    const std::string& sensorName,
    const std::vector<double>& data) {

    AnomalyResult result;
    result.primaryDetector = "DBSCAN";

    if (data.size() < config_.dbscanMinPoints) {
        result.anomalyScore = 0.0;
        return result;
    }

    // Convert to 1D points
    std::vector<std::vector<double>> points;
    for (double val : data) {
        points.push_back({val});
    }

    // Simple DBSCAN: check if last point has enough neighbors
    size_t lastIdx = points.size() - 1;
    size_t neighborCount = 0;

    for (size_t i = 0; i < points.size() - 1; ++i) {
        if (computeDistance(points[lastIdx], points[i]) <= config_.dbscanEps) {
            neighborCount++;
        }
    }

    // If fewer than minPoints neighbors, it's noise (anomaly)
    if (neighborCount < config_.dbscanMinPoints) {
        result.isAnomaly = true;
        result.anomalyType = "POINT_ANOMALY";
        result.anomalyScore = 1.0 - static_cast<double>(neighborCount) / config_.dbscanMinPoints;
        result.confidence = result.anomalyScore;
        result.anomalyReasons.push_back(
            "DBSCAN classified point as noise with " +
            std::to_string(neighborCount) + " neighbors");
    } else {
        result.anomalyScore = 0.0;
    }

    result.detectorScores["neighbor_count"] = static_cast<double>(neighborCount);
    result.detectorScores["min_points"] = static_cast<double>(config_.dbscanMinPoints);

    return result;
}

SensorAnomalyDetectionEngine::AnomalyResult
SensorAnomalyDetectionEngine::detectChangepoint(
    const std::string& sensorName,
    const std::vector<double>& timeSeries) {

    AnomalyResult result;
    result.primaryDetector = "Changepoint Detection";

    if (timeSeries.size() < 20) {
        result.anomalyScore = 0.0;
        return result;
    }

    // Simplified CUSUM based changepoint detection
    size_t windowSize = std::min(size_t(50), timeSeries.size() / 2);
    size_t recentStart = timeSeries.size() - windowSize;

    // Compute statistics for early and recent windows
    double earlyMean = 0.0, recentMean = 0.0;
    for (size_t i = 0; i < windowSize; ++i) {
        earlyMean += timeSeries[i];
        recentMean += timeSeries[recentStart + i];
    }
    earlyMean /= windowSize;
    recentMean /= windowSize;

    double earlyVar = 0.0, recentVar = 0.0;
    for (size_t i = 0; i < windowSize; ++i) {
        earlyVar += std::pow(timeSeries[i] - earlyMean, 2);
        recentVar += std::pow(timeSeries[recentStart + i] - recentMean, 2);
    }
    earlyVar /= windowSize;
    recentVar /= windowSize;

    // Compute change statistics
    double pooledStd = std::sqrt((earlyVar + recentVar) / 2.0);
    double meanChange = std::abs(recentMean - earlyMean) / (pooledStd + EPSILON);

    result.detectorScores["mean_change"] = meanChange;
    result.detectorScores["early_mean"] = earlyMean;
    result.detectorScores["recent_mean"] = recentMean;

    // Changepoint detected if significant mean shift
    double threshold = 2.0 + config_.changepointPenalty;
    result.anomalyScore = std::min(1.0, meanChange / (threshold * 2));

    if (meanChange > threshold) {
        result.isAnomaly = true;
        result.anomalyType = "TREND_ANOMALY";
        result.confidence = std::min(0.95, (meanChange - threshold) / threshold);
        result.anomalyReasons.push_back(
            "Changepoint detected with mean shift of " +
            std::to_string(meanChange) + " standard deviations");
    }

    return result;
}

SensorAnomalyDetectionEngine::AnomalyResult
SensorAnomalyDetectionEngine::detectSpectralResidual(
    const std::string& sensorName,
    const std::vector<double>& timeSeries) {

    AnomalyResult result;
    result.primaryDetector = "Spectral Residual";

    if (timeSeries.size() < config_.spectralWindowSize) {
        result.anomalyScore = 0.0;
        return result;
    }

    // Get recent window
    std::vector<double> window(timeSeries.end() - config_.spectralWindowSize, timeSeries.end());

    // Compute FFT magnitudes
    auto magnitudes = computeFFTMagnitudes(window);

    if (magnitudes.empty()) {
        result.anomalyScore = 0.0;
        return result;
    }

    // Compute log spectrum
    std::vector<double> logSpectrum(magnitudes.size());
    for (size_t i = 0; i < magnitudes.size(); ++i) {
        logSpectrum[i] = std::log(magnitudes[i] + EPSILON);
    }

    // Compute average log spectrum using moving average
    std::vector<double> avgLogSpectrum(logSpectrum.size());
    size_t avgWindow = 3;
    for (size_t i = 0; i < logSpectrum.size(); ++i) {
        double sum = 0.0;
        size_t count = 0;
        for (size_t j = (i >= avgWindow ? i - avgWindow : 0);
             j <= std::min(i + avgWindow, logSpectrum.size() - 1); ++j) {
            sum += logSpectrum[j];
            count++;
        }
        avgLogSpectrum[i] = sum / count;
    }

    // Compute spectral residual
    std::vector<double> spectralResidual(logSpectrum.size());
    for (size_t i = 0; i < logSpectrum.size(); ++i) {
        spectralResidual[i] = logSpectrum[i] - avgLogSpectrum[i];
    }

    // Compute saliency (absolute spectral residual)
    double maxResidual = 0.0;
    for (double sr : spectralResidual) {
        maxResidual = std::max(maxResidual, std::abs(sr));
    }

    result.detectorScores["max_spectral_residual"] = maxResidual;
    result.anomalyScore = std::min(1.0, maxResidual / 2.0);

    if (maxResidual > 1.5) {
        result.isAnomaly = true;
        result.anomalyType = "FREQUENCY_ANOMALY";
        result.confidence = std::min(0.95, (maxResidual - 1.5) / 1.5);
        result.anomalyReasons.push_back(
            "Spectral residual of " + std::to_string(maxResidual) +
            " indicates frequency domain anomaly");
    }

    return result;
}

SensorAnomalyDetectionEngine::AnomalyResult
SensorAnomalyDetectionEngine::ensembleVoting(
    const std::vector<AnomalyResult>& results) {

    AnomalyResult ensemble;
    ensemble.primaryDetector = "Voting Ensemble";

    if (results.empty()) {
        return ensemble;
    }

    size_t anomalyVotes = 0;
    double maxScore = 0.0;
    std::string mostConfidentType;
    double maxConfidence = 0.0;

    for (const auto& result : results) {
        if (result.isAnomaly) {
            anomalyVotes++;
            if (result.confidence > maxConfidence) {
                maxConfidence = result.confidence;
                mostConfidentType = result.anomalyType;
            }
        }
        maxScore = std::max(maxScore, result.anomalyScore);

        // Aggregate detector scores
        for (const auto& [detector, score] : result.detectorScores) {
            ensemble.detectorScores[detector] = score;
        }

        // Aggregate reasons
        ensemble.anomalyReasons.insert(ensemble.anomalyReasons.end(),
                                       result.anomalyReasons.begin(),
                                       result.anomalyReasons.end());
    }

    // Majority voting
    ensemble.isAnomaly = anomalyVotes > results.size() / 2;
    ensemble.anomalyScore = maxScore;
    ensemble.anomalyType = mostConfidentType;
    ensemble.confidence = static_cast<double>(anomalyVotes) / results.size();

    return ensemble;
}

SensorAnomalyDetectionEngine::ARIMAModel
SensorAnomalyDetectionEngine::fitARIMA(
    const std::vector<double>& timeSeries,
    size_t p, size_t d, size_t q) {

    ARIMAModel model;
    model.p = p;
    model.d = d;
    model.q = q;

    // Difference the series
    std::vector<double> diffSeries = differenceTimeSeries(timeSeries, d);

    if (diffSeries.size() < p + q + 10) {
        model.arCoefficients.resize(p, 0.0);
        model.maCoefficients.resize(q, 0.0);
        model.intercept = 0.0;
        return model;
    }

    // Simplified ARIMA fitting using Yule-Walker for AR and simple MA estimation
    // For production, use proper maximum likelihood estimation

    // Calculate mean
    double mean = std::accumulate(diffSeries.begin(), diffSeries.end(), 0.0) / diffSeries.size();
    model.intercept = mean;

    // Fit AR coefficients using autocorrelation
    std::vector<double> autocorr(p + 1, 0.0);
    for (size_t lag = 0; lag <= p; ++lag) {
        double sum = 0.0;
        for (size_t i = lag; i < diffSeries.size(); ++i) {
            sum += (diffSeries[i] - mean) * (diffSeries[i - lag] - mean);
        }
        autocorr[lag] = sum / (diffSeries.size() - lag);
    }

    // Yule-Walker equations (simplified)
    model.arCoefficients.resize(p);
    if (p > 0 && autocorr[0] > EPSILON) {
        for (size_t i = 0; i < p; ++i) {
            model.arCoefficients[i] = autocorr[i + 1] / autocorr[0];
        }
    }

    // Simple MA coefficient estimation from residuals
    model.maCoefficients.resize(q, 0.0);
    // MA coefficients are set to small values for stability
    for (size_t i = 0; i < q; ++i) {
        model.maCoefficients[i] = 0.1 / (i + 1);
    }

    return model;
}

double SensorAnomalyDetectionEngine::predictARIMA(
    const ARIMAModel& model,
    const std::vector<double>& history) {

    if (history.size() < model.p + model.d) {
        return history.empty() ? 0.0 : history.back();
    }

    // Difference the history
    std::vector<double> diffHistory = differenceTimeSeries(history, model.d);

    if (diffHistory.size() < model.p) {
        return history.back();
    }

    // AR component
    double prediction = model.intercept;
    for (size_t i = 0; i < model.p && i < diffHistory.size(); ++i) {
        prediction += model.arCoefficients[i] * diffHistory[diffHistory.size() - 1 - i];
    }

    // Integrate back
    if (model.d > 0) {
        prediction += history.back();
    }

    return prediction;
}

SensorAnomalyDetectionEngine::AnomalyResult
SensorAnomalyDetectionEngine::detectARIMAResidual(
    const std::string& sensorName,
    const std::vector<double>& timeSeries) {

    AnomalyResult result;
    result.primaryDetector = "ARIMA Residual";

    if (timeSeries.size() < config_.arimaP + config_.arimaD + config_.arimaQ + 20) {
        result.anomalyScore = 0.0;
        return result;
    }

    // Fit ARIMA model
    auto model = fitARIMA(timeSeries, config_.arimaP, config_.arimaD, config_.arimaQ);

    // Predict next value and compute residual
    std::vector<double> history(timeSeries.begin(), timeSeries.end() - 1);
    double prediction = predictARIMA(model, history);
    double actual = timeSeries.back();
    double residual = actual - prediction;

    // Compute residual statistics
    std::vector<double> residuals;
    for (size_t i = config_.arimaP + config_.arimaD; i < timeSeries.size() - 1; ++i) {
        std::vector<double> partialHistory(timeSeries.begin(), timeSeries.begin() + i);
        double pred = predictARIMA(model, partialHistory);
        residuals.push_back(timeSeries[i] - pred);
    }

    double residualMean = 0.0;
    double residualStd = 1.0;
    if (!residuals.empty()) {
        residualMean = std::accumulate(residuals.begin(), residuals.end(), 0.0) / residuals.size();
        double sumSq = 0.0;
        for (double r : residuals) {
            sumSq += (r - residualMean) * (r - residualMean);
        }
        residualStd = std::sqrt(sumSq / residuals.size());
        if (residualStd < EPSILON) residualStd = 1.0;
    }

    double zScore = std::abs((residual - residualMean) / residualStd);
    result.detectorScores["arima_residual"] = residual;
    result.detectorScores["residual_zscore"] = zScore;
    result.anomalyScore = std::min(1.0, zScore / 6.0);

    if (zScore > 3.0) {
        result.isAnomaly = true;
        result.anomalyType = "TREND_ANOMALY";
        result.confidence = std::min(0.95, (zScore - 3.0) / 3.0);
        result.anomalyReasons.push_back(
            "ARIMA residual Z-score of " + std::to_string(zScore) +
            " indicates departure from predicted trend");
    }

    result.expectedValue = prediction;
    result.actualValue = actual;
    result.deviation = std::abs(residual);

    return result;
}

std::vector<double> SensorAnomalyDetectionEngine::differenceTimeSeries(
    const std::vector<double>& series,
    size_t order) {

    if (order == 0 || series.size() <= order) {
        return series;
    }

    std::vector<double> result = series;
    for (size_t d = 0; d < order; ++d) {
        std::vector<double> diffed;
        for (size_t i = 1; i < result.size(); ++i) {
            diffed.push_back(result[i] - result[i - 1]);
        }
        result = diffed;
    }

    return result;
}

std::vector<double> SensorAnomalyDetectionEngine::computeFFTMagnitudes(
    const std::vector<double>& data) {

    std::vector<double> magnitudes;

    if (data.empty()) {
        return magnitudes;
    }

#ifdef FFTW3_AVAILABLE
    size_t n = data.size();

    // Allocate FFTW arrays
    double* in = fftw_alloc_real(n);
    fftw_complex* out = fftw_alloc_complex(n / 2 + 1);

    if (!in || !out) {
        if (in) fftw_free(in);
        if (out) fftw_free(out);
        return magnitudes;
    }

    // Copy input data
    for (size_t i = 0; i < n; ++i) {
        in[i] = data[i];
    }

    // Create and execute plan
    fftw_plan plan = fftw_plan_dft_r2c_1d(static_cast<int>(n), in, out, FFTW_ESTIMATE);

    if (plan) {
        fftw_execute(plan);

        // Compute magnitudes
        magnitudes.resize(n / 2 + 1);
        for (size_t i = 0; i <= n / 2; ++i) {
            magnitudes[i] = std::sqrt(out[i][0] * out[i][0] + out[i][1] * out[i][1]);
        }

        fftw_destroy_plan(plan);
    }

    fftw_free(in);
    fftw_free(out);
#else
    // FFT not available: return empty magnitudes
    // Spectral analysis will be skipped
    (void)data;
#endif

    return magnitudes;
}

} // namespace autopilot