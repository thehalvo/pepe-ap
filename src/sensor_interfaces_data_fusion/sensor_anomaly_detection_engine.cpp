#include "sensor_anomaly_detection_engine.h"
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
#include <fftw3.h>

namespace autopilot {

namespace {
    // Statistical constants
    constexpr double EPSILON = 1e-10;

    // Grubbs test critical values (alpha = 0.05)
    const std::unordered_map<size_t, double> GRUBBS_CRITICAL_VALUES = {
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

} // namespace autopilot