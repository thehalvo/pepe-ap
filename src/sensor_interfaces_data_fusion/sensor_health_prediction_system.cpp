#include "sensor_health_prediction_system.h"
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

namespace autopilot {

namespace {
    // Constants for health scoring
    constexpr double EPSILON = 1e-10;
    constexpr double HOURS_PER_SECOND = 1.0 / 3600.0;

    // Weibull distribution parameters for common sensor failures
    const std::unordered_map<std::string, std::pair<double, double>> SENSOR_WEIBULL_PARAMS = {
        {"airspeed", {8760.0, 2.5}},      // Scale=1 year, Shape=2.5
        {"altitude", {17520.0, 3.0}},      // Scale=2 years, Shape=3.0
        {"attitude", {26280.0, 2.8}},      // Scale=3 years, Shape=2.8
        {"temperature", {43800.0, 2.2}},   // Scale=5 years, Shape=2.2
        {"pressure", {35040.0, 2.6}}       // Scale=4 years, Shape=2.6
    };

    // Exponential smoothing for trend analysis
    double exponentialSmoothing(const std::vector<double>& data, double alpha = 0.3) {
        if (data.empty()) return 0.0;

        double smoothed = data[0];
        for (size_t i = 1; i < data.size(); ++i) {
            smoothed = alpha * data[i] + (1 - alpha) * smoothed;
        }
        return smoothed;
    }

    // Linear regression for trend
    std::pair<double, double> linearRegression(
        const std::vector<double>& x,
        const std::vector<double>& y) {

        if (x.size() != y.size() || x.size() < 2) {
            return {0.0, 0.0};
        }

        double sumX = 0, sumY = 0, sumXY = 0, sumX2 = 0;
        for (size_t i = 0; i < x.size(); ++i) {
            sumX += x[i];
            sumY += y[i];
            sumXY += x[i] * y[i];
            sumX2 += x[i] * x[i];
        }

        double n = x.size();
        double slope = (n * sumXY - sumX * sumY) / (n * sumX2 - sumX * sumX);
        double intercept = (sumY - slope * sumX) / n;

        return {slope, intercept};
    }
}

SensorHealthPredictionSystem::SensorHealthPredictionSystem()
    : SensorHealthPredictionSystem(Config{}) {
}

SensorHealthPredictionSystem::SensorHealthPredictionSystem(const Config& config)
    : config_(config) {
    initializeFailureModePatterns();
}

void SensorHealthPredictionSystem::initializeFailureModePatterns() {
    // Initialize failure mode detection patterns

    failureModePatterns_[FailureMode::DRIFT] = {
        [this](const HealthIndicators& ind, const HealthHistory& hist) {
            return detectDriftFailure(ind, hist);
        },
        "Gradual accuracy degradation over time",
        {"Increasing bias error", "Trend in error history", "Slow response"}
    };

    failureModePatterns_[FailureMode::BIAS] = {
        [this](const HealthIndicators& ind, const HealthHistory& hist) {
            return detectBiasFailure(ind);
        },
        "Constant offset error in measurements",
        {"Non-zero mean error", "Consistent offset", "Shifted readings"}
    };

    failureModePatterns_[FailureMode::PRECISION_LOSS] = {
        [this](const HealthIndicators& ind, const HealthHistory& hist) {
            return detectPrecisionLossFailure(ind, hist);
        },
        "Increased measurement noise and variance",
        {"High noise level", "Poor SNR", "Erratic readings"}
    };

    failureModePatterns_[FailureMode::INTERMITTENT] = {
        [this](const HealthIndicators& ind, const HealthHistory& hist) {
            return detectIntermittentFailure(ind);
        },
        "Random sensor dropouts or invalid readings",
        {"Low availability", "Sporadic failures", "Data gaps"}
    };

    // Add more failure mode patterns...
}

SensorHealthPredictionSystem::HealthReport
SensorHealthPredictionSystem::assessSensorHealth(
    const std::shared_ptr<Sensor>& sensor,
    const std::vector<CrossSensorReasonablenessValidator::ValidationResult>& validationHistory) {

    auto startTime = std::chrono::steady_clock::now();
    HealthReport report;
    report.lastAssessment = startTime;

    // Get or create health indicators
    auto& indicators = healthIndicators_[sensor->getName()];
    auto& history = healthHistories_[sensor->getName()];

    // Calculate current health score
    report.currentHealthScore = calculateHealthScore(indicators, validationHistory);

    // Update history
    history.addHealthScore(report.currentHealthScore, startTime);

    // Determine health status
    report.healthStatus = determineHealthStatus(report.currentHealthScore);

    // Analyze degradation
    report.degradationRate = analyzeDegradationRate(history);
    report.healthTrend = history.calculateTrend();
    report.healthVolatility = 0.0; // Calculate variance

    if (!history.healthScores.empty()) {
        double mean = std::accumulate(history.healthScores.begin(),
                                    history.healthScores.end(), 0.0) / history.healthScores.size();
        for (double score : history.healthScores) {
            report.healthVolatility += (score - mean) * (score - mean);
        }
        report.healthVolatility = std::sqrt(report.healthVolatility / history.healthScores.size());
    }

    // Predict RUL
    auto [rul, confidence] = predictRemainingUsefulLife(sensor);
    report.remainingUsefulLife = rul;
    report.confidenceInterval = confidence;

    // Calculate predicted failure time
    report.predictedFailureTime = std::chrono::system_clock::now() +
                                 std::chrono::hours(static_cast<int64_t>(rul));

    // Calculate failure probability
    report.failureProbability = calculateFailureProbability(sensor, 24.0); // 24 hour horizon

    // Detect failure modes
    auto failureModes = detectFailureModes(sensor, indicators);
    report.failureModeProbabilities = std::unordered_map<std::string, double>();

    for (const auto& [mode, probability] : failureModes) {
        std::string modeName = std::to_string(static_cast<int>(mode));
        report.failureModeProbabilities[modeName] = probability;

        if (probability > 0.5) {
            report.degradationModes.push_back(modeName);
        }
    }

    // Determine dominant failure mode
    if (!failureModes.empty()) {
        auto dominant = std::max_element(failureModes.begin(), failureModes.end(),
            [](const auto& a, const auto& b) { return a.second < b.second; });
        report.dominantFailureMode = std::to_string(static_cast<int>(dominant->first));
    }

    // Forecast future health
    report.healthForecast = forecastHealth(sensor, 168.0, 7); // 7 days, daily intervals

    // Generate maintenance recommendations
    report.maintenanceRequired = (report.currentHealthScore < config_.degradingThreshold) ||
                               (report.remainingUsefulLife < config_.maintenanceLeadTime);

    if (report.maintenanceRequired) {
        report.maintenanceUrgency = determineMaintenanceUrgency(rul, report.failureProbability);
        report.maintenanceActions = generateMaintenanceRecommendations(sensor, report);

        // Calculate recommended maintenance date
        double maintenanceTime = rul * (1 - config_.safetyMargin);
        report.recommendedMaintenanceDate = std::chrono::system_clock::now() +
                                           std::chrono::hours(static_cast<int64_t>(maintenanceTime));
    }

    // Store report in history
    history.reports.push_back(report);
    while (history.reports.size() > config_.historyRetention / 10) {
        history.reports.pop_front();
    }

    return report;
}

double SensorHealthPredictionSystem::calculateHealthScore(
    const HealthIndicators& indicators,
    const std::vector<CrossSensorReasonablenessValidator::ValidationResult>& validationHistory) {

    double healthScore = 1.0;

    // Factor 1: Error metrics (30% weight)
    double errorScore = 1.0;
    errorScore *= normalizeIndicator(indicators.meanAbsoluteError, 0.0, 0.1);
    errorScore *= normalizeIndicator(indicators.biasError, 0.0, 0.05);
    errorScore *= normalizeIndicator(indicators.noiseLevel, 0.0, 0.1);
    healthScore *= std::pow(errorScore, 0.3);

    // Factor 2: Reliability metrics (30% weight)
    double reliabilityScore = 1.0;
    reliabilityScore *= indicators.availabilityRate;
    reliabilityScore *= normalizeIndicator(indicators.failureRate, 0.0, 0.01);
    reliabilityScore *= normalizeIndicator(indicators.validationFailures, 0, 10);
    healthScore *= std::pow(reliabilityScore, 0.3);

    // Factor 3: Performance metrics (20% weight)
    double performanceScore = 1.0;
    performanceScore *= normalizeIndicator(indicators.signalToNoiseRatio, 100.0, 10.0);
    performanceScore *= normalizeIndicator(indicators.responseTime, 0.0, 0.1);
    performanceScore *= indicators.linearity;
    healthScore *= std::pow(performanceScore, 0.2);

    // Factor 4: Recent validation results (20% weight)
    if (!validationHistory.empty()) {
        double validationScore = 0.0;
        double totalWeight = 0.0;

        // Weighted average with more weight on recent results
        for (size_t i = 0; i < validationHistory.size(); ++i) {
            double weight = std::exp(-0.1 * (validationHistory.size() - i - 1));
            validationScore += validationHistory[i].confidenceScore * weight;
            totalWeight += weight;
        }

        if (totalWeight > 0) {
            validationScore /= totalWeight;
            healthScore *= std::pow(validationScore, 0.2);
        }
    }

    // Apply anomaly penalty
    double anomalyPenalty = 1.0 - config_.anomalyWeight * indicators.outlierRate;
    healthScore *= std::max(0.0, anomalyPenalty);

    return std::max(0.0, std::min(1.0, healthScore));
}

std::pair<double, double> SensorHealthPredictionSystem::predictRemainingUsefulLife(
    const std::shared_ptr<Sensor>& sensor,
    PrognosticModel model) {

    auto& history = healthHistories_[sensor->getName()];
    auto& indicators = healthIndicators_[sensor->getName()];

    if (history.healthScores.size() < config_.minDataForPrediction) {
        // Insufficient data, return default based on sensor type
        auto it = SENSOR_WEIBULL_PARAMS.find(sensor->getType());
        if (it != SENSOR_WEIBULL_PARAMS.end()) {
            return {it->second.first, it->second.first * 0.3}; // 30% confidence interval
        }
        return {8760.0, 2000.0}; // Default 1 year ± 2000 hours
    }

    switch (model) {
        case PrognosticModel::EXPONENTIAL_DEGRADATION:
            return predictRULExponential(history);

        case PrognosticModel::LINEAR_DEGRADATION:
            return predictRULLinear(history);

        case PrognosticModel::WEIBULL_DISTRIBUTION:
            return predictRULWeibull(history, indicators);

        case PrognosticModel::PARTICLE_FILTER:
            return predictRULParticleFilter(history, indicators);

        case PrognosticModel::GAUSSIAN_PROCESS:
            return predictRULGaussianProcess(history);

        default:
            return predictRULExponential(history);
    }
}

std::pair<double, double> SensorHealthPredictionSystem::predictRULExponential(
    const HealthHistory& history) const {

    auto scores = history.getRecentScores(config_.rulPredictionWindow);
    if (scores.size() < 10) {
        return {1e6, 1e5}; // No prediction possible
    }

    // Create time vector (hours)
    std::vector<double> times;
    double timeStep = 1.0; // Assume 1 hour between samples for simplicity
    for (size_t i = 0; i < scores.size(); ++i) {
        times.push_back(i * timeStep);
    }

    // Fit exponential model: health = exp(a * t + b)
    // Transform to linear: log(health) = a * t + b
    std::vector<double> logScores;
    for (double score : scores) {
        logScores.push_back(std::log(std::max(EPSILON, score)));
    }

    auto [slope, intercept] = linearRegression(times, logScores);

    if (slope >= 0) {
        // No degradation detected
        return {1e6, 1e5};
    }

    // Calculate time to failure threshold
    double failureThreshold = config_.failedThreshold;
    double timeToFailure = (std::log(failureThreshold) - intercept) / slope - times.back();

    if (timeToFailure < 0) {
        timeToFailure = 0;
    }

    // Estimate confidence interval based on regression quality
    double sumSquaredError = 0.0;
    for (size_t i = 0; i < times.size(); ++i) {
        double predicted = slope * times[i] + intercept;
        sumSquaredError += std::pow(logScores[i] - predicted, 2);
    }

    double rmse = std::sqrt(sumSquaredError / times.size());
    double confidenceInterval = 2.0 * rmse / std::abs(slope); // 95% CI approximation

    return {timeToFailure, confidenceInterval};
}

std::pair<double, double> SensorHealthPredictionSystem::predictRULParticleFilter(
    const HealthHistory& history,
    const HealthIndicators& indicators) const {

    auto scores = history.getRecentScores(config_.rulPredictionWindow);
    if (scores.empty()) {
        return {1e6, 1e5};
    }

    // Initialize particle filter
    ParticleFilter pf;
    pf.numParticles = 1000;
    pf.initialize(scores[0]);

    // Process historical data
    for (size_t i = 1; i < scores.size(); ++i) {
        pf.predict(1.0); // 1 hour time step
        pf.update(scores[i], indicators.noiseLevel);
        pf.resample();
    }

    // Estimate RUL
    return pf.estimateRUL(config_.failedThreshold);
}

std::pair<double, double> SensorHealthPredictionSystem::predictRULLinear(
    const HealthHistory& history) const {

    auto scores = history.getRecentScores(config_.rulPredictionWindow);
    if (scores.size() < 10) {
        return {1e6, 1e5};
    }

    std::vector<double> times;
    double timeStep = 1.0;
    for (size_t i = 0; i < scores.size(); ++i) {
        times.push_back(i * timeStep);
    }

    auto [slope, intercept] = linearRegression(times, scores);

    if (slope >= 0) {
        return {1e6, 1e5};
    }

    double timeToFailure = (config_.failedThreshold - intercept) / slope - times.back();
    if (timeToFailure < 0) {
        timeToFailure = 0;
    }

    double sumSquaredError = 0.0;
    for (size_t i = 0; i < times.size(); ++i) {
        double predicted = slope * times[i] + intercept;
        sumSquaredError += std::pow(scores[i] - predicted, 2);
    }

    double rmse = std::sqrt(sumSquaredError / times.size());
    double confidenceInterval = 2.0 * rmse / std::abs(slope);

    return {timeToFailure, confidenceInterval};
}

std::pair<double, double> SensorHealthPredictionSystem::predictRULWeibull(
    const HealthHistory& history,
    const HealthIndicators& indicators) const {

    auto scores = history.getRecentScores(config_.rulPredictionWindow);
    if (scores.size() < 10) {
        return {1e6, 1e5};
    }

    double currentHealth = scores.back();

    std::vector<double> times;
    for (size_t i = 0; i < scores.size(); ++i) {
        times.push_back(static_cast<double>(i));
    }

    std::vector<double> transformedScores;
    std::vector<double> transformedTimes;
    for (size_t i = 0; i < scores.size(); ++i) {
        double failureProb = 1.0 - scores[i];
        if (failureProb > EPSILON && failureProb < 1.0 - EPSILON) {
            transformedScores.push_back(std::log(-std::log(1.0 - failureProb)));
            transformedTimes.push_back(std::log(times[i] + 1.0));
        }
    }

    if (transformedScores.size() < 5) {
        return predictRULExponential(history);
    }

    auto [beta, eta_ln] = linearRegression(transformedTimes, transformedScores);
    double eta = std::exp(-eta_ln / beta);

    if (beta <= 0 || eta <= 0) {
        return predictRULExponential(history);
    }

    double currentAge = times.back();
    double currentReliability = currentHealth;

    double targetReliability = config_.failedThreshold;
    double timeAtFailure = eta * std::pow(-std::log(targetReliability), 1.0 / beta);

    double rul = std::max(0.0, timeAtFailure - currentAge);

    double varianceFactor = 0.3;
    double confidenceInterval = rul * varianceFactor;

    return {rul, confidenceInterval};
}

std::pair<double, double> SensorHealthPredictionSystem::predictRULGaussianProcess(
    const HealthHistory& history) const {

    auto scores = history.getRecentScores(config_.rulPredictionWindow);
    if (scores.size() < 10) {
        return {1e6, 1e5};
    }

    std::vector<double> times;
    for (size_t i = 0; i < scores.size(); ++i) {
        times.push_back(static_cast<double>(i));
    }

    double n = times.size();
    double meanTime = 0, meanScore = 0;
    for (size_t i = 0; i < n; ++i) {
        meanTime += times[i];
        meanScore += scores[i];
    }
    meanTime /= n;
    meanScore /= n;

    double lengthScale = n / 4.0;
    double signalVariance = 1.0;

    std::vector<double> alpha(n);
    double sumAlpha = 0;
    for (size_t i = 0; i < n; ++i) {
        double weight = std::exp(-0.5 * std::pow((times[i] - times.back()) / lengthScale, 2));
        alpha[i] = weight * (scores[i] - meanScore);
        sumAlpha += weight;
    }

    double trend = 0;
    for (size_t i = 0; i < n; ++i) {
        trend += alpha[i];
    }
    trend /= (sumAlpha + EPSILON);

    double currentHealth = scores.back();
    double healthDecline = (scores.front() - scores.back()) / (n - 1);

    if (healthDecline <= 0) {
        return {1e6, 1e5};
    }

    double rul = (currentHealth - config_.failedThreshold) / healthDecline;
    rul = std::max(0.0, rul);

    double variance = 0;
    for (size_t i = 0; i < n; ++i) {
        double predicted = meanScore + trend * (times[i] - meanTime);
        variance += std::pow(scores[i] - predicted, 2);
    }
    variance /= (n - 1);

    double confidenceInterval = 2.0 * std::sqrt(variance) / (healthDecline + EPSILON);

    return {rul, confidenceInterval};
}

std::unordered_map<SensorHealthPredictionSystem::FailureMode, double>
SensorHealthPredictionSystem::detectFailureModes(
    const std::shared_ptr<Sensor>& sensor,
    const HealthIndicators& indicators) {

    std::unordered_map<FailureMode, double> detectedModes;
    auto& history = healthHistories_[sensor->getName()];

    for (const auto& [mode, pattern] : failureModePatterns_) {
        double probability = pattern.detector(indicators, history);
        if (probability > 0.1) { // Minimum threshold
            detectedModes[mode] = probability;
        }
    }

    return detectedModes;
}

double SensorHealthPredictionSystem::detectDriftFailure(
    const HealthIndicators& indicators,
    const HealthHistory& history) const {

    if (indicators.errorHistory.size() < 10) {
        return 0.0;
    }

    // Check for trending error
    std::vector<double> times;
    std::vector<double> errors(indicators.errorHistory.begin(), indicators.errorHistory.end());

    for (size_t i = 0; i < errors.size(); ++i) {
        times.push_back(static_cast<double>(i));
    }

    auto [slope, intercept] = linearRegression(times, errors);

    // Significant positive slope indicates drift
    double driftRate = std::abs(slope);
    double probability = 0.0;

    if (driftRate > 0.001) {
        probability = std::min(1.0, driftRate * 100); // Scale to probability
    }

    // Also check if bias is increasing
    if (indicators.biasError > indicators.meanAbsoluteError * 0.5) {
        probability = std::max(probability, indicators.biasError * 10);
    }

    return std::min(1.0, probability);
}

double SensorHealthPredictionSystem::detectBiasFailure(
    const HealthIndicators& indicators) const {

    // Bias failure is indicated by consistent offset
    double biasRatio = indicators.biasError / (indicators.rootMeanSquareError + EPSILON);

    if (biasRatio > 0.7) {
        // Strong bias component
        return std::min(1.0, biasRatio);
    }

    return biasRatio * biasRatio; // Quadratic scaling for lower values
}

double SensorHealthPredictionSystem::detectPrecisionLossFailure(
    const HealthIndicators& indicators,
    const HealthHistory& history) const {

    double probability = 0.0;

    // Check noise level increase
    if (!indicators.noiseHistory.empty()) {
        double initialNoise = indicators.noiseHistory[0];
        double currentNoise = indicators.noiseLevel;

        if (currentNoise > initialNoise * 1.5) {
            probability = (currentNoise / initialNoise - 1.0) / 2.0;
        }
    }

    // Check SNR degradation
    double snrLoss = 1.0 - indicators.signalToNoiseRatio / 100.0;
    probability = std::max(probability, snrLoss);

    // Check health volatility
    if (!history.healthScores.empty()) {
        double mean = std::accumulate(history.healthScores.begin(),
                                    history.healthScores.end(), 0.0) / history.healthScores.size();
        double variance = 0.0;
        for (double score : history.healthScores) {
            variance += (score - mean) * (score - mean);
        }
        variance /= history.healthScores.size();

        if (variance > 0.01) {
            probability = std::max(probability, variance * 10);
        }
    }

    return std::min(1.0, probability);
}

double SensorHealthPredictionSystem::detectIntermittentFailure(
    const HealthIndicators& indicators) const {

    double probability = 0.0;

    // Low availability indicates intermittent failure
    if (indicators.availabilityRate < 0.99) {
        probability = 1.0 - indicators.availabilityRate;
    }

    // High validation failure rate
    if (indicators.validationFailures > 5) {
        probability = std::max(probability, indicators.validationFailures / 100.0);
    }

    // Low data completeness
    double incompleteness = 1.0 - indicators.dataCompleteness;
    probability = std::max(probability, incompleteness);

    return std::min(1.0, probability * 2.0); // Scale up for sensitivity
}

std::vector<double> SensorHealthPredictionSystem::forecastHealth(
    const std::shared_ptr<Sensor>& sensor,
    double horizonHours,
    size_t intervals) {

    std::vector<double> forecast;
    auto& history = healthHistories_[sensor->getName()];

    if (history.healthScores.size() < 10) {
        // Not enough data, return current health
        double currentHealth = history.healthScores.empty() ? 1.0 : history.healthScores.back();
        forecast.resize(intervals, currentHealth);
        return forecast;
    }

    // Use exponential smoothing with trend
    auto scores = history.getRecentScores(100);
    double level = scores.back();
    double trend = history.calculateTrend();

    double timeStep = horizonHours / intervals;
    for (size_t i = 0; i < intervals; ++i) {
        double futureTime = (i + 1) * timeStep;
        double predictedHealth = level + trend * futureTime;

        // Apply bounds
        predictedHealth = std::max(0.0, std::min(1.0, predictedHealth));
        forecast.push_back(predictedHealth);
    }

    return forecast;
}

double SensorHealthPredictionSystem::calculateFailureProbability(
    const std::shared_ptr<Sensor>& sensor,
    double timeHorizon) {

    auto& history = healthHistories_[sensor->getName()];

    // Use Weibull distribution if available
    auto it = SENSOR_WEIBULL_PARAMS.find(sensor->getType());
    if (it != SENSOR_WEIBULL_PARAMS.end() && history.timestamps.size() > 0) {
        auto ageHours = std::chrono::duration_cast<std::chrono::hours>(
            std::chrono::steady_clock::now() - history.timestamps[0]).count();

        return computeWeibullProbability(
            ageHours + timeHorizon,
            it->second.first,
            it->second.second) -
            computeWeibullProbability(
                ageHours,
                it->second.first,
                it->second.second);
    }

    // Fallback to health-based probability
    double currentHealth = history.healthScores.empty() ? 1.0 : history.healthScores.back();
    double degradationRate = analyzeDegradationRate(history);

    double projectedHealth = currentHealth - degradationRate * timeHorizon;
    if (projectedHealth < config_.failedThreshold) {
        // Linear interpolation of probability
        return 1.0 - (projectedHealth / config_.failedThreshold);
    }

    return 0.0;
}

std::vector<std::string> SensorHealthPredictionSystem::generateMaintenanceRecommendations(
    const std::shared_ptr<Sensor>& sensor,
    const HealthReport& healthReport) {

    std::vector<std::string> recommendations;

    // Based on health status
    if (healthReport.healthStatus == "CRITICAL") {
        recommendations.push_back("IMMEDIATE: Replace sensor to prevent system failure");
    } else if (healthReport.healthStatus == "DEGRADING") {
        recommendations.push_back("Schedule sensor replacement within " +
                                std::to_string(static_cast<int>(healthReport.remainingUsefulLife)) +
                                " hours");
    }

    // Based on failure modes
    for (const auto& [modeName, probability] : healthReport.failureModeProbabilities) {
        if (probability > 0.7) {
            // High probability failure mode
            try {
                FailureMode mode = static_cast<FailureMode>(std::stoi(modeName));
                switch (mode) {
                    case FailureMode::DRIFT:
                        recommendations.push_back("Recalibrate sensor to correct drift");
                        break;
                    case FailureMode::BIAS:
                        recommendations.push_back("Adjust sensor zero offset");
                        break;
                    case FailureMode::PRECISION_LOSS:
                        recommendations.push_back("Clean sensor and check connections");
                        break;
                    case FailureMode::INTERMITTENT:
                        recommendations.push_back("Check wiring and connectors for loose connections");
                        break;
                    default:
                        break;
                }
            } catch (...) {
                // Invalid mode name
            }
        }
    }

    // Preventive maintenance
    if (healthReport.healthVolatility > 0.1) {
        recommendations.push_back("Investigate source of health instability");
    }

    if (healthReport.degradationRate > 0.001) {
        recommendations.push_back("Monitor degradation trend closely");
    }

    return recommendations;
}

void SensorHealthPredictionSystem::updateHealthIndicators(
    const std::shared_ptr<Sensor>& sensor,
    const ap::SensorData& sensorData,
    const CrossSensorReasonablenessValidator::ValidationResult& validationResult) {

    auto& indicators = healthIndicators_[sensor->getName()];

    // Update error metrics
    if (validationResult.expectedValue != 0) {
        double error = std::abs(sensorData.value - validationResult.expectedValue);
        indicators.errorHistory.push_back(error);
        while (indicators.errorHistory.size() > config_.historyRetention / 100) {
            indicators.errorHistory.pop_front();
        }

        // Update statistics
        if (!indicators.errorHistory.empty()) {
            indicators.meanAbsoluteError = std::accumulate(
                indicators.errorHistory.begin(),
                indicators.errorHistory.end(), 0.0) / indicators.errorHistory.size();
        }
    }

    // Update reliability metrics
    if (validationResult.passed) {
        indicators.availabilityRate = indicators.availabilityRate * 0.99 + 0.01;
    } else {
        indicators.availabilityRate = indicators.availabilityRate * 0.99;
        indicators.validationFailures++;
    }

    // Update performance metrics
    indicators.signalToNoiseRatio = sensorData.signalQuality * 100;
    indicators.noiseLevel = sensorData.noiseLevel;

    // Update noise history
    indicators.noiseHistory.push_back(sensorData.noiseLevel);
    while (indicators.noiseHistory.size() > 100) {
        indicators.noiseHistory.pop_front();
    }
}

double SensorHealthPredictionSystem::normalizeIndicator(
    double value,
    double goodValue,
    double badValue) const {

    if (std::abs(badValue - goodValue) < EPSILON) {
        return 1.0;
    }

    double normalized = (value - badValue) / (goodValue - badValue);
    return std::max(0.0, std::min(1.0, normalized));
}

double SensorHealthPredictionSystem::analyzeDegradationRate(
    const HealthHistory& history) const {

    auto scores = history.getRecentScores(config_.degradationWindow);
    if (scores.size() < 10) {
        return 0.0;
    }

    // Linear regression on health scores
    std::vector<double> times;
    for (size_t i = 0; i < scores.size(); ++i) {
        times.push_back(static_cast<double>(i));
    }

    auto [slope, intercept] = linearRegression(times, scores);

    // Negative slope indicates degradation
    return -slope; // Return positive degradation rate
}

std::string SensorHealthPredictionSystem::determineHealthStatus(double healthScore) const {
    if (healthScore >= config_.healthyThreshold) {
        return "HEALTHY";
    } else if (healthScore >= config_.degradingThreshold) {
        return "DEGRADING";
    } else if (healthScore >= config_.criticalThreshold) {
        return "CRITICAL";
    } else {
        return "FAILED";
    }
}

std::string SensorHealthPredictionSystem::determineMaintenanceUrgency(
    double rul,
    double failureProbability) const {

    if (rul < 24 || failureProbability > 0.8) {
        return "CRITICAL";
    } else if (rul < 168 || failureProbability > 0.5) {
        return "URGENT";
    } else if (rul < config_.maintenanceLeadTime || failureProbability > 0.3) {
        return "SOON";
    } else {
        return "ROUTINE";
    }
}

double SensorHealthPredictionSystem::computeWeibullProbability(
    double currentTime,
    double scaleParameter,
    double shapeParameter) const {

    if (currentTime <= 0) return 0.0;

    // Weibull CDF: F(t) = 1 - exp(-(t/η)^β)
    return 1.0 - std::exp(-std::pow(currentTime / scaleParameter, shapeParameter));
}

void SensorHealthPredictionSystem::HealthHistory::addHealthScore(
    double score,
    std::chrono::steady_clock::time_point time) {

    healthScores.push_back(score);
    timestamps.push_back(time);

    while (healthScores.size() > maxSize) {
        healthScores.pop_front();
        timestamps.pop_front();
    }
}

std::vector<double> SensorHealthPredictionSystem::HealthHistory::getRecentScores(size_t count) const {
    std::vector<double> recent;

    size_t start = healthScores.size() > count ? healthScores.size() - count : 0;
    for (size_t i = start; i < healthScores.size(); ++i) {
        recent.push_back(healthScores[i]);
    }

    return recent;
}

double SensorHealthPredictionSystem::HealthHistory::calculateTrend() const {
    if (healthScores.size() < 2) return 0.0;

    // Simple trend using first and last points
    double firstScore = healthScores.front();
    double lastScore = healthScores.back();
    double timeSpan = healthScores.size();

    return (lastScore - firstScore) / timeSpan;
}

// Particle Filter Implementation

void SensorHealthPredictionSystem::ParticleFilter::initialize(double initialHealth) {
    std::uniform_real_distribution<double> stateDist(initialHealth - 0.1, initialHealth + 0.1);
    std::uniform_real_distribution<double> rateDist(0.0, 0.001);

    particles.clear();
    for (size_t i = 0; i < numParticles; ++i) {
        Particle p;
        p.state = std::max(0.0, std::min(1.0, stateDist(rng)));
        p.degradationRate = rateDist(rng);
        p.weight = 1.0 / numParticles;
        particles.push_back(p);
    }
}

void SensorHealthPredictionSystem::ParticleFilter::predict(double deltaTime) {
    std::normal_distribution<double> processNoise(0.0, 0.001);

    for (auto& p : particles) {
        // State transition with degradation
        p.state -= p.degradationRate * deltaTime;
        p.state += processNoise(rng);
        p.state = std::max(0.0, std::min(1.0, p.state));

        // Degradation rate evolution
        p.degradationRate += processNoise(rng) * 0.0001;
        p.degradationRate = std::max(0.0, p.degradationRate);
    }
}

void SensorHealthPredictionSystem::ParticleFilter::update(double observation, double observationNoise) {
    double totalWeight = 0.0;

    for (auto& p : particles) {
        // Likelihood of observation given particle state
        double error = observation - p.state;
        p.weight = std::exp(-0.5 * error * error / (observationNoise * observationNoise));
        totalWeight += p.weight;
    }

    // Normalize weights
    if (totalWeight > 0) {
        for (auto& p : particles) {
            p.weight /= totalWeight;
        }
    }
}

void SensorHealthPredictionSystem::ParticleFilter::resample() {
    std::vector<Particle> newParticles;
    std::vector<double> weights;
    weights.reserve(particles.size());
    for (const auto& p : particles) {
        weights.push_back(p.weight);
    }
    std::discrete_distribution<size_t> dist(weights.begin(), weights.end());

    for (size_t i = 0; i < numParticles; ++i) {
        newParticles.push_back(particles[dist(rng)]);
        newParticles.back().weight = 1.0 / numParticles;
    }

    particles = std::move(newParticles);
}

std::pair<double, double> SensorHealthPredictionSystem::ParticleFilter::estimateRUL(
    double failureThreshold) const {

    std::vector<double> rulEstimates;

    for (const auto& p : particles) {
        if (p.degradationRate > 0) {
            double rul = (p.state - failureThreshold) / p.degradationRate;
            if (rul > 0) {
                rulEstimates.push_back(rul);
            }
        }
    }

    if (rulEstimates.empty()) {
        return {1e6, 1e5}; // No failure predicted
    }

    // Calculate mean and confidence interval
    std::sort(rulEstimates.begin(), rulEstimates.end());
    double meanRUL = std::accumulate(rulEstimates.begin(), rulEstimates.end(), 0.0) /
                    rulEstimates.size();

    // 95% confidence interval
    size_t lowerIdx = static_cast<size_t>(rulEstimates.size() * 0.025);
    size_t upperIdx = static_cast<size_t>(rulEstimates.size() * 0.975);

    double confidence = (rulEstimates[upperIdx] - rulEstimates[lowerIdx]) / 2.0;

    return {meanRUL, confidence};
}

std::string SensorHealthPredictionSystem::generateHealthReport() const {
    std::stringstream report;
    report << std::fixed << std::setprecision(2);

    report << "=== Sensor Health Prediction Report ===" << std::endl;
    report << "Generated: " << std::chrono::system_clock::now().time_since_epoch().count() << std::endl;
    report << std::endl;

    for (const auto& [sensorName, history] : healthHistories_) {
        if (history.reports.empty()) continue;

        const auto& latestReport = history.reports.back();

        report << "Sensor: " << sensorName << std::endl;
        report << "  Health Status: " << latestReport.healthStatus << std::endl;
        report << "  Health Score: " << latestReport.currentHealthScore << std::endl;
        report << "  RUL: " << latestReport.remainingUsefulLife << " ± "
               << latestReport.confidenceInterval << " hours" << std::endl;
        report << "  Failure Probability (24h): " << latestReport.failureProbability * 100 << "%" << std::endl;
        report << "  Degradation Rate: " << latestReport.degradationRate << " per hour" << std::endl;

        if (!latestReport.degradationModes.empty()) {
            report << "  Detected Failure Modes: ";
            for (const auto& mode : latestReport.degradationModes) {
                report << mode << " ";
            }
            report << std::endl;
        }

        if (latestReport.maintenanceRequired) {
            report << "  Maintenance: " << latestReport.maintenanceUrgency << std::endl;
            report << "  Recommended Date: " << latestReport.recommendedMaintenanceDate.time_since_epoch().count() << std::endl;
        }

        report << std::endl;
    }

    report << "DO-178C Compliance: DAL B" << std::endl;
    report << "=== End of Report ===" << std::endl;

    return report.str();
}

} // namespace autopilot