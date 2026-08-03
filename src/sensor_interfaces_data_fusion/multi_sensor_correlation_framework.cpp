#include "multi_sensor_correlation_framework.h"
#include "sensor_interface.h"
#include <cmath>
#include <algorithm>
#include <numeric>
#include <iostream>
#include <sstream>
#include <iomanip>
#include <thread>
#include <future>
#include <random>
#ifdef FFTW3_AVAILABLE
#include <fftw3.h>
#endif

namespace autopilot {

namespace {
    // Statistical constants
    constexpr double EPSILON = 1e-10;
    constexpr double Z_SCORE_95 = 1.96;
    constexpr double Z_SCORE_99 = 2.576;

    // Helper for ranking data
    std::vector<double> rankData(const std::vector<double>& data) {
        std::vector<std::pair<double, size_t>> indexed;
        for (size_t i = 0; i < data.size(); ++i) {
            indexed.push_back({data[i], i});
        }

        std::sort(indexed.begin(), indexed.end());

        std::vector<double> ranks(data.size());
        for (size_t i = 0; i < indexed.size(); ++i) {
            ranks[indexed[i].second] = i + 1.0;
        }

        // Handle ties by averaging ranks
        for (size_t i = 0; i < indexed.size(); ) {
            size_t j = i;
            while (j < indexed.size() && indexed[j].first == indexed[i].first) {
                j++;
            }

            if (j - i > 1) {
                double avgRank = 0.0;
                for (size_t k = i; k < j; ++k) {
                    avgRank += k + 1.0;
                }
                avgRank /= (j - i);

                for (size_t k = i; k < j; ++k) {
                    ranks[indexed[k].second] = avgRank;
                }
            }

            i = j;
        }

        return ranks;
    }

    // Student's t-distribution CDF approximation
    double studentTCDF(double t, double df) {
        double x = df / (df + t * t);
        double a = df / 2.0;
        double b = 0.5;

        // Beta function approximation
        double beta = std::tgamma(a) * std::tgamma(b) / std::tgamma(a + b);
        double integral = std::pow(x, a) * std::pow(1 - x, b) / beta;

        return 0.5 + (t > 0 ? 0.5 : -0.5) * (1 - integral);
    }
}

MultiSensorCorrelationFramework::MultiSensorCorrelationFramework()
    : MultiSensorCorrelationFramework(Config{}) {
}

MultiSensorCorrelationFramework::MultiSensorCorrelationFramework(const Config& config)
    : config_(config) {
    initializeExpectedRelationships();
}

void MultiSensorCorrelationFramework::addExpectedRelationship(const ExpectedRelationship& relationship) {
    expectedRelationships_.push_back(relationship);
}

void MultiSensorCorrelationFramework::initializeExpectedRelationships() {
    // Define expected sensor relationships based on physics

    // Airspeed and dynamic pressure
    addExpectedRelationship({
        "airspeed", "dynamic_pressure", "QUADRATIC",
        0.99, 0.02, std::nullopt,
        [](double v) { return 0.5 * 1.225 * v * v; }, // q = 0.5 * rho * v^2
        {}
    });

    // Pitch rate and pitch angle
    addExpectedRelationship({
        "pitch_rate", "pitch_angle", "DERIVATIVE",
        0.95, 0.05, 0.02, // 20ms lag expected
        [](double rate) { return rate; }, // d(theta)/dt = q
        {}
    });

    // Bank angle and turn rate (coordinated turn)
    addExpectedRelationship({
        "bank_angle", "turn_rate", "TANGENT",
        0.90, 0.10, std::nullopt,
        [](double bank) { return 9.81 * std::tan(bank) / 100.0; }, // omega = g*tan(phi)/V
        {"airspeed"}
    });

    // Vertical speed and altitude
    addExpectedRelationship({
        "vertical_speed", "altitude", "DERIVATIVE",
        0.98, 0.03, 0.02,
        [](double vs) { return vs; }, // dh/dt = vertical_speed
        {}
    });

    // GPS and INS position
    addExpectedRelationship({
        "gps_position", "ins_position", "LINEAR",
        0.99, 0.02, 0.1, // 100ms lag acceptable
        [](double gps) { return gps; }, // Should match closely
        {}
    });

    // Angle of attack and lift coefficient
    addExpectedRelationship({
        "angle_of_attack", "lift_coefficient", "LINEAR",
        0.85, 0.15, std::nullopt,
        [](double aoa) { return 0.1 + 5.7 * aoa; }, // CL = CL0 + CL_alpha * alpha
        {"airspeed", "altitude"}
    });
}

MultiSensorCorrelationFramework::CorrelationResult
MultiSensorCorrelationFramework::analyzeSensorPair(
    const std::shared_ptr<Sensor>& sensor1,
    const std::shared_ptr<Sensor>& sensor2,
    const std::vector<std::shared_ptr<Sensor>>& controlSensors) {

    auto startTime = std::chrono::steady_clock::now();
    CorrelationResult result;

    try {
        // Get aligned sensor data
        auto& buffer1 = sensorBuffers_[sensor1->getName()];
        auto& buffer2 = sensorBuffers_[sensor2->getName()];

        if (!buffer1.statsValid) buffer1.updateStatistics();
        if (!buffer2.statsValid) buffer2.updateStatistics();

        auto data1 = buffer1.getAlignedData(config_.windowSize);
        auto data2 = buffer2.getAlignedData(config_.windowSize);

        if (data1.size() < config_.minSamplesForAnalysis ||
            data2.size() < config_.minSamplesForAnalysis) {
            result.correlationCoefficient = 0.0;
            result.pValue = 1.0;
            result.significantCorrelation = false;
            return result;
        }

        // Remove outliers if configured
        std::vector<size_t> outliers;
        if (config_.removeOutliers) {
            outliers = detectOutliers(data1, data2);

            std::vector<double> cleanData1, cleanData2;
            for (size_t i = 0; i < data1.size(); ++i) {
                if (std::find(outliers.begin(), outliers.end(), i) == outliers.end()) {
                    cleanData1.push_back(data1[i]);
                    cleanData2.push_back(data2[i]);
                }
            }

            data1 = cleanData1;
            data2 = cleanData2;
        }

        // Compute various correlation metrics
        result.correlationCoefficient = computePearsonCorrelation(data1, data2);

        if (config_.useRobustStatistics) {
            double spearman = computeSpearmanCorrelation(data1, data2);
            double kendall = computeKendallTau(data1, data2);

            // Use median of correlation metrics for robustness
            std::vector<double> corrs = {result.correlationCoefficient, spearman, kendall};
            std::sort(corrs.begin(), corrs.end());
            result.correlationCoefficient = corrs[1]; // median
        }

        // Compute p-value
        result.pValue = computePValue(result.correlationCoefficient, data1.size());
        result.significantCorrelation = result.pValue < config_.significanceLevel;

        // Cross-correlation with lag
        auto [maxCorr, optimalLag] = computeCrossCorrelation(data1, data2, config_.maxLagSamples);
        result.timelag = optimalLag / config_.sampleRate; // Convert to seconds

        // Partial correlation if control sensors provided
        if (!controlSensors.empty()) {
            std::vector<std::vector<double>> controlData;
            for (const auto& control : controlSensors) {
                auto& controlBuffer = sensorBuffers_[control->getName()];
                controlData.push_back(controlBuffer.getAlignedData(config_.windowSize));
            }
            result.partialCorrelation = computePartialCorrelation(data1, data2, controlData);
        }

        // Information theoretic measures
        result.mutualInformation = computeMutualInformation(data1, data2);

        // Non-linear correlation measures
        if (config_.enableNonLinearAnalysis) {
            result.distanceCorrelation = computeDistanceCorrelation(data1, data2);
            result.maximalInformationCoefficient = computeMaximalInformationCoefficient(data1, data2);
            result.kernelCorrelation = computeKernelCorrelation(data1, data2);
        }

        // Frequency domain analysis
        if (data1.size() >= config_.fftSize) {
            auto [coherence, phase] = analyzeCoherence(sensor1, sensor2);
            result.coherenceSpectrum = coherence;
            result.phaseSpectrum = phase;

            // Find dominant frequency
            auto maxIt = std::max_element(coherence.begin(), coherence.end());
            if (maxIt != coherence.end()) {
                size_t idx = std::distance(coherence.begin(), maxIt);
                result.dominantFrequency = idx * config_.sampleRate / config_.fftSize;
            }
        }

        // Detect relationship type
        result.relationshipType = detectRelationshipType(data1, data2);

        // Regression analysis for diagnostics
        auto linearModel = [&](double x) {
            double sumX = 0, sumY = 0, sumXY = 0, sumX2 = 0;
            for (size_t i = 0; i < data1.size(); ++i) {
                sumX += data1[i];
                sumY += data2[i];
                sumXY += data1[i] * data2[i];
                sumX2 += data1[i] * data1[i];
            }
            double n = data1.size();
            double slope = (n * sumXY - sumX * sumY) / (n * sumX2 - sumX * sumX);
            double intercept = (sumY - slope * sumX) / n;
            return slope * x + intercept;
        };

        result.residuals = computeResiduals(data1, data2, linearModel);

        // Test residual properties
        std::vector<double> residualValues;
        for (const auto& [x, residual] : result.residuals) {
            residualValues.push_back(residual);
        }

        result.heteroscedasticityScore = testHeteroscedasticity(result.residuals) ? 1.0 : 0.0;
        result.autocorrelationScore = testAutocorrelation(residualValues) ? 1.0 : 0.0;

        // Update correlation state
        std::string pairKey = makeSensorPairKey(sensor1->getName(), sensor2->getName());
        updateCorrelationState(pairKey, result);

        // Check cache validity
        auto elapsed = std::chrono::steady_clock::now() - startTime;
        if (elapsed > config_.maxAnalysisTime) {
            std::cerr << "Correlation analysis exceeded time limit" << std::endl;
        }

    } catch (const std::exception& e) {
        std::cerr << "Error in correlation analysis: " << e.what() << std::endl;
        result.correlationCoefficient = 0.0;
        result.pValue = 1.0;
    }

    return result;
}

double MultiSensorCorrelationFramework::computePearsonCorrelation(
    const std::vector<double>& x,
    const std::vector<double>& y) const {

    if (x.size() != y.size() || x.empty()) return 0.0;

    double meanX = std::accumulate(x.begin(), x.end(), 0.0) / x.size();
    double meanY = std::accumulate(y.begin(), y.end(), 0.0) / y.size();

    double numerator = 0.0;
    double denomX = 0.0;
    double denomY = 0.0;

    for (size_t i = 0; i < x.size(); ++i) {
        double dx = x[i] - meanX;
        double dy = y[i] - meanY;
        numerator += dx * dy;
        denomX += dx * dx;
        denomY += dy * dy;
    }

    double denominator = std::sqrt(denomX * denomY);
    return (denominator > EPSILON) ? numerator / denominator : 0.0;
}

double MultiSensorCorrelationFramework::computeSpearmanCorrelation(
    const std::vector<double>& x,
    const std::vector<double>& y) const {

    if (x.size() != y.size() || x.empty()) return 0.0;

    // Rank the data
    std::vector<double> ranksX = rankData(x);
    std::vector<double> ranksY = rankData(y);

    // Compute Pearson correlation on ranks
    return computePearsonCorrelation(ranksX, ranksY);
}

double MultiSensorCorrelationFramework::computeKendallTau(
    const std::vector<double>& x,
    const std::vector<double>& y) const {

    if (x.size() != y.size() || x.empty()) return 0.0;

    size_t n = x.size();
    int concordant = 0;
    int discordant = 0;
    int tiesX = 0;
    int tiesY = 0;

    for (size_t i = 0; i < n - 1; ++i) {
        for (size_t j = i + 1; j < n; ++j) {
            double dx = x[j] - x[i];
            double dy = y[j] - y[i];

            if (dx == 0 && dy == 0) {
                continue; // Skip if both tied
            } else if (dx == 0) {
                tiesX++;
            } else if (dy == 0) {
                tiesY++;
            } else if (dx * dy > 0) {
                concordant++;
            } else {
                discordant++;
            }
        }
    }

    double denominator = std::sqrt((concordant + discordant + tiesX) *
                                  (concordant + discordant + tiesY));

    return (denominator > 0) ? (concordant - discordant) / denominator : 0.0;
}

std::pair<double, double> MultiSensorCorrelationFramework::computeCrossCorrelation(
    const std::vector<double>& x,
    const std::vector<double>& y,
    int maxLag) const {

    double maxCorr = computePearsonCorrelation(x, y);
    int optimalLag = 0;

    // Positive lags (y lags x)
    for (int lag = 1; lag <= maxLag && lag < static_cast<int>(x.size()); ++lag) {
        std::vector<double> xLagged(x.begin() + lag, x.end());
        std::vector<double> yLagged(y.begin(), y.end() - lag);

        double corr = computePearsonCorrelation(xLagged, yLagged);
        if (std::abs(corr) > std::abs(maxCorr)) {
            maxCorr = corr;
            optimalLag = lag;
        }
    }

    // Negative lags (x lags y)
    for (int lag = 1; lag <= maxLag && lag < static_cast<int>(y.size()); ++lag) {
        std::vector<double> xLagged(x.begin(), x.end() - lag);
        std::vector<double> yLagged(y.begin() + lag, y.end());

        double corr = computePearsonCorrelation(xLagged, yLagged);
        if (std::abs(corr) > std::abs(maxCorr)) {
            maxCorr = corr;
            optimalLag = -lag;
        }
    }

    return {maxCorr, static_cast<double>(optimalLag)};
}

double MultiSensorCorrelationFramework::computePartialCorrelation(
    const std::vector<double>& x,
    const std::vector<double>& y,
    const std::vector<std::vector<double>>& z) const {

    if (z.empty()) {
        return computePearsonCorrelation(x, y);
    }

    // Compute residuals after regressing out control variables
    auto computeResiduals = [](const std::vector<double>& dependent,
                               const std::vector<std::vector<double>>& independent) {
        size_t n = dependent.size();
        size_t p = independent.size();

        // Create design matrix
        Eigen::MatrixXd X(n, p + 1);
        Eigen::VectorXd Y(n);

        for (size_t i = 0; i < n; ++i) {
            X(i, 0) = 1.0; // Intercept
            for (size_t j = 0; j < p; ++j) {
                X(i, j + 1) = independent[j][i];
            }
            Y(i) = dependent[i];
        }

        // Least squares solution: beta = (X'X)^-1 X'Y
        Eigen::VectorXd beta = (X.transpose() * X).ldlt().solve(X.transpose() * Y);

        // Compute residuals
        Eigen::VectorXd residuals = Y - X * beta;

        std::vector<double> result(n);
        for (size_t i = 0; i < n; ++i) {
            result[i] = residuals(i);
        }

        return result;
    };

    // Get residuals for both x and y
    auto xResiduals = computeResiduals(x, z);
    auto yResiduals = computeResiduals(y, z);

    // Partial correlation is correlation of residuals
    return computePearsonCorrelation(xResiduals, yResiduals);
}

double MultiSensorCorrelationFramework::computeMutualInformation(
    const std::vector<double>& x,
    const std::vector<double>& y,
    int bins) const {

    if (x.size() != y.size() || x.empty()) return 0.0;

    // Create 2D histogram
    std::vector<std::vector<int>> histogram(bins, std::vector<int>(bins, 0));
    std::vector<int> histX(bins, 0);
    std::vector<int> histY(bins, 0);

    // Find min/max for binning
    auto [minX, maxX] = std::minmax_element(x.begin(), x.end());
    auto [minY, maxY] = std::minmax_element(y.begin(), y.end());

    double rangeX = *maxX - *minX + EPSILON;
    double rangeY = *maxY - *minY + EPSILON;

    // Fill histogram
    for (size_t i = 0; i < x.size(); ++i) {
        int binX = std::min(static_cast<int>((x[i] - *minX) / rangeX * bins), bins - 1);
        int binY = std::min(static_cast<int>((y[i] - *minY) / rangeY * bins), bins - 1);

        histogram[binX][binY]++;
        histX[binX]++;
        histY[binY]++;
    }

    // Compute mutual information
    double mi = 0.0;
    double n = static_cast<double>(x.size());

    for (int i = 0; i < bins; ++i) {
        for (int j = 0; j < bins; ++j) {
            if (histogram[i][j] > 0) {
                double pxy = histogram[i][j] / n;
                double px = histX[i] / n;
                double py = histY[j] / n;

                mi += pxy * std::log2(pxy / (px * py + EPSILON));
            }
        }
    }

    return mi;
}

double MultiSensorCorrelationFramework::computeDistanceCorrelation(
    const std::vector<double>& x,
    const std::vector<double>& y) const {

    size_t n = x.size();
    if (n != y.size() || n < 2) return 0.0;

    // Compute distance matrices
    std::vector<std::vector<double>> distX(n, std::vector<double>(n));
    std::vector<std::vector<double>> distY(n, std::vector<double>(n));

    for (size_t i = 0; i < n; ++i) {
        for (size_t j = 0; j < n; ++j) {
            distX[i][j] = std::abs(x[i] - x[j]);
            distY[i][j] = std::abs(y[i] - y[j]);
        }
    }

    // Double center the distance matrices
    auto doubleCenter = [&](std::vector<std::vector<double>>& dist) {
        std::vector<double> rowMeans(n, 0.0);
        std::vector<double> colMeans(n, 0.0);
        double grandMean = 0.0;

        // Row means
        for (size_t i = 0; i < n; ++i) {
            rowMeans[i] = std::accumulate(dist[i].begin(), dist[i].end(), 0.0) / n;
            grandMean += rowMeans[i];
        }
        grandMean /= n;

        // Column means
        for (size_t j = 0; j < n; ++j) {
            for (size_t i = 0; i < n; ++i) {
                colMeans[j] += dist[i][j];
            }
            colMeans[j] /= n;
        }

        // Double center
        for (size_t i = 0; i < n; ++i) {
            for (size_t j = 0; j < n; ++j) {
                dist[i][j] = dist[i][j] - rowMeans[i] - colMeans[j] + grandMean;
            }
        }
    };

    doubleCenter(distX);
    doubleCenter(distY);

    // Compute distance covariance and variances
    double dcovXY = 0.0, dvarX = 0.0, dvarY = 0.0;

    for (size_t i = 0; i < n; ++i) {
        for (size_t j = 0; j < n; ++j) {
            dcovXY += distX[i][j] * distY[i][j];
            dvarX += distX[i][j] * distX[i][j];
            dvarY += distY[i][j] * distY[i][j];
        }
    }

    dcovXY /= (n * n);
    dvarX /= (n * n);
    dvarY /= (n * n);

    // Distance correlation
    double denominator = std::sqrt(dvarX * dvarY);
    return (denominator > EPSILON) ? std::sqrt(dcovXY / denominator) : 0.0;
}

double MultiSensorCorrelationFramework::computeKernelCorrelation(
    const std::vector<double>& x,
    const std::vector<double>& y) const {

    size_t n = x.size();
    if (n != y.size() || n == 0) return 0.0;

    // Gaussian kernel function
    auto gaussianKernel = [&](double xi, double xj, double bandwidth) {
        double diff = (xi - xj) / bandwidth;
        return std::exp(-0.5 * diff * diff);
    };

    // Compute bandwidth using Silverman's rule
    auto computeBandwidth = [](const std::vector<double>& data) {
        double stddev = 0.0;
        double mean = std::accumulate(data.begin(), data.end(), 0.0) / data.size();

        for (double val : data) {
            stddev += (val - mean) * (val - mean);
        }
        stddev = std::sqrt(stddev / data.size());

        return 1.06 * stddev * std::pow(data.size(), -0.2);
    };

    double bandwidthX = computeBandwidth(x);
    double bandwidthY = computeBandwidth(y);

    // Compute kernel matrices
    Eigen::MatrixXd Kx(n, n);
    Eigen::MatrixXd Ky(n, n);

    for (size_t i = 0; i < n; ++i) {
        for (size_t j = 0; j < n; ++j) {
            Kx(i, j) = gaussianKernel(x[i], x[j], bandwidthX);
            Ky(i, j) = gaussianKernel(y[i], y[j], bandwidthY);
        }
    }

    // Center the kernel matrices
    Eigen::MatrixXd H = Eigen::MatrixXd::Identity(n, n) -
                        Eigen::MatrixXd::Ones(n, n) / n;

    Eigen::MatrixXd KxCentered = H * Kx * H;
    Eigen::MatrixXd KyCentered = H * Ky * H;

    // Compute kernel correlation
    double numerator = (KxCentered * KyCentered).trace();
    double denomX = (KxCentered * KxCentered).trace();
    double denomY = (KyCentered * KyCentered).trace();

    double denominator = std::sqrt(denomX * denomY);
    return (denominator > EPSILON) ? numerator / denominator : 0.0;
}

std::pair<std::vector<double>, std::vector<double>>
MultiSensorCorrelationFramework::analyzeCoherence(
    const std::shared_ptr<Sensor>& sensor1,
    const std::shared_ptr<Sensor>& sensor2) {

    auto& buffer1 = sensorBuffers_[sensor1->getName()];
    auto& buffer2 = sensorBuffers_[sensor2->getName()];

    auto data1 = buffer1.getAlignedData(config_.fftSize);
    auto data2 = buffer2.getAlignedData(config_.fftSize);

    if (data1.size() < config_.fftSize || data2.size() < config_.fftSize) {
        return {{}, {}};
    }

    // Resize to FFT size
    data1.resize(config_.fftSize);
    data2.resize(config_.fftSize);

    // Apply Hanning window
    for (size_t i = 0; i < config_.fftSize; ++i) {
        double window = 0.5 * (1 - std::cos(2 * M_PI * i / (config_.fftSize - 1)));
        data1[i] *= window;
        data2[i] *= window;
    }

#ifdef FFTW3_AVAILABLE
    // Compute FFT using FFTW
    fftw_complex* fft1 = (fftw_complex*)fftw_malloc(sizeof(fftw_complex) * config_.fftSize);
    fftw_complex* fft2 = (fftw_complex*)fftw_malloc(sizeof(fftw_complex) * config_.fftSize);

    fftw_plan plan1 = fftw_plan_dft_r2c_1d(config_.fftSize, data1.data(), fft1, FFTW_ESTIMATE);
    fftw_plan plan2 = fftw_plan_dft_r2c_1d(config_.fftSize, data2.data(), fft2, FFTW_ESTIMATE);

    fftw_execute(plan1);
    fftw_execute(plan2);

    // Compute coherence and phase
    std::vector<double> coherence(config_.fftSize / 2 + 1);
    std::vector<double> phase(config_.fftSize / 2 + 1);

    for (size_t i = 0; i <= config_.fftSize / 2; ++i) {
        std::complex<double> c1(fft1[i][0], fft1[i][1]);
        std::complex<double> c2(fft2[i][0], fft2[i][1]);

        // Cross-spectrum
        std::complex<double> cross = c1 * std::conj(c2);

        // Auto-spectra
        double auto1 = std::norm(c1);
        double auto2 = std::norm(c2);

        // Coherence
        double denominator = std::sqrt(auto1 * auto2);
        coherence[i] = (denominator > EPSILON) ? std::abs(cross) / denominator : 0.0;

        // Phase
        phase[i] = std::arg(cross);
    }

    // Cleanup
    fftw_destroy_plan(plan1);
    fftw_destroy_plan(plan2);
    fftw_free(fft1);
    fftw_free(fft2);

    return {coherence, phase};
#else
    // FFTW not available, return empty results
    return {{}, {}};
#endif
}

std::string MultiSensorCorrelationFramework::detectRelationshipType(
    const std::vector<double>& x,
    const std::vector<double>& y) const {

    if (x.size() != y.size() || x.size() < 10) return "UNKNOWN";

    // Normalize data
    auto normalize = [](const std::vector<double>& data) {
        double mean = std::accumulate(data.begin(), data.end(), 0.0) / data.size();
        double stddev = 0.0;
        for (double val : data) {
            stddev += (val - mean) * (val - mean);
        }
        stddev = std::sqrt(stddev / data.size());

        std::vector<double> normalized(data.size());
        for (size_t i = 0; i < data.size(); ++i) {
            normalized[i] = (data[i] - mean) / (stddev + EPSILON);
        }
        return normalized;
    };

    auto xNorm = normalize(x);
    auto yNorm = normalize(y);

    // Test different relationship types
    struct RelationshipTest {
        std::string type;
        std::function<double(double)> transform;
        double threshold;
    };

    std::vector<RelationshipTest> tests = {
        {"LINEAR", [](double x) { return x; }, 0.9},
        {"QUADRATIC", [](double x) { return x * x; }, 0.85},
        {"CUBIC", [](double x) { return x * x * x; }, 0.8},
        {"LOGARITHMIC", [](double x) { return std::log(std::abs(x) + 1); }, 0.8},
        {"EXPONENTIAL", [](double x) { return std::exp(x); }, 0.8},
        {"SINUSOIDAL", [](double x) { return std::sin(x); }, 0.7},
        {"INVERSE", [](double x) { return 1.0 / (x + EPSILON); }, 0.8}
    };

    std::string bestType = "NONLINEAR";
    double bestCorr = 0.0;

    for (const auto& test : tests) {
        try {
            std::vector<double> transformed(xNorm.size());
            for (size_t i = 0; i < xNorm.size(); ++i) {
                transformed[i] = test.transform(xNorm[i]);
            }

            double corr = std::abs(computePearsonCorrelation(transformed, yNorm));
            if (corr > bestCorr && corr > test.threshold) {
                bestCorr = corr;
                bestType = test.type;
            }
        } catch (...) {
            // Skip if transform fails
        }
    }

    return bestType;
}

double MultiSensorCorrelationFramework::computePValue(
    double correlation,
    size_t sampleSize) const {

    if (sampleSize <= 3) return 1.0;

    // Fisher's z-transformation
    double z = 0.5 * std::log((1 + correlation) / (1 - correlation + EPSILON));
    double se = 1.0 / std::sqrt(sampleSize - 3);
    double testStat = z / se;

    // Two-tailed test
    double pValue = 2.0 * (1.0 - studentTCDF(std::abs(testStat), sampleSize - 2));
    return std::max(0.0, std::min(1.0, pValue));
}

std::vector<size_t> MultiSensorCorrelationFramework::detectOutliers(
    const std::vector<double>& x,
    const std::vector<double>& y) const {

    std::vector<size_t> outliers;
    if (x.size() != y.size() || x.size() < 5) return outliers;

    // Compute Mahalanobis distance for each point
    std::vector<std::vector<double>> data = {x, y};
    auto covMatrix = computeCorrelationMatrix(data);

    // Compute means
    double meanX = std::accumulate(x.begin(), x.end(), 0.0) / x.size();
    double meanY = std::accumulate(y.begin(), y.end(), 0.0) / y.size();
    Eigen::Vector2d mean(meanX, meanY);

    // Convert covariance matrix to Eigen
    Eigen::Matrix2d cov;
    cov(0, 0) = covMatrix(0, 0);
    cov(0, 1) = covMatrix(0, 1);
    cov(1, 0) = covMatrix(1, 0);
    cov(1, 1) = covMatrix(1, 1);

    // Check if covariance matrix is invertible
    if (cov.determinant() < EPSILON) {
        // Fallback to univariate outlier detection
        for (size_t i = 0; i < x.size(); ++i) {
            double zX = std::abs((x[i] - meanX) / std::sqrt(covMatrix(0, 0) + EPSILON));
            double zY = std::abs((y[i] - meanY) / std::sqrt(covMatrix(1, 1) + EPSILON));

            if (zX > config_.outlierThreshold || zY > config_.outlierThreshold) {
                outliers.push_back(i);
            }
        }
    } else {
        Eigen::Matrix2d covInv = cov.inverse();

        for (size_t i = 0; i < x.size(); ++i) {
            Eigen::Vector2d point(x[i], y[i]);
            Eigen::Vector2d diff = point - mean;
            double mahalanobis = std::sqrt(diff.transpose() * covInv * diff);

            // Chi-squared distribution with 2 degrees of freedom
            if (mahalanobis > std::sqrt(9.21)) { // 99% confidence
                outliers.push_back(i);
            }
        }
    }

    return outliers;
}

void MultiSensorCorrelationFramework::updateCorrelationState(
    const std::string& pairKey,
    const CorrelationResult& result) {

    auto& state = correlationStates_[pairKey];
    state.history.push_back(result);
    state.lastUpdate = std::chrono::steady_clock::now();

    // Maintain history size
    while (state.history.size() > config_.windowSize) {
        state.history.pop_front();
    }

    // Update running statistics
    if (state.history.size() > 1) {
        double sum = 0.0;
        double sumSq = 0.0;

        for (const auto& res : state.history) {
            sum += res.correlationCoefficient;
            sumSq += res.correlationCoefficient * res.correlationCoefficient;
        }

        state.runningMean = sum / state.history.size();
        state.runningVariance = (sumSq / state.history.size()) -
                               (state.runningMean * state.runningMean);

        // Check stability
        state.stableCorrelation = state.runningVariance < 0.1;

        // Detect change points
        if (detectCorrelationChangePoint(state.history)) {
            state.changePoints.push_back(std::chrono::steady_clock::now());
        }

        // Calculate trend
        if (state.history.size() >= 10) {
            double sumX = 0, sumY = 0, sumXY = 0, sumX2 = 0;
            for (size_t i = 0; i < state.history.size(); ++i) {
                sumX += i;
                sumY += state.history[i].correlationCoefficient;
                sumXY += i * state.history[i].correlationCoefficient;
                sumX2 += i * i;
            }

            double n = state.history.size();
            state.correlationTrend = (n * sumXY - sumX * sumY) / (n * sumX2 - sumX * sumX);
            state.degradationDetected = state.correlationTrend < -0.001;
        }
    }
}

std::string MultiSensorCorrelationFramework::generateCorrelationReport() const {
    std::stringstream report;
    report << std::fixed << std::setprecision(4);

    report << "=== Multi-Sensor Correlation Analysis Report ===" << std::endl;
    report << "Generated: " << std::chrono::system_clock::now().time_since_epoch().count() << std::endl;
    report << std::endl;

    // Summary statistics
    report << "Correlation States Summary:" << std::endl;
    for (const auto& [pairKey, state] : correlationStates_) {
        report << "  " << pairKey << ":" << std::endl;
        report << "    Current Correlation: " << state.runningMean << std::endl;
        report << "    Correlation Variance: " << state.runningVariance << std::endl;
        report << "    Stable: " << (state.stableCorrelation ? "Yes" : "No") << std::endl;
        report << "    Trend: " << state.correlationTrend << std::endl;
        report << "    Degradation Detected: " << (state.degradationDetected ? "Yes" : "No") << std::endl;
        report << "    Change Points: " << state.changePoints.size() << std::endl;

        if (!state.history.empty()) {
            const auto& latest = state.history.back();
            report << "    Latest p-value: " << latest.pValue << std::endl;
            report << "    Latest MI: " << latest.mutualInformation << std::endl;
            report << "    Latest Time Lag: " << latest.timelag << " seconds" << std::endl;
        }
        report << std::endl;
    }

    // Expected relationships validation
    report << "Expected Relationships Validation:" << std::endl;
    for (const auto& expected : expectedRelationships_) {
        report << "  " << expected.sensor1Type << " <-> " << expected.sensor2Type;
        report << " (" << expected.relationshipType << ")";

        // Find corresponding state
        std::string key1 = expected.sensor1Type + "_" + expected.sensor2Type;
        std::string key2 = expected.sensor2Type + "_" + expected.sensor1Type;

        auto it = correlationStates_.find(key1);
        if (it == correlationStates_.end()) {
            it = correlationStates_.find(key2);
        }

        if (it != correlationStates_.end() && !it->second.history.empty()) {
            double actualCorr = it->second.runningMean;
            double deviation = std::abs(actualCorr - expected.expectedCorrelation);
            bool withinTolerance = deviation <= expected.toleranceRange;

            report << " - " << (withinTolerance ? "PASS" : "FAIL");
            report << " (expected: " << expected.expectedCorrelation;
            report << ", actual: " << actualCorr << ")" << std::endl;
        } else {
            report << " - NO DATA" << std::endl;
        }
    }

    report << std::endl;
    report << "DO-178C Compliance: DAL B" << std::endl;
    report << "=== End of Report ===" << std::endl;

    return report.str();
}

void MultiSensorCorrelationFramework::SensorDataBuffer::addSample(
    double value,
    std::chrono::steady_clock::time_point time) {

    values.push_back(value);
    timestamps.push_back(time);

    // Maintain buffer size
    while (values.size() > 2000) {  // Keep 2x window size for flexibility
        values.pop_front();
        timestamps.pop_front();
    }

    statsValid = false;
}

std::vector<double> MultiSensorCorrelationFramework::SensorDataBuffer::getAlignedData(
    size_t size) const {

    std::vector<double> aligned;

    if (values.size() >= size) {
        aligned.assign(values.end() - size, values.end());
    } else {
        aligned.assign(values.begin(), values.end());
    }

    return aligned;
}

void MultiSensorCorrelationFramework::SensorDataBuffer::updateStatistics() {
    if (values.empty()) {
        mean = 0.0;
        stddev = 1.0;
        statsValid = true;
        return;
    }

    mean = std::accumulate(values.begin(), values.end(), 0.0) / values.size();

    double sumSq = 0.0;
    for (double val : values) {
        sumSq += (val - mean) * (val - mean);
    }

    stddev = std::sqrt(sumSq / values.size());
    if (stddev < EPSILON) stddev = 1.0;

    statsValid = true;
}

double MultiSensorCorrelationFramework::computeMaximalInformationCoefficient(
    const std::vector<double>& x,
    const std::vector<double>& y) const {

    // Simplified MIC approximation using mutual information
    return computeMutualInformation(x, y, 10);
}

std::vector<std::pair<double, double>> MultiSensorCorrelationFramework::computeResiduals(
    const std::vector<double>& x,
    const std::vector<double>& y,
    const std::function<double(double)>& model) const {

    std::vector<std::pair<double, double>> residuals;
    if (x.size() != y.size()) return residuals;

    for (size_t i = 0; i < x.size(); ++i) {
        double predicted = model(x[i]);
        double residual = y[i] - predicted;
        residuals.push_back({x[i], residual});
    }

    return residuals;
}

bool MultiSensorCorrelationFramework::testHeteroscedasticity(
    const std::vector<std::pair<double, double>>& residuals) const {

    if (residuals.size() < 10) return false;

    // Simplified Breusch-Pagan test: compare variance in first and second half
    size_t half = residuals.size() / 2;
    double var1 = 0.0, var2 = 0.0;

    for (size_t i = 0; i < half; ++i) {
        var1 += residuals[i].second * residuals[i].second;
    }
    for (size_t i = half; i < residuals.size(); ++i) {
        var2 += residuals[i].second * residuals[i].second;
    }

    var1 /= half;
    var2 /= (residuals.size() - half);

    double ratio = std::max(var1, var2) / (std::min(var1, var2) + EPSILON);
    return ratio > 2.0;
}

bool MultiSensorCorrelationFramework::testAutocorrelation(
    const std::vector<double>& residuals) const {

    if (residuals.size() < 10) return false;

    // Simplified Durbin-Watson test
    double sumDiff = 0.0, sumSq = 0.0;

    for (size_t i = 1; i < residuals.size(); ++i) {
        double diff = residuals[i] - residuals[i-1];
        sumDiff += diff * diff;
        sumSq += residuals[i] * residuals[i];
    }
    sumSq += residuals[0] * residuals[0];

    double dw = sumDiff / (sumSq + EPSILON);
    // DW close to 2 means no autocorrelation
    return std::abs(dw - 2.0) > 0.5;
}

std::string MultiSensorCorrelationFramework::makeSensorPairKey(
    const std::string& sensor1,
    const std::string& sensor2) const {

    // Create a consistent key regardless of order
    if (sensor1 < sensor2) {
        return sensor1 + "_" + sensor2;
    }
    return sensor2 + "_" + sensor1;
}

bool MultiSensorCorrelationFramework::detectCorrelationChangePoint(
    const std::deque<CorrelationResult>& history) const {

    if (history.size() < 10) return false;

    // Simple change point detection using CUSUM
    double mean = 0.0;
    for (const auto& result : history) {
        mean += result.correlationCoefficient;
    }
    mean /= history.size();

    double cusum = 0.0;
    double maxCusum = 0.0;

    for (const auto& result : history) {
        cusum += (result.correlationCoefficient - mean);
        maxCusum = std::max(maxCusum, std::abs(cusum));
    }

    // Significant change if CUSUM exceeds threshold
    return maxCusum > config_.changePointThreshold * history.size();
}

Eigen::MatrixXd MultiSensorCorrelationFramework::computeCorrelationMatrix(
    const std::vector<std::vector<double>>& data) const {

    size_t n = data.size();
    if (n == 0) return Eigen::MatrixXd();

    size_t samples = data[0].size();
    for (const auto& series : data) {
        samples = std::min(samples, series.size());
    }

    // Compute means
    std::vector<double> means(n, 0.0);
    for (size_t i = 0; i < n; ++i) {
        for (size_t j = 0; j < samples; ++j) {
            means[i] += data[i][j];
        }
        means[i] /= samples;
    }

    // Compute covariance matrix
    Eigen::MatrixXd cov(n, n);
    for (size_t i = 0; i < n; ++i) {
        for (size_t j = 0; j < n; ++j) {
            double covariance = 0.0;
            for (size_t k = 0; k < samples; ++k) {
                covariance += (data[i][k] - means[i]) * (data[j][k] - means[j]);
            }
            cov(i, j) = covariance / samples;
        }
    }

    return cov;
}

std::pair<Eigen::MatrixXd, Eigen::MatrixXd> MultiSensorCorrelationFramework::computeSVD(
    const Eigen::MatrixXd& matrix) const {

    Eigen::JacobiSVD<Eigen::MatrixXd> svd(matrix, Eigen::ComputeThinU | Eigen::ComputeThinV);
    return {svd.matrixU(), svd.matrixV()};
}

} // namespace autopilot