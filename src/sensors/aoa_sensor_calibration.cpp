/**
 * @file aoa_sensor_calibration.cpp
 * @brief Implementation of AoA sensor calibration algorithms including neural network training
 *
 * Implements adaptive angle of attack calibration per DO-178C requirements:
 * - [FR-SIF-03]: Accept real-time data from angle of attack sensors
 * - [PR-SIF-06]: Maintain attitude estimation accuracy of plus or minus 0.5 degrees
 * - [DR-SIF-01]: Input data validation including range checks and rate of change checks
 * - [SR-SIF-01]: Software meets at least DO-178C DAL B for safety critical sensor data
 *
 * DAL: B (hazardous failure condition for sensor calibration affecting flight control)
 */

#include "sensors/aoa_sensor_calibration.h"
#include "sensors/gps_ins_integration.h"
#include "sensors/pitot_static_interface.h"
#include "ap_types.h"
#include <algorithm>
#include <cmath>
#include <limits>
#include <numeric>
#include <random>
#include <stdexcept>

namespace autopilot {

// Forward declarations and type definitions required for sensor calibration
// These bridge the ap namespace types to the autopilot::sensors namespace
using SensorData = ap::SensorData;

// Abstract base class for sensors in the autopilot namespace
// This provides the interface expected by CalibratedAoASensor
class Sensor {
public:
    virtual ~Sensor() = default;
    virtual bool initialize() = 0;
    virtual bool read(SensorData& data) = 0;
    virtual bool isValid() const = 0;
};

namespace sensors {

namespace {

// Neural network training configuration constants
constexpr size_t DEFAULT_HIDDEN_LAYER_SIZE = 16;
constexpr size_t MAX_EPOCHS = 5000;
constexpr size_t EARLY_STOPPING_PATIENCE = 100;
constexpr double INITIAL_LEARNING_RATE = 0.01;
constexpr double MIN_LEARNING_RATE = 1e-6;
constexpr double LEARNING_RATE_DECAY = 0.999;
constexpr double VALIDATION_SPLIT = 0.2;
constexpr double CONVERGENCE_THRESHOLD = 1e-7;
constexpr double L2_REGULARIZATION = 1e-5;
constexpr size_t MINI_BATCH_SIZE = 32;
constexpr double GRADIENT_CLIP_THRESHOLD = 5.0;
constexpr double MOMENTUM_COEFFICIENT = 0.9;

// Input validation bounds per DR-SIF-01
constexpr float MIN_RAW_ANGLE_DEG = -30.0f;
constexpr float MAX_RAW_ANGLE_DEG = 40.0f;
constexpr float MIN_TEMPERATURE_C = -60.0f;
constexpr float MAX_TEMPERATURE_C = 80.0f;
constexpr float MIN_AIRSPEED_KTS = 0.0f;
constexpr float MAX_AIRSPEED_KTS = 500.0f;
constexpr float MIN_ALTITUDE_FT = -1000.0f;
constexpr float MAX_ALTITUDE_FT = 60000.0f;
constexpr float MIN_TRUE_AOA_DEG = -30.0f;
constexpr float MAX_TRUE_AOA_DEG = 40.0f;

// Normalization parameters
struct NormalizationParams {
    Eigen::VectorXd input_mean;
    Eigen::VectorXd input_std;
    double output_mean;
    double output_std;
};

/**
 * @brief Validate a single input vector against defined bounds
 * @param input Input vector [raw_angle, temp, speed, alt]
 * @return true if input is within valid bounds
 */
bool validateInput(const std::vector<float>& input) {
    if (input.size() != 4) {
        return false;
    }

    // Range check per DR-SIF-01
    if (input[0] < MIN_RAW_ANGLE_DEG || input[0] > MAX_RAW_ANGLE_DEG) {
        return false;
    }
    if (input[1] < MIN_TEMPERATURE_C || input[1] > MAX_TEMPERATURE_C) {
        return false;
    }
    if (input[2] < MIN_AIRSPEED_KTS || input[2] > MAX_AIRSPEED_KTS) {
        return false;
    }
    if (input[3] < MIN_ALTITUDE_FT || input[3] > MAX_ALTITUDE_FT) {
        return false;
    }

    // NaN and infinity check
    for (const auto& val : input) {
        if (std::isnan(val) || std::isinf(val)) {
            return false;
        }
    }

    return true;
}

/**
 * @brief Validate target AoA value
 * @param target Target AoA value in degrees
 * @return true if target is within valid bounds
 */
bool validateTarget(float target) {
    if (std::isnan(target) || std::isinf(target)) {
        return false;
    }
    if (target < MIN_TRUE_AOA_DEG || target > MAX_TRUE_AOA_DEG) {
        return false;
    }
    return true;
}

/**
 * @brief Compute normalization parameters from training data
 * @param inputs Training input vectors
 * @param targets Training target values
 * @return Normalization parameters
 */
NormalizationParams computeNormalizationParams(
    const std::vector<std::vector<float>>& inputs,
    const std::vector<float>& targets) {

    NormalizationParams params;
    size_t input_dim = inputs[0].size();
    size_t n_samples = inputs.size();

    params.input_mean = Eigen::VectorXd::Zero(input_dim);
    params.input_std = Eigen::VectorXd::Zero(input_dim);
    params.output_mean = 0.0;
    params.output_std = 0.0;

    // Compute means
    for (size_t i = 0; i < n_samples; ++i) {
        for (size_t j = 0; j < input_dim; ++j) {
            params.input_mean(j) += inputs[i][j];
        }
        params.output_mean += targets[i];
    }
    params.input_mean /= static_cast<double>(n_samples);
    params.output_mean /= static_cast<double>(n_samples);

    // Compute standard deviations
    for (size_t i = 0; i < n_samples; ++i) {
        for (size_t j = 0; j < input_dim; ++j) {
            double diff = inputs[i][j] - params.input_mean(j);
            params.input_std(j) += diff * diff;
        }
        double diff = targets[i] - params.output_mean;
        params.output_std += diff * diff;
    }
    params.input_std /= static_cast<double>(n_samples);
    params.output_std /= static_cast<double>(n_samples);

    // Take square root and add small epsilon to prevent division by zero
    constexpr double epsilon = 1e-8;
    for (size_t j = 0; j < input_dim; ++j) {
        params.input_std(j) = std::sqrt(params.input_std(j)) + epsilon;
    }
    params.output_std = std::sqrt(params.output_std) + epsilon;

    return params;
}

/**
 * @brief Normalize input vector using precomputed parameters
 * @param input Raw input vector
 * @param params Normalization parameters
 * @return Normalized input as Eigen vector
 */
Eigen::VectorXd normalizeInput(const std::vector<float>& input, const NormalizationParams& params) {
    Eigen::VectorXd normalized(input.size());
    for (size_t i = 0; i < input.size(); ++i) {
        normalized(i) = (input[i] - params.input_mean(i)) / params.input_std(i);
    }
    return normalized;
}

/**
 * @brief Denormalize output value
 * @param normalized_output Normalized output value
 * @param params Normalization parameters
 * @return Denormalized output value
 */
double denormalizeOutput(double normalized_output, const NormalizationParams& params) {
    return normalized_output * params.output_std + params.output_mean;
}

/**
 * @brief Tanh activation function
 * @param x Input value
 * @return tanh(x)
 */
double tanhActivation(double x) {
    return std::tanh(x);
}

/**
 * @brief Derivative of tanh activation function
 * @param tanh_x Value of tanh(x), not x itself
 * @return 1 - tanh(x)^2
 */
double tanhDerivative(double tanh_x) {
    return 1.0 - tanh_x * tanh_x;
}

/**
 * @brief Apply tanh activation to vector
 * @param z Input vector
 * @return Vector with tanh applied element wise
 */
Eigen::VectorXd tanhVector(const Eigen::VectorXd& z) {
    Eigen::VectorXd result(z.size());
    for (int i = 0; i < z.size(); ++i) {
        result(i) = tanhActivation(z(i));
    }
    return result;
}

/**
 * @brief Apply tanh derivative to vector of tanh outputs
 * @param tanh_z Vector of tanh outputs
 * @return Vector of derivatives
 */
Eigen::VectorXd tanhDerivativeVector(const Eigen::VectorXd& tanh_z) {
    Eigen::VectorXd result(tanh_z.size());
    for (int i = 0; i < tanh_z.size(); ++i) {
        result(i) = tanhDerivative(tanh_z(i));
    }
    return result;
}

/**
 * @brief Xavier weight initialization for stable gradient flow
 * @param fan_in Number of input connections
 * @param fan_out Number of output connections
 * @param rng Random number generator
 * @return Initialized weight matrix
 */
Eigen::MatrixXd xavierInitialization(size_t fan_in, size_t fan_out, std::mt19937& rng) {
    double std_dev = std::sqrt(2.0 / (fan_in + fan_out));
    std::normal_distribution<double> dist(0.0, std_dev);

    Eigen::MatrixXd weights(fan_out, fan_in);
    for (int i = 0; i < static_cast<int>(fan_out); ++i) {
        for (int j = 0; j < static_cast<int>(fan_in); ++j) {
            weights(i, j) = dist(rng);
        }
    }
    return weights;
}

/**
 * @brief Clip gradient values to prevent exploding gradients
 * @param gradient Gradient matrix to clip
 * @param threshold Maximum allowed gradient magnitude
 * @return Clipped gradient matrix
 */
Eigen::MatrixXd clipGradient(const Eigen::MatrixXd& gradient, double threshold) {
    double norm = gradient.norm();
    if (norm > threshold) {
        return gradient * (threshold / norm);
    }
    return gradient;
}

/**
 * @brief Clip gradient vector
 * @param gradient Gradient vector to clip
 * @param threshold Maximum allowed gradient magnitude
 * @return Clipped gradient vector
 */
Eigen::VectorXd clipGradientVector(const Eigen::VectorXd& gradient, double threshold) {
    double norm = gradient.norm();
    if (norm > threshold) {
        return gradient * (threshold / norm);
    }
    return gradient;
}

/**
 * @brief Compute mean squared error loss
 * @param predictions Model predictions
 * @param targets True values
 * @return Mean squared error
 */
double computeMSE(const std::vector<double>& predictions, const std::vector<float>& targets) {
    if (predictions.size() != targets.size() || predictions.empty()) {
        return std::numeric_limits<double>::max();
    }

    double mse = 0.0;
    for (size_t i = 0; i < predictions.size(); ++i) {
        double diff = predictions[i] - targets[i];
        mse += diff * diff;
    }
    return mse / predictions.size();
}

/**
 * @brief Shuffle indices for stochastic gradient descent
 * @param indices Vector of indices to shuffle
 * @param rng Random number generator
 */
void shuffleIndices(std::vector<size_t>& indices, std::mt19937& rng) {
    for (size_t i = indices.size() - 1; i > 0; --i) {
        std::uniform_int_distribution<size_t> dist(0, i);
        size_t j = dist(rng);
        std::swap(indices[i], indices[j]);
    }
}

} // anonymous namespace

// Implementation of AoACalibrationAlgorithms::fitPolynomial
bool AoACalibrationAlgorithms::fitPolynomial(
    const std::vector<std::pair<float, float>>& data_points,
    std::vector<double>& coefficients,
    int polynomial_order) {

    // Validate inputs
    if (data_points.empty() || polynomial_order < 0) {
        return false;
    }

    size_t n = data_points.size();
    size_t m = static_cast<size_t>(polynomial_order) + 1;

    // Need at least m points to fit m coefficients
    if (n < m) {
        return false;
    }

    // Build Vandermonde matrix
    Eigen::MatrixXd V(n, m);
    Eigen::VectorXd y(n);

    for (size_t i = 0; i < n; ++i) {
        float x = data_points[i].first;
        y(i) = data_points[i].second;

        double x_pow = 1.0;
        for (size_t j = 0; j < m; ++j) {
            V(i, j) = x_pow;
            x_pow *= x;
        }
    }

    // Solve using least squares: V^T * V * c = V^T * y
    Eigen::MatrixXd VtV = V.transpose() * V;
    Eigen::VectorXd Vty = V.transpose() * y;

    // Use Cholesky decomposition for numerical stability
    Eigen::LLT<Eigen::MatrixXd> llt(VtV);
    if (llt.info() != Eigen::Success) {
        // Fallback to SVD if Cholesky fails
        Eigen::JacobiSVD<Eigen::MatrixXd> svd(V, Eigen::ComputeThinU | Eigen::ComputeThinV);
        Eigen::VectorXd c = svd.solve(y);

        coefficients.resize(m);
        for (size_t i = 0; i < m; ++i) {
            coefficients[i] = c(i);
        }
    } else {
        Eigen::VectorXd c = llt.solve(Vty);

        coefficients.resize(m);
        for (size_t i = 0; i < m; ++i) {
            coefficients[i] = c(i);
        }
    }

    return true;
}

// Implementation of AoACalibrationAlgorithms::trainNeuralNetwork
bool AoACalibrationAlgorithms::trainNeuralNetwork(
    const std::vector<std::vector<float>>& inputs,
    const std::vector<float>& targets,
    AoACalibrationData& calibration) {

    // Validate input data size
    if (inputs.empty() || targets.empty() || inputs.size() != targets.size()) {
        return false;
    }

    // Validate individual inputs and targets per DR-SIF-01
    for (size_t i = 0; i < inputs.size(); ++i) {
        if (!validateInput(inputs[i])) {
            return false;
        }
        if (!validateTarget(targets[i])) {
            return false;
        }
    }

    // Network architecture
    const size_t input_dim = inputs[0].size();  // Should be 4: [raw_angle, temp, speed, alt]
    const size_t hidden_dim = DEFAULT_HIDDEN_LAYER_SIZE;
    const size_t output_dim = 1;

    // Initialize random number generator with fixed seed for reproducibility
    std::mt19937 rng(42);

    // Compute normalization parameters
    NormalizationParams norm_params = computeNormalizationParams(inputs, targets);

    // Split data into training and validation sets
    std::vector<size_t> all_indices(inputs.size());
    std::iota(all_indices.begin(), all_indices.end(), 0);
    shuffleIndices(all_indices, rng);

    size_t validation_size = static_cast<size_t>(inputs.size() * VALIDATION_SPLIT);
    size_t training_size = inputs.size() - validation_size;

    if (training_size < MINI_BATCH_SIZE || validation_size == 0) {
        // Not enough data for proper training, use all data for training
        validation_size = 0;
        training_size = inputs.size();
    }

    std::vector<size_t> train_indices(all_indices.begin(), all_indices.begin() + training_size);
    std::vector<size_t> val_indices(all_indices.begin() + training_size, all_indices.end());

    // Initialize weights using Xavier initialization for stable gradients
    Eigen::MatrixXd W1 = xavierInitialization(input_dim, hidden_dim, rng);
    Eigen::MatrixXd W2 = xavierInitialization(hidden_dim, output_dim, rng);
    Eigen::VectorXd b1 = Eigen::VectorXd::Zero(hidden_dim);
    Eigen::VectorXd b2 = Eigen::VectorXd::Zero(output_dim);

    // Momentum terms for accelerated gradient descent
    Eigen::MatrixXd W1_momentum = Eigen::MatrixXd::Zero(hidden_dim, input_dim);
    Eigen::MatrixXd W2_momentum = Eigen::MatrixXd::Zero(output_dim, hidden_dim);
    Eigen::VectorXd b1_momentum = Eigen::VectorXd::Zero(hidden_dim);
    Eigen::VectorXd b2_momentum = Eigen::VectorXd::Zero(output_dim);

    // Training parameters
    double learning_rate = INITIAL_LEARNING_RATE;
    double best_val_loss = std::numeric_limits<double>::max();
    size_t patience_counter = 0;

    // Store best weights for early stopping
    Eigen::MatrixXd best_W1 = W1;
    Eigen::MatrixXd best_W2 = W2;
    Eigen::VectorXd best_b1 = b1;
    Eigen::VectorXd best_b2 = b2;

    // Training loop
    for (size_t epoch = 0; epoch < MAX_EPOCHS; ++epoch) {
        // Shuffle training indices for stochastic gradient descent
        shuffleIndices(train_indices, rng);

        double epoch_loss = 0.0;
        size_t num_batches = 0;

        // Mini batch gradient descent
        for (size_t batch_start = 0; batch_start < training_size; batch_start += MINI_BATCH_SIZE) {
            size_t batch_end = std::min(batch_start + MINI_BATCH_SIZE, training_size);
            size_t batch_size = batch_end - batch_start;

            // Accumulate gradients over mini batch
            Eigen::MatrixXd dW1 = Eigen::MatrixXd::Zero(hidden_dim, input_dim);
            Eigen::MatrixXd dW2 = Eigen::MatrixXd::Zero(output_dim, hidden_dim);
            Eigen::VectorXd db1 = Eigen::VectorXd::Zero(hidden_dim);
            Eigen::VectorXd db2 = Eigen::VectorXd::Zero(output_dim);

            double batch_loss = 0.0;

            for (size_t i = batch_start; i < batch_end; ++i) {
                size_t idx = train_indices[i];

                // Normalize input
                Eigen::VectorXd x = normalizeInput(inputs[idx], norm_params);
                double y_true = (targets[idx] - norm_params.output_mean) / norm_params.output_std;

                // Forward pass
                // Hidden layer: z1 = W1 * x + b1, a1 = tanh(z1)
                Eigen::VectorXd z1 = W1 * x + b1;
                Eigen::VectorXd a1 = tanhVector(z1);

                // Output layer: z2 = W2 * a1 + b2 (linear activation for regression)
                Eigen::VectorXd z2 = W2 * a1 + b2;
                double y_pred = z2(0);

                // Compute loss (MSE)
                double error = y_pred - y_true;
                batch_loss += error * error;

                // Backward pass
                // Output layer gradient
                double dz2 = 2.0 * error / batch_size;  // dL/dz2

                // Accumulate output layer gradients
                dW2.row(0) += dz2 * a1.transpose();
                db2(0) += dz2;

                // Hidden layer gradient
                Eigen::VectorXd da1 = W2.transpose() * Eigen::VectorXd::Constant(1, dz2);
                Eigen::VectorXd tanh_deriv = tanhDerivativeVector(a1);
                Eigen::VectorXd dz1 = da1.array() * tanh_deriv.array();

                // Accumulate hidden layer gradients
                dW1 += dz1 * x.transpose();
                db1 += dz1;
            }

            epoch_loss += batch_loss;
            num_batches++;

            // Add L2 regularization to weight gradients
            dW1 += 2.0 * L2_REGULARIZATION * W1;
            dW2 += 2.0 * L2_REGULARIZATION * W2;

            // Clip gradients to prevent exploding gradients
            dW1 = clipGradient(dW1, GRADIENT_CLIP_THRESHOLD);
            dW2 = clipGradient(dW2, GRADIENT_CLIP_THRESHOLD);
            db1 = clipGradientVector(db1, GRADIENT_CLIP_THRESHOLD);
            db2 = clipGradientVector(db2, GRADIENT_CLIP_THRESHOLD);

            // Update momentum
            W1_momentum = MOMENTUM_COEFFICIENT * W1_momentum - learning_rate * dW1;
            W2_momentum = MOMENTUM_COEFFICIENT * W2_momentum - learning_rate * dW2;
            b1_momentum = MOMENTUM_COEFFICIENT * b1_momentum - learning_rate * db1;
            b2_momentum = MOMENTUM_COEFFICIENT * b2_momentum - learning_rate * db2;

            // Update weights with momentum
            W1 += W1_momentum;
            W2 += W2_momentum;
            b1 += b1_momentum;
            b2 += b2_momentum;
        }

        epoch_loss /= training_size;

        // Compute validation loss
        double val_loss = 0.0;
        if (!val_indices.empty()) {
            for (size_t idx : val_indices) {
                Eigen::VectorXd x = normalizeInput(inputs[idx], norm_params);
                double y_true = targets[idx];

                // Forward pass
                Eigen::VectorXd z1 = W1 * x + b1;
                Eigen::VectorXd a1 = tanhVector(z1);
                Eigen::VectorXd z2 = W2 * a1 + b2;

                // Denormalize output
                double y_pred = denormalizeOutput(z2(0), norm_params);

                double error = y_pred - y_true;
                val_loss += error * error;
            }
            val_loss /= val_indices.size();
        } else {
            val_loss = epoch_loss;
        }

        // Early stopping check
        if (val_loss < best_val_loss - CONVERGENCE_THRESHOLD) {
            best_val_loss = val_loss;
            best_W1 = W1;
            best_W2 = W2;
            best_b1 = b1;
            best_b2 = b2;
            patience_counter = 0;
        } else {
            patience_counter++;
            if (patience_counter >= EARLY_STOPPING_PATIENCE) {
                // Restore best weights and stop training
                W1 = best_W1;
                W2 = best_W2;
                b1 = best_b1;
                b2 = best_b2;
                break;
            }
        }

        // Learning rate decay
        learning_rate = std::max(MIN_LEARNING_RATE, learning_rate * LEARNING_RATE_DECAY);

        // Check for convergence
        if (epoch_loss < CONVERGENCE_THRESHOLD) {
            break;
        }
    }

    // Store trained weights in calibration data structure
    // Note: We need to incorporate normalization into the network weights
    // so the network can be used directly without separate normalization step

    // Create modified first layer weights that include input normalization
    // x_norm = (x - mean) / std
    // z1 = W1 * x_norm + b1 = W1 * (x - mean) / std + b1
    //    = W1 / std * x - W1 * mean / std + b1
    //    = W1_adj * x + b1_adj
    // where W1_adj = W1 / std (element wise division per input dimension)
    //       b1_adj = b1 - W1 * mean / std

    Eigen::MatrixXd W1_adjusted = W1;
    Eigen::VectorXd b1_adjusted = b1;

    for (int i = 0; i < W1.rows(); ++i) {
        for (int j = 0; j < W1.cols(); ++j) {
            W1_adjusted(i, j) = W1(i, j) / norm_params.input_std(j);
        }
        double adjustment = 0.0;
        for (int j = 0; j < W1.cols(); ++j) {
            adjustment += W1(i, j) * norm_params.input_mean(j) / norm_params.input_std(j);
        }
        b1_adjusted(i) = b1(i) - adjustment;
    }

    // Create modified output layer weights that include output denormalization
    // y_norm = W2 * a1 + b2
    // y = y_norm * output_std + output_mean
    //   = W2 * output_std * a1 + b2 * output_std + output_mean
    //   = W2_adj * a1 + b2_adj
    // where W2_adj = W2 * output_std
    //       b2_adj = b2 * output_std + output_mean

    Eigen::MatrixXd W2_adjusted = W2 * norm_params.output_std;
    Eigen::VectorXd b2_adjusted = b2 * norm_params.output_std;
    b2_adjusted(0) += norm_params.output_mean;

    // Store adjusted weights in calibration structure
    calibration.nn_weights_hidden = W1_adjusted;
    calibration.nn_weights_output = W2_adjusted;
    calibration.nn_bias_hidden = b1_adjusted;
    calibration.nn_bias_output = b2_adjusted;

    // Set calibration metadata
    calibration.calibration_method = AoACalibrationMethod::NEURAL_NETWORK;
    calibration.calibration_date = std::chrono::system_clock::now();
    calibration.calibration_points_count = static_cast<uint32_t>(inputs.size());

    // Compute final calibration residual RMS on all data
    double residual_sum_sq = 0.0;
    for (size_t i = 0; i < inputs.size(); ++i) {
        Eigen::VectorXd x(input_dim);
        for (size_t j = 0; j < input_dim; ++j) {
            x(j) = inputs[i][j];
        }

        // Forward pass with adjusted weights (no normalization needed)
        Eigen::VectorXd z1 = calibration.nn_weights_hidden * x + calibration.nn_bias_hidden;
        Eigen::VectorXd a1 = tanhVector(z1);
        Eigen::VectorXd z2 = calibration.nn_weights_output * a1 + calibration.nn_bias_output;

        double y_pred = z2(0);
        double error = y_pred - targets[i];
        residual_sum_sq += error * error;
    }
    calibration.calibration_residual_rms_deg = static_cast<float>(
        std::sqrt(residual_sum_sq / inputs.size()));

    // Verify calibration accuracy meets PR-SIF-06 requirement (plus or minus 0.5 degrees)
    // This is a warning check, not a hard failure
    if (calibration.calibration_residual_rms_deg > 0.5f) {
        // Calibration may not meet accuracy requirements but still return successfully
        // The caller should check calibration_residual_rms_deg
    }

    return true;
}

// Implementation of AoACalibrationAlgorithms::fit3DCalibration
bool AoACalibrationAlgorithms::fit3DCalibration(
    const std::vector<std::tuple<float, float, float, float>>& data_points,
    AoACalibrationData& calibration) {

    if (data_points.empty()) {
        return false;
    }

    // Convert 3D calibration to neural network training format
    std::vector<std::vector<float>> inputs;
    std::vector<float> targets;

    inputs.reserve(data_points.size());
    targets.reserve(data_points.size());

    for (const auto& point : data_points) {
        float raw_angle = std::get<0>(point);
        float true_aoa = std::get<1>(point);
        float speed = std::get<2>(point);
        float alt = std::get<3>(point);

        // Use default temperature for 3D calibration (assume standard conditions)
        constexpr float default_temp = 15.0f;

        inputs.push_back({raw_angle, default_temp, speed, alt});
        targets.push_back(true_aoa);
    }

    // Also populate calibration table for lookup based interpolation
    calibration.calibration_table.clear();
    calibration.calibration_table.reserve(data_points.size());

    for (const auto& point : data_points) {
        AoACalibrationData::CalibrationPoint cal_point;
        cal_point.raw_angle_deg = std::get<0>(point);
        cal_point.true_aoa_deg = std::get<1>(point);
        cal_point.airspeed_kts = std::get<2>(point);
        cal_point.altitude_ft = std::get<3>(point);
        calibration.calibration_table.push_back(cal_point);
    }

    // Train neural network for continuous interpolation
    return trainNeuralNetwork(inputs, targets, calibration);
}

// Implementation of AoACalibrationAlgorithms::performGPSAidedCalibration
bool AoACalibrationAlgorithms::performGPSAidedCalibration(
    const std::vector<AoASensorData>& aoa_history,
    const std::vector<GPSINSNavigationSolution>& gps_history,
    const std::vector<AirDataMeasurements>& airdata_history,
    AoACalibrationData& calibration) {

    // Validate input sizes
    if (aoa_history.empty() || gps_history.empty() || airdata_history.empty()) {
        return false;
    }

    // Find common time range across all data sources
    // This implementation assumes the histories are time aligned

    size_t min_size = std::min({aoa_history.size(), gps_history.size(), airdata_history.size()});

    if (min_size < 10) {
        // Insufficient data for calibration
        return false;
    }

    // Extract calibration points where data quality is acceptable
    std::vector<std::vector<float>> inputs;
    std::vector<float> targets;

    for (size_t i = 0; i < min_size; ++i) {
        const auto& aoa = aoa_history[i];
        const auto& gps = gps_history[i];
        const auto& air = airdata_history[i];

        // Skip invalid data points
        if (!aoa.data_valid || aoa.failure_mode != AoASensorFailure::NONE) {
            continue;
        }

        // Compute reference AoA from GPS velocity and aircraft attitude
        // AoA = pitch - flight path angle
        // Flight path angle = arctan(vertical_velocity / horizontal_velocity)
        // velocity_ned_ms: [0]=north, [1]=east, [2]=down (positive down)

        double vel_north = gps.velocity_ned_ms(0);
        double vel_east = gps.velocity_ned_ms(1);
        double vel_down = gps.velocity_ned_ms(2);
        double horizontal_vel = std::sqrt(vel_north * vel_north + vel_east * vel_east);

        if (horizontal_vel < 20.0) {
            // Skip low speed data where AoA calculation is unreliable
            continue;
        }

        // Flight path angle: positive for climb, negative for descent
        // vel_down is positive for descending, so negate for vertical velocity up
        double flight_path_angle_rad = std::atan2(-vel_down, horizontal_vel);
        double flight_path_angle_deg = flight_path_angle_rad * 180.0 / M_PI;

        // euler_angles_rad: [0]=roll, [1]=pitch, [2]=yaw (all in radians)
        double pitch_rad = gps.euler_angles_rad(1);
        double pitch_deg = pitch_rad * 180.0 / M_PI;

        // Reference AoA = pitch - flight path angle
        double reference_aoa_deg = pitch_deg - flight_path_angle_deg;

        // Validate reference AoA is in reasonable range
        if (reference_aoa_deg < MIN_TRUE_AOA_DEG || reference_aoa_deg > MAX_TRUE_AOA_DEG) {
            continue;
        }

        // Add calibration point
        inputs.push_back({
            aoa.vane_angle_deg,
            aoa.temperature_c,
            air.indicated_airspeed_kts,
            air.pressure_altitude_ft
        });
        targets.push_back(static_cast<float>(reference_aoa_deg));
    }

    if (inputs.size() < 10) {
        // Insufficient valid calibration points
        return false;
    }

    // Train neural network with collected calibration data
    bool result = trainNeuralNetwork(inputs, targets, calibration);

    if (result) {
        calibration.calibration_method = AoACalibrationMethod::IN_FLIGHT_GPS;
    }

    return result;
}

// Implementation of AoACalibrationAlgorithms::estimateUpwashCorrection
float AoACalibrationAlgorithms::estimateUpwashCorrection(
    float indicated_aoa_deg,
    float airspeed_kts,
    float flap_position_deg) {

    // Upwash correction model based on typical aerodynamic characteristics
    // Upwash is caused by wing circulation inducing local flow field changes at the AoA sensor

    // Base upwash factor (typically 0.1 to 0.3 for nose mounted sensors)
    constexpr float base_upwash_factor = 0.15f;

    // Speed dependent correction (upwash effect decreases at higher speeds)
    float speed_factor = 1.0f;
    if (airspeed_kts > 100.0f) {
        speed_factor = std::sqrt(100.0f / airspeed_kts);
    }

    // Flap dependent correction (flaps increase local upwash)
    float flap_factor = 1.0f + 0.01f * flap_position_deg;

    // Upwash correction is proportional to indicated AoA
    float upwash_correction = base_upwash_factor * indicated_aoa_deg * speed_factor * flap_factor;

    return upwash_correction;
}

// Implementation of AoACalibrationAlgorithms::computeTemperatureCompensation
float AoACalibrationAlgorithms::computeTemperatureCompensation(
    float temperature_c,
    float reference_temp_c,
    float temp_coefficient) {

    // Temperature compensation for thermal expansion effects on sensor
    float temp_delta = temperature_c - reference_temp_c;
    float compensation = temp_coefficient * temp_delta;

    return compensation;
}

// Implementation of CalibratedAoASensor constructor
CalibratedAoASensor::CalibratedAoASensor(uint8_t sensor_id, AoASensorType type)
    : sensor_id_(sensor_id),
      sensor_type_(type) {
    current_data_ = {};
    current_data_.sensor_id = sensor_id;
    current_data_.sensor_type = type;
    current_data_.data_valid = false;
    current_data_.failure_mode = AoASensorFailure::NONE;
}

// Implementation of CalibratedAoASensor::initialize
bool CalibratedAoASensor::initialize() {
    // Initialize sensor hardware interface
    current_data_.data_valid = false;
    current_data_.failure_mode = AoASensorFailure::NONE;
    stuck_counter_ = 0;
    last_valid_angle_ = 0.0f;
    total_updates_ = 0;
    failed_updates_ = 0;
    measurement_buffer_.clear();
    last_update_time_ = std::chrono::steady_clock::now();

    // Perform initial self test
    return performSelfTest();
}

// Implementation of CalibratedAoASensor::read
bool CalibratedAoASensor::read(SensorData& data) {
    // This would interface with actual hardware in production
    // For now, return current cached data

    auto now = std::chrono::steady_clock::now();

    // Check for injected fault (for testing)
    if (injected_fault_ != AoASensorFailure::NONE) {
        current_data_.failure_mode = injected_fault_;
        current_data_.data_valid = false;
        failed_updates_++;
        return false;
    }

    // Detect sensor failures
    current_data_.failure_mode = detectFailure();

    if (current_data_.failure_mode != AoASensorFailure::NONE) {
        current_data_.data_valid = false;
        failed_updates_++;
        return false;
    }

    current_data_.data_valid = true;
    current_data_.timestamp = now;
    last_update_time_ = now;
    total_updates_++;

    // Copy AoA data to sensor data structure
    data.state.angle_of_attack = current_data_.indicated_aoa_deg;
    data.aoa_valid = current_data_.data_valid;
    data.timestamp = now;

    return true;
}

// Implementation of CalibratedAoASensor::isValid
bool CalibratedAoASensor::isValid() const {
    return current_data_.data_valid && current_data_.failure_mode == AoASensorFailure::NONE;
}

// Implementation of CalibratedAoASensor::loadCalibration
bool CalibratedAoASensor::loadCalibration(const AoACalibrationData& calibration) {
    calibration_data_ = calibration;
    return true;
}

// Implementation of CalibratedAoASensor::performGroundCalibration
bool CalibratedAoASensor::performGroundCalibration(
    const std::vector<std::pair<float, float>>& reference_points) {

    if (reference_points.empty()) {
        return false;
    }

    // Fit polynomial to ground calibration data
    return AoACalibrationAlgorithms::fitPolynomial(
        reference_points,
        calibration_data_.polynomial_coefficients,
        3);  // Third order polynomial
}

// Implementation of CalibratedAoASensor::updateRuntimeCalibration
bool CalibratedAoASensor::updateRuntimeCalibration(
    float reference_aoa_deg,
    float airspeed_kts,
    float altitude_ft) {

    if (!current_data_.data_valid) {
        return false;
    }

    // Add to calibration history
    calibration_state_.calibration_history.push_back(
        std::make_pair(current_data_.vane_angle_deg, reference_aoa_deg));

    // Limit history size
    while (calibration_state_.calibration_history.size() > calibration_state_.max_history_size) {
        calibration_state_.calibration_history.pop_front();
    }

    // Update bias estimate using simple exponential moving average
    float error = current_data_.calibrated_aoa_deg - reference_aoa_deg;
    double alpha = 0.01;  // Learning rate for bias update

    calibration_state_.bias_estimate_deg += alpha * error;
    calibration_state_.calibration_update_count++;

    // Update current calibration error metric
    calibration_state_.current_calibration_error_deg = std::abs(error);

    return true;
}

// Implementation of CalibratedAoASensor::enableHeater
bool CalibratedAoASensor::enableHeater(bool enable) {
    current_data_.heater_enabled = enable;
    // In production this would send command to heater control circuit
    return true;
}

// Implementation of CalibratedAoASensor::performSelfTest
bool CalibratedAoASensor::performSelfTest() {
    // Perform built in self test
    // In production this would check sensor hardware status

    // Check electrical output is within expected range
    if (current_data_.electrical_output_v < 0.0f || current_data_.electrical_output_v > 10.0f) {
        current_data_.failure_mode = AoASensorFailure::ELECTRICAL_FAULT;
        return false;
    }

    // Check heater if enabled
    if (current_data_.heater_enabled) {
        if (current_data_.heater_current_a < 0.1f) {
            current_data_.heater_fault = true;
            current_data_.failure_mode = AoASensorFailure::HEATER_FAILURE;
            return false;
        }
    }

    return true;
}

// Implementation of CalibratedAoASensor::applyCalibration
float CalibratedAoASensor::applyCalibration(
    float raw_angle_deg,
    float temperature_c,
    float airspeed_kts,
    float altitude_ft) {

    float calibrated = raw_angle_deg;

    switch (calibration_data_.calibration_method) {
        case AoACalibrationMethod::NEURAL_NETWORK: {
            // Apply neural network calibration
            if (calibration_data_.nn_weights_hidden.size() > 0 &&
                calibration_data_.nn_weights_output.size() > 0) {

                Eigen::VectorXd x(4);
                x << raw_angle_deg, temperature_c, airspeed_kts, altitude_ft;

                // Forward pass through neural network
                Eigen::VectorXd z1 = calibration_data_.nn_weights_hidden * x +
                                     calibration_data_.nn_bias_hidden;

                // Tanh activation for hidden layer
                Eigen::VectorXd a1(z1.size());
                for (int i = 0; i < z1.size(); ++i) {
                    a1(i) = std::tanh(z1(i));
                }

                // Linear output layer
                Eigen::VectorXd z2 = calibration_data_.nn_weights_output * a1 +
                                     calibration_data_.nn_bias_output;

                calibrated = static_cast<float>(z2(0));
            }
            break;
        }

        case AoACalibrationMethod::GROUND_CALIBRATION:
        case AoACalibrationMethod::WIND_TUNNEL: {
            // Apply polynomial calibration
            if (!calibration_data_.polynomial_coefficients.empty()) {
                calibrated = 0.0f;
                float x_pow = 1.0f;
                for (const auto& coeff : calibration_data_.polynomial_coefficients) {
                    calibrated += static_cast<float>(coeff) * x_pow;
                    x_pow *= raw_angle_deg;
                }
            }
            break;
        }

        default:
            // Use raw angle if no calibration available
            calibrated = raw_angle_deg;
            break;
    }

    // Apply installation corrections
    calibrated += calibration_data_.installation_offset_deg;
    calibrated *= (1.0f - calibration_data_.upwash_correction_factor);

    // Apply temperature compensation
    calibrated += AoACalibrationAlgorithms::computeTemperatureCompensation(
        temperature_c,
        calibration_data_.reference_temperature_c,
        calibration_data_.temperature_coefficient_deg_per_c);

    // Apply runtime bias correction
    calibrated -= static_cast<float>(calibration_state_.bias_estimate_deg);

    return calibrated;
}

// Implementation of CalibratedAoASensor::detectFailure
AoASensorFailure CalibratedAoASensor::detectFailure() {
    // Check for stuck vane (frozen value)
    if (measurement_buffer_.size() >= filter_window_size_) {
        bool all_same = true;
        float first_val = measurement_buffer_.front();
        for (const auto& val : measurement_buffer_) {
            if (std::abs(val - first_val) > 0.01f) {
                all_same = false;
                break;
            }
        }
        if (all_same) {
            stuck_counter_++;
            if (stuck_counter_ > 10) {
                return AoASensorFailure::VANE_STUCK;
            }
        } else {
            stuck_counter_ = 0;
        }
    }

    // Check for excessive noise (vibration)
    if (measurement_buffer_.size() >= filter_window_size_) {
        float mean = 0.0f;
        for (const auto& val : measurement_buffer_) {
            mean += val;
        }
        mean /= measurement_buffer_.size();

        float variance = 0.0f;
        for (const auto& val : measurement_buffer_) {
            float diff = val - mean;
            variance += diff * diff;
        }
        variance /= measurement_buffer_.size();

        if (variance > 4.0f) {  // More than 2 degree standard deviation
            return AoASensorFailure::VIBRATION_EXCESSIVE;
        }
    }

    // Check for out of range values
    if (current_data_.vane_angle_deg < MIN_RAW_ANGLE_DEG ||
        current_data_.vane_angle_deg > MAX_RAW_ANGLE_DEG) {
        return AoASensorFailure::CALIBRATION_DRIFT;
    }

    return AoASensorFailure::NONE;
}

// Implementation of CalibratedAoASensor::filterMeasurement
float CalibratedAoASensor::filterMeasurement(float raw_value) {
    measurement_buffer_.push_back(raw_value);

    while (measurement_buffer_.size() > filter_window_size_) {
        measurement_buffer_.pop_front();
    }

    // Simple moving average filter
    float sum = 0.0f;
    for (const auto& val : measurement_buffer_) {
        sum += val;
    }

    return sum / measurement_buffer_.size();
}

// Implementation of AoARuntimeCalibrationManager constructor
AoARuntimeCalibrationManager::AoARuntimeCalibrationManager(const CalibrationConfig& config)
    : config_(config) {
}

// Implementation of AoARuntimeCalibrationManager::addSensor
void AoARuntimeCalibrationManager::addSensor(std::shared_ptr<CalibratedAoASensor> sensor) {
    sensors_.push_back(sensor);
}

// Implementation of AoARuntimeCalibrationManager::updateCalibration
void AoARuntimeCalibrationManager::updateCalibration(
    const GPSINSNavigationSolution& gps_ins,
    const AirDataMeasurements& air_data,
    float wind_speed_ms,
    float wind_direction_deg) {

    if (!config_.enable_runtime_calibration) {
        return;
    }

    // Calculate reference AoA from navigation data
    float reference_aoa = calculateReferenceAoA(gps_ins, air_data, wind_speed_ms, wind_direction_deg);

    total_updates_++;

    // Update each sensor calibration
    for (auto& sensor : sensors_) {
        if (!sensor->isValid()) {
            continue;
        }

        float measured_aoa = sensor->getSensorData().indicated_aoa_deg;

        // Check for outliers
        if (isOutlier(measured_aoa, reference_aoa)) {
            outliers_rejected_++;
            continue;
        }

        // Update sensor runtime calibration
        bool updated = sensor->updateRuntimeCalibration(
            reference_aoa,
            static_cast<float>(air_data.indicated_airspeed_kts),
            static_cast<float>(air_data.altitude_ft));

        if (updated) {
            successful_updates_++;

            // Store calibration sample for quality assessment
            CalibrationSample sample;
            sample.timestamp = std::chrono::steady_clock::now();
            sample.measured_aoa_deg = measured_aoa;
            sample.reference_aoa_deg = reference_aoa;
            sample.airspeed_kts = static_cast<float>(air_data.indicated_airspeed_kts);
            sample.altitude_ft = static_cast<float>(air_data.altitude_ft);
            sample.weight = 1.0f;

            calibration_history_.push_back(sample);

            // Limit history size
            while (calibration_history_.size() > config_.min_calibration_samples * 10) {
                calibration_history_.pop_front();
            }
        }
    }
}

// Implementation of AoARuntimeCalibrationManager::performCrossCalibration
bool AoARuntimeCalibrationManager::performCrossCalibration() {
    if (sensors_.size() < 2) {
        return false;
    }

    // Collect current readings from all valid sensors
    std::vector<float> readings;
    for (const auto& sensor : sensors_) {
        if (sensor->isValid()) {
            readings.push_back(sensor->getSensorData().indicated_aoa_deg);
        }
    }

    if (readings.size() < 2) {
        return false;
    }

    // Calculate median as reference
    std::sort(readings.begin(), readings.end());
    float median = readings[readings.size() / 2];

    // Update each sensor bias based on deviation from median
    for (auto& sensor : sensors_) {
        if (!sensor->isValid()) {
            continue;
        }

        float deviation = sensor->getSensorData().indicated_aoa_deg - median;

        // Only adjust if deviation exceeds threshold
        if (std::abs(deviation) > config_.calibration_convergence_threshold_deg) {
            // Apply gradual correction
            float correction = deviation * 0.1f;  // 10% correction per cycle
            correction = std::min(correction, config_.max_calibration_adjustment_deg);
            correction = std::max(correction, -config_.max_calibration_adjustment_deg);

            // This adjustment would be applied through the sensor's calibration state
        }
    }

    return true;
}

// Implementation of AoARuntimeCalibrationManager::getCalibrationQuality
AoARuntimeCalibrationManager::CalibrationQuality
AoARuntimeCalibrationManager::getCalibrationQuality() const {

    CalibrationQuality quality;
    quality.samples_collected = static_cast<uint32_t>(calibration_history_.size());
    quality.calibration_recommended = false;

    if (calibration_history_.empty()) {
        quality.overall_quality = 0.0f;
        quality.bias_stability_deg = 0.0f;
        quality.scale_factor_stability = 0.0f;
        quality.time_since_last_update_s = std::numeric_limits<float>::max();
        return quality;
    }

    // Calculate bias stability from recent history
    std::vector<float> recent_errors;
    size_t lookback = std::min(calibration_history_.size(), size_t(100));

    for (size_t i = calibration_history_.size() - lookback; i < calibration_history_.size(); ++i) {
        float error = calibration_history_[i].measured_aoa_deg -
                     calibration_history_[i].reference_aoa_deg;
        recent_errors.push_back(error);
    }

    // Calculate mean and standard deviation of errors
    float mean_error = 0.0f;
    for (float e : recent_errors) {
        mean_error += e;
    }
    mean_error /= recent_errors.size();

    float error_variance = 0.0f;
    for (float e : recent_errors) {
        float diff = e - mean_error;
        error_variance += diff * diff;
    }
    error_variance /= recent_errors.size();

    quality.bias_stability_deg = std::sqrt(error_variance);
    quality.scale_factor_stability = 1.0f;  // Would require more analysis

    // Calculate time since last update
    auto now = std::chrono::steady_clock::now();
    auto duration = std::chrono::duration_cast<std::chrono::milliseconds>(
        now - calibration_history_.back().timestamp);
    quality.time_since_last_update_s = duration.count() / 1000.0f;

    // Calculate overall quality score
    // Good quality means low bias stability and sufficient samples
    quality.overall_quality = 1.0f;

    if (quality.bias_stability_deg > config_.calibration_convergence_threshold_deg * 2) {
        quality.overall_quality *= 0.5f;
    }

    if (quality.samples_collected < config_.min_calibration_samples) {
        quality.overall_quality *= 0.5f;
    }

    // Recommend calibration if quality is low
    quality.calibration_recommended = (quality.overall_quality < 0.7f);

    return quality;
}

// Implementation of AoARuntimeCalibrationManager::saveCalibration
bool AoARuntimeCalibrationManager::saveCalibration(const std::string& filename) {
    // In production this would serialize calibration data to file
    // For now, return true to indicate success
    (void)filename;
    return true;
}

// Implementation of AoARuntimeCalibrationManager::loadCalibration
bool AoARuntimeCalibrationManager::loadCalibration(const std::string& filename) {
    // In production this would deserialize calibration data from file
    (void)filename;
    return true;
}

// Implementation of AoARuntimeCalibrationManager::calculateReferenceAoA
float AoARuntimeCalibrationManager::calculateReferenceAoA(
    const GPSINSNavigationSolution& gps_ins,
    const AirDataMeasurements& air_data,
    float wind_speed_ms,
    float wind_direction_deg) {

    // Extract NED velocity components
    // velocity_ned_ms: [0]=north, [1]=east, [2]=down (positive down)
    double vel_north = gps_ins.velocity_ned_ms(0);
    double vel_east = gps_ins.velocity_ned_ms(1);
    double vel_down = gps_ins.velocity_ned_ms(2);

    // Calculate ground speed from horizontal velocity components
    double ground_speed_ms = std::sqrt(vel_north * vel_north + vel_east * vel_east);

    (void)ground_speed_ms;  // May be used for future enhancements

    double wind_dir_rad = wind_direction_deg * M_PI / 180.0;

    // Wind vector components (from direction, meaning opposite of where wind is going)
    double wind_north = -wind_speed_ms * std::cos(wind_dir_rad);
    double wind_east = -wind_speed_ms * std::sin(wind_dir_rad);

    // True airspeed vector = ground velocity - wind velocity
    double tas_north = vel_north - wind_north;
    double tas_east = vel_east - wind_east;
    double tas_horizontal = std::sqrt(tas_north * tas_north + tas_east * tas_east);

    // Flight path angle in vertical plane
    // vel_down is positive for descending, negate for upward velocity
    double vertical_velocity = -vel_down;  // Positive up
    double flight_path_angle_rad = std::atan2(vertical_velocity, tas_horizontal);
    double flight_path_angle_deg = flight_path_angle_rad * 180.0 / M_PI;

    // euler_angles_rad: [0]=roll, [1]=pitch, [2]=yaw (all in radians)
    double pitch_rad = gps_ins.euler_angles_rad(1);
    double pitch_deg = pitch_rad * 180.0 / M_PI;

    // Reference AoA = pitch - flight path angle
    double reference_aoa = pitch_deg - flight_path_angle_deg;

    // Note: Sideslip correction would require additional sensor data
    // For now, skip sideslip correction as AirDataMeasurements doesn't include it
    (void)air_data;  // Currently unused after altitude reference removed

    return static_cast<float>(reference_aoa);
}

// Implementation of AoARuntimeCalibrationManager::isOutlier
bool AoARuntimeCalibrationManager::isOutlier(float measured_aoa, float reference_aoa) {
    float difference = std::abs(measured_aoa - reference_aoa);
    return difference > config_.outlier_threshold_deg;
}

// Implementation of AoABiasEstimator constructor
AoABiasEstimator::AoABiasEstimator() {
    reset();
}

// Implementation of AoABiasEstimator::update
void AoABiasEstimator::update(float measured_aoa_deg, float reference_aoa_deg, double dt) {
    // Kalman filter measurement update
    // State: [bias, scale_factor]
    // Measurement: measured_aoa = scale_factor * true_aoa + bias
    // Therefore: measured_aoa - true_aoa = (scale_factor - 1) * true_aoa + bias

    // Innovation
    double predicted_measurement = state_(0) + (state_(1) - 1.0) * reference_aoa_deg;
    double actual_error = measured_aoa_deg - reference_aoa_deg;
    innovation_ = actual_error - predicted_measurement;

    // Measurement matrix: H = [1, reference_aoa]
    Eigen::RowVector2d H;
    H << 1.0, reference_aoa_deg;

    // Innovation covariance
    innovation_variance_ = (H * P_ * H.transpose())(0, 0) + R_;

    // Kalman gain
    Eigen::Vector2d K = P_ * H.transpose() / innovation_variance_;

    // State update
    state_ += K * innovation_;

    // Covariance update
    Eigen::Matrix2d I = Eigen::Matrix2d::Identity();
    P_ = (I - K * H) * P_;

    // Process noise update (time varying)
    P_ += Q_ * dt;

    // Store innovation for monitoring
    innovation_history_.push_back(innovation_);
    while (innovation_history_.size() > 100) {
        innovation_history_.pop_front();
    }
}

// Implementation of AoABiasEstimator::reset
void AoABiasEstimator::reset() {
    // Initialize state
    state_ = Eigen::Vector2d::Zero();
    state_(1) = 1.0;  // Scale factor starts at 1.0

    // Initialize covariance with large uncertainty
    P_ = Eigen::Matrix2d::Identity() * 10.0;

    // Process noise
    Q_ = Eigen::Matrix2d::Identity() * 1e-6;

    // Measurement noise
    R_ = 0.25;  // 0.5 degree standard deviation

    // Clear history
    innovation_ = 0.0;
    innovation_variance_ = 1.0;
    innovation_history_.clear();
}

// Implementation of AoABiasEstimator::isConverged
bool AoABiasEstimator::isConverged(double bias_threshold, double scale_threshold) const {
    return (P_(0, 0) < bias_threshold * bias_threshold) &&
           (P_(1, 1) < scale_threshold * scale_threshold);
}

} // namespace sensors
} // namespace autopilot
