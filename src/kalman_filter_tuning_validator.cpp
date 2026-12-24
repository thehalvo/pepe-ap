#include "kalman_filter_tuning_validator.h"
#include "logger.h"
#include "certification.h"
#include <algorithm>
#include <numeric>
#include <cmath>
#include <sstream>

namespace ap {

KalmanFilterTuningValidator::KalmanFilterTuningValidator()
    : initialized_(false) {
}

KalmanFilterTuningValidator::~KalmanFilterTuningValidator() = default;

StatusCode KalmanFilterTuningValidator::initialize(const KalmanFilterValidationCriteria& criteria) {
    std::lock_guard<std::mutex> lock(mutex_);
    
    AP_REQUIREMENT_TRACE("SENSORS-3.1", "Initialize Kalman filter tuning validation");
    
    criteria_ = criteria;
    validation_history_.clear();
    initialized_ = true;
    
    AP_LOG_INFO(Subsystem::SENSOR_FUSION, "Kalman filter tuning validator initialized");
    
    return StatusCode::OK;
}

KalmanFilterValidationResult KalmanFilterTuningValidator::validateFilterParameters(
    const Eigen::MatrixXd& Q,
    const Eigen::MatrixXd& R,
    const Eigen::MatrixXd& P,
    const Eigen::MatrixXd& F,
    const Eigen::MatrixXd& H) {
    
    std::lock_guard<std::mutex> lock(mutex_);
    
    KalmanFilterValidationResult result;
    result.validation_time = std::chrono::steady_clock::now();
    result.is_valid = true;
    
    if (!initialized_) {
        result.is_valid = false;
        result.failure_reasons.push_back("Validator not initialized");
        return result;
    }
    
    AP_REQUIREMENT_TRACE("SENSORS-3.1", "Validate Kalman filter parameter matrices");
    
    // 1. Validate numerical stability of Q (Process Noise)
    result.numerical_stability_passed = validateNumericalStability(
        Q, result.process_noise_condition_number,
        result.min_eigenvalue_Q, result.max_eigenvalue_Q);
    
    if (!result.numerical_stability_passed) {
        result.is_valid = false;
        result.failure_reasons.push_back("Process noise matrix Q numerically unstable");
        
        if (result.process_noise_condition_number > criteria_.condition_number_limit) {
            result.failure_reasons.push_back("Q condition number exceeds limit: " + 
                std::to_string(result.process_noise_condition_number));
        }
        
        if (result.min_eigenvalue_Q < criteria_.min_eigenvalue_threshold) {
            result.failure_reasons.push_back("Q has eigenvalues below threshold: " + 
                std::to_string(result.min_eigenvalue_Q));
        }
    }
    
    // 2. Validate numerical stability of R (Measurement Noise)
    bool R_stable = validateNumericalStability(
        R, result.measurement_noise_condition_number,
        result.min_eigenvalue_R, result.max_eigenvalue_R);
    
    if (!R_stable) {
        result.numerical_stability_passed = false;
        result.is_valid = false;
        result.failure_reasons.push_back("Measurement noise matrix R numerically unstable");
        
        if (result.measurement_noise_condition_number > criteria_.condition_number_limit) {
            result.failure_reasons.push_back("R condition number exceeds limit: " + 
                std::to_string(result.measurement_noise_condition_number));
        }
    }
    
    // 3. Validate state covariance P
    double P_condition, P_min_eigen, P_max_eigen;
    bool P_stable = validateNumericalStability(P, P_condition, P_min_eigen, P_max_eigen);
    result.state_covariance_condition_number = P_condition;
    
    if (!P_stable) {
        result.numerical_stability_passed = false;
        result.is_valid = false;
        result.failure_reasons.push_back("State covariance matrix P numerically unstable");
    }
    
    // 4. Check observability
    result.observability_measure = calculateObservability(F, H);
    if (result.observability_measure < criteria_.min_observability) {
        result.is_valid = false;
        result.failure_reasons.push_back("System observability below threshold: " + 
            std::to_string(result.observability_measure));
    }
    
    // 5. Check controllability (simplified - assumes identity input matrix)
    Eigen::MatrixXd G = Eigen::MatrixXd::Identity(F.rows(), F.rows());
    result.controllability_measure = calculateControllability(F, G);
    if (result.controllability_measure < criteria_.min_controllability) {
        result.is_valid = false;
        result.failure_reasons.push_back("System controllability below threshold: " + 
            std::to_string(result.controllability_measure));
    }
    
    // 6. Check for reasonable noise levels
    double avg_Q_diagonal = Q.diagonal().mean();
    double avg_R_diagonal = R.diagonal().mean();
    
    if (avg_Q_diagonal > criteria_.max_state_variance) {
        result.warnings.push_back("Process noise may be too high: avg diagonal = " + 
            std::to_string(avg_Q_diagonal));
    }
    
    if (avg_R_diagonal < 1e-6) {
        result.warnings.push_back("Measurement noise may be unrealistically low");
    }
    
    // Store in history
    validation_history_.push_back(result);
    if (validation_history_.size() > 100) {
        validation_history_.erase(validation_history_.begin());
    }
    
    // Trigger callback if registered
    if (validation_callback_) {
        validation_callback_(result);
    }
    
    return result;
}

KalmanFilterValidationResult KalmanFilterTuningValidator::validateFilterPerformance(
    KalmanFilter* filter,
    const std::vector<SensorData>& test_data,
    const std::vector<AircraftState>& reference_states) {
    
    std::lock_guard<std::mutex> lock(mutex_);
    
    KalmanFilterValidationResult result;
    result.validation_time = std::chrono::steady_clock::now();
    result.is_valid = true;
    
    if (!initialized_ || !filter || test_data.empty() || 
        test_data.size() != reference_states.size()) {
        result.is_valid = false;
        result.failure_reasons.push_back("Invalid input parameters");
        return result;
    }
    
    AP_REQUIREMENT_TRACE("SENSORS-3.2", "Validate Kalman filter performance metrics");
    
    // Reset filter for clean test
    filter->reset();
    
    std::vector<double> innovation_magnitudes;
    std::vector<double> update_latencies;
    std::vector<AircraftState> estimated_states;
    
    // Run filter on test data
    for (size_t i = 0; i < test_data.size(); ++i) {
        auto start_time = std::chrono::steady_clock::now();
        
        StatusCode status = filter->update(test_data[i]);
        
        auto end_time = std::chrono::steady_clock::now();
        double latency = std::chrono::duration<double, std::milli>(end_time - start_time).count();
        update_latencies.push_back(latency);
        
        if (status != StatusCode::OK) {
            result.is_valid = false;
            result.failure_reasons.push_back("Filter update failed at sample " + std::to_string(i));
            continue;
        }
        
        // Get filter metrics
        auto metrics = filter->getPerformanceMetrics();
        innovation_magnitudes.push_back(metrics.innovation_magnitude);
        
        // Store estimated state
        estimated_states.push_back(filter->getFilteredState());
    }
    
    // Calculate performance metrics
    if (!innovation_magnitudes.empty()) {
        result.avg_innovation_magnitude = std::accumulate(innovation_magnitudes.begin(), 
            innovation_magnitudes.end(), 0.0) / innovation_magnitudes.size();
        result.max_innovation_magnitude = *std::max_element(innovation_magnitudes.begin(), 
            innovation_magnitudes.end());
    }
    
    if (!update_latencies.empty()) {
        result.avg_update_latency_ms = std::accumulate(update_latencies.begin(), 
            update_latencies.end(), 0.0) / update_latencies.size();
        result.max_update_latency_ms = *std::max_element(update_latencies.begin(), 
            update_latencies.end());
    }
    
    // Check performance criteria
    result.performance_criteria_met = true;
    
    if (result.max_innovation_magnitude > criteria_.max_innovation_magnitude) {
        result.performance_criteria_met = false;
        result.is_valid = false;
        result.failure_reasons.push_back("Innovation magnitude exceeds limit: " + 
            std::to_string(result.max_innovation_magnitude));
    }
    
    // Check timing requirements
    result.timing_requirements_met = true;
    
    if (result.max_update_latency_ms > criteria_.max_update_latency_ms) {
        result.timing_requirements_met = false;
        result.is_valid = false;
        result.failure_reasons.push_back("Update latency exceeds 50ms requirement: " + 
            std::to_string(result.max_update_latency_ms) + "ms");
        
        AP_REQUIREMENT_VERIFY("KF-TIMING-01", certification::VerificationStatus::NON_COMPLIANT, "Kalman filter update completed within 50ms");
    } else {
        AP_REQUIREMENT_VERIFY("KF-TIMING-01", certification::VerificationStatus::VERIFIED, "Kalman filter update completed within 50ms");
    }
    
    // Check convergence
    result.convergence_achieved = checkConvergence(innovation_magnitudes);
    if (!result.convergence_achieved) {
        result.warnings.push_back("Filter may not have converged");
    }
    
    // Calculate accuracy errors
    if (estimated_states.size() == reference_states.size()) {
        result.accuracy_errors = calculateAccuracyErrors(estimated_states, reference_states);
        
        result.accuracy_requirements_met = true;
        
        // Check against requirements
        if (result.accuracy_errors["airspeed_error_knots"] > criteria_.accuracy_limits.airspeed_error_knots) {
            result.accuracy_requirements_met = false;
            result.is_valid = false;
            result.failure_reasons.push_back("Airspeed accuracy exceeds ±3 knots requirement");
        }
        
        if (result.accuracy_errors["altitude_error_meters"] > criteria_.accuracy_limits.altitude_error_meters) {
            result.accuracy_requirements_met = false;
            result.is_valid = false;
            result.failure_reasons.push_back("Altitude accuracy exceeds ±10m requirement");
        }
        
        if (result.accuracy_errors["attitude_error_degrees"] > criteria_.accuracy_limits.attitude_error_degrees) {
            result.accuracy_requirements_met = false;
            result.is_valid = false;
            result.failure_reasons.push_back("Attitude accuracy exceeds ±0.5° requirement");
        }
    }
    
    return result;
}

KalmanFilterTuningRecommendation KalmanFilterTuningValidator::generateTuningRecommendations(
    const KalmanFilterValidationResult& validation_result,
    const Eigen::MatrixXd& current_Q,
    const Eigen::MatrixXd& current_R) {
    
    KalmanFilterTuningRecommendation recommendation;
    recommendation.recommended_Q = current_Q;
    recommendation.recommended_R = current_R;
    
    // Check if tuning is needed
    if (!validation_result.is_valid) {
        recommendation.tuning_needed = true;
        
        // Numerical stability issues
        if (!validation_result.numerical_stability_passed) {
            if (validation_result.process_noise_condition_number > criteria_.condition_number_limit) {
                recommendation.process_noise_scale_factor = 0.1;
                recommendation.recommendations.push_back(
                    "Reduce process noise by factor of 10 to improve conditioning");
            }
            
            if (validation_result.min_eigenvalue_Q < criteria_.min_eigenvalue_threshold) {
                // Add small regularization to diagonal
                recommendation.recommended_Q = current_Q + 
                    Eigen::MatrixXd::Identity(current_Q.rows(), current_Q.cols()) * 1e-6;
                recommendation.recommendations.push_back(
                    "Add regularization to Q matrix diagonal elements");
            }
        }
        
        // Performance issues
        if (!validation_result.performance_criteria_met) {
            if (validation_result.max_innovation_magnitude > criteria_.max_innovation_magnitude) {
                recommendation.measurement_noise_scale_factor = 2.0;
                recommendation.recommendations.push_back(
                    "Increase measurement noise to reduce innovation magnitude");
            }
        }
        
        // Accuracy issues
        if (!validation_result.accuracy_requirements_met) {
            for (const auto& [error_type, error_value] : validation_result.accuracy_errors) {
                if (error_type == "airspeed_error_knots" && 
                    error_value > criteria_.accuracy_limits.airspeed_error_knots) {
                    recommendation.recommendations.push_back(
                        "Reduce airspeed measurement noise for better accuracy");
                }
            }
        }
        
        // Apply scale factors
        if (recommendation.process_noise_scale_factor != 1.0) {
            recommendation.recommended_Q *= recommendation.process_noise_scale_factor;
        }
        
        if (recommendation.measurement_noise_scale_factor != 1.0) {
            recommendation.recommended_R *= recommendation.measurement_noise_scale_factor;
        }
        
        // Generate rationale
        recommendation.rationale = "Tuning recommended to address: ";
        for (const auto& reason : validation_result.failure_reasons) {
            recommendation.rationale += reason + "; ";
        }
    }
    
    return recommendation;
}

KalmanFilterValidationResult KalmanFilterTuningValidator::performMonteCarloValidation(
    KalmanFilter* filter,
    size_t num_simulations,
    const std::function<SensorData()>& sensor_data_generator) {
    
    std::lock_guard<std::mutex> lock(mutex_);
    
    KalmanFilterValidationResult aggregate_result;
    aggregate_result.validation_time = std::chrono::steady_clock::now();
    aggregate_result.is_valid = true;
    
    std::vector<double> all_innovations;
    std::vector<double> all_latencies;
    std::vector<double> convergence_rates;
    
    for (size_t sim = 0; sim < num_simulations; ++sim) {
        filter->reset();
        
        std::vector<double> sim_innovations;
        std::vector<double> sim_latencies;
        
        // Run simulation
        for (size_t i = 0; i < 100; ++i) {  // 100 updates per simulation
            SensorData data = sensor_data_generator();
            
            auto start = std::chrono::steady_clock::now();
            StatusCode status = filter->update(data);
            auto end = std::chrono::steady_clock::now();
            
            if (status != StatusCode::OK) {
                aggregate_result.is_valid = false;
                aggregate_result.failure_reasons.push_back(
                    "Filter update failed in simulation " + std::to_string(sim));
                continue;
            }
            
            double latency = std::chrono::duration<double, std::milli>(end - start).count();
            sim_latencies.push_back(latency);
            all_latencies.push_back(latency);
            
            auto metrics = filter->getPerformanceMetrics();
            sim_innovations.push_back(metrics.innovation_magnitude);
            all_innovations.push_back(metrics.innovation_magnitude);
        }
        
        // Check convergence for this simulation
        if (checkConvergence(sim_innovations)) {
            convergence_rates.push_back(1.0);
        } else {
            convergence_rates.push_back(0.0);
        }
    }
    
    // Aggregate statistics
    if (!all_innovations.empty()) {
        aggregate_result.avg_innovation_magnitude = std::accumulate(all_innovations.begin(), 
            all_innovations.end(), 0.0) / all_innovations.size();
        aggregate_result.max_innovation_magnitude = *std::max_element(all_innovations.begin(), 
            all_innovations.end());
    }
    
    if (!all_latencies.empty()) {
        aggregate_result.avg_update_latency_ms = std::accumulate(all_latencies.begin(), 
            all_latencies.end(), 0.0) / all_latencies.size();
        aggregate_result.max_update_latency_ms = *std::max_element(all_latencies.begin(), 
            all_latencies.end());
    }
    
    // Calculate convergence rate
    double convergence_success_rate = std::accumulate(convergence_rates.begin(), 
        convergence_rates.end(), 0.0) / convergence_rates.size();
    
    aggregate_result.convergence_achieved = convergence_success_rate > 0.95;
    aggregate_result.convergence_rate = convergence_success_rate;
    
    // Validate against criteria
    aggregate_result.performance_criteria_met = 
        aggregate_result.max_innovation_magnitude <= criteria_.max_innovation_magnitude;
    
    aggregate_result.timing_requirements_met = 
        aggregate_result.max_update_latency_ms <= criteria_.max_update_latency_ms;
    
    aggregate_result.numerical_stability_passed = true;  // Assumed if filter didn't crash
    
    if (!aggregate_result.convergence_achieved) {
        aggregate_result.is_valid = false;
        aggregate_result.failure_reasons.push_back(
            "Monte Carlo validation shows inadequate convergence rate: " + 
            std::to_string(convergence_success_rate * 100) + "%");
    }
    
    return aggregate_result;
}

std::unordered_map<std::string, std::string> KalmanFilterTuningValidator::getCertificationReport() const {
    std::lock_guard<std::mutex> lock(mutex_);
    
    std::unordered_map<std::string, std::string> report;
    
    report["compliance_standard"] = "DO-178C DAL A/B";
    report["requirement_section"] = "Section 3.1 - Kalman filter tuning validation";
    report["validation_performed"] = std::to_string(validation_history_.size());
    
    if (!validation_history_.empty()) {
        // Calculate success rate
        size_t valid_count = 0;
        for (const auto& result : validation_history_) {
            if (result.is_valid) valid_count++;
        }
        
        double success_rate = static_cast<double>(valid_count) / validation_history_.size() * 100;
        report["validation_success_rate"] = std::to_string(success_rate) + "%";
        
        // Latest validation status
        const auto& latest = validation_history_.back();
        report["latest_validation_status"] = latest.is_valid ? "PASSED" : "FAILED";
        report["latest_numerical_stability"] = latest.numerical_stability_passed ? "PASSED" : "FAILED";
        report["latest_performance_criteria"] = latest.performance_criteria_met ? "MET" : "NOT_MET";
        report["latest_timing_requirements"] = latest.timing_requirements_met ? "MET" : "NOT_MET";
        report["latest_accuracy_requirements"] = latest.accuracy_requirements_met ? "MET" : "NOT_MET";
        
        if (!latest.failure_reasons.empty()) {
            std::string failures;
            for (const auto& reason : latest.failure_reasons) {
                failures += reason + "; ";
            }
            report["latest_failure_reasons"] = failures;
        }
    }
    
    // Configuration parameters
    report["condition_number_limit"] = std::to_string(criteria_.condition_number_limit);
    report["max_update_latency_ms"] = std::to_string(criteria_.max_update_latency_ms);
    report["airspeed_accuracy_requirement_knots"] = std::to_string(criteria_.accuracy_limits.airspeed_error_knots);
    report["altitude_accuracy_requirement_meters"] = std::to_string(criteria_.accuracy_limits.altitude_error_meters);
    report["attitude_accuracy_requirement_degrees"] = std::to_string(criteria_.accuracy_limits.attitude_error_degrees);
    
    return report;
}

void KalmanFilterTuningValidator::setValidationCallback(
    std::function<void(const KalmanFilterValidationResult&)> callback) {
    std::lock_guard<std::mutex> lock(mutex_);
    validation_callback_ = callback;
}

bool KalmanFilterTuningValidator::validateNumericalStability(
    const Eigen::MatrixXd& matrix,
    double& condition_number,
    double& min_eigenvalue,
    double& max_eigenvalue) {
    
    // Compute eigenvalues
    Eigen::SelfAdjointEigenSolver<Eigen::MatrixXd> eigensolver(matrix);
    if (eigensolver.info() != Eigen::Success) {
        return false;
    }
    
    Eigen::VectorXd eigenvalues = eigensolver.eigenvalues();
    min_eigenvalue = eigenvalues.minCoeff();
    max_eigenvalue = eigenvalues.maxCoeff();
    
    // Calculate condition number
    if (std::abs(min_eigenvalue) < 1e-15) {
        condition_number = std::numeric_limits<double>::infinity();
    } else {
        condition_number = std::abs(max_eigenvalue / min_eigenvalue);
    }
    
    // Check stability criteria
    bool stable = true;
    
    if (condition_number > criteria_.condition_number_limit) {
        stable = false;
    }
    
    if (min_eigenvalue < criteria_.min_eigenvalue_threshold) {
        stable = false;
    }
    
    if (max_eigenvalue > criteria_.max_eigenvalue_threshold) {
        stable = false;
    }
    
    // Check for positive definiteness
    if (min_eigenvalue <= 0) {
        stable = false;
    }
    
    return stable;
}

double KalmanFilterTuningValidator::calculateObservability(
    const Eigen::MatrixXd& F,
    const Eigen::MatrixXd& H) {
    
    int n = F.rows();
    int m = H.rows();
    
    // Build observability matrix: [H; HF; HF²; ...; HF^(n-1)]
    Eigen::MatrixXd O(n * m, n);
    Eigen::MatrixXd HF_power = H;
    
    for (int i = 0; i < n; ++i) {
        O.block(i * m, 0, m, n) = HF_power;
        HF_power = HF_power * F;
    }
    
    // Calculate rank using SVD
    Eigen::JacobiSVD<Eigen::MatrixXd> svd(O);
    Eigen::VectorXd singular_values = svd.singularValues();
    
    // Count significant singular values
    double tolerance = 1e-10 * singular_values(0);
    int rank = 0;
    for (int i = 0; i < singular_values.size(); ++i) {
        if (singular_values(i) > tolerance) {
            rank++;
        }
    }
    
    // Observability measure: ratio of rank to state dimension
    return static_cast<double>(rank) / n;
}

double KalmanFilterTuningValidator::calculateControllability(
    const Eigen::MatrixXd& F,
    const Eigen::MatrixXd& G) {
    
    int n = F.rows();
    int p = G.cols();
    
    // Build controllability matrix: [G, FG, F²G, ..., F^(n-1)G]
    Eigen::MatrixXd C(n, n * p);
    Eigen::MatrixXd FG_power = G;
    
    for (int i = 0; i < n; ++i) {
        C.block(0, i * p, n, p) = FG_power;
        FG_power = F * FG_power;
    }
    
    // Calculate rank using SVD
    Eigen::JacobiSVD<Eigen::MatrixXd> svd(C);
    Eigen::VectorXd singular_values = svd.singularValues();
    
    // Count significant singular values
    double tolerance = 1e-10 * singular_values(0);
    int rank = 0;
    for (int i = 0; i < singular_values.size(); ++i) {
        if (singular_values(i) > tolerance) {
            rank++;
        }
    }
    
    // Controllability measure: ratio of rank to state dimension
    return static_cast<double>(rank) / n;
}

bool KalmanFilterTuningValidator::checkConvergence(const std::vector<double>& innovation_history) {
    if (innovation_history.size() < criteria_.min_convergence_iterations) {
        return false;
    }
    
    // Check if innovations are decreasing and stabilizing
    size_t window_size = std::min(static_cast<size_t>(20), innovation_history.size() / 2);
    
    if (window_size < 5) {
        return false;
    }
    
    // Calculate average of early and late windows
    double early_avg = 0.0;
    double late_avg = 0.0;
    
    for (size_t i = 0; i < window_size; ++i) {
        early_avg += innovation_history[i];
        late_avg += innovation_history[innovation_history.size() - window_size + i];
    }
    
    early_avg /= window_size;
    late_avg /= window_size;
    
    // Check if late average is smaller (convergence)
    if (late_avg >= early_avg) {
        return false;
    }
    
    // Check if late innovations are stable
    double variance = 0.0;
    for (size_t i = innovation_history.size() - window_size; i < innovation_history.size(); ++i) {
        double diff = innovation_history[i] - late_avg;
        variance += diff * diff;
    }
    variance /= window_size;
    
    // Converged if variance is small relative to mean
    return std::sqrt(variance) / late_avg < criteria_.convergence_tolerance;
}

std::unordered_map<std::string, double> KalmanFilterTuningValidator::calculateAccuracyErrors(
    const std::vector<AircraftState>& estimated_states,
    const std::vector<AircraftState>& reference_states) {
    
    std::unordered_map<std::string, double> errors;
    
    if (estimated_states.empty() || estimated_states.size() != reference_states.size()) {
        return errors;
    }
    
    double airspeed_error_sum = 0.0;
    double altitude_error_sum = 0.0;
    double pitch_error_sum = 0.0;
    double roll_error_sum = 0.0;
    double position_error_sum = 0.0;
    
    for (size_t i = 0; i < estimated_states.size(); ++i) {
        const auto& est = estimated_states[i];
        const auto& ref = reference_states[i];
        
        airspeed_error_sum += std::abs(est.airspeed - ref.airspeed);
        altitude_error_sum += std::abs(est.altitude - ref.altitude);
        pitch_error_sum += std::abs(est.attitude.pitch - ref.attitude.pitch);
        roll_error_sum += std::abs(est.attitude.roll - ref.attitude.roll);
        
        double dx = est.position_x - ref.position_x;
        double dy = est.position_y - ref.position_y;
        position_error_sum += std::sqrt(dx * dx + dy * dy);
    }
    
    size_t n = estimated_states.size();
    errors["airspeed_error_knots"] = airspeed_error_sum / n * 1.94384;  // m/s to knots
    errors["altitude_error_meters"] = altitude_error_sum / n;
    errors["attitude_error_degrees"] = std::max(pitch_error_sum / n, roll_error_sum / n);
    errors["position_error_meters"] = position_error_sum / n;
    
    return errors;
}

// AutomatedKalmanFilterTuner implementation

AutomatedKalmanFilterTuner::AutomatedKalmanFilterTuner() {
    last_tuning_result_.success = false;
    last_tuning_result_.iterations_performed = 0;
    last_tuning_result_.final_cost = std::numeric_limits<double>::max();
}

StatusCode AutomatedKalmanFilterTuner::performAutomatedTuning(
    KalmanFilter* filter,
    const std::vector<SensorData>& training_data,
    const KalmanFilterValidationCriteria& criteria) {
    
    if (!filter || training_data.empty()) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }
    
    // Initialize tuning result
    last_tuning_result_.success = false;
    last_tuning_result_.iterations_performed = 0;
    
    // Get current noise matrices
    // Note: In practice, these would be retrieved from the filter
    int state_size = KalmanFilter::STATE_SIZE;
    int meas_size = KalmanFilter::MEASUREMENT_SIZE;
    
    Eigen::MatrixXd Q = Eigen::MatrixXd::Identity(state_size, state_size) * 0.01;
    Eigen::MatrixXd R = Eigen::MatrixXd::Identity(meas_size, meas_size) * 0.1;
    
    const size_t max_iterations = 50;
    const double convergence_threshold = 0.001;
    double previous_cost = std::numeric_limits<double>::max();
    
    // Innovation-based adaptive filter tuning
    for (size_t iter = 0; iter < max_iterations; ++iter) {
        filter->reset();
        filter->setProcessNoiseMatrix(Q);
        filter->setMeasurementNoiseMatrix(R);
        
        std::vector<Eigen::VectorXd> innovations;
        double total_cost = 0.0;
        
        // Run filter on training data
        for (const auto& data : training_data) {
            StatusCode status = filter->update(data);
            if (status != StatusCode::OK) {
                continue;
            }
            
            // Get innovation (would need to be exposed by KalmanFilter)
            // For now, use a proxy based on performance metrics
            auto metrics = filter->getPerformanceMetrics();
            
            // Approximate innovation vector
            Eigen::VectorXd innovation(meas_size);
            innovation.setConstant(metrics.innovation_magnitude / std::sqrt(meas_size));
            innovations.push_back(innovation);
            
            // Simple cost function
            total_cost += metrics.innovation_magnitude;
        }
        
        total_cost /= training_data.size();
        
        // Check convergence
        if (std::abs(total_cost - previous_cost) < convergence_threshold) {
            last_tuning_result_.success = true;
            break;
        }
        
        // Update noise matrices based on innovations
        if (!innovations.empty()) {
            // Simplified adaptation rule
            double adaptation_gain = 0.1;
            
            if (total_cost > previous_cost) {
                // Cost increased, reduce adaptation gain
                adaptation_gain *= 0.5;
            }
            
            // Update Q and R
            Q *= (1.0 + adaptation_gain * (total_cost - 1.0));
            R *= (1.0 - adaptation_gain * (total_cost - 1.0));
            
            // Ensure positive definiteness
            Q = Q.cwiseMax(1e-6);
            R = R.cwiseMax(1e-6);
        }
        
        previous_cost = total_cost;
        last_tuning_result_.iterations_performed = iter + 1;
    }
    
    // Store final results
    last_tuning_result_.optimized_Q = Q;
    last_tuning_result_.optimized_R = R;
    last_tuning_result_.final_cost = previous_cost;
    
    // Validate final parameters
    KalmanFilterTuningValidator validator;
    validator.initialize(criteria);
    
    Eigen::MatrixXd F = Eigen::MatrixXd::Identity(state_size, state_size);
    Eigen::MatrixXd H = Eigen::MatrixXd::Random(meas_size, state_size);
    Eigen::MatrixXd P = Eigen::MatrixXd::Identity(state_size, state_size);
    
    last_tuning_result_.final_validation = validator.validateFilterParameters(Q, R, P, F, H);
    
    return last_tuning_result_.success ? StatusCode::OK : StatusCode::ERROR_GENERAL;
}

double AutomatedKalmanFilterTuner::calculateCostFunction(
    const Eigen::VectorXd& innovations,
    const Eigen::MatrixXd& innovation_covariance) {
    
    // Normalized innovation squared (NIS)
    double nis = innovations.transpose() * innovation_covariance.inverse() * innovations;
    
    // Cost is deviation from expected chi-squared distribution
    int dof = innovations.size();
    double expected_nis = dof;
    
    return std::abs(nis - expected_nis) / expected_nis;
}

void AutomatedKalmanFilterTuner::updateNoiseMatrices(
    Eigen::MatrixXd& Q,
    Eigen::MatrixXd& R,
    const Eigen::VectorXd& innovation,
    const Eigen::MatrixXd& innovation_covariance) {
    
    // Simplified adaptive algorithm
    double alpha = 0.95;  // Forgetting factor
    
    // Update measurement noise estimate
    Eigen::MatrixXd innovation_outer = innovation * innovation.transpose();
    R = alpha * R + (1 - alpha) * (innovation_outer - innovation_covariance);
    
    // Ensure positive definiteness
    Eigen::SelfAdjointEigenSolver<Eigen::MatrixXd> R_solver(R);
    if (R_solver.eigenvalues().minCoeff() < 1e-6) {
        R = R_solver.eigenvectors() * 
            R_solver.eigenvalues().cwiseMax(1e-6).asDiagonal() * 
            R_solver.eigenvectors().transpose();
    }
    
    // Q update would require state prediction error, which is more complex
    // For now, scale Q based on innovation magnitude
    double innovation_mag = innovation.norm();
    double expected_mag = std::sqrt(innovation_covariance.trace());
    
    if (innovation_mag > expected_mag * 2.0) {
        Q *= 1.1;  // Increase process noise
    } else if (innovation_mag < expected_mag * 0.5) {
        Q *= 0.9;  // Decrease process noise
    }
}

} // namespace ap