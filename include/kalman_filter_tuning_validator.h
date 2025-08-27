#ifndef KALMAN_FILTER_TUNING_VALIDATOR_H
#define KALMAN_FILTER_TUNING_VALIDATOR_H

#include "ap_types.h"
#include "data_fusion.h"
#include "certification.h"
#include <Eigen/Dense>
#include <vector>
#include <unordered_map>
#include <chrono>
#include <functional>
#include <limits>

namespace ap {

/**
 * @brief Validation criteria for Kalman filter parameters
 * 
 * DO-178C DAL A/B compliance for filter parameter validation
 */
struct KalmanFilterValidationCriteria {
    // Numerical stability criteria
    double condition_number_limit = 1e12;
    double min_eigenvalue_threshold = 1e-9;
    double max_eigenvalue_threshold = 1e9;
    
    // Performance criteria (per Section 3.2)
    double max_innovation_magnitude = 10.0;
    double max_state_variance = 100.0;
    double min_observability = 0.1;
    double min_controllability = 0.1;
    
    // Timing requirements (milliseconds)
    double max_update_latency_ms = 50.0;  // Section 3.2 requirement
    double max_prediction_time_ms = 10.0;
    double max_correction_time_ms = 20.0;
    
    // Convergence criteria
    size_t min_convergence_iterations = 10;
    double convergence_tolerance = 0.01;
    double steady_state_variance_limit = 10.0;
    
    // Accuracy requirements (per Section 3.2)
    struct AccuracyLimits {
        double airspeed_error_knots = 3.0;     // ±3 knots
        double altitude_error_meters = 10.0;   // ±10 meters horizontal
        double attitude_error_degrees = 0.5;   // ±0.5 degrees
        double position_error_meters = 10.0;   // ±10 meters
    } accuracy_limits;
};

/**
 * @brief Kalman filter tuning validation result
 */
struct KalmanFilterValidationResult {
    bool is_valid = false;
    bool numerical_stability_passed = false;
    bool performance_criteria_met = false;
    bool timing_requirements_met = false;
    bool convergence_achieved = false;
    bool accuracy_requirements_met = false;
    
    // Detailed metrics
    double process_noise_condition_number = 0.0;
    double measurement_noise_condition_number = 0.0;
    double state_covariance_condition_number = 0.0;
    double min_eigenvalue_Q = 0.0;
    double max_eigenvalue_Q = 0.0;
    double min_eigenvalue_R = 0.0;
    double max_eigenvalue_R = 0.0;
    double observability_measure = 0.0;
    double controllability_measure = 0.0;
    
    // Performance metrics
    double avg_innovation_magnitude = 0.0;
    double max_innovation_magnitude = 0.0;
    double avg_state_variance = 0.0;
    double convergence_rate = 0.0;
    size_t convergence_iterations = 0;
    
    // Timing metrics
    double avg_update_latency_ms = 0.0;
    double max_update_latency_ms = 0.0;
    
    // Accuracy metrics
    std::unordered_map<std::string, double> accuracy_errors;
    
    // Validation timestamp
    std::chrono::steady_clock::time_point validation_time;
    
    // Detailed failure reasons
    std::vector<std::string> failure_reasons;
    std::vector<std::string> warnings;
};

/**
 * @brief Kalman filter tuning recommendations
 */
struct KalmanFilterTuningRecommendation {
    bool tuning_needed = false;
    
    // Recommended adjustments
    double process_noise_scale_factor = 1.0;
    double measurement_noise_scale_factor = 1.0;
    
    // Specific matrix adjustments
    Eigen::MatrixXd recommended_Q;
    Eigen::MatrixXd recommended_R;
    
    // Explanation
    std::vector<std::string> recommendations;
    std::string rationale;
};

/**
 * @brief Validates Kalman filter tuning parameters for DO-178C compliance
 * 
 * This class ensures that Kalman filter parameters meet formal validation
 * requirements as specified in Section 3.1 of the requirements
 */
class KalmanFilterTuningValidator {
public:
    KalmanFilterTuningValidator();
    ~KalmanFilterTuningValidator();
    
    // Initialize validator with criteria
    StatusCode initialize(const KalmanFilterValidationCriteria& criteria);
    
    // Validate current filter parameters
    KalmanFilterValidationResult validateFilterParameters(
        const Eigen::MatrixXd& Q,  // Process noise covariance
        const Eigen::MatrixXd& R,  // Measurement noise covariance
        const Eigen::MatrixXd& P,  // State covariance
        const Eigen::MatrixXd& F,  // State transition matrix
        const Eigen::MatrixXd& H   // Observation matrix
    );
    
    // Validate filter performance with actual data
    KalmanFilterValidationResult validateFilterPerformance(
        KalmanFilter* filter,
        const std::vector<SensorData>& test_data,
        const std::vector<AircraftState>& reference_states
    );
    
    // Generate tuning recommendations
    KalmanFilterTuningRecommendation generateTuningRecommendations(
        const KalmanFilterValidationResult& validation_result,
        const Eigen::MatrixXd& current_Q,
        const Eigen::MatrixXd& current_R
    );
    
    // Perform Monte Carlo validation
    KalmanFilterValidationResult performMonteCarloValidation(
        KalmanFilter* filter,
        size_t num_simulations,
        const std::function<SensorData()>& sensor_data_generator
    );
    
    // Get certification report
    std::unordered_map<std::string, std::string> getCertificationReport() const;
    
    // Set validation callback
    void setValidationCallback(
        std::function<void(const KalmanFilterValidationResult&)> callback);
    
private:
    // Validation criteria
    KalmanFilterValidationCriteria criteria_;
    bool initialized_;
    
    // Validation history
    std::vector<KalmanFilterValidationResult> validation_history_;
    
    // Callbacks
    std::function<void(const KalmanFilterValidationResult&)> validation_callback_;
    
    // Mutex for thread safety
    mutable std::mutex mutex_;
    
    // Internal validation methods
    bool validateNumericalStability(const Eigen::MatrixXd& matrix, 
                                   double& condition_number,
                                   double& min_eigenvalue,
                                   double& max_eigenvalue);
    
    double calculateObservability(const Eigen::MatrixXd& F, 
                                 const Eigen::MatrixXd& H);
    
    double calculateControllability(const Eigen::MatrixXd& F, 
                                   const Eigen::MatrixXd& G);
    
    bool checkConvergence(const std::vector<double>& innovation_history);
    
    std::unordered_map<std::string, double> calculateAccuracyErrors(
        const std::vector<AircraftState>& estimated_states,
        const std::vector<AircraftState>& reference_states
    );
    
    Eigen::MatrixXd optimizeNoiseCovariance(
        const Eigen::MatrixXd& current_matrix,
        const std::vector<double>& residuals,
        bool is_process_noise
    );
};

/**
 * @brief Automated Kalman filter tuning system
 */
class AutomatedKalmanFilterTuner {
public:
    AutomatedKalmanFilterTuner();
    
    // Perform automated tuning using innovation-based adaptive filtering
    StatusCode performAutomatedTuning(
        KalmanFilter* filter,
        const std::vector<SensorData>& training_data,
        const KalmanFilterValidationCriteria& criteria
    );
    
    // Get tuning results
    struct TuningResult {
        bool success;
        Eigen::MatrixXd optimized_Q;
        Eigen::MatrixXd optimized_R;
        KalmanFilterValidationResult final_validation;
        size_t iterations_performed;
        double final_cost;
    };
    
    TuningResult getTuningResult() const { return last_tuning_result_; }
    
private:
    TuningResult last_tuning_result_;
    
    // Cost function for optimization
    double calculateCostFunction(
        const Eigen::VectorXd& innovations,
        const Eigen::MatrixXd& innovation_covariance
    );
    
    // Gradient-based optimization
    void updateNoiseMatrices(
        Eigen::MatrixXd& Q,
        Eigen::MatrixXd& R,
        const Eigen::VectorXd& innovation,
        const Eigen::MatrixXd& innovation_covariance
    );
};

/**
 * @brief Factory for creating validators with standard configurations
 */
class KalmanFilterTuningValidatorFactory {
public:
    // Create validator for DAL A compliance
    static std::unique_ptr<KalmanFilterTuningValidator> createDALAValidator() {
        auto validator = std::make_unique<KalmanFilterTuningValidator>();
        
        KalmanFilterValidationCriteria criteria;
        criteria.condition_number_limit = 1e10;  // Stricter for DAL A
        criteria.min_eigenvalue_threshold = 1e-8;
        criteria.max_eigenvalue_threshold = 1e8;
        criteria.max_innovation_magnitude = 5.0;  // Tighter bounds
        criteria.max_update_latency_ms = 40.0;    // More stringent timing
        criteria.accuracy_limits.airspeed_error_knots = 2.0;
        criteria.accuracy_limits.altitude_error_meters = 5.0;
        criteria.accuracy_limits.attitude_error_degrees = 0.3;
        
        validator->initialize(criteria);
        return validator;
    }
    
    // Create validator for DAL B compliance
    static std::unique_ptr<KalmanFilterTuningValidator> createDALBValidator() {
        auto validator = std::make_unique<KalmanFilterTuningValidator>();
        
        KalmanFilterValidationCriteria criteria;
        // Default criteria are appropriate for DAL B
        
        validator->initialize(criteria);
        return validator;
    }
};

} // namespace ap

#endif // KALMAN_FILTER_TUNING_VALIDATOR_H