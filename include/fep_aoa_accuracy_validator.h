#ifndef FEP_AOA_ACCURACY_VALIDATOR_H
#define FEP_AOA_ACCURACY_VALIDATOR_H

#include "ap_types.h"
#include "aircraft_configuration.h"
#include <chrono>
#include <vector>
#include <deque>
#include <memory>
#include <mutex>
#include <atomic>

namespace ap {

// Forward declaration
class FlightDynamicsModel;

/**
 * @brief Statistics for AoA control accuracy analysis
 */
struct AccuracyStatistics {
    double mean_error = 0.0;
    double std_deviation = 0.0;
    double percentile_95 = 0.0;
    double percentile_99 = 0.0;
    double compliance_rate = 0.0;
    size_t sample_size = 0;
};

/**
 * @brief Result of AoA control validation
 */
struct ValidationResult {
    std::chrono::steady_clock::time_point timestamp;
    bool is_valid = false;
    bool meets_requirement = false;
    double actual_aoa = 0.0;
    double target_aoa = 0.0;
    double predicted_aoa = 0.0;
    double aoa_error = 0.0;
    AccuracyStatistics statistics;
    std::vector<std::string> validation_errors;
};

/**
 * @brief FEP AoA Control Accuracy Validator
 * 
 * Implements formal validation of ±0.5° AoA control accuracy
 * as required by DO-178C Section 4.2
 * 
 * DAL: A (catastrophic failure condition)
 */
class FEPAoAAccuracyValidator {
public:
    /**
     * @brief Constructor
     * @param config Aircraft configuration
     */
    explicit FEPAoAAccuracyValidator(const AircraftConfiguration& config);
    
    /**
     * @brief Initialize the validator
     * @return Status code
     */
    StatusCode initialize();
    
    /**
     * @brief Validate AoA control accuracy
     * @param current_state Current aircraft state
     * @param original_commands Original control commands
     * @param protected_commands FEP-protected control commands
     * @param target_aoa Target angle of attack
     * @return Validation result
     */
    ValidationResult validateAoAControl(
        const AircraftState& current_state,
        const ControlCommands& original_commands,
        const ControlCommands& protected_commands,
        double target_aoa);
    
    /**
     * @brief Get current accuracy statistics
     * @return Accuracy statistics
     */
    AccuracyStatistics getCurrentStatistics() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return analyzeAccuracyTrend();
    }
    
    /**
     * @brief Get total validations performed
     * @return Total validation count
     */
    size_t getTotalValidations() const { return total_validations_; }
    
    /**
     * @brief Get accuracy violations count
     * @return Number of accuracy violations
     */
    size_t getAccuracyViolations() const { return accuracy_violations_; }
    
    /**
     * @brief Get worst case error observed
     * @return Worst case AoA error in degrees
     */
    double getWorstCaseError() const { return worst_case_error_; }
    
    /**
     * @brief Generate certification report
     * @param filepath Path for report file
     * @return true if successful
     */
    bool generateCertificationReport(const std::string& filepath);
    
    /**
     * @brief Check if validator is DAL-A certified
     * @return true if certified
     */
    bool isDALACertified() const { return dal_a_certified_; }
    
    /**
     * @brief Set AoA accuracy requirement
     * @param accuracy_deg Accuracy requirement in degrees
     */
    void setAccuracyRequirement(double accuracy_deg) { 
        aoa_accuracy_requirement_ = accuracy_deg; 
    }

private:
    /**
     * @brief AoA prediction result
     */
    struct AoAPrediction {
        double predicted_aoa = 0.0;
        double aoa_rate = 0.0;
        double settling_time = 0.0;
        double confidence = 0.0;
    };
    
    /**
     * @brief AoA violation record
     */
    struct AoAViolation {
        std::chrono::steady_clock::time_point timestamp;
        AircraftState state;
        ControlCommands commands;
        double target_aoa;
        double actual_error;
        double predicted_settling_time;
    };
    
    /**
     * @brief Predict AoA response to control input
     */
    AoAPrediction predictAoAResponse(
        const AircraftState& state,
        const ControlCommands& commands);
    
    /**
     * @brief Calculate prediction confidence
     */
    double calculatePredictionConfidence(
        const AircraftState& state,
        const ControlCommands& commands);
    
    /**
     * @brief Add result to validation history
     */
    void addToHistory(const ValidationResult& result);
    
    /**
     * @brief Analyze accuracy trend from history
     */
    AccuracyStatistics analyzeAccuracyTrend() const;
    
    /**
     * @brief Get current timestamp as string
     */
    std::string getCurrentTimestamp();
    
    /**
     * @brief Format time point as string
     */
    std::string formatTimestamp(const std::chrono::steady_clock::time_point& tp);
    
    AircraftConfiguration aircraft_config_;
    double aoa_accuracy_requirement_;
    std::atomic<bool> validation_active_;
    std::atomic<bool> dal_a_certified_;
    
    // Validation tracking
    std::atomic<size_t> total_validations_;
    std::atomic<size_t> accuracy_violations_;
    std::atomic<double> worst_case_error_;
    AircraftState worst_case_state_;
    ControlCommands worst_case_commands_;
    
    // Validation history
    mutable std::mutex mutex_;
    std::deque<ValidationResult> validation_history_;
    std::vector<AoAViolation> aoa_violations_;
    size_t validation_history_size_;
    
    // Flight dynamics model for prediction
    std::unique_ptr<FlightDynamicsModel> flight_dynamics_model_;
};

/**
 * @brief Simplified flight dynamics model for AoA prediction
 */
class FlightDynamicsModel {
public:
    explicit FlightDynamicsModel(const AircraftConfiguration& config);
    
    StatusCode initialize();
    
    struct StateDerivatives {
        double alpha_dot = 0.0;  // AoA rate
        double theta_dot = 0.0;  // Pitch rate
        double q_dot = 0.0;      // Pitch acceleration
    };
    
    StateDerivatives calculateDerivatives(
        const AircraftState& state,
        const ControlCommands& commands);
    
    double getElevatorEffectiveness(const AircraftState& state);

private:
    AircraftConfiguration aircraft_config_;
    
    void initializeAerodynamicCoefficients();
};

} // namespace ap

#endif // FEP_AOA_ACCURACY_VALIDATOR_H