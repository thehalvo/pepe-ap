#ifndef FEP_BANK_ANGLE_ACCURACY_VALIDATOR_H
#define FEP_BANK_ANGLE_ACCURACY_VALIDATOR_H

#include "ap_types.h"
#include "aircraft_configuration.h"
#include <chrono>
#include <vector>
#include <deque>
#include <memory>
#include <mutex>
#include <atomic>

namespace ap {

class BankAngleFlightDynamicsModel;

/**
 * @brief Statistics for bank angle control accuracy analysis
 *
 * @requirement [PR-FEP-04] System shall limit bank angle commands to prevent
 *              exceedance of maximum allowable bank angle plus or minus 2 degrees
 */
struct BankAngleAccuracyStatistics {
    double mean_error = 0.0;
    double std_deviation = 0.0;
    double percentile_95 = 0.0;
    double percentile_99 = 0.0;
    double compliance_rate = 0.0;
    size_t sample_size = 0;
};

/**
 * @brief Result of bank angle control validation
 */
struct BankAngleValidationResult {
    std::chrono::steady_clock::time_point timestamp;
    bool is_valid = false;
    bool meets_requirement = false;
    double actual_bank_angle = 0.0;
    double target_bank_angle = 0.0;
    double predicted_bank_angle = 0.0;
    double bank_angle_error = 0.0;
    BankAngleAccuracyStatistics statistics;
    std::vector<std::string> validation_errors;
};

/**
 * @brief FEP Bank Angle Control Accuracy Validator
 *
 * Implements formal validation of plus or minus 2.0 degree bank angle control accuracy
 * as required by PR-FEP-04 for DO-178C certification.
 *
 * @requirement [PR-FEP-04] System shall limit bank angle commands to prevent
 *              exceedance of maximum allowable bank angle plus or minus 2 degrees
 * @requirement [FR-FEP-03] System shall continuously monitor bank angle relative
 *              to maximum allowable limits
 * @requirement [SR-FEP-01] FEP software shall be assigned DO-178C DAL A
 * @requirement [SR-FEP-02] System shall achieve full DO-178C MC/DC coverage
 *              for all protective logic
 *
 * DAL: A (catastrophic failure condition)
 */
class FEPBankAngleAccuracyValidator {
public:
    /**
     * @brief Constructor
     * @param config Aircraft configuration
     */
    explicit FEPBankAngleAccuracyValidator(const AircraftConfiguration& config);

    /**
     * @brief Initialize the validator
     * @return Status code
     */
    StatusCode initialize();

    /**
     * @brief Validate bank angle control accuracy
     * @param current_state Current aircraft state
     * @param original_commands Original control commands
     * @param protected_commands FEP protected control commands
     * @param target_bank_angle Target bank angle in degrees
     * @return Validation result
     *
     * @requirement [PR-FEP-04] Bank angle accuracy validation at plus or minus 2 degrees
     */
    BankAngleValidationResult validateBankAngleControl(
        const AircraftState& current_state,
        const ControlCommands& original_commands,
        const ControlCommands& protected_commands,
        double target_bank_angle);

    /**
     * @brief Get current accuracy statistics
     * @return Accuracy statistics
     */
    BankAngleAccuracyStatistics getCurrentStatistics() const {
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
     * @return Worst case bank angle error in degrees
     */
    double getWorstCaseError() const { return worst_case_error_; }

    /**
     * @brief Generate certification report for PR-FEP-04 compliance
     * @param filepath Path for report file
     * @return true if successful
     *
     * @requirement [CR-DEL-01] Requirements Traceability Matrix
     * @requirement [CR-DEL-02] Structural Coverage Analysis Report
     */
    bool generateCertificationReport(const std::string& filepath);

    /**
     * @brief Check if validator is DAL A certified
     * @return true if certified
     */
    bool isDALACertified() const { return dal_a_certified_; }

    /**
     * @brief Set bank angle accuracy requirement
     * @param accuracy_deg Accuracy requirement in degrees
     */
    void setAccuracyRequirement(double accuracy_deg) {
        bank_angle_accuracy_requirement_ = accuracy_deg;
    }

    /**
     * @brief Get configured accuracy requirement
     * @return Accuracy requirement in degrees
     */
    double getAccuracyRequirement() const {
        return bank_angle_accuracy_requirement_;
    }

private:
    /**
     * @brief Bank angle prediction result
     */
    struct BankAnglePrediction {
        double predicted_bank_angle = 0.0;
        double roll_rate = 0.0;
        double settling_time = 0.0;
        double confidence = 0.0;
    };

    /**
     * @brief Bank angle violation record for certification traceability
     *
     * @requirement [DR-FEP-03] Log all protection activations with timestamps
     *              and aircraft state for post flight analysis
     */
    struct BankAngleViolation {
        std::chrono::steady_clock::time_point timestamp;
        AircraftState state;
        ControlCommands commands;
        double target_bank_angle;
        double actual_error;
        double predicted_settling_time;
    };

    /**
     * @brief Predict bank angle response to control input
     */
    BankAnglePrediction predictBankAngleResponse(
        const AircraftState& state,
        const ControlCommands& commands);

    /**
     * @brief Calculate prediction confidence based on flight conditions
     */
    double calculatePredictionConfidence(
        const AircraftState& state,
        const ControlCommands& commands);

    /**
     * @brief Add result to validation history
     */
    void addToHistory(const BankAngleValidationResult& result);

    /**
     * @brief Analyze accuracy trend from history
     */
    BankAngleAccuracyStatistics analyzeAccuracyTrend() const;

    /**
     * @brief Get current timestamp as string for reporting
     */
    std::string getCurrentTimestamp();

    /**
     * @brief Format time point as string for reporting
     */
    std::string formatTimestamp(const std::chrono::steady_clock::time_point& tp);

    AircraftConfiguration aircraft_config_;
    double bank_angle_accuracy_requirement_;
    std::atomic<bool> validation_active_;
    std::atomic<bool> dal_a_certified_;

    std::atomic<size_t> total_validations_;
    std::atomic<size_t> accuracy_violations_;
    std::atomic<double> worst_case_error_;
    AircraftState worst_case_state_;
    ControlCommands worst_case_commands_;

    mutable std::mutex mutex_;
    std::deque<BankAngleValidationResult> validation_history_;
    std::vector<BankAngleViolation> bank_angle_violations_;
    size_t validation_history_size_;

    std::unique_ptr<BankAngleFlightDynamicsModel> flight_dynamics_model_;
};

/**
 * @brief Flight dynamics model for bank angle prediction
 *
 * Implements roll axis dynamics for predicting bank angle response
 * to aileron control inputs per DO-178C requirements.
 *
 * @requirement [FR-FCC-01] Execute real time control algorithms for roll control laws
 * @requirement [PR-FCC-06] Control law computations with minimum 32 bit floating point
 */
class BankAngleFlightDynamicsModel {
public:
    explicit BankAngleFlightDynamicsModel(const AircraftConfiguration& config);

    StatusCode initialize();

    struct RollStateDerivatives {
        double phi_dot = 0.0;    // Roll angle rate (deg/s)
        double p_dot = 0.0;      // Roll rate acceleration (deg/s^2)
        double beta_effect = 0.0; // Sideslip coupling effect
    };

    /**
     * @brief Calculate roll axis state derivatives
     * @param state Current aircraft state
     * @param commands Control commands
     * @return Roll state derivatives
     */
    RollStateDerivatives calculateDerivatives(
        const AircraftState& state,
        const ControlCommands& commands);

    /**
     * @brief Get aileron effectiveness at current flight condition
     * @param state Current aircraft state
     * @return Aileron effectiveness factor (degrees bank per unit aileron)
     */
    double getAileronEffectiveness(const AircraftState& state);

    /**
     * @brief Get roll damping coefficient
     * @param state Current aircraft state
     * @return Roll damping coefficient
     */
    double getRollDamping(const AircraftState& state);

private:
    AircraftConfiguration aircraft_config_;

    void initializeAerodynamicCoefficients();

    double Cl_da_ = 0.0;     // Roll moment coefficient due to aileron
    double Cl_p_ = 0.0;      // Roll damping derivative
    double Cl_beta_ = 0.0;   // Dihedral effect derivative
};

} // namespace ap

#endif // FEP_BANK_ANGLE_ACCURACY_VALIDATOR_H
