#ifndef FEP_OVERSPEED_PITCH_CALCULATOR_H
#define FEP_OVERSPEED_PITCH_CALCULATOR_H

#include "ap_types.h"
#include "aircraft_configuration.h"
#include <chrono>
#include <vector>
#include <deque>
#include <memory>
#include <mutex>
#include <atomic>

namespace ap {

// Forward declarations
class AerodynamicModel;
class PitchDynamicsModel;

/**
 * @brief Components of the pitch command calculation
 */
struct PitchCommandComponents {
    double proportional = 0.0;   // Speed excess feedback
    double derivative = 0.0;     // Acceleration damping
    double integral = 0.0;       // Not used for transient protection
    double feedforward = 0.0;    // Energy state compensation
};

/**
 * @brief Expected response from pitch command
 */
struct ExpectedResponse {
    double pitch_rate = 0.0;           // degrees/second
    double deceleration_rate = 0.0;    // knots/second
    double settling_time = 0.0;        // seconds
    double time_to_target = 0.0;       // seconds to reach target speed
    double effectiveness = 0.0;        // 0.0 to 1.0 normalized
};

/**
 * @brief Result of pitch command calculation
 */
struct PitchCommandResult {
    std::chrono::steady_clock::time_point timestamp;
    bool command_valid = false;
    bool protection_active = false;
    
    double current_airspeed = 0.0;
    double vmo = 0.0;
    double target_margin = 0.0;
    double speed_excess = 0.0;
    
    double pitch_command = 0.0;  // Elevator command (negative for nose-up)
    PitchCommandComponents command_components;
    ExpectedResponse expected_response;
};

/**
 * @brief FEP Overspeed Nose-Up Pitch Command Calculator
 * 
 * Implements formal calculation of nose-up pitch commands
 * for overspeed protection as required by DO-178C Section 4.2
 * 
 * DAL: A (catastrophic failure condition)
 */
class FEPOverspeedPitchCalculator {
public:
    /**
     * @brief Constructor
     * @param config Aircraft configuration
     */
    explicit FEPOverspeedPitchCalculator(const AircraftConfiguration& config);
    
    /**
     * @brief Initialize the calculator
     * @return Status code
     */
    StatusCode initialize();
    
    /**
     * @brief Calculate nose-up pitch command for overspeed protection
     * @param state Current aircraft state
     * @param vmo Maximum operating speed
     * @param target_margin Desired margin below VMO
     * @return Pitch command result
     */
    PitchCommandResult calculateNoseUpCommand(
        const AircraftState& state,
        double vmo,
        double target_margin);
    
    /**
     * @brief Get total calculations performed
     * @return Total calculation count
     */
    size_t getTotalCalculations() const { return total_calculations_; }
    
    /**
     * @brief Set maximum nose-up pitch rate
     * @param rate_deg_per_sec Maximum rate in degrees/second
     */
    void setMaxNoseUpRate(double rate_deg_per_sec) { 
        max_nose_up_rate_ = rate_deg_per_sec; 
    }
    
    /**
     * @brief Set maximum pitch command magnitude
     * @param command Maximum command (negative for nose-up)
     */
    void setMaxPitchCommand(double command) { 
        max_pitch_command_ = command; 
    }
    
    /**
     * @brief Set command rate limit
     * @param rate_limit Rate limit per control cycle
     */
    void setCommandRateLimit(double rate_limit) { 
        command_rate_limit_ = rate_limit; 
    }
    
    /**
     * @brief Generate formal design report
     * @param filepath Path for report file
     * @return true if successful
     */
    bool generateDesignReport(const std::string& filepath);
    
    /**
     * @brief Check if calculator is DAL-A certified
     * @return true if certified
     */
    bool isDALACertified() const { return dal_a_certified_; }

private:
    /**
     * @brief Calculate pitch command components
     */
    PitchCommandComponents calculatePitchComponents(
        const AircraftState& state,
        double speed_excess,
        double vmo);
    
    /**
     * @brief Apply command shaping based on flight conditions
     */
    double applyCommandShaping(double raw_command, const AircraftState& state);
    
    /**
     * @brief Apply rate limiting to command
     */
    double applyRateLimit(double command);
    
    /**
     * @brief Validate and limit final command
     */
    double validateAndLimitCommand(double command, const AircraftState& state);
    
    /**
     * @brief Calculate expected response from command
     */
    ExpectedResponse calculateExpectedResponse(
        const AircraftState& state,
        double pitch_command);
    
    /**
     * @brief Verify command will be effective
     */
    bool verifyCommandEffectiveness(
        const AircraftState& state,
        const PitchCommandResult& result);
    
    /**
     * @brief Add result to calculation history
     */
    void addToHistory(const PitchCommandResult& result);
    
    /**
     * @brief Get current timestamp as string
     */
    std::string getCurrentTimestamp();
    
    AircraftConfiguration aircraft_config_;
    double max_nose_up_rate_;
    double max_pitch_command_;
    double command_rate_limit_;
    double last_command_;
    std::atomic<bool> dal_a_certified_;
    
    // Calculation tracking
    std::atomic<size_t> total_calculations_;
    
    // Calculation history
    std::mutex mutex_;
    std::deque<PitchCommandResult> calculation_history_;
    
    // Models
    std::unique_ptr<AerodynamicModel> aero_model_;
    std::unique_ptr<PitchDynamicsModel> pitch_dynamics_;
};

/**
 * @brief Simplified aerodynamic model for drag calculations
 */
class AerodynamicModel {
public:
    explicit AerodynamicModel(const AircraftConfiguration& config);
    
    StatusCode initialize();
    
    double calculateDragIncrease(const AircraftState& state, double pitch_rate);

private:
    AircraftConfiguration aircraft_config_;
};

/**
 * @brief Pitch dynamics model for response prediction
 */
class PitchDynamicsModel {
public:
    explicit PitchDynamicsModel(const AircraftConfiguration& config);
    
    StatusCode initialize();
    
    double predictPitchRate(const AircraftState& state, double elevator_command);
    
    double predictSettlingTime(const AircraftState& state, double elevator_command);

private:
    AircraftConfiguration aircraft_config_;
};

} // namespace ap

#endif // FEP_OVERSPEED_PITCH_CALCULATOR_H