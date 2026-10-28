#ifndef FEP_RECOVERY_VALIDATION_H
#define FEP_RECOVERY_VALIDATION_H

#include "ap_types.h"
#include "flight_envelope_protection.h"
#include "aircraft_configuration.h"
#include <vector>
#include <string>
#include <memory>
#include <chrono>
#include <map>
#include <functional>
#include <limits>

namespace ap {
namespace validation {

/**
 * @brief Recovery scenario types
 */
enum class RecoveryScenarioType {
    STALL_RECOVERY,              // Recovery from approach to stall
    OVERSPEED_RECOVERY,          // Recovery from VMO/MMO exceedance
    UPSET_RECOVERY,              // Recovery from extreme attitudes
    OVERBANK_RECOVERY,           // Recovery from excessive bank angle
    HIGH_G_RECOVERY,             // Recovery from g-limit exceedance
    LOW_G_RECOVERY,              // Recovery from negative g
    WINDSHEAR_ESCAPE,            // Recovery from windshear
    SPIN_RECOVERY,               // Recovery from incipient spin
    DEEP_STALL_RECOVERY,         // Recovery from deep stall
    MACH_TUCK_RECOVERY,          // Recovery from high-speed instability
    COMBINED_LIMIT_RECOVERY      // Recovery from multiple limits
};

/**
 * @brief Recovery validation criteria
 */
struct RecoveryValidationCriteria {
    // Timing requirements
    double max_detection_time_ms = 200.0;
    double max_intervention_time_ms = 200.0;
    double max_recovery_time_sec = 5.0;

    // Performance requirements
    double min_recovery_margin = 0.1;
    double max_altitude_loss_ft = 1000.0;
    double max_speed_excursion_kts = 20.0;
    double max_g_excursion = 0.5;

    // Safety requirements
    bool maintain_control_authority = true;
    bool prevent_secondary_exceedance = true;
    bool allow_pilot_override = true;

    // Effectiveness metrics
    double target_recovery_rate = 95.0;
    double acceptable_overshoot = 0.05;
};

/**
 * @brief Recovery phase tracking
 */
enum class RecoveryPhase {
    PRE_EXCEEDANCE,     // Normal flight
    APPROACHING_LIMIT,  // Approaching envelope limit
    LIMIT_EXCEEDED,     // Limit has been exceeded
    INTERVENTION_ACTIVE,// FEP intervention active
    RECOVERY_INITIATED, // Recovery maneuver started
    RECOVERING,         // Active recovery in progress
    STABILIZING,        // Returning to stable flight
    RECOVERED,          // Safe flight restored
    FAILED              // Recovery failed
};

/**
 * @brief Recovery state tracking
 */
struct RecoveryState {
    RecoveryPhase phase;
    double phase_start_time;
    double phase_duration;

    // State at exceedance
    AircraftState exceedance_state;
    EnvelopeLimit exceeded_limit;
    double exceedance_magnitude;

    // Recovery progress
    double recovery_progress_percent;
    double margin_to_limit;
    double recovery_rate;

    // Control effectiveness
    double control_authority_remaining;
    bool pilot_override_active;
    double override_force_applied;
};

/**
 * @brief Recovery validation result
 */
struct RecoveryValidationResult {
    RecoveryScenarioType scenario_type = RecoveryScenarioType::COMBINED_LIMIT_RECOVERY;
    std::string scenario_name;
    bool validation_passed = false;

    // Timing analysis
    double detection_time_ms = std::numeric_limits<double>::quiet_NaN();
    double intervention_time_ms = std::numeric_limits<double>::quiet_NaN();
    double total_recovery_time_sec = std::numeric_limits<double>::quiet_NaN();
    bool timing_requirements_met = false;

    // Recovery effectiveness
    double min_margin_achieved = 0.0;
    double max_excursion_magnitude = 0.0;
    std::vector<RecoveryState> recovery_timeline;

    // Safety analysis
    bool control_maintained = false;
    bool secondary_exceedances = false;
    std::vector<std::string> safety_violations;

    // Performance metrics
    double altitude_loss_ft = 0.0;
    double speed_excursion_kts = 0.0;
    double max_g_load = 0.0;
    double max_bank_angle = 0.0;

    // Pilot interaction
    int override_attempts = 0;
    double max_override_force = 0.0;
    bool override_successful = false;

    // Data quality
    double data_validity_percent = 0.0;
    std::vector<std::string> anomalies;
};

/**
 * @brief Recovery validation system for FEP
 *
 * Validates that FEP enables safe recovery to normal flight
 * after envelope exceedances or upset conditions
 *
 * DAL: A (safety critical for recovery validation)
 */
class FEPRecoveryValidation {
public:
    FEPRecoveryValidation();
    ~FEPRecoveryValidation();

    /**
     * @brief Initialize the recovery validation system
     * @param config Aircraft configuration
     * @param fep Flight envelope protection instance
     * @return Success status
     */
    bool initialize(const AircraftConfiguration& config,
                   std::shared_ptr<FlightEnvelopeProtection> fep);

    /**
     * @brief Set validation criteria for a scenario type
     * @param scenario Scenario type
     * @param criteria Validation criteria
     */
    void setValidationCriteria(RecoveryScenarioType scenario,
                              const RecoveryValidationCriteria& criteria);

    /**
     * @brief Start recovery validation for a scenario
     * @param scenario Recovery scenario type
     * @param initial_state Initial aircraft state
     * @return Success status
     */
    bool startValidation(RecoveryScenarioType scenario,
                        const AircraftState& initial_state);

    /**
     * @brief Update validation with current state
     * State timestamps must increase and use the same monotonic clock as the initial state.
     * @param current_state Current aircraft state
     * @param pilot_commands Current pilot commands
     * @param fep_commands FEP output commands
     */
    void updateValidation(const AircraftState& current_state,
                         const ControlCommands& pilot_commands,
                         const ControlCommands& fep_commands);

    /**
     * @brief Complete validation and get results
     * @return Validation results
     */
    RecoveryValidationResult completeValidation();

    /**
     * @brief Check if recovery is in progress
     * @return True if recovery active
     */
    bool isRecoveryActive() const;

    /**
     * @brief Get current recovery phase
     * @return Current recovery phase
     */
    RecoveryPhase getCurrentPhase() const;

    /**
     * @brief Get recovery progress percentage
     * @return Progress 0-100%
     */
    double getRecoveryProgress() const;

    /**
     * @brief Validate a complete recovery sequence
     * @param states Sequence of aircraft states
     * @param pilot_inputs Pilot command sequence
     * @param fep_outputs FEP command sequence
     * @return Validation result
     */
    RecoveryValidationResult validateRecoverySequence(
        const std::vector<AircraftState>& states,
        const std::vector<ControlCommands>& pilot_inputs,
        const std::vector<ControlCommands>& fep_outputs);

    /**
     * @brief Generate recovery validation report
     * @param results Vector of validation results
     * @param output_path Report output path
     * @return Success status
     */
    bool generateValidationReport(
        const std::vector<RecoveryValidationResult>& results,
        const std::string& output_path);

    /**
     * @brief Register monitoring callback
     * @param callback Callback for recovery events
     */
    void registerMonitoringCallback(
        std::function<void(const RecoveryState&)> callback);

private:
    struct ValidationState;
    std::unique_ptr<ValidationState> state_;

    // Internal methods
    void detectPhaseTransition(const AircraftState& current_state);
    void updateRecoveryMetrics(const AircraftState& current_state);
    bool checkRecoveryComplete(const AircraftState& current_state);
    void analyzeControlEffectiveness(const ControlCommands& pilot,
                                    const ControlCommands& fep);
    double calculateRecoveryProgress(const AircraftState& current,
                                   const AircraftState& target);
    RecoveryScenarioType detectScenarioType(const std::vector<AircraftState>& states);
    std::string getScenarioName(RecoveryScenarioType type);
};

/**
 * @brief Recovery scenario generator
 */
class RecoveryScenarioGenerator {
public:
    /**
     * @brief Generate stall recovery scenario
     * @param altitude Initial altitude
     * @param severity Stall severity (0-1)
     * @return Initial state and expected recovery
     */
    static std::pair<AircraftState, RecoveryValidationCriteria>
        generateStallRecoveryScenario(double altitude, double severity);

    /**
     * @brief Generate overspeed recovery scenario
     * @param altitude Initial altitude
     * @param speed_excess Excess speed above VMO
     * @return Initial state and criteria
     */
    static std::pair<AircraftState, RecoveryValidationCriteria>
        generateOverspeedRecoveryScenario(double altitude, double speed_excess);

    /**
     * @brief Generate upset recovery scenario
     * @param upset_type Type of upset condition
     * @return Initial state and criteria
     */
    static std::pair<AircraftState, RecoveryValidationCriteria>
        generateUpsetRecoveryScenario(const std::string& upset_type);

    /**
     * @brief Generate combined limit scenario
     * @param limits Vector of limits to exceed
     * @return Initial state and criteria
     */
    static std::pair<AircraftState, RecoveryValidationCriteria>
        generateCombinedLimitScenario(const std::vector<LimitType>& limits);
};

/**
 * @brief Recovery effectiveness analyzer
 */
class RecoveryEffectivenessAnalyzer {
public:
    /**
     * @brief Analyze recovery time distribution
     * @param results Vector of recovery results
     * @return Statistical analysis
     */
    static std::map<std::string, double> analyzeRecoveryTimes(
        const std::vector<RecoveryValidationResult>& results);

    /**
     * @brief Analyze control authority usage
     * @param results Recovery results
     * @return Control usage statistics
     */
    static std::map<std::string, double> analyzeControlUsage(
        const std::vector<RecoveryValidationResult>& results);

    /**
     * @brief Calculate recovery success rate
     * @param results Recovery results
     * @return Success rate by scenario type
     */
    static std::map<RecoveryScenarioType, double> calculateSuccessRates(
        const std::vector<RecoveryValidationResult>& results);

    /**
     * @brief Identify recovery improvement areas
     * @param results Recovery results
     * @return Recommendations
     */
    static std::vector<std::string> identifyImprovementAreas(
        const std::vector<RecoveryValidationResult>& results);
};

} // namespace validation
} // namespace ap

#endif // FEP_RECOVERY_VALIDATION_H
