#pragma once

#include "ap_types.h"
#include <vector>
#include <unordered_map>
#include <string>
#include <functional>
#include <chrono>
#include <mutex>

namespace ap {

/**
 * @brief Mode Transition Matrix Validator
 * 
 * Validates all possible mode transitions against DO-178C DAL B requirements.
 * Ensures complete coverage of all mode combinations and validates:
 * - Transition safety conditions
 * - Aircraft state requirements
 * - Timing constraints (< 1 second)
 * - Control handover smoothness (< ±5° attitude change)
 */
class ModeTransitionMatrixValidator {
public:
    struct TransitionValidationResult {
        bool is_valid;
        std::string reason;
        std::chrono::milliseconds validation_time;
        double max_attitude_deviation;  // degrees
        double max_rate_deviation;      // degrees/sec
    };

    struct TransitionRequirement {
        AutopilotMode from_mode;
        AutopilotMode to_mode;
        std::vector<FlightPhase> allowed_phases;
        std::function<bool(const AircraftState&)> state_validator;
        double max_bank_change;    // degrees
        double max_pitch_change;   // degrees
        double max_transition_time; // seconds
        std::string description;
    };

    struct ValidationMetrics {
        size_t total_transitions;
        size_t validated_transitions;
        size_t failed_transitions;
        size_t missing_transitions;
        std::vector<std::pair<AutopilotMode, AutopilotMode>> missing_pairs;
        std::chrono::milliseconds total_validation_time;
        double coverage_percentage;
    };

    ModeTransitionMatrixValidator();

    // Validate a specific transition
    TransitionValidationResult validateTransition(
        AutopilotMode from_mode,
        AutopilotMode to_mode,
        const AircraftState& aircraft_state,
        FlightPhase flight_phase
    );

    // Validate all possible transitions
    ValidationMetrics validateCompleteMatrix(const AircraftState& aircraft_state);

    // Check if transition matrix is complete (all combinations covered)
    bool isTransitionMatrixComplete() const;

    // Get missing transitions
    std::vector<std::pair<AutopilotMode, AutopilotMode>> getMissingTransitions() const;

    // Add custom transition requirement
    void addTransitionRequirement(const TransitionRequirement& requirement);

    // Generate DO-178C compliance report
    std::string generateComplianceReport() const;

    // Get transition requirements for a specific mode pair
    const TransitionRequirement* getTransitionRequirement(
        AutopilotMode from_mode,
        AutopilotMode to_mode
    ) const;

private:
    void initializeStandardTransitions();
    void initializeEmergencyTransitions();
    void initializeApproachTransitions();
    void initializeFMSTransitions();
    
    bool validateStateConditions(
        const TransitionRequirement& requirement,
        const AircraftState& aircraft_state,
        FlightPhase flight_phase
    );

    bool validateTimingConstraints(
        const TransitionRequirement& requirement,
        std::chrono::milliseconds actual_time
    );

    bool validateAttitudeConstraints(
        const TransitionRequirement& requirement,
        double actual_bank_change,
        double actual_pitch_change
    );

    std::unordered_map<uint32_t, TransitionRequirement> transition_requirements_;
    mutable std::mutex mutex_;
    ValidationMetrics last_validation_metrics_;

    // Helper to create unique key for mode pair
    uint32_t createTransitionKey(AutopilotMode from, AutopilotMode to) const {
        return (static_cast<uint32_t>(from) << 16) | static_cast<uint32_t>(to);
    }

    // Standard state validators
    static bool altitudeHoldValidator(const AircraftState& state);
    static bool approachValidator(const AircraftState& state);
    static bool goAroundValidator(const AircraftState& state);
    static bool autolandValidator(const AircraftState& state);
    static bool emergencyDescentValidator(const AircraftState& state);
};

} // namespace ap