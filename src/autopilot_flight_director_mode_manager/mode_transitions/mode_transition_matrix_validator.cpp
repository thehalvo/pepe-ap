#include "mode_transition_matrix_validator.h"
#include <algorithm>
#include <sstream>
#include <iomanip>

namespace ap {

ModeTransitionMatrixValidator::ModeTransitionMatrixValidator() {
    initializeStandardTransitions();
    initializeEmergencyTransitions();
    initializeApproachTransitions();
    initializeFMSTransitions();
}

void ModeTransitionMatrixValidator::initializeStandardTransitions() {
    // NONE to initial engagement modes
    addTransitionRequirement({
        AutopilotMode::NONE, AutopilotMode::ALTITUDE_HOLD,
        {FlightPhase::CRUISE, FlightPhase::CLIMB, FlightPhase::DESCENT},
        altitudeHoldValidator,
        5.0, 5.0, 1.0,
        "Initial engagement to altitude hold"
    });

    addTransitionRequirement({
        AutopilotMode::NONE, AutopilotMode::HEADING_HOLD,
        {FlightPhase::CRUISE, FlightPhase::CLIMB, FlightPhase::DESCENT},
        [](const AircraftState& state) { return state.bank_angle < 30.0; },
        5.0, 5.0, 1.0,
        "Initial engagement to heading hold"
    });

    // Altitude hold transitions
    addTransitionRequirement({
        AutopilotMode::ALTITUDE_HOLD, AutopilotMode::CLIMB,
        {FlightPhase::CRUISE, FlightPhase::CLIMB},
        [](const AircraftState& state) { return state.indicated_airspeed > 100.0; },
        5.0, 5.0, 1.0,
        "Altitude hold to climb"
    });

    addTransitionRequirement({
        AutopilotMode::ALTITUDE_HOLD, AutopilotMode::DESCENT,
        {FlightPhase::CRUISE, FlightPhase::DESCENT},
        [](const AircraftState& state) { return state.altitude_msl > 1000.0; },
        5.0, 5.0, 1.0,
        "Altitude hold to descent"
    });

    // Climb/Descent transitions
    addTransitionRequirement({
        AutopilotMode::CLIMB, AutopilotMode::ALTITUDE_HOLD,
        {FlightPhase::CRUISE, FlightPhase::CLIMB},
        [](const AircraftState& state) { return std::abs(state.vertical_speed) < 100.0; },
        5.0, 5.0, 2.0,
        "Climb to altitude hold (level off)"
    });

    addTransitionRequirement({
        AutopilotMode::DESCENT, AutopilotMode::ALTITUDE_HOLD,
        {FlightPhase::CRUISE, FlightPhase::DESCENT},
        [](const AircraftState& state) { return std::abs(state.vertical_speed) < 100.0; },
        5.0, 5.0, 2.0,
        "Descent to altitude hold (level off)"
    });

    // Heading hold transitions
    addTransitionRequirement({
        AutopilotMode::HEADING_HOLD, AutopilotMode::LNAV,
        {FlightPhase::CRUISE, FlightPhase::CLIMB, FlightPhase::DESCENT},
        [](const AircraftState& state) { return state.fms_available && state.bank_angle < 25.0; },
        5.0, 5.0, 1.0,
        "Heading hold to LNAV"
    });

    // Cross-mode transitions
    addTransitionRequirement({
        AutopilotMode::ALTITUDE_HOLD, AutopilotMode::LNAV_VNAV,
        {FlightPhase::CRUISE},
        [](const AircraftState& state) { 
            return state.fms_available && state.on_fms_path && 
                   std::abs(state.cross_track_error) < 0.5;
        },
        5.0, 5.0, 2.0,
        "Altitude hold to LNAV/VNAV"
    });

    // Disconnect transitions (always allowed)
    for (int from = 0; from <= static_cast<int>(AutopilotMode::WINDSHEAR_ESCAPE); ++from) {
        if (from == static_cast<int>(AutopilotMode::NONE)) continue;
        
        addTransitionRequirement({
            static_cast<AutopilotMode>(from), AutopilotMode::NONE,
            {FlightPhase::GROUND, FlightPhase::TAKEOFF, FlightPhase::CLIMB, 
             FlightPhase::CRUISE, FlightPhase::DESCENT, FlightPhase::APPROACH, 
             FlightPhase::LANDING, FlightPhase::ROLLOUT},
            [](const AircraftState&) { return true; }, // Always allowed
            10.0, 10.0, 0.5,  // Relaxed limits for disconnect
            "Autopilot disconnect"
        });
    }
}

void ModeTransitionMatrixValidator::initializeEmergencyTransitions() {
    // Go-around from any approach/landing mode
    std::vector<AutopilotMode> approach_modes = {
        AutopilotMode::APPROACH, AutopilotMode::APPROACH_LNAV, 
        AutopilotMode::APPROACH_VNAV, AutopilotMode::AUTOLAND,
        AutopilotMode::LANDING
    };

    for (auto from_mode : approach_modes) {
        addTransitionRequirement({
            from_mode, AutopilotMode::GO_AROUND,
            {FlightPhase::APPROACH, FlightPhase::LANDING},
            goAroundValidator,
            10.0, 10.0, 1.0,  // Relaxed limits for emergency
            "Emergency go-around"
        });
    }

    // Emergency descent from any cruise/climb mode
    std::vector<AutopilotMode> cruise_modes = {
        AutopilotMode::ALTITUDE_HOLD, AutopilotMode::HEADING_HOLD,
        AutopilotMode::CLIMB, AutopilotMode::LNAV, AutopilotMode::VNAV,
        AutopilotMode::LNAV_VNAV
    };

    for (auto from_mode : cruise_modes) {
        addTransitionRequirement({
            from_mode, AutopilotMode::EMERGENCY_DESCENT,
            {FlightPhase::CRUISE, FlightPhase::CLIMB},
            emergencyDescentValidator,
            15.0, 15.0, 2.0,  // Very relaxed for emergency
            "Emergency descent activation"
        });
    }

    // Windshear escape
    addTransitionRequirement({
        AutopilotMode::APPROACH, AutopilotMode::WINDSHEAR_ESCAPE,
        {FlightPhase::APPROACH, FlightPhase::LANDING},
        [](const AircraftState& state) { return state.windshear_detected; },
        20.0, 20.0, 0.5,  // Immediate response required
        "Windshear escape activation"
    });
}

void ModeTransitionMatrixValidator::initializeApproachTransitions() {
    // Descent to approach
    addTransitionRequirement({
        AutopilotMode::DESCENT, AutopilotMode::APPROACH,
        {FlightPhase::DESCENT, FlightPhase::APPROACH},
        approachValidator,
        3.0, 3.0, 3.0,  // Tighter limits for approach
        "Descent to approach"
    });

    // LNAV/VNAV to approach modes
    addTransitionRequirement({
        AutopilotMode::LNAV_VNAV, AutopilotMode::APPROACH_LNAV,
        {FlightPhase::APPROACH},
        [](const AircraftState& state) { 
            return state.localizer_valid && state.altitude_agl < 5000.0;
        },
        3.0, 3.0, 2.0,
        "LNAV/VNAV to approach with lateral guidance"
    });

    // Approach to autoland
    addTransitionRequirement({
        AutopilotMode::APPROACH, AutopilotMode::AUTOLAND,
        {FlightPhase::APPROACH},
        autolandValidator,
        2.0, 2.0, 2.0,  // Very tight for autoland
        "Approach to autoland (CAT III)"
    });

    // Autoland to landing
    addTransitionRequirement({
        AutopilotMode::AUTOLAND, AutopilotMode::LANDING,
        {FlightPhase::LANDING},
        [](const AircraftState& state) { return state.radio_altitude < 50.0; },
        1.0, 1.0, 1.0,  // Extremely tight during flare
        "Autoland to landing flare"
    });

    // Landing to rollout
    addTransitionRequirement({
        AutopilotMode::LANDING, AutopilotMode::ROLLOUT,
        {FlightPhase::LANDING, FlightPhase::ROLLOUT},
        [](const AircraftState& state) { 
            return state.weight_on_wheels && state.ground_speed > 30.0;
        },
        0.0, 2.0, 0.5,  // No bank change on ground
        "Landing to rollout"
    });
}

void ModeTransitionMatrixValidator::initializeFMSTransitions() {
    // LNAV transitions
    addTransitionRequirement({
        AutopilotMode::LNAV, AutopilotMode::LNAV_VNAV,
        {FlightPhase::CRUISE, FlightPhase::CLIMB, FlightPhase::DESCENT},
        [](const AircraftState& state) { 
            return state.vnav_available && state.altitude_constraint_valid;
        },
        5.0, 5.0, 2.0,
        "LNAV to combined LNAV/VNAV"
    });

    // VNAV transitions
    addTransitionRequirement({
        AutopilotMode::VNAV, AutopilotMode::LNAV_VNAV,
        {FlightPhase::CRUISE, FlightPhase::CLIMB, FlightPhase::DESCENT},
        [](const AircraftState& state) { 
            return state.lnav_available && std::abs(state.cross_track_error) < 0.5;
        },
        5.0, 5.0, 2.0,
        "VNAV to combined LNAV/VNAV"
    });

    // LNAV/VNAV decomposition
    addTransitionRequirement({
        AutopilotMode::LNAV_VNAV, AutopilotMode::LNAV,
        {FlightPhase::CRUISE, FlightPhase::CLIMB, FlightPhase::DESCENT},
        [](const AircraftState& state) { return !state.vnav_available; },
        5.0, 5.0, 1.0,
        "LNAV/VNAV to LNAV only"
    });

    addTransitionRequirement({
        AutopilotMode::LNAV_VNAV, AutopilotMode::VNAV,
        {FlightPhase::CRUISE, FlightPhase::CLIMB, FlightPhase::DESCENT},
        [](const AircraftState& state) { return !state.lnav_available; },
        5.0, 5.0, 1.0,
        "LNAV/VNAV to VNAV only"
    });
}

ModeTransitionMatrixValidator::TransitionValidationResult 
ModeTransitionMatrixValidator::validateTransition(
    AutopilotMode from_mode,
    AutopilotMode to_mode,
    const AircraftState& aircraft_state,
    FlightPhase flight_phase
) {
    std::lock_guard<std::mutex> lock(mutex_);
    auto start_time = std::chrono::steady_clock::now();

    TransitionValidationResult result;
    result.is_valid = false;
    result.max_attitude_deviation = 0.0;
    result.max_rate_deviation = 0.0;

    // Get transition requirement
    const TransitionRequirement* requirement = getTransitionRequirement(from_mode, to_mode);
    
    if (!requirement) {
        result.reason = "No transition defined for " + 
                       autopilotModeToString(from_mode) + " to " + 
                       autopilotModeToString(to_mode);
        result.validation_time = std::chrono::duration_cast<std::chrono::milliseconds>(
            std::chrono::steady_clock::now() - start_time);
        return result;
    }

    // Validate flight phase
    auto phase_it = std::find(requirement->allowed_phases.begin(), 
                             requirement->allowed_phases.end(), 
                             flight_phase);
    if (phase_it == requirement->allowed_phases.end()) {
        result.reason = "Transition not allowed in flight phase " + 
                       flightPhaseToString(flight_phase);
        result.validation_time = std::chrono::duration_cast<std::chrono::milliseconds>(
            std::chrono::steady_clock::now() - start_time);
        return result;
    }

    // Validate state conditions
    if (!requirement->state_validator(aircraft_state)) {
        result.reason = "Aircraft state conditions not met";
        result.validation_time = std::chrono::duration_cast<std::chrono::milliseconds>(
            std::chrono::steady_clock::now() - start_time);
        return result;
    }

    // All validations passed
    result.is_valid = true;
    result.reason = "Transition validated: " + requirement->description;
    result.validation_time = std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::steady_clock::now() - start_time);

    return result;
}

ModeTransitionMatrixValidator::ValidationMetrics 
ModeTransitionMatrixValidator::validateCompleteMatrix(const AircraftState& aircraft_state) {
    std::lock_guard<std::mutex> lock(mutex_);
    auto start_time = std::chrono::steady_clock::now();

    ValidationMetrics metrics;
    metrics.total_transitions = 0;
    metrics.validated_transitions = 0;
    metrics.failed_transitions = 0;
    metrics.missing_transitions = 0;

    // Test all possible mode combinations
    const int num_modes = static_cast<int>(AutopilotMode::WINDSHEAR_ESCAPE) + 1;
    
    for (int from = 0; from < num_modes; ++from) {
        for (int to = 0; to < num_modes; ++to) {
            if (from == to) continue; // Skip same-mode transitions
            
            metrics.total_transitions++;
            
            AutopilotMode from_mode = static_cast<AutopilotMode>(from);
            AutopilotMode to_mode = static_cast<AutopilotMode>(to);
            
            const TransitionRequirement* requirement = getTransitionRequirement(from_mode, to_mode);
            
            if (!requirement) {
                metrics.missing_transitions++;
                metrics.missing_pairs.push_back({from_mode, to_mode});
            } else {
                // Validate with representative flight phase
                FlightPhase test_phase = requirement->allowed_phases.empty() ? 
                    FlightPhase::CRUISE : requirement->allowed_phases[0];
                    
                auto result = validateTransition(from_mode, to_mode, aircraft_state, test_phase);
                
                if (result.is_valid) {
                    metrics.validated_transitions++;
                } else {
                    metrics.failed_transitions++;
                }
            }
        }
    }

    metrics.coverage_percentage = 
        (metrics.validated_transitions + metrics.failed_transitions) * 100.0 / metrics.total_transitions;
        
    metrics.total_validation_time = std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::steady_clock::now() - start_time);

    last_validation_metrics_ = metrics;
    return metrics;
}

bool ModeTransitionMatrixValidator::isTransitionMatrixComplete() const {
    std::lock_guard<std::mutex> lock(mutex_);
    
    const int num_modes = static_cast<int>(AutopilotMode::WINDSHEAR_ESCAPE) + 1;
    
    for (int from = 0; from < num_modes; ++from) {
        for (int to = 0; to < num_modes; ++to) {
            if (from == to) continue;
            
            AutopilotMode from_mode = static_cast<AutopilotMode>(from);
            AutopilotMode to_mode = static_cast<AutopilotMode>(to);
            
            if (!getTransitionRequirement(from_mode, to_mode)) {
                return false;
            }
        }
    }
    
    return true;
}

std::vector<std::pair<AutopilotMode, AutopilotMode>> 
ModeTransitionMatrixValidator::getMissingTransitions() const {
    std::lock_guard<std::mutex> lock(mutex_);
    
    std::vector<std::pair<AutopilotMode, AutopilotMode>> missing;
    const int num_modes = static_cast<int>(AutopilotMode::WINDSHEAR_ESCAPE) + 1;
    
    for (int from = 0; from < num_modes; ++from) {
        for (int to = 0; to < num_modes; ++to) {
            if (from == to) continue;
            
            AutopilotMode from_mode = static_cast<AutopilotMode>(from);
            AutopilotMode to_mode = static_cast<AutopilotMode>(to);
            
            if (!getTransitionRequirement(from_mode, to_mode)) {
                missing.push_back({from_mode, to_mode});
            }
        }
    }
    
    return missing;
}

void ModeTransitionMatrixValidator::addTransitionRequirement(const TransitionRequirement& requirement) {
    std::lock_guard<std::mutex> lock(mutex_);
    uint32_t key = createTransitionKey(requirement.from_mode, requirement.to_mode);
    transition_requirements_[key] = requirement;
}

const ModeTransitionMatrixValidator::TransitionRequirement* 
ModeTransitionMatrixValidator::getTransitionRequirement(
    AutopilotMode from_mode,
    AutopilotMode to_mode
) const {
    uint32_t key = createTransitionKey(from_mode, to_mode);
    auto it = transition_requirements_.find(key);
    return (it != transition_requirements_.end()) ? &it->second : nullptr;
}

std::string ModeTransitionMatrixValidator::generateComplianceReport() const {
    std::lock_guard<std::mutex> lock(mutex_);
    std::stringstream report;
    
    report << "=== DO-178C Mode Transition Matrix Compliance Report ===\n\n";
    report << "Total Possible Transitions: " << last_validation_metrics_.total_transitions << "\n";
    report << "Defined Transitions: " 
           << (last_validation_metrics_.validated_transitions + last_validation_metrics_.failed_transitions) << "\n";
    report << "Missing Transitions: " << last_validation_metrics_.missing_transitions << "\n";
    report << "Coverage Percentage: " << std::fixed << std::setprecision(2) 
           << last_validation_metrics_.coverage_percentage << "%\n\n";
    
    report << "Validation Time: " << last_validation_metrics_.total_validation_time.count() << "ms\n\n";
    
    if (!last_validation_metrics_.missing_pairs.empty()) {
        report << "Missing Transition Pairs:\n";
        for (const auto& pair : last_validation_metrics_.missing_pairs) {
            report << "  - " << autopilotModeToString(pair.first) 
                   << " → " << autopilotModeToString(pair.second) << "\n";
        }
    }
    
    report << "\nCompliance Status: " 
           << (isTransitionMatrixComplete() ? "COMPLETE" : "INCOMPLETE") << "\n";
    
    return report.str();
}

// State validator implementations
bool ModeTransitionMatrixValidator::altitudeHoldValidator(const AircraftState& state) {
    return state.altitude_msl > 500.0 &&  // Minimum altitude
           std::abs(state.vertical_speed) < 1000.0 &&  // Not in rapid climb/descent
           state.indicated_airspeed > 80.0 &&  // Above stall speed
           std::abs(state.bank_angle) < 30.0;  // Not in steep turn
}

bool ModeTransitionMatrixValidator::approachValidator(const AircraftState& state) {
    return state.altitude_agl < 10000.0 &&  // Below approach altitude
           state.localizer_valid &&  // ILS available
           state.indicated_airspeed < 250.0 &&  // Below 250 knots
           std::abs(state.bank_angle) < 25.0;  // Limited bank
}

bool ModeTransitionMatrixValidator::goAroundValidator(const AircraftState& state) {
    return state.thrust_available &&  // Engines operational
           !state.weight_on_wheels;  // Not on ground
}

bool ModeTransitionMatrixValidator::autolandValidator(const AircraftState& state) {
    return state.localizer_valid && state.glideslope_valid &&  // CAT III ILS
           state.radio_altitude < 2000.0 &&  // Below decision height
           state.autopilot_dual_channel &&  // Dual channel required
           std::abs(state.localizer_deviation) < 0.5 &&  // On localizer
           std::abs(state.glideslope_deviation) < 0.5;  // On glideslope
}

bool ModeTransitionMatrixValidator::emergencyDescentValidator(const AircraftState& state) {
    return state.cabin_pressure_warning ||  // Pressurization failure
           (state.altitude_msl > 25000.0 && !state.oxygen_available);  // High altitude emergency
}

} // namespace ap