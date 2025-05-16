#include "autopilot_flight_director.h"
#include <chrono>
#include <iostream>

namespace ap {

AutopilotFlightDirector::AutopilotFlightDirector()
    : active_mode_(AutopilotMode::NONE),
      last_mode_change_time_(std::chrono::steady_clock::now()),
      pilot_override_active_(false) {
    
    // Initialize armed modes
    armed_modes_[AutopilotMode::ALTITUDE_HOLD] = false;
    armed_modes_[AutopilotMode::HEADING_HOLD] = false;
    armed_modes_[AutopilotMode::APPROACH] = false;
    armed_modes_[AutopilotMode::GO_AROUND] = false;
    armed_modes_[AutopilotMode::CLIMB] = false;
    armed_modes_[AutopilotMode::DESCENT] = false;
    
    // Initialize mode targets with defaults
    mode_targets_[AutopilotMode::ALTITUDE_HOLD] = 0.0;  // Default altitude (feet)
    mode_targets_[AutopilotMode::HEADING_HOLD] = 0.0;   // Default heading (degrees)
    mode_targets_[AutopilotMode::APPROACH] = 0.0;       // Default approach target (varies by type)
    mode_targets_[AutopilotMode::GO_AROUND] = 0.0;      // Default go-around target
    mode_targets_[AutopilotMode::CLIMB] = 1000.0;       // Default climb rate (feet per minute)
    mode_targets_[AutopilotMode::DESCENT] = -500.0;     // Default descent rate (feet per minute)
    
    // Initialize mode annunciations
    for (auto& pair : armed_modes_) {
        ModeAnnunciation annunciation;
        annunciation.mode = pair.first;
        annunciation.active = false;
        annunciation.armed = false;
        annunciation.activation_time = std::chrono::steady_clock::time_point();
        annunciation.deactivation_time = std::chrono::steady_clock::time_point();
        mode_annunciations_[pair.first] = annunciation;
    }
    
    // Define valid mode transitions
    // From NONE to any mode
    valid_transitions_.push_back({AutopilotMode::NONE, AutopilotMode::ALTITUDE_HOLD, true, "Direct engagement"});
    valid_transitions_.push_back({AutopilotMode::NONE, AutopilotMode::HEADING_HOLD, true, "Direct engagement"});
    valid_transitions_.push_back({AutopilotMode::NONE, AutopilotMode::APPROACH, true, "Direct engagement"});
    valid_transitions_.push_back({AutopilotMode::NONE, AutopilotMode::GO_AROUND, true, "Direct engagement"});
    valid_transitions_.push_back({AutopilotMode::NONE, AutopilotMode::CLIMB, true, "Direct engagement"});
    valid_transitions_.push_back({AutopilotMode::NONE, AutopilotMode::DESCENT, true, "Direct engagement"});
    
    // From ALTITUDE_HOLD to other modes
    valid_transitions_.push_back({AutopilotMode::ALTITUDE_HOLD, AutopilotMode::HEADING_HOLD, true, "Can add heading hold while maintaining altitude"});
    valid_transitions_.push_back({AutopilotMode::ALTITUDE_HOLD, AutopilotMode::APPROACH, true, "Transition to approach mode"});
    valid_transitions_.push_back({AutopilotMode::ALTITUDE_HOLD, AutopilotMode::CLIMB, true, "Transition to climb mode"});
    valid_transitions_.push_back({AutopilotMode::ALTITUDE_HOLD, AutopilotMode::DESCENT, true, "Transition to descent mode"});
    valid_transitions_.push_back({AutopilotMode::ALTITUDE_HOLD, AutopilotMode::GO_AROUND, true, "Emergency go-around"});
    valid_transitions_.push_back({AutopilotMode::ALTITUDE_HOLD, AutopilotMode::NONE, true, "Disengage autopilot"});
    
    // From HEADING_HOLD to other modes
    valid_transitions_.push_back({AutopilotMode::HEADING_HOLD, AutopilotMode::ALTITUDE_HOLD, true, "Can add altitude hold while maintaining heading"});
    valid_transitions_.push_back({AutopilotMode::HEADING_HOLD, AutopilotMode::APPROACH, true, "Transition to approach mode"});
    valid_transitions_.push_back({AutopilotMode::HEADING_HOLD, AutopilotMode::CLIMB, true, "Transition to climb mode"});
    valid_transitions_.push_back({AutopilotMode::HEADING_HOLD, AutopilotMode::DESCENT, true, "Transition to descent mode"});
    valid_transitions_.push_back({AutopilotMode::HEADING_HOLD, AutopilotMode::GO_AROUND, true, "Emergency go-around"});
    valid_transitions_.push_back({AutopilotMode::HEADING_HOLD, AutopilotMode::NONE, true, "Disengage autopilot"});
    
    // From APPROACH to other modes
    valid_transitions_.push_back({AutopilotMode::APPROACH, AutopilotMode::GO_AROUND, true, "Execute go-around procedure"});
    valid_transitions_.push_back({AutopilotMode::APPROACH, AutopilotMode::NONE, true, "Disengage autopilot"});
    valid_transitions_.push_back({AutopilotMode::APPROACH, AutopilotMode::ALTITUDE_HOLD, false, "Invalid during approach"});
    valid_transitions_.push_back({AutopilotMode::APPROACH, AutopilotMode::HEADING_HOLD, false, "Invalid during approach"});
    valid_transitions_.push_back({AutopilotMode::APPROACH, AutopilotMode::CLIMB, false, "Use go-around instead"});
    valid_transitions_.push_back({AutopilotMode::APPROACH, AutopilotMode::DESCENT, false, "Already descending in approach"});
    
    // From GO_AROUND to other modes
    valid_transitions_.push_back({AutopilotMode::GO_AROUND, AutopilotMode::ALTITUDE_HOLD, true, "Transition to altitude hold after go-around"});
    valid_transitions_.push_back({AutopilotMode::GO_AROUND, AutopilotMode::HEADING_HOLD, true, "Transition to heading hold after go-around"});
    valid_transitions_.push_back({AutopilotMode::GO_AROUND, AutopilotMode::CLIMB, true, "Transition to climb after go-around"});
    valid_transitions_.push_back({AutopilotMode::GO_AROUND, AutopilotMode::NONE, true, "Disengage autopilot"});
    valid_transitions_.push_back({AutopilotMode::GO_AROUND, AutopilotMode::APPROACH, false, "Invalid after go-around"});
    valid_transitions_.push_back({AutopilotMode::GO_AROUND, AutopilotMode::DESCENT, false, "Invalid after go-around"});
    
    // From CLIMB to other modes
    valid_transitions_.push_back({AutopilotMode::CLIMB, AutopilotMode::ALTITUDE_HOLD, true, "Transition to altitude hold after reaching target"});
    valid_transitions_.push_back({AutopilotMode::CLIMB, AutopilotMode::HEADING_HOLD, true, "Can add heading hold while climbing"});
    valid_transitions_.push_back({AutopilotMode::CLIMB, AutopilotMode::APPROACH, true, "Transition to approach mode"});
    valid_transitions_.push_back({AutopilotMode::CLIMB, AutopilotMode::GO_AROUND, true, "Emergency go-around"});
    valid_transitions_.push_back({AutopilotMode::CLIMB, AutopilotMode::DESCENT, true, "Transition to descent mode"});
    valid_transitions_.push_back({AutopilotMode::CLIMB, AutopilotMode::NONE, true, "Disengage autopilot"});
    
    // From DESCENT to other modes
    valid_transitions_.push_back({AutopilotMode::DESCENT, AutopilotMode::ALTITUDE_HOLD, true, "Transition to altitude hold after reaching target"});
    valid_transitions_.push_back({AutopilotMode::DESCENT, AutopilotMode::HEADING_HOLD, true, "Can add heading hold while descending"});
    valid_transitions_.push_back({AutopilotMode::DESCENT, AutopilotMode::APPROACH, true, "Transition to approach mode"});
    valid_transitions_.push_back({AutopilotMode::DESCENT, AutopilotMode::GO_AROUND, true, "Emergency go-around"});
    valid_transitions_.push_back({AutopilotMode::DESCENT, AutopilotMode::CLIMB, true, "Transition to climb mode"});
    valid_transitions_.push_back({AutopilotMode::DESCENT, AutopilotMode::NONE, true, "Disengage autopilot"});
}

AutopilotFlightDirector::~AutopilotFlightDirector() {
    // Nothing to do in destructor
}

StatusCode AutopilotFlightDirector::initialize() {
    std::lock_guard<std::mutex> lock(mutex_);
    
    // Reset to initial state
    active_mode_ = AutopilotMode::NONE;
    
    // Reset all armed modes to false
    for (auto& pair : armed_modes_) {
        pair.second = false;
    }
    
    // Reset mode annunciations
    for (auto& pair : mode_annunciations_) {
        pair.second.active = false;
        pair.second.armed = false;
    }
    
    pilot_override_active_ = false;
    
    // Reset last mode change time
    last_mode_change_time_ = std::chrono::steady_clock::now();
    
    return StatusCode::OK;
}

StatusCode AutopilotFlightDirector::processInputs(const AircraftState& state, const ControlCommands& pilot_input) {
    std::lock_guard<std::mutex> lock(mutex_);
    
    // Check for pilot override first
    bool override_detected = false;
    
    // Check if control inputs exceed override thresholds
    // These thresholds would be determined based on aircraft type and control feel
    if (std::abs(pilot_input.elevator) > 0.3 || 
        std::abs(pilot_input.aileron) > 0.3 || 
        std::abs(pilot_input.rudder) > 0.3) {
        override_detected = true;
    }
    
    // Process any detected override
    if (override_detected && !pilot_override_active_) {
        processPilotOverride(true);
    } else if (!override_detected && pilot_override_active_) {
        processPilotOverride(false);
    }
    
    // Check for automatic mode transitions
    
    // For example, if in CLIMB mode and we've reached or exceeded the target altitude,
    // we should transition to ALTITUDE_HOLD
    if (active_mode_ == AutopilotMode::CLIMB) {
        double target_altitude = mode_targets_[AutopilotMode::ALTITUDE_HOLD];
        if (state.altitude >= target_altitude) {
            // We've reached our target altitude, transition to ALTITUDE_HOLD
            performTransition(AutopilotMode::ALTITUDE_HOLD);
        }
    }
    
    // Similarly for DESCENT mode
    if (active_mode_ == AutopilotMode::DESCENT) {
        double target_altitude = mode_targets_[AutopilotMode::ALTITUDE_HOLD];
        if (state.altitude <= target_altitude) {
            // We've reached our target altitude, transition to ALTITUDE_HOLD
            performTransition(AutopilotMode::ALTITUDE_HOLD);
        }
    }
    
    // Additional automatic mode transitions would be implemented here based on
    // specific aircraft and autopilot requirements
    
    return StatusCode::OK;
}

AutopilotMode AutopilotFlightDirector::getActiveMode() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return active_mode_;
}

StatusCode AutopilotFlightDirector::engageMode(AutopilotMode mode) {
    std::lock_guard<std::mutex> lock(mutex_);
    
    // Check if the transition is valid
    if (!isTransitionValid(active_mode_, mode)) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }
    
    // Perform the mode transition
    return performTransition(mode);
}

StatusCode AutopilotFlightDirector::armMode(AutopilotMode mode) {
    std::lock_guard<std::mutex> lock(mutex_);
    
    // Cannot arm NONE mode
    if (mode == AutopilotMode::NONE) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }
    
    // Update the armed state for this mode
    armed_modes_[mode] = true;
    
    // Update the mode annunciation
    updateModeAnnunciation(mode, false, true);
    
    return StatusCode::OK;
}

StatusCode AutopilotFlightDirector::disengageAll() {
    std::lock_guard<std::mutex> lock(mutex_);
    
    // Store the previous mode for notification
    AutopilotMode previous_mode = active_mode_;
    
    // Set active mode to NONE
    active_mode_ = AutopilotMode::NONE;
    
    // Clear all armed modes
    for (auto& pair : armed_modes_) {
        pair.second = false;
    }
    
    // Update all mode annunciations
    for (auto& pair : mode_annunciations_) {
        updateModeAnnunciation(pair.first, false, false);
    }
    
    // Notify of mode change
    notifyModeChange(previous_mode, AutopilotMode::NONE);
    
    return StatusCode::OK;
}

bool AutopilotFlightDirector::isModeActive(AutopilotMode mode) const {
    std::lock_guard<std::mutex> lock(mutex_);
    return (active_mode_ == mode);
}

bool AutopilotFlightDirector::isModeArmed(AutopilotMode mode) const {
    std::lock_guard<std::mutex> lock(mutex_);
    auto it = armed_modes_.find(mode);
    if (it != armed_modes_.end()) {
        return it->second;
    }
    return false;
}

std::vector<ModeAnnunciation> AutopilotFlightDirector::getModeAnnunciations() const {
    std::lock_guard<std::mutex> lock(mutex_);
    
    std::vector<ModeAnnunciation> result;
    for (const auto& pair : mode_annunciations_) {
        if (pair.second.active || pair.second.armed) {
            result.push_back(pair.second);
        }
    }
    
    return result;
}

StatusCode AutopilotFlightDirector::processPilotOverride(bool override_active) {
    // Note: No mutex lock here as this is called from methods that already have the lock
    
    pilot_override_active_ = override_active;
    
    if (override_active) {
        // Pilot is overriding, disengage the autopilot
        AutopilotMode previous_mode = active_mode_;
        active_mode_ = AutopilotMode::NONE;
        
        // Update mode annunciations
        for (auto& pair : mode_annunciations_) {
            if (pair.second.active) {
                updateModeAnnunciation(pair.first, false, false);
            }
        }
        
        // Notify of mode change
        notifyModeChange(previous_mode, AutopilotMode::NONE);
        
        // In a real system, this would trigger an aural alert
        std::cout << "AUTOPILOT DISCONNECTED" << std::endl;
    }
    
    return StatusCode::OK;
}

StatusCode AutopilotFlightDirector::setModeTarget(AutopilotMode mode, double target_value) {
    std::lock_guard<std::mutex> lock(mutex_);
    
    // Cannot set target for NONE mode
    if (mode == AutopilotMode::NONE) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }
    
    // Store the target value
    mode_targets_[mode] = target_value;
    
    return StatusCode::OK;
}

double AutopilotFlightDirector::getModeTarget(AutopilotMode mode) const {
    std::lock_guard<std::mutex> lock(mutex_);
    
    auto it = mode_targets_.find(mode);
    if (it != mode_targets_.end()) {
        return it->second;
    }
    
    return 0.0; // Default target value
}

bool AutopilotFlightDirector::isTransitionValid(AutopilotMode from_mode, AutopilotMode to_mode) const {
    // If transitioning to the same mode, it's always valid
    if (from_mode == to_mode) {
        return true;
    }
    
    // Look up the transition in the valid transitions table
    for (const auto& transition : valid_transitions_) {
        if (transition.from_mode == from_mode && transition.to_mode == to_mode) {
            return transition.is_valid;
        }
    }
    
    // If transition not found, assume it's invalid
    return false;
}

StatusCode AutopilotFlightDirector::performTransition(AutopilotMode to_mode) {
    // Note: No mutex lock here as this is called from methods that already have the lock
    
    // Store the previous mode for notification
    AutopilotMode previous_mode = active_mode_;
    
    // Update the active mode
    active_mode_ = to_mode;
    
    // If the mode was armed, clear the armed state
    if (to_mode != AutopilotMode::NONE) {
        armed_modes_[to_mode] = false;
    }
    
    // Update mode annunciations
    updateModeAnnunciation(previous_mode, false, armed_modes_[previous_mode]);
    updateModeAnnunciation(to_mode, true, false);
    
    // Update last mode change time
    last_mode_change_time_ = std::chrono::steady_clock::now();
    
    // Notify of mode change
    notifyModeChange(previous_mode, to_mode);
    
    return StatusCode::OK;
}

void AutopilotFlightDirector::notifyModeChange(AutopilotMode old_mode, AutopilotMode new_mode) {
    // This would typically generate an aural alert or visual indication
    // For this implementation, we'll just print to console
    
    std::string old_mode_str;
    std::string new_mode_str;
    
    // Convert modes to strings
    switch (old_mode) {
        case AutopilotMode::NONE: old_mode_str = "NONE"; break;
        case AutopilotMode::ALTITUDE_HOLD: old_mode_str = "ALTITUDE HOLD"; break;
        case AutopilotMode::HEADING_HOLD: old_mode_str = "HEADING HOLD"; break;
        case AutopilotMode::APPROACH: old_mode_str = "APPROACH"; break;
        case AutopilotMode::GO_AROUND: old_mode_str = "GO AROUND"; break;
        case AutopilotMode::CLIMB: old_mode_str = "CLIMB"; break;
        case AutopilotMode::DESCENT: old_mode_str = "DESCENT"; break;
    }
    
    switch (new_mode) {
        case AutopilotMode::NONE: new_mode_str = "NONE"; break;
        case AutopilotMode::ALTITUDE_HOLD: new_mode_str = "ALTITUDE HOLD"; break;
        case AutopilotMode::HEADING_HOLD: new_mode_str = "HEADING HOLD"; break;
        case AutopilotMode::APPROACH: new_mode_str = "APPROACH"; break;
        case AutopilotMode::GO_AROUND: new_mode_str = "GO AROUND"; break;
        case AutopilotMode::CLIMB: new_mode_str = "CLIMB"; break;
        case AutopilotMode::DESCENT: new_mode_str = "DESCENT"; break;
    }
    
    std::cout << "Mode change: " << old_mode_str << " -> " << new_mode_str << std::endl;
}

void AutopilotFlightDirector::updateModeAnnunciation(AutopilotMode mode, bool active, bool armed) {
    // Note: No mutex lock here as this is called from methods that already have the lock
    
    auto it = mode_annunciations_.find(mode);
    if (it != mode_annunciations_.end()) {
        // Update active state
        bool was_active = it->second.active;
        it->second.active = active;
        
        // Update armed state
        it->second.armed = armed;
        
        // Update activation/deactivation times
        auto current_time = std::chrono::steady_clock::now();
        
        if (active && !was_active) {
            // Mode was just activated
            it->second.activation_time = current_time;
        } else if (!active && was_active) {
            // Mode was just deactivated
            it->second.deactivation_time = current_time;
        }
    }
}

} // namespace ap