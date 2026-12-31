#include "mode_reversion_manager.h"
#include <algorithm>
#include <cmath>
#include <iostream>
#include <sstream>
#include <utility>

namespace ap {

ModeReversionManager::ModeReversionManager() {
    // Constructor
}

ModeReversionManager::~ModeReversionManager() {
    // Destructor
}

StatusCode ModeReversionManager::initialize() {
    if (initialized_) {
        return StatusCode::OK;
    }

    initializeReversionPriorityMatrix();
    loadDefaultReversionRules();
    initialized_ = true;
    return StatusCode::OK;
}

void ModeReversionManager::initializeReversionPriorityMatrix() {
    // Priority matrix defines the safety criticality of each reversion target
    // Lower priority value = higher safety priority (selected first in conflicts)
    //
    // EMERGENCY (0): Immediate pilot intervention required
    // CRITICAL (1): Basic manual modes for degraded operation
    // HIGH (2): Simple hold modes maintaining current state
    // STANDARD (3): Standard mode degradation paths
    // LOW (4): Convenience or optimization reversions

    reversion_priority_matrix_[AutopilotMode::NONE] = ReversionPriority::EMERGENCY;
    reversion_priority_matrix_[AutopilotMode::GO_AROUND] = ReversionPriority::EMERGENCY;
    reversion_priority_matrix_[AutopilotMode::EMERGENCY_DESCENT] = ReversionPriority::EMERGENCY;
    reversion_priority_matrix_[AutopilotMode::WINDSHEAR_ESCAPE] = ReversionPriority::EMERGENCY;

    reversion_priority_matrix_[AutopilotMode::HEADING_HOLD] = ReversionPriority::CRITICAL;
    reversion_priority_matrix_[AutopilotMode::ALTITUDE_HOLD] = ReversionPriority::HIGH;
    reversion_priority_matrix_[AutopilotMode::VERTICAL_SPEED] = ReversionPriority::HIGH;

    reversion_priority_matrix_[AutopilotMode::CLIMB] = ReversionPriority::STANDARD;
    reversion_priority_matrix_[AutopilotMode::DESCENT] = ReversionPriority::STANDARD;
    reversion_priority_matrix_[AutopilotMode::FLIGHT_LEVEL_CHANGE] = ReversionPriority::STANDARD;
    reversion_priority_matrix_[AutopilotMode::NAVIGATION] = ReversionPriority::STANDARD;

    reversion_priority_matrix_[AutopilotMode::LNAV] = ReversionPriority::LOW;
    reversion_priority_matrix_[AutopilotMode::VNAV] = ReversionPriority::LOW;
    reversion_priority_matrix_[AutopilotMode::LNAV_VNAV] = ReversionPriority::LOW;
    reversion_priority_matrix_[AutopilotMode::APPROACH] = ReversionPriority::LOW;
    reversion_priority_matrix_[AutopilotMode::APPROACH_LNAV] = ReversionPriority::LOW;
    reversion_priority_matrix_[AutopilotMode::APPROACH_VNAV] = ReversionPriority::LOW;
    reversion_priority_matrix_[AutopilotMode::AUTOLAND] = ReversionPriority::LOW;
    reversion_priority_matrix_[AutopilotMode::LANDING] = ReversionPriority::LOW;
    reversion_priority_matrix_[AutopilotMode::ROLLOUT] = ReversionPriority::LOW;
}

void ModeReversionManager::loadDefaultReversionRules() {
    // FMS Failure Reversions
    registerReversionRule({
        .from_mode = AutopilotMode::LNAV,
        .to_mode = AutopilotMode::HEADING_HOLD,
        .failure_type = SystemFailureType::FMS_FAILURE,
        .min_severity = FailureSeverity::MAJOR,
        .condition_check = [](const AircraftState&) { return true; },
        .reversion_reason = "FMS failure - reverting to basic heading hold",
        .requires_pilot_notification = true,
        .max_reversion_time = std::chrono::milliseconds(500),
        .priority = ReversionPriority::CRITICAL
    });

    registerReversionRule({
        .from_mode = AutopilotMode::VNAV,
        .to_mode = AutopilotMode::ALTITUDE_HOLD,
        .failure_type = SystemFailureType::FMS_FAILURE,
        .min_severity = FailureSeverity::MAJOR,
        .condition_check = [](const AircraftState&) { return true; },
        .reversion_reason = "FMS failure - reverting to altitude hold",
        .requires_pilot_notification = true,
        .max_reversion_time = std::chrono::milliseconds(500),
        .priority = ReversionPriority::HIGH
    });

    registerReversionRule({
        .from_mode = AutopilotMode::LNAV_VNAV,
        .to_mode = AutopilotMode::ALTITUDE_HOLD,
        .failure_type = SystemFailureType::FMS_FAILURE,
        .min_severity = FailureSeverity::MAJOR,
        .condition_check = [](const AircraftState&) { return true; },
        .reversion_reason = "FMS failure - reverting to basic modes",
        .requires_pilot_notification = true,
        .max_reversion_time = std::chrono::milliseconds(500),
        .priority = ReversionPriority::HIGH
    });

    // Sensor Failure Reversions
    registerReversionRule({
        .from_mode = AutopilotMode::APPROACH,
        .to_mode = AutopilotMode::GO_AROUND,
        .failure_type = SystemFailureType::SENSOR_FAILURE,
        .min_severity = FailureSeverity::HAZARDOUS,
        .condition_check = [](const AircraftState& state) {
            return state.altitude < 1000.0; // Only if low altitude
        },
        .reversion_reason = "Critical sensor failure during approach - initiating go-around",
        .requires_pilot_notification = true,
        .max_reversion_time = std::chrono::milliseconds(200),
        .priority = ReversionPriority::EMERGENCY
    });

    registerReversionRule({
        .from_mode = AutopilotMode::APPROACH_LNAV,
        .to_mode = AutopilotMode::GO_AROUND,
        .failure_type = SystemFailureType::SENSOR_FAILURE,
        .min_severity = FailureSeverity::HAZARDOUS,
        .condition_check = [](const AircraftState& state) {
            return state.altitude < 1000.0;
        },
        .reversion_reason = "Navigation sensor failure during LNAV approach - go-around",
        .requires_pilot_notification = true,
        .max_reversion_time = std::chrono::milliseconds(200),
        .priority = ReversionPriority::EMERGENCY
    });

    registerReversionRule({
        .from_mode = AutopilotMode::APPROACH_VNAV,
        .to_mode = AutopilotMode::GO_AROUND,
        .failure_type = SystemFailureType::SENSOR_FAILURE,
        .min_severity = FailureSeverity::HAZARDOUS,
        .condition_check = [](const AircraftState& state) {
            return state.altitude < 1000.0;
        },
        .reversion_reason = "Altitude sensor failure during VNAV approach - go-around",
        .requires_pilot_notification = true,
        .max_reversion_time = std::chrono::milliseconds(200),
        .priority = ReversionPriority::EMERGENCY
    });

    for (const auto mode : {
             AutopilotMode::APPROACH,
             AutopilotMode::APPROACH_LNAV,
             AutopilotMode::APPROACH_VNAV}) {
        registerReversionRule({
            .from_mode = mode,
            .to_mode = AutopilotMode::GO_AROUND,
            .failure_type = SystemFailureType::APPROACH_CAPTURE_LOST,
            .min_severity = FailureSeverity::HAZARDOUS,
            .condition_check = [](const AircraftState&) { return true; },
            .reversion_reason = "Approach capture lost, initiating go around",
            .requires_pilot_notification = true,
            .max_reversion_time = std::chrono::milliseconds(200),
            .priority = ReversionPriority::EMERGENCY
        });
    }

    for (uint8_t mode_value = 1;
         mode_value < static_cast<uint8_t>(AutopilotMode::NUM_MODES);
         ++mode_value) {
        const auto mode = static_cast<AutopilotMode>(mode_value);
        registerReversionRule({
            .from_mode = mode,
            .to_mode = AutopilotMode::NONE,
            .failure_type = SystemFailureType::AIRCRAFT_STATE_UNAVAILABLE,
            .min_severity = FailureSeverity::HAZARDOUS,
            .condition_check = [](const AircraftState&) { return true; },
            .reversion_reason = "Aircraft state unavailable, disengaging autopilot",
            .requires_pilot_notification = true,
            .max_reversion_time = std::chrono::milliseconds(100),
            .priority = ReversionPriority::EMERGENCY
        });
    }

    // Control Surface Failure Reversions
    registerReversionRule({
        .from_mode = AutopilotMode::HEADING_HOLD,
        .to_mode = AutopilotMode::NONE,
        .failure_type = SystemFailureType::CONTROL_SURFACE_FAILURE,
        .min_severity = FailureSeverity::HAZARDOUS,
        .condition_check = [](const AircraftState&) { return true; },
        .reversion_reason = "Control surface failure - autopilot disconnect",
        .requires_pilot_notification = true,
        .max_reversion_time = std::chrono::milliseconds(100),
        .priority = ReversionPriority::EMERGENCY
    });

    registerReversionRule({
        .from_mode = AutopilotMode::ALTITUDE_HOLD,
        .to_mode = AutopilotMode::NONE,
        .failure_type = SystemFailureType::CONTROL_SURFACE_FAILURE,
        .min_severity = FailureSeverity::HAZARDOUS,
        .condition_check = [](const AircraftState&) { return true; },
        .reversion_reason = "Control surface failure - autopilot disconnect",
        .requires_pilot_notification = true,
        .max_reversion_time = std::chrono::milliseconds(100),
        .priority = ReversionPriority::EMERGENCY
    });

    // Envelope Violation Reversions
    registerReversionRule({
        .from_mode = AutopilotMode::CLIMB,
        .to_mode = AutopilotMode::ALTITUDE_HOLD,
        .failure_type = SystemFailureType::ENVELOPE_VIOLATION,
        .min_severity = FailureSeverity::MAJOR,
        .condition_check = [](const AircraftState& state) {
            return state.attitude.pitch > 25.0; // Excessive pitch
        },
        .reversion_reason = "Envelope protection activated - excessive pitch",
        .requires_pilot_notification = true,
        .max_reversion_time = std::chrono::milliseconds(300),
        .priority = ReversionPriority::HIGH
    });

    registerReversionRule({
        .from_mode = AutopilotMode::DESCENT,
        .to_mode = AutopilotMode::ALTITUDE_HOLD,
        .failure_type = SystemFailureType::ENVELOPE_VIOLATION,
        .min_severity = FailureSeverity::MAJOR,
        .condition_check = [](const AircraftState& state) {
            return state.airspeed > state.vmo - 10.0; // Near overspeed
        },
        .reversion_reason = "Approaching overspeed - leveling off",
        .requires_pilot_notification = true,
        .max_reversion_time = std::chrono::milliseconds(300),
        .priority = ReversionPriority::HIGH
    });

    // Electrical Failure Reversions
    registerReversionRule({
        .from_mode = AutopilotMode::LNAV_VNAV,
        .to_mode = AutopilotMode::HEADING_HOLD,
        .failure_type = SystemFailureType::ELECTRICAL_FAILURE,
        .min_severity = FailureSeverity::MAJOR,
        .condition_check = [](const AircraftState&) { return true; },
        .reversion_reason = "Electrical failure - reverting to basic mode",
        .requires_pilot_notification = true,
        .max_reversion_time = std::chrono::milliseconds(400),
        .priority = ReversionPriority::CRITICAL
    });

    // Computational Failure Reversions
    registerReversionRule({
        .from_mode = AutopilotMode::LNAV_VNAV,
        .to_mode = AutopilotMode::ALTITUDE_HOLD,
        .failure_type = SystemFailureType::COMPUTATIONAL_FAILURE,
        .min_severity = FailureSeverity::MAJOR,
        .condition_check = [](const AircraftState&) { return true; },
        .reversion_reason = "Computational overload - simplifying autopilot mode",
        .requires_pilot_notification = true,
        .max_reversion_time = std::chrono::milliseconds(300),
        .priority = ReversionPriority::HIGH
    });
}

StatusCode ModeReversionManager::registerReversionRule(const ModeReversionRule& rule) {
    reversion_rules_[rule.failure_type].push_back(rule);
    return StatusCode::OK;
}

AutopilotMode ModeReversionManager::checkForReversion(
    AutopilotMode current_mode,
    const AircraftState& state,
    const std::map<SystemFailureType, FailureSeverity>& active_failures) {

    // Use priority based analysis for conflict resolution per FR-AFDM-08
    ReversionConflictAnalysis analysis = analyzeReversionCandidates(
        current_mode, state, active_failures);

    if (analysis.candidate_count == 0) {
        return current_mode; // No reversion needed
    }

    // Execute the selected highest priority reversion
    auto status = executeReversion(
        current_mode,
        analysis.selected_candidate.target_mode,
        analysis.selected_candidate.triggering_failure,
        analysis.selected_candidate.failure_severity,
        state);

    if (status == StatusCode::OK) {
        return analysis.selected_candidate.target_mode;
    }

    return current_mode;
}

ReversionConflictAnalysis ModeReversionManager::analyzeReversionCandidates(
    AutopilotMode current_mode,
    const AircraftState& state,
    const std::map<SystemFailureType, FailureSeverity>& active_failures) {

    ReversionConflictAnalysis analysis;
    analysis.analysis_timestamp = std::chrono::steady_clock::now();
    analysis.conflict_detected = false;
    analysis.candidate_count = 0;

    // Collect all applicable reversion candidates
    analysis.all_candidates = collectReversionCandidates(current_mode, state, active_failures);
    analysis.candidate_count = analysis.all_candidates.size();

    if (analysis.candidate_count == 0) {
        // No reversion needed
        analysis.resolution_rationale = "No applicable reversion rules for current failure conditions";
        return analysis;
    }

    if (analysis.candidate_count == 1) {
        // Single candidate, no conflict
        analysis.selected_candidate = analysis.all_candidates[0];
        analysis.resolution_rationale = "Single reversion candidate selected: " +
            analysis.selected_candidate.reason;
        return analysis;
    }

    // Multiple candidates detected, conflict resolution required
    analysis.conflict_detected = true;
    priority_conflicts_resolved_++;

    // Select highest priority candidate
    analysis.selected_candidate = selectHighestPriorityCandidate(analysis.all_candidates);
    analysis.resolution_rationale = generateResolutionRationale(
        analysis.selected_candidate, analysis.all_candidates);

    // Log conflict analysis for certification evidence
    {
        std::lock_guard<std::mutex> lock(conflict_history_mutex_);
        conflict_history_.push_back(analysis);
        if (conflict_history_.size() > 1000) {
            conflict_history_.erase(conflict_history_.begin());
        }
    }

    return analysis;
}

std::vector<ReversionCandidate> ModeReversionManager::collectReversionCandidates(
    AutopilotMode current_mode,
    const AircraftState& state,
    const std::map<SystemFailureType, FailureSeverity>& active_failures) const {

    std::vector<ReversionCandidate> candidates;

    for (const auto& [failure_type, severity] : active_failures) {
        auto it = reversion_rules_.find(failure_type);
        if (it == reversion_rules_.end()) {
            continue;
        }

        for (const auto& rule : it->second) {
            // Check if rule applies to current mode and severity threshold
            if (rule.from_mode == current_mode &&
                severity <= rule.min_severity &&
                rule.condition_check(state)) {

                ReversionCandidate candidate;
                candidate.target_mode = rule.to_mode;
                candidate.triggering_failure = failure_type;
                candidate.failure_severity = severity;
                candidate.priority = rule.priority;
                candidate.reason = rule.reversion_reason;
                candidate.max_time = rule.max_reversion_time;
                candidate.requires_notification = rule.requires_pilot_notification;

                candidates.push_back(candidate);
            }
        }
    }

    return candidates;
}

ReversionCandidate ModeReversionManager::selectHighestPriorityCandidate(
    const std::vector<ReversionCandidate>& candidates) const {

    if (candidates.empty()) {
        return ReversionCandidate{};
    }

    // Find candidate with lowest priority value (highest priority)
    auto best_it = candidates.begin();
    for (auto it = candidates.begin(); it != candidates.end(); ++it) {
        // Lower enum value = higher priority
        if (static_cast<uint8_t>(it->priority) < static_cast<uint8_t>(best_it->priority)) {
            best_it = it;
        } else if (it->priority == best_it->priority) {
            // Tie breaker: prefer higher failure severity
            if (static_cast<uint8_t>(it->failure_severity) <
                static_cast<uint8_t>(best_it->failure_severity)) {
                best_it = it;
            }
        }
    }

    return *best_it;
}

std::string ModeReversionManager::generateResolutionRationale(
    const ReversionCandidate& selected,
    const std::vector<ReversionCandidate>& all_candidates) const {

    std::stringstream ss;
    ss << "Priority conflict resolved: " << all_candidates.size()
       << " candidates evaluated. Selected '"
       << selected.reason << "' with priority "
       << priorityToString(selected.priority) << ". ";

    // List rejected candidates for certification traceability
    ss << "Rejected candidates: ";
    bool first = true;
    for (const auto& candidate : all_candidates) {
        if (candidate.target_mode != selected.target_mode ||
            candidate.triggering_failure != selected.triggering_failure) {
            if (!first) {
                ss << ", ";
            }
            ss << priorityToString(candidate.priority);
            first = false;
        }
    }

    return ss.str();
}

std::string ModeReversionManager::priorityToString(ReversionPriority priority) const {
    switch (priority) {
        case ReversionPriority::EMERGENCY: return "EMERGENCY";
        case ReversionPriority::CRITICAL: return "CRITICAL";
        case ReversionPriority::HIGH: return "HIGH";
        case ReversionPriority::STANDARD: return "STANDARD";
        case ReversionPriority::LOW: return "LOW";
        default: return "UNKNOWN";
    }
}

std::map<AutopilotMode, ReversionPriority> ModeReversionManager::getReversionPriorityMatrix() const {
    return reversion_priority_matrix_;
}

StatusCode ModeReversionManager::executeReversion(
    AutopilotMode from_mode,
    AutopilotMode to_mode,
    SystemFailureType failure_type,
    FailureSeverity severity) {
    return executeReversionInternal(
        from_mode, to_mode, failure_type, severity, nullptr);
}

StatusCode ModeReversionManager::executeReversion(
    AutopilotMode from_mode,
    AutopilotMode to_mode,
    SystemFailureType failure_type,
    FailureSeverity severity,
    const AircraftState& state) {
    return executeReversionInternal(
        from_mode, to_mode, failure_type, severity, &state);
}

StatusCode ModeReversionManager::executeReversionInternal(
    AutopilotMode from_mode,
    AutopilotMode to_mode,
    SystemFailureType failure_type,
    FailureSeverity severity,
    const AircraftState* state) {
    auto start_time = std::chrono::steady_clock::now();

    ReversionEvent event{};
    event.timestamp = start_time;
    event.from_mode = from_mode;
    event.to_mode = to_mode;
    event.failure_type = failure_type;
    event.severity = severity;
    event.successful = false;
    if (state != nullptr) {
        event.state_at_reversion = *state;
    }
    
    // Find the matching rule
    std::string reason = "Unknown reversion reason";
    bool requires_notification = true;
    
    auto it = reversion_rules_.find(failure_type);
    if (it != reversion_rules_.end()) {
        for (const auto& rule : it->second) {
            if (rule.from_mode == from_mode && rule.to_mode == to_mode) {
                reason = rule.reversion_reason;
                requires_notification = rule.requires_pilot_notification;
                break;
            }
        }
    }
    
    event.reason = reason;

    auto record_failure = [&](StatusCode status) {
        const auto end_time = std::chrono::steady_clock::now();
        event.reversion_duration = std::chrono::duration_cast<std::chrono::milliseconds>(
            end_time - start_time);
        total_reversions_++;
        failed_reversions_++;
        logReversionEvent(event);
        return status;
    };

    if (state != nullptr && !validateReversionSafety(from_mode, to_mode, *state)) {
        return record_failure(StatusCode::ERROR_INVALID_STATE);
    }

    if (reversion_action_callback_) {
        const StatusCode action_status = reversion_action_callback_(from_mode, to_mode);
        if (action_status != StatusCode::OK) {
            return record_failure(action_status);
        }
    }

    if (requires_notification && pilot_notification_callback_) {
        std::stringstream ss;
        ss << "AUTOPILOT MODE REVERSION: " << reason;
        pilot_notification_callback_(ss.str());
    }

    const auto end_time = std::chrono::steady_clock::now();
    event.reversion_duration = std::chrono::duration_cast<std::chrono::milliseconds>(
        end_time - start_time);

    event.successful = true;
    total_reversions_++;
    successful_reversions_++;
    last_reversion_time_ = end_time;
    logReversionEvent(event);

    return StatusCode::OK;
}

bool ModeReversionManager::validateReversionSafety(
    AutopilotMode from_mode,
    AutopilotMode to_mode,
    const AircraftState& state) const {
    
    // Basic safety checks
    if (state.airspeed < 60.0) {
        return false; // Too slow for any autopilot mode
    }
    
    // Check attitude limits
    if (std::abs(state.attitude.roll) > 45.0 || 
        std::abs(state.attitude.pitch) > 30.0) {
        return to_mode == AutopilotMode::NONE; // Only allow disconnect in extreme attitudes
    }
    
    // Altitude checks for approach modes
    if (to_mode == AutopilotMode::APPROACH || 
        to_mode == AutopilotMode::APPROACH_LNAV || 
        to_mode == AutopilotMode::APPROACH_VNAV) {
        if (state.altitude > 5000.0) {
            return false; // Too high for approach modes
        }
    }
    
    return true;
}

void ModeReversionManager::logReversionEvent(const ReversionEvent& event) {
    std::lock_guard<std::mutex> lock(history_mutex_);
    reversion_history_.push_back(event);
    
    // Keep history size manageable
    if (reversion_history_.size() > 1000) {
        reversion_history_.erase(reversion_history_.begin());
    }
}

std::vector<ReversionEvent> ModeReversionManager::getReversionHistory(size_t max_events) const {
    std::lock_guard<std::mutex> lock(history_mutex_);
    
    size_t count = std::min(max_events, reversion_history_.size());
    return std::vector<ReversionEvent>(
        reversion_history_.end() - count,
        reversion_history_.end());
}

void ModeReversionManager::clearReversionHistory() {
    std::lock_guard<std::mutex> lock(history_mutex_);
    reversion_history_.clear();
}

std::map<std::string, double> ModeReversionManager::getCertificationMetrics() const {
    std::map<std::string, double> metrics;

    metrics["total_reversions"] = static_cast<double>(total_reversions_.load());
    metrics["successful_reversions"] = static_cast<double>(successful_reversions_.load());
    metrics["failed_reversions"] = static_cast<double>(failed_reversions_.load());
    metrics["priority_conflicts_resolved"] = static_cast<double>(priority_conflicts_resolved_.load());

    if (total_reversions_ > 0) {
        metrics["success_rate"] = static_cast<double>(successful_reversions_) /
                                 static_cast<double>(total_reversions_);
    } else {
        metrics["success_rate"] = 1.0;
    }

    // Calculate average reversion time
    double avg_time = 0.0;
    {
        std::lock_guard<std::mutex> lock(history_mutex_);
        if (!reversion_history_.empty()) {
            for (const auto& event : reversion_history_) {
                avg_time += event.reversion_duration.count();
            }
            avg_time /= reversion_history_.size();
        }
    }
    metrics["average_reversion_time_ms"] = avg_time;

    // Conflict resolution statistics
    {
        std::lock_guard<std::mutex> lock(conflict_history_mutex_);
        metrics["total_conflict_analyses"] = static_cast<double>(conflict_history_.size());

        double avg_candidates = 0.0;
        if (!conflict_history_.empty()) {
            for (const auto& analysis : conflict_history_) {
                avg_candidates += static_cast<double>(analysis.candidate_count);
            }
            avg_candidates /= conflict_history_.size();
        }
        metrics["average_candidates_per_analysis"] = avg_candidates;
    }

    return metrics;
}

bool ModeReversionManager::isReversionAllowed(
    AutopilotMode from_mode,
    AutopilotMode to_mode,
    SystemFailureType failure_type) const {
    
    auto it = reversion_rules_.find(failure_type);
    if (it == reversion_rules_.end()) {
        return false;
    }
    
    for (const auto& rule : it->second) {
        if (rule.from_mode == from_mode && rule.to_mode == to_mode) {
            return true;
        }
    }
    
    return false;
}

void ModeReversionManager::setPilotNotificationCallback(
    std::function<void(const std::string&)> callback) {
    pilot_notification_callback_ = callback;
}

void ModeReversionManager::setReversionActionCallback(
    ReversionActionCallback callback) {
    reversion_action_callback_ = std::move(callback);
}

} // namespace ap
