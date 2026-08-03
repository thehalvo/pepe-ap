#include "pitch_authority_reserve_enforcer.h"
#include "control_laws.h"
#include "logger.h"
#include "certification.h"
#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <sstream>

namespace ap {

// ============================================================================
// PITCH AUTHORITY RESERVE ENFORCEMENT IMPLEMENTATION
// ============================================================================
//
// This implementation follows the explicit methodology documented in
// pitch_authority_reserve_enforcer.h. Each public method references the
// specific section of the methodology it implements.
//
// DO-178C Compliance Notes:
//   DAL: A (Safety critical, affecting primary flight controls)
//   Coverage: MC/DC required per CR-SW-01
//   Traceability: FR-FCC-07, PR-FCC-03, FR-FEP-05, FR-FEP-06, DR-FEP-02
// ============================================================================

PitchAuthorityReserveEnforcer::PitchAuthorityReserveEnforcer(
    const AircraftConfiguration& config)
    : config_(config),
      enforcement_active_(false),
      current_action_(EnforcementAction::NONE),
      in_steady_state_(false),
      hysteresis_enforcement_active_(false),
      persistent_violation_(false),
      max_nose_up_deficit_(0.0),
      max_nose_down_deficit_(0.0),
      max_enforcement_duration_(0),
      total_enforcement_time_(0),
      total_violations_(0),
      total_trim_requests_(0),
      timing_violations_(0) {

    // Initialize timing references
    auto now = std::chrono::steady_clock::now();
    enforcement_start_time_ = now;
    last_update_time_ = now;
    steady_state_start_time_ = now;
    hysteresis_start_time_ = now;
    violation_start_time_ = now;

    // Initialize current status
    current_status_.nose_up_reserve_pct = 50.0;
    current_status_.nose_down_reserve_pct = 50.0;
    current_status_.required_nose_up_pct = 20.0;
    current_status_.required_nose_down_pct = 15.0;
    current_status_.nose_up_adequate = true;
    current_status_.nose_down_adequate = true;
    current_status_.in_steady_state = false;
    current_status_.enforcement_active = false;
    current_status_.timestamp = now;

    // Initialize default phase authority requirements per Section 4
    initializeDefaultPhaseRequirements();

    AP_LOG_INFO(Subsystem::ENVELOPE_PROTECTION, "PitchAuthorityReserveEnforcer constructed with methodology version 1.0");
}

StatusCode PitchAuthorityReserveEnforcer::initialize() {
    std::lock_guard<std::mutex> lock(mutex_);

    // Requirement: DR-FCC-06 (BIT capabilities for power up monitoring)
    // Validate phase authority requirements are properly configured

    if (phase_requirements_.empty()) {
        AP_LOG_ERROR(Subsystem::ENVELOPE_PROTECTION, "Phase authority requirements not configured");
        return StatusCode::ERROR_INVALID_PARAMETER;
    }

    // Verify all flight phases have requirements defined
    std::vector<FlightPhase> required_phases = {
        FlightPhase::CRUISE, FlightPhase::CLIMB, FlightPhase::DESCENT,
        FlightPhase::APPROACH, FlightPhase::LANDING, FlightPhase::INITIAL_CLIMB,
        FlightPhase::TAKEOFF_ROLL, FlightPhase::GO_AROUND
    };

    for (const auto& phase : required_phases) {
        if (phase_requirements_.find(phase) == phase_requirements_.end()) {
            AP_LOG_ERROR(Subsystem::ENVELOPE_PROTECTION, "Missing authority requirements for flight phase: "
                      + std::to_string(static_cast<int>(phase)));
            return StatusCode::ERROR_INVALID_PARAMETER;
        }
    }

    // Validate reserve percentages are within reasonable bounds
    for (const auto& [phase, requirements] : phase_requirements_) {
        if (requirements.min_nose_up_reserve_pct < 5.0 ||
            requirements.min_nose_up_reserve_pct > 50.0) {
            AP_LOG_ERROR(Subsystem::ENVELOPE_PROTECTION, "Invalid nose up reserve for phase: "
                      + std::to_string(requirements.min_nose_up_reserve_pct));
            return StatusCode::ERROR_INVALID_PARAMETER;
        }
        if (requirements.min_nose_down_reserve_pct < 5.0 ||
            requirements.min_nose_down_reserve_pct > 50.0) {
            AP_LOG_ERROR(Subsystem::ENVELOPE_PROTECTION, "Invalid nose down reserve for phase: "
                      + std::to_string(requirements.min_nose_down_reserve_pct));
            return StatusCode::ERROR_INVALID_PARAMETER;
        }
    }

    // Reset enforcement state
    enforcement_active_ = false;
    current_action_ = EnforcementAction::NONE;
    in_steady_state_ = false;
    hysteresis_enforcement_active_ = false;
    persistent_violation_ = false;
    pending_trim_request_.reset();

    // Clear certification evidence history
    enforcement_history_.clear();
    violations_by_phase_.clear();
    actions_by_type_.clear();
    max_nose_up_deficit_ = 0.0;
    max_nose_down_deficit_ = 0.0;
    max_enforcement_duration_ = std::chrono::milliseconds(0);
    total_enforcement_time_ = std::chrono::milliseconds(0);
    total_violations_ = 0;
    total_trim_requests_ = 0;
    timing_violations_ = 0;

    // Verify timing measurement capability
    auto start = std::chrono::steady_clock::now();
    auto end = std::chrono::steady_clock::now();
    auto resolution = std::chrono::duration_cast<std::chrono::microseconds>(end - start);

    if (resolution.count() > 1000) {  // Should resolve to at least 1ms
        AP_LOG_WARNING(Subsystem::ENVELOPE_PROTECTION, "Timer resolution may be insufficient for PR-FEP-01 compliance");
    }

    AP_LOG_INFO(Subsystem::ENVELOPE_PROTECTION, "PitchAuthorityReserveEnforcer initialized successfully");
    return StatusCode::OK;
}

void PitchAuthorityReserveEnforcer::initializeDefaultPhaseRequirements() {
    // Initialize default phase authority requirements per Section 4 of methodology
    //
    // The reserve percentages are derived from:
    //   a) Certification requirements (FAR 25.143, CS 25.143)
    //   b) Operational experience data
    //   c) Safety margins for gust response capability
    //   d) Flight phase specific maneuver requirements

    phase_requirements_[FlightPhase::CRUISE] = {
        FlightPhase::CRUISE,
        20.0,   // Nose up reserve: moderate for altitude maintenance
        15.0,   // Nose down reserve: lower, less aggressive maneuvers expected
        "Cruise: Balanced reserves for altitude hold accuracy per PR-FCC-03"
    };

    phase_requirements_[FlightPhase::CLIMB] = {
        FlightPhase::CLIMB,
        15.0,   // Nose up reserve: lower, already commanding pitch up
        20.0,   // Nose down reserve: higher for level off capability
        "Climb: Reduced nose up reserve acceptable, maintain nose down for level off"
    };

    phase_requirements_[FlightPhase::DESCENT] = {
        FlightPhase::DESCENT,
        20.0,   // Nose up reserve: higher for level off capability
        15.0,   // Nose down reserve: lower, already commanding pitch down
        "Descent: Maintain nose up reserve for level off and go around"
    };

    phase_requirements_[FlightPhase::APPROACH] = {
        FlightPhase::APPROACH,
        25.0,   // Nose up reserve: higher for flare capability
        20.0,   // Nose down reserve: for speed management and go around
        "Approach: Increased reserves for precision tracking and go around"
    };

    phase_requirements_[FlightPhase::LANDING] = {
        FlightPhase::LANDING,
        30.0,   // Nose up reserve: maximum for flare authority
        15.0,   // Nose down reserve: lower, flare is primary concern
        "Landing: Maximum nose up reserve ensures adequate flare authority"
    };

    phase_requirements_[FlightPhase::INITIAL_CLIMB] = {
        FlightPhase::INITIAL_CLIMB,
        15.0,   // Nose up reserve: lower, aggressive pitch up expected
        30.0,   // Nose down reserve: maximum for overspeed protection
        "Initial climb: High nose down reserve for subsequent speed management"
    };

    phase_requirements_[FlightPhase::GO_AROUND] = {
        FlightPhase::GO_AROUND,
        15.0,
        30.0,
        "Go around: High nose down reserve for subsequent speed management"
    };

    phase_requirements_[FlightPhase::TAKEOFF_ROLL] = {
        FlightPhase::TAKEOFF_ROLL,
        15.0,   // Nose up reserve: lower, rotation requires full authority
        25.0,   // Nose down reserve: for rejected takeoff capability
        "Takeoff: Maintain nose down reserve for abort capability"
    };

    AP_LOG_INFO(Subsystem::ENVELOPE_PROTECTION, "Initialized default phase authority requirements for 8 phases");
}

bool PitchAuthorityReserveEnforcer::evaluateSteadyState(const AircraftState& state) {
    // Implements steady state evaluation per Section 2 of methodology
    //
    // Steady state criteria (all must be met):
    //   a) Vertical speed magnitude less than 200 ft/min
    //   b) Pitch rate magnitude less than 2 degrees/second
    //   c) Roll rate magnitude less than 5 degrees/second
    //   d) Airspeed rate of change magnitude less than 5 knots/second
    //   e) Altitude rate of change magnitude less than 300 ft/min
    //   f) Load factor between 0.9g and 1.1g
    //   g) These conditions sustained for at least 3 seconds

    auto now = std::chrono::steady_clock::now();

    // Calculate state rates if we have previous state
    double dt = std::chrono::duration<double>(now - last_update_time_).count();
    if (dt <= 0.0) {
        dt = 0.02;  // Default 50Hz
    }

    double airspeed_rate = 0.0;
    double altitude_rate = 0.0;

    if (dt > 0.0 && dt < 1.0) {
        airspeed_rate = (state.airspeed - previous_state_.airspeed) / dt;
        altitude_rate = (state.altitude - previous_state_.altitude) / dt * 60.0;  // Convert to fpm
    }

    // Estimate vertical speed from altitude rate
    double vertical_speed = altitude_rate;

    // Check each criterion
    bool vs_ok = std::abs(vertical_speed) < steady_state_criteria_.max_vertical_speed_fpm;
    bool pitch_rate_ok = std::abs(state.pitch_rate) < steady_state_criteria_.max_pitch_rate_deg_sec;
    bool roll_rate_ok = std::abs(state.roll_rate) < steady_state_criteria_.max_roll_rate_deg_sec;
    bool airspeed_rate_ok = std::abs(airspeed_rate) < steady_state_criteria_.max_airspeed_rate_kts_sec;
    bool altitude_rate_ok = std::abs(altitude_rate) < steady_state_criteria_.max_altitude_rate_fpm;
    bool load_factor_ok = state.nz >= steady_state_criteria_.min_load_factor_g &&
                          state.nz <= steady_state_criteria_.max_load_factor_g;

    bool all_criteria_met = vs_ok && pitch_rate_ok && roll_rate_ok &&
                            airspeed_rate_ok && altitude_rate_ok && load_factor_ok;

    // Update steady state tracking
    if (all_criteria_met) {
        if (!in_steady_state_) {
            // Just entered potential steady state, start timing
            steady_state_start_time_ = now;
        }

        // Check duration requirement
        auto duration = std::chrono::duration_cast<std::chrono::milliseconds>(
            now - steady_state_start_time_);

        if (duration >= steady_state_criteria_.min_duration_ms) {
            in_steady_state_ = true;
        }
    } else {
        // Criteria not met, reset steady state tracking
        in_steady_state_ = false;
    }

    // Store state for next iteration
    previous_state_ = state;
    last_update_time_ = now;

    return in_steady_state_;
}

AuthorityReserveStatus PitchAuthorityReserveEnforcer::calculateAuthorityReserve(
    const AircraftState& state,
    double current_elevator_command,
    FlightPhase phase) {

    // Implements authority reserve calculation per Section 3 of methodology
    //
    // Reserve_Nose_Up = (Max_Elevator_Up - Current_Elevator) / Total_Range
    // Reserve_Nose_Down = (Current_Elevator - Max_Elevator_Down) / Total_Range
    //
    // Elevator command is normalized: -1.0 = full nose up, +1.0 = full nose down
    // Total range = 2.0

    AuthorityReserveStatus status;
    status.timestamp = std::chrono::steady_clock::now();

    // Calculate reserves as percentage
    // Nose up authority: how much room to command more nose up (toward -1.0)
    double max_nose_up = -1.0;
    double max_nose_down = 1.0;
    double total_range = 2.0;

    status.nose_up_reserve_pct =
        ((current_elevator_command - max_nose_up) / total_range) * 100.0;
    status.nose_down_reserve_pct =
        ((max_nose_down - current_elevator_command) / total_range) * 100.0;

    // Clamp to valid range
    status.nose_up_reserve_pct = std::max(0.0, std::min(100.0, status.nose_up_reserve_pct));
    status.nose_down_reserve_pct = std::max(0.0, std::min(100.0, status.nose_down_reserve_pct));

    // Get requirements for current phase
    auto req_it = phase_requirements_.find(phase);
    if (req_it != phase_requirements_.end()) {
        status.required_nose_up_pct = req_it->second.min_nose_up_reserve_pct;
        status.required_nose_down_pct = req_it->second.min_nose_down_reserve_pct;
    } else {
        // Use default cruise requirements if phase not found
        status.required_nose_up_pct = 20.0;
        status.required_nose_down_pct = 15.0;
    }

    // Evaluate adequacy
    status.nose_up_adequate = status.nose_up_reserve_pct >= status.required_nose_up_pct;
    status.nose_down_adequate = status.nose_down_reserve_pct >= status.required_nose_down_pct;

    // Check steady state
    status.in_steady_state = in_steady_state_;
    status.enforcement_active = enforcement_active_;

    return status;
}

double PitchAuthorityReserveEnforcer::enforceAuthorityReserve(
    double elevator_command,
    const AircraftState& state,
    FlightPhase phase) {

    // Implements enforcement methodology per Section 5:
    //   Step 1: Detection of steady state and reserve violation
    //   Step 2: Assessment against phase specific requirements
    //   Step 3: Graduated response (advisory, soft, hard limiting)
    //   Step 4: Trim adjustment request if persistent
    //   Step 5: Certification logging
    //
    // Requirements: PR-FEP-01 (200ms response time), DR-FEP-02 (hysteresis)

    std::lock_guard<std::mutex> lock(mutex_);

    auto start_time = std::chrono::steady_clock::now();
    double limited_command = elevator_command;

    // Step 1: Detection
    // Evaluate steady state (updates in_steady_state_)
    evaluateSteadyState(state);

    // Calculate current authority reserve
    current_status_ = calculateAuthorityReserve(state, elevator_command, phase);

    // Only enforce during steady state flight
    if (!in_steady_state_) {
        enforcement_active_ = false;
        current_action_ = EnforcementAction::NONE;
        current_status_.enforcement_active = false;
        return elevator_command;
    }

    // Step 2: Assessment
    // Calculate deficits
    double nose_up_deficit = 0.0;
    double nose_down_deficit = 0.0;

    if (!current_status_.nose_up_adequate) {
        nose_up_deficit = current_status_.required_nose_up_pct -
                          current_status_.nose_up_reserve_pct;
    }
    if (!current_status_.nose_down_adequate) {
        nose_down_deficit = current_status_.required_nose_down_pct -
                            current_status_.nose_down_reserve_pct;
    }

    double max_deficit = std::max(nose_up_deficit, nose_down_deficit);

    // Apply hysteresis to enforcement decision per Section 6
    bool should_enforce = max_deficit > 0.0;

    if (nose_up_deficit > 0.0) {
        should_enforce = applyEnforcementHysteresis(
            should_enforce,
            current_status_.nose_up_reserve_pct,
            current_status_.required_nose_up_pct);
    }
    if (nose_down_deficit > 0.0) {
        should_enforce = applyEnforcementHysteresis(
            should_enforce,
            current_status_.nose_down_reserve_pct,
            current_status_.required_nose_down_pct);
    }

    // Step 3: Graduated Response
    if (should_enforce) {
        // Track enforcement start
        if (!enforcement_active_) {
            enforcement_start_time_ = start_time;
            violation_start_time_ = start_time;
        }
        enforcement_active_ = true;
        total_violations_++;
        violations_by_phase_[phase]++;

        // Track maximum deficits
        if (nose_up_deficit > max_nose_up_deficit_) {
            max_nose_up_deficit_ = nose_up_deficit;
        }
        if (nose_down_deficit > max_nose_down_deficit_) {
            max_nose_down_deficit_ = nose_down_deficit;
        }

        // Calculate graduated response
        auto [action, reduction_factor] = calculateGraduatedResponse(max_deficit);
        current_action_ = action;
        actions_by_type_[action]++;

        // Apply limiting based on which reserve is violated
        if (nose_up_deficit > 0.0 && elevator_command < 0.0) {
            // Nose up command when nose up reserve inadequate
            // Reduce the magnitude of the nose up command
            limited_command = elevator_command * (1.0 - reduction_factor);
        }
        if (nose_down_deficit > 0.0 && elevator_command > 0.0) {
            // Nose down command when nose down reserve inadequate
            // Reduce the magnitude of the nose down command
            limited_command = elevator_command * (1.0 - reduction_factor);
        }

        // Apply rate limiting during enforcement per Section 6
        static double previous_limited_command = 0.0;
        double dt = std::chrono::duration<double>(start_time - last_update_time_).count();
        if (dt > 0.0 && dt < 1.0) {
            double max_change = hysteresis_config_.enforcement_rate_limit * dt;
            double change = limited_command - previous_limited_command;
            if (std::abs(change) > max_change) {
                limited_command = previous_limited_command +
                                  (change > 0 ? max_change : -max_change);
            }
        }
        previous_limited_command = limited_command;

        // Step 4: Check for persistent violation and trim request
        auto violation_duration = std::chrono::duration_cast<std::chrono::milliseconds>(
            start_time - violation_start_time_);

        if (violation_duration >= PERSISTENT_VIOLATION_THRESHOLD_MS && !persistent_violation_) {
            persistent_violation_ = true;

            if (shouldRequestTrimAdjustment()) {
                double trim_adjustment = calculateTrimAdjustment();
                pending_trim_request_ = TrimAdjustmentRequest{
                    start_time,
                    trim_adjustment,
                    "Persistent authority reserve violation requiring trim adjustment",
                    false
                };
                total_trim_requests_++;
                current_action_ = EnforcementAction::TRIM_ADJUSTMENT_REQUESTED;
            }
        }

        // Update enforcement duration tracking
        auto enforcement_duration = std::chrono::duration_cast<std::chrono::milliseconds>(
            start_time - enforcement_start_time_);
        total_enforcement_time_ += std::chrono::milliseconds(
            static_cast<long>(std::chrono::duration<double>(
                start_time - last_update_time_).count() * 1000));

        if (enforcement_duration > max_enforcement_duration_) {
            max_enforcement_duration_ = enforcement_duration;
        }

        // Step 5: Certification logging
        EnforcementEvent event;
        event.timestamp = start_time;
        event.action = current_action_;
        event.phase = phase;
        event.nose_up_deficit_pct = nose_up_deficit;
        event.nose_down_deficit_pct = nose_down_deficit;
        event.original_command = elevator_command;
        event.limited_command = limited_command;
        event.enforcement_duration_ms = enforcement_duration.count();
        event.description = "Authority reserve enforcement applied";

        recordEnforcementEvent(event);

    } else {
        // No enforcement needed
        if (enforcement_active_) {
            // Log enforcement end
            auto enforcement_duration = std::chrono::duration_cast<std::chrono::milliseconds>(
                start_time - enforcement_start_time_);

            EnforcementEvent event;
            event.timestamp = start_time;
            event.action = EnforcementAction::NONE;
            event.phase = phase;
            event.nose_up_deficit_pct = 0.0;
            event.nose_down_deficit_pct = 0.0;
            event.original_command = elevator_command;
            event.limited_command = elevator_command;
            event.enforcement_duration_ms = enforcement_duration.count();
            event.description = "Authority reserve enforcement deactivated";

            recordEnforcementEvent(event);
        }

        enforcement_active_ = false;
        current_action_ = EnforcementAction::NONE;
        persistent_violation_ = false;
    }

    current_status_.enforcement_active = enforcement_active_;
    last_update_time_ = start_time;

    // Verify timing requirement PR-FEP-01 (200ms)
    auto end_time = std::chrono::steady_clock::now();
    auto processing_time = std::chrono::duration_cast<std::chrono::microseconds>(
        end_time - start_time);

    if (processing_time.count() > 200000) {  // 200ms in microseconds
        timing_violations_++;
        AP_LOG_ERROR(Subsystem::ENVELOPE_PROTECTION, "Authority reserve enforcement timing violation: "
                  + std::to_string(processing_time.count()) + " us exceeds 200ms requirement");
    }

    return limited_command;
}

std::pair<EnforcementAction, double> PitchAuthorityReserveEnforcer::calculateGraduatedResponse(
    double deficit_pct) {

    // Implements graduated response per Section 5:
    //   0 to 5% deficit: Advisory only (no command reduction)
    //   5 to 10% deficit: Soft limiting (gradual reduction)
    //   Greater than 10% deficit: Hard limiting (proportional reduction)

    if (deficit_pct <= 0.0) {
        return {EnforcementAction::NONE, 0.0};
    }

    if (deficit_pct <= 5.0) {
        // Advisory only: log warning but no command reduction
        return {EnforcementAction::ADVISORY_WARNING, 0.0};
    }

    if (deficit_pct <= 10.0) {
        // Soft limiting: gradual reduction from 0 to 20%
        double reduction = (deficit_pct - 5.0) / 5.0 * 0.2;
        return {EnforcementAction::SOFT_LIMITING, reduction};
    }

    // Hard limiting: proportional reduction starting at 20%, max 50%
    double reduction = 0.2 + std::min(0.3, (deficit_pct - 10.0) / 40.0 * 0.3);
    return {EnforcementAction::HARD_LIMITING, reduction};
}

bool PitchAuthorityReserveEnforcer::applyEnforcementHysteresis(
    bool should_enforce,
    double current_reserve,
    double required_reserve) {

    // Implements hysteresis per Section 6 and DR-FEP-02:
    //   Entry threshold: reserve less than (minimum minus entry_offset)
    //   Exit threshold: reserve greater than (minimum plus exit_offset)
    //   Minimum enforcement duration: configurable once activated

    double entry_threshold = required_reserve - hysteresis_config_.entry_offset_pct;
    double exit_threshold = required_reserve + hysteresis_config_.exit_offset_pct;

    auto now = std::chrono::steady_clock::now();

    if (hysteresis_enforcement_active_) {
        // Check if we can exit enforcement
        auto enforcement_duration = std::chrono::duration_cast<std::chrono::milliseconds>(
            now - hysteresis_start_time_);

        // Must maintain enforcement for minimum duration
        if (enforcement_duration < hysteresis_config_.min_enforcement_duration_ms) {
            return true;
        }

        // Exit when reserve exceeds exit threshold
        if (current_reserve > exit_threshold) {
            hysteresis_enforcement_active_ = false;
            return false;
        }

        return true;

    } else {
        // Check entry condition
        if (current_reserve < entry_threshold) {
            hysteresis_enforcement_active_ = true;
            hysteresis_start_time_ = now;
            return true;
        }

        return false;
    }
}

bool PitchAuthorityReserveEnforcer::shouldRequestTrimAdjustment() const {
    // Request trim adjustment when:
    //   1. Persistent violation (greater than 5 seconds)
    //   2. No pending trim request already
    //   3. Deficit is significant (greater than 5%)

    if (pending_trim_request_.has_value() && !pending_trim_request_->acknowledged) {
        return false;
    }

    double max_deficit = std::max(
        current_status_.required_nose_up_pct - current_status_.nose_up_reserve_pct,
        current_status_.required_nose_down_pct - current_status_.nose_down_reserve_pct);

    return max_deficit > 5.0;
}

double PitchAuthorityReserveEnforcer::calculateTrimAdjustment() const {
    // Calculate trim adjustment to restore authority reserve
    // Positive adjustment = more nose down trim
    // Negative adjustment = more nose up trim

    double nose_up_deficit = current_status_.required_nose_up_pct -
                             current_status_.nose_up_reserve_pct;
    double nose_down_deficit = current_status_.required_nose_down_pct -
                               current_status_.nose_down_reserve_pct;

    if (nose_up_deficit > nose_down_deficit) {
        // Need more nose up reserve, so trim more nose up (negative)
        // Convert deficit percentage to trim units (approximate)
        return -nose_up_deficit * 0.02;  // 2% command per 1% deficit
    } else {
        // Need more nose down reserve, so trim more nose down (positive)
        return nose_down_deficit * 0.02;
    }
}

void PitchAuthorityReserveEnforcer::recordEnforcementEvent(const EnforcementEvent& event) {
    enforcement_history_.push_back(event);

    // Maintain history size limit
    while (enforcement_history_.size() > MAX_HISTORY_SIZE) {
        enforcement_history_.pop_front();
    }
}

AuthorityReserveStatus PitchAuthorityReserveEnforcer::getCurrentStatus() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return current_status_;
}

std::optional<TrimAdjustmentRequest>
PitchAuthorityReserveEnforcer::getPendingTrimRequest() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return pending_trim_request_;
}

void PitchAuthorityReserveEnforcer::acknowledgeTrimAdjustment(double adjustment_applied) {
    std::lock_guard<std::mutex> lock(mutex_);

    if (pending_trim_request_.has_value()) {
        pending_trim_request_->acknowledged = true;

        AP_LOG_INFO(Subsystem::ENVELOPE_PROTECTION, "Trim adjustment acknowledged: " + std::to_string(adjustment_applied)
                 + " (requested: " + std::to_string(pending_trim_request_->requested_trim_change) + ")");

        // Reset persistent violation tracking
        persistent_violation_ = false;
        pending_trim_request_.reset();
    }
}

bool PitchAuthorityReserveEnforcer::setPhaseRequirements(
    const PhaseAuthorityReserveRequirements& requirements) {

    std::lock_guard<std::mutex> lock(mutex_);

    // Validate requirements
    if (requirements.min_nose_up_reserve_pct < 5.0 ||
        requirements.min_nose_up_reserve_pct > 50.0) {
        AP_LOG_ERROR(Subsystem::ENVELOPE_PROTECTION, "Invalid nose up reserve requirement: "
                  + std::to_string(requirements.min_nose_up_reserve_pct));
        return false;
    }

    if (requirements.min_nose_down_reserve_pct < 5.0 ||
        requirements.min_nose_down_reserve_pct > 50.0) {
        AP_LOG_ERROR(Subsystem::ENVELOPE_PROTECTION, "Invalid nose down reserve requirement: "
                  + std::to_string(requirements.min_nose_down_reserve_pct));
        return false;
    }

    phase_requirements_[requirements.phase] = requirements;

    AP_LOG_INFO(Subsystem::ENVELOPE_PROTECTION, "Updated authority requirements for phase: "
             + std::to_string(static_cast<int>(requirements.phase)));

    return true;
}

void PitchAuthorityReserveEnforcer::setSteadyStateCriteria(
    const SteadyStateDetectionCriteria& criteria) {

    std::lock_guard<std::mutex> lock(mutex_);
    steady_state_criteria_ = criteria;

    AP_LOG_INFO(Subsystem::ENVELOPE_PROTECTION, "Updated steady state detection criteria");
}

bool PitchAuthorityReserveEnforcer::configureHysteresis(const HysteresisConfiguration& config) {
    // Requirement: DR FEP 02 (Hysteresis in protection activation/deactivation)
    // Validates and applies hysteresis configuration for deadband control

    if (!config.isValid()) {
        AP_LOG_ERROR(Subsystem::ENVELOPE_PROTECTION, "Invalid hysteresis configuration: entry_offset=" + std::to_string(config.entry_offset_pct)
                  + ", exit_offset=" + std::to_string(config.exit_offset_pct)
                  + ", min_duration=" + std::to_string(config.min_enforcement_duration_ms.count())
                  + ", rate_limit=" + std::to_string(config.enforcement_rate_limit));
        return false;
    }

    std::lock_guard<std::mutex> lock(mutex_);
    hysteresis_config_ = config;

    AP_LOG_INFO(Subsystem::ENVELOPE_PROTECTION, "Hysteresis configuration updated: entry_offset=" + std::to_string(config.entry_offset_pct)
             + "%, exit_offset=" + std::to_string(config.exit_offset_pct)
             + "%, min_duration=" + std::to_string(config.min_enforcement_duration_ms.count())
             + "ms, rate_limit=" + std::to_string(config.enforcement_rate_limit));

    return true;
}

bool PitchAuthorityReserveEnforcer::setHysteresis(double entry_offset_pct, double exit_offset_pct) {
    // Requirement: DR-FEP-02 (Hysteresis in protection activation/deactivation)
    // Simplified API for configuring entry/exit deadband offsets

    HysteresisConfiguration config = hysteresis_config_;
    config.entry_offset_pct = entry_offset_pct;
    config.exit_offset_pct = exit_offset_pct;

    return configureHysteresis(config);
}

HysteresisConfiguration PitchAuthorityReserveEnforcer::getHysteresis() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return hysteresis_config_;
}

PhaseAuthorityReserveRequirements PitchAuthorityReserveEnforcer::getPhaseRequirements(
    FlightPhase phase) const {

    std::lock_guard<std::mutex> lock(mutex_);

    auto it = phase_requirements_.find(phase);
    if (it != phase_requirements_.end()) {
        return it->second;
    }

    // Return default cruise requirements if not found
    return {phase, 20.0, 15.0, "Default requirements"};
}

bool PitchAuthorityReserveEnforcer::isEnforcementActive() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return enforcement_active_;
}

EnforcementAction PitchAuthorityReserveEnforcer::getCurrentEnforcementAction() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return current_action_;
}

AuthorityReserveCertificationEvidence
PitchAuthorityReserveEnforcer::getCertificationEvidence() const {

    std::lock_guard<std::mutex> lock(mutex_);

    AuthorityReserveCertificationEvidence evidence;

    // Copy enforcement events
    evidence.enforcement_events.assign(
        enforcement_history_.begin(), enforcement_history_.end());

    // Copy statistics
    evidence.violations_by_phase = violations_by_phase_;
    evidence.actions_taken = actions_by_type_;
    evidence.max_nose_up_deficit_observed = max_nose_up_deficit_;
    evidence.max_nose_down_deficit_observed = max_nose_down_deficit_;
    evidence.max_enforcement_duration = max_enforcement_duration_;
    evidence.total_enforcement_time = total_enforcement_time_;
    evidence.total_violations = total_violations_;
    evidence.total_trim_requests = total_trim_requests_;
    evidence.all_timing_requirements_met = (timing_violations_ == 0);

    return evidence;
}

bool PitchAuthorityReserveEnforcer::generateCertificationReport(const std::string& filepath) {
    std::lock_guard<std::mutex> lock(mutex_);

    std::ofstream report(filepath);
    if (!report.is_open()) {
        AP_LOG_ERROR(Subsystem::ENVELOPE_PROTECTION, "Failed to open certification report file: " + filepath);
        return false;
    }

    report << "============================================================================\n";
    report << "PITCH AUTHORITY RESERVE ENFORCEMENT CERTIFICATION REPORT\n";
    report << "============================================================================\n\n";

    report << "Generated: " << getCurrentTimestamp() << "\n";
    report << "Report Version: 1.0\n\n";

    report << "1. METHODOLOGY SUMMARY\n";
    report << "----------------------\n";
    report << "This report documents the implementation and operation of the Pitch\n";
    report << "Authority Reserve Enforcement system per the methodology defined in\n";
    report << "pitch_authority_reserve_enforcer.h.\n\n";

    report << "2. REQUIREMENTS TRACEABILITY\n";
    report << "----------------------------\n";
    report << "| Requirement | Description | Implementation Status |\n";
    report << "|-------------|-------------|----------------------|\n";
    report << "| FR-FCC-07 | Control surface command limits | IMPLEMENTED |\n";
    report << "| PR-FCC-03 | Altitude hold accuracy | SUPPORTED |\n";
    report << "| FR-FEP-05 | Safe operating limit intervention | IMPLEMENTED |\n";
    report << "| FR-FEP-06 | Autopilot override/limiting | IMPLEMENTED |\n";
    report << "| DR-FEP-02 | Hysteresis for oscillation prevention | IMPLEMENTED |\n";
    report << "| PR-FEP-01 | 200ms response time | "
           << (timing_violations_ == 0 ? "COMPLIANT" : "VIOLATIONS") << " |\n\n";

    report << "3. PHASE AUTHORITY REQUIREMENTS\n";
    report << "-------------------------------\n";
    report << "| Flight Phase | Nose Up Reserve | Nose Down Reserve | Rationale |\n";
    report << "|--------------|-----------------|-------------------|----------|\n";

    for (const auto& [phase, req] : phase_requirements_) {
        std::string phase_name;
        switch (phase) {
            case FlightPhase::CRUISE: phase_name = "CRUISE"; break;
            case FlightPhase::CLIMB: phase_name = "CLIMB"; break;
            case FlightPhase::DESCENT: phase_name = "DESCENT"; break;
            case FlightPhase::APPROACH: phase_name = "APPROACH"; break;
            case FlightPhase::LANDING: phase_name = "LANDING"; break;
            case FlightPhase::INITIAL_CLIMB: phase_name = "GO_AROUND"; break;
            case FlightPhase::TAKEOFF_ROLL: phase_name = "TAKEOFF"; break;
            default: phase_name = "UNKNOWN"; break;
        }

        report << "| " << std::left << std::setw(12) << phase_name
               << " | " << std::setw(15) << std::fixed << std::setprecision(1)
               << req.min_nose_up_reserve_pct << "% "
               << " | " << std::setw(17) << req.min_nose_down_reserve_pct << "% "
               << " | " << req.rationale << " |\n";
    }
    report << "\n";

    report << "4. ENFORCEMENT STATISTICS\n";
    report << "-------------------------\n";
    report << "Total Violations: " << total_violations_ << "\n";
    report << "Max Nose Up Deficit: " << std::fixed << std::setprecision(2)
           << max_nose_up_deficit_ << "%\n";
    report << "Max Nose Down Deficit: " << max_nose_down_deficit_ << "%\n";
    report << "Max Enforcement Duration: " << max_enforcement_duration_.count() << " ms\n";
    report << "Total Enforcement Time: " << total_enforcement_time_.count() << " ms\n";
    report << "Trim Adjustment Requests: " << total_trim_requests_ << "\n";
    report << "Timing Violations: " << timing_violations_ << "\n\n";

    report << "5. ENFORCEMENT ACTIONS\n";
    report << "----------------------\n";
    for (const auto& [action, count] : actions_by_type_) {
        std::string action_name;
        switch (action) {
            case EnforcementAction::NONE: action_name = "None"; break;
            case EnforcementAction::ADVISORY_WARNING: action_name = "Advisory Warning"; break;
            case EnforcementAction::SOFT_LIMITING: action_name = "Soft Limiting"; break;
            case EnforcementAction::HARD_LIMITING: action_name = "Hard Limiting"; break;
            case EnforcementAction::TRIM_ADJUSTMENT_REQUESTED:
                action_name = "Trim Adjustment Requested"; break;
        }
        report << action_name << ": " << count << "\n";
    }
    report << "\n";

    report << "6. VIOLATIONS BY PHASE\n";
    report << "----------------------\n";
    for (const auto& [phase, count] : violations_by_phase_) {
        std::string phase_name;
        switch (phase) {
            case FlightPhase::CRUISE: phase_name = "CRUISE"; break;
            case FlightPhase::CLIMB: phase_name = "CLIMB"; break;
            case FlightPhase::DESCENT: phase_name = "DESCENT"; break;
            case FlightPhase::APPROACH: phase_name = "APPROACH"; break;
            case FlightPhase::LANDING: phase_name = "LANDING"; break;
            case FlightPhase::INITIAL_CLIMB: phase_name = "GO_AROUND"; break;
            case FlightPhase::TAKEOFF_ROLL: phase_name = "TAKEOFF"; break;
            default: phase_name = "UNKNOWN"; break;
        }
        report << phase_name << ": " << count << "\n";
    }
    report << "\n";

    report << "7. CERTIFICATION EVIDENCE\n";
    report << "-------------------------\n";
    report << "a) Methodology documentation: pitch_authority_reserve_enforcer.h\n";
    report << "b) Implementation: pitch_authority_reserve_enforcer.cpp\n";
    report << "c) All timing requirements met: "
           << (timing_violations_ == 0 ? "YES" : "NO") << "\n";
    report << "d) Hysteresis implemented per DR-FEP-02: YES\n";
    report << "e) Graduated response implemented: YES\n";
    report << "f) Trim adjustment capability: YES\n\n";

    report << "8. RECENT ENFORCEMENT EVENTS\n";
    report << "----------------------------\n";

    size_t event_count = std::min(enforcement_history_.size(), static_cast<size_t>(20));
    auto it = enforcement_history_.rbegin();

    for (size_t i = 0; i < event_count && it != enforcement_history_.rend(); ++i, ++it) {
        report << "Event " << (i + 1) << ":\n";
        report << "  Nose Up Deficit: " << it->nose_up_deficit_pct << "%\n";
        report << "  Nose Down Deficit: " << it->nose_down_deficit_pct << "%\n";
        report << "  Original Command: " << it->original_command << "\n";
        report << "  Limited Command: " << it->limited_command << "\n";
        report << "  Duration: " << it->enforcement_duration_ms << " ms\n";
        report << "  Description: " << it->description << "\n\n";
    }

    report << "============================================================================\n";
    report << "END OF CERTIFICATION REPORT\n";
    report << "============================================================================\n";

    report.close();

    AP_LOG_INFO(Subsystem::ENVELOPE_PROTECTION, "Certification report generated: " + filepath);
    return true;
}

bool PitchAuthorityReserveEnforcer::meetsTimingRequirements() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return timing_violations_ == 0;
}

void PitchAuthorityReserveEnforcer::reset() {
    std::lock_guard<std::mutex> lock(mutex_);

    enforcement_active_ = false;
    current_action_ = EnforcementAction::NONE;
    in_steady_state_ = false;
    hysteresis_enforcement_active_ = false;
    persistent_violation_ = false;
    pending_trim_request_.reset();

    enforcement_history_.clear();
    violations_by_phase_.clear();
    actions_by_type_.clear();

    max_nose_up_deficit_ = 0.0;
    max_nose_down_deficit_ = 0.0;
    max_enforcement_duration_ = std::chrono::milliseconds(0);
    total_enforcement_time_ = std::chrono::milliseconds(0);
    total_violations_ = 0;
    total_trim_requests_ = 0;
    timing_violations_ = 0;

    auto now = std::chrono::steady_clock::now();
    enforcement_start_time_ = now;
    last_update_time_ = now;
    steady_state_start_time_ = now;
    hysteresis_start_time_ = now;
    violation_start_time_ = now;

    AP_LOG_INFO(Subsystem::ENVELOPE_PROTECTION, "PitchAuthorityReserveEnforcer reset");
}

std::string PitchAuthorityReserveEnforcer::getCurrentTimestamp() const {
    auto now = std::chrono::system_clock::now();
    auto time_t = std::chrono::system_clock::to_time_t(now);
    std::stringstream ss;
    ss << std::put_time(std::localtime(&time_t), "%Y-%m-%dT%H:%M:%S");
    return ss.str();
}

} // namespace ap
