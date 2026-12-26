#include "sps_fep_coordination_verifier.h"
#include "certification.h"
#include <algorithm>
#include <sstream>
#include <fstream>
#include <iomanip>
#include <cmath>

/**
 * @file sps_fep_coordination_verifier.cpp
 * @brief SPS to FEP coordination verification implementation
 *
 * @requirement [IR-SP-06] Provide stall protection status to the Flight Envelope Protection system
 * @requirement [SR-SP-03] Coordinate with or embed within the broader Envelope Protection system
 * @requirement [SR-FEP-06] Maintain protection capability in the presence of single sensor failures
 */

namespace ap {

SPSFEPCoordinationVerifier::SPSFEPCoordinationVerifier()
    : sps_(nullptr)
    , fep_(nullptr)
    , initialized_(false)
    , verification_active_(false)
    , total_cycles_(0)
    , conflict_count_(0)
    , resolution_count_(0)
    , timing_violation_count_(0)
    , total_coordination_time_(0)
    , max_coordination_latency_(0)
    , sps_callback_registered_(false)
    , fep_callback_registered_(false)
    , callback_invocation_count_(0) {
}

SPSFEPCoordinationVerifier::~SPSFEPCoordinationVerifier() {
    if (verification_active_) {
        stopVerification();
    }
}

/**
 * @brief Initialize SPS to FEP coordination verifier
 * @requirement [IR-SP-06] Provide stall protection status to the Flight Envelope Protection system
 */
StatusCode SPSFEPCoordinationVerifier::initialize(
    StallProtectionSystem* sps,
    FlightEnvelopeProtection* fep) {
    AP_REQUIREMENT_TRACE("IR-SP-06", "Initialize SPS to FEP status interface for coordination");

    if (!sps || !fep) {
        return StatusCode::NULL_POINTER;
    }

    sps_ = sps;
    fep_ = fep;

    // Register coordination callbacks
    auto sps_callback = [this](const ProtectionStatus& status) {
        std::lock_guard<std::mutex> lock(mutex_);
        callback_invocation_count_++;
        callback_statuses_.push_back(status);

        // Record callback event
        CoordinationEvent event;
        event.type = CoordinationEventType::PROTECTION_ACTIVATED;
        event.initiating_system = status.system;
        event.initiating_priority = status.priority;
        event.timestamp = std::chrono::steady_clock::now();
        event.description = "SPS callback invoked: " + status.reason;
        event.violation_detected = false;
        recordEvent(event);
    };

    StatusCode status = sps_->registerCoordinationCallback(sps_callback);
    if (status == StatusCode::OK) {
        sps_callback_registered_ = true;
    }

    // Note: FEP callback registration would be similar if FEP had the same interface
    // For now, we'll monitor FEP state directly during verification cycles

    initialized_ = true;
    return StatusCode::OK;
}

StatusCode SPSFEPCoordinationVerifier::startVerification(const std::string& test_name) {
    if (!initialized_) {
        return StatusCode::NOT_INITIALIZED;
    }

    if (verification_active_) {
        return StatusCode::ALREADY_ACTIVE;
    }

    std::lock_guard<std::mutex> lock(mutex_);

    current_test_name_ = test_name;
    verification_active_ = true;

    // Clear previous data
    events_.clear();
    violations_.clear();
    command_conflicts_.clear();
    callback_statuses_.clear();

    // Reset counters
    total_cycles_ = 0;
    conflict_count_ = 0;
    resolution_count_ = 0;
    timing_violation_count_ = 0;
    callback_invocation_count_ = 0;
    total_coordination_time_ = std::chrono::milliseconds(0);
    max_coordination_latency_ = std::chrono::milliseconds(0);

    return StatusCode::OK;
}

CoordinationVerificationResult SPSFEPCoordinationVerifier::stopVerification() {
    if (!verification_active_) {
        return CoordinationVerificationResult{};
    }

    std::lock_guard<std::mutex> lock(mutex_);

    verification_active_ = false;

    // Calculate final metrics
    calculateMetrics();

    // Build result
    CoordinationVerificationResult result;
    result.passed = violations_.empty() && timing_violation_count_ == 0;
    result.total_events = events_.size();
    result.conflicts_detected = conflict_count_;
    result.conflicts_resolved = resolution_count_;
    result.timing_violations = timing_violation_count_;
    result.command_conflicts = command_conflicts_.size();
    result.max_coordination_latency = max_coordination_latency_;

    if (total_cycles_ > 0) {
        result.avg_coordination_latency = std::chrono::milliseconds(
            total_coordination_time_.count() / total_cycles_);
    } else {
        result.avg_coordination_latency = std::chrono::milliseconds(0);
    }

    result.violations = violations_;

    return result;
}

StatusCode SPSFEPCoordinationVerifier::verifyCoordinationCycle(
    const AircraftState& state,
    const ControlCommands& input_commands) {

    if (!verification_active_) {
        return StatusCode::NOT_ACTIVE;
    }

    auto cycle_start = std::chrono::steady_clock::now();

    // Get initial states
    StallProtectionState initial_sps_state = sps_->getState();
    bool initial_fep_active = fep_->isProtectionActive();

    // Update both systems
    auto sps_update_start = std::chrono::steady_clock::now();
    StatusCode sps_status = sps_->update(state);
    auto sps_update_end = std::chrono::steady_clock::now();

    auto fep_update_start = std::chrono::steady_clock::now();
    StatusCode fep_status = fep_->update(state);
    auto fep_update_end = std::chrono::steady_clock::now();

    if (sps_status != StatusCode::OK || fep_status != StatusCode::OK) {
        violations_.push_back("Update failure in coordination cycle");
        return StatusCode::ERROR_GENERAL;
    }

    // Check timing requirements
    auto sps_update_time = std::chrono::duration_cast<std::chrono::milliseconds>(
        sps_update_end - sps_update_start).count();
    auto fep_update_time = std::chrono::duration_cast<std::chrono::milliseconds>(
        fep_update_end - fep_update_start).count();

    if (sps_update_time > MAX_SPS_RESPONSE_TIME_MS) {
        CoordinationEvent timing_event;
        timing_event.type = CoordinationEventType::TIMING_VIOLATION;
        timing_event.initiating_system = ProtectionSystem::STALL_PROTECTION;
        timing_event.description = "SPS update exceeded " +
            std::to_string(MAX_SPS_RESPONSE_TIME_MS) + "ms limit";
        timing_event.violation_detected = true;
        recordEvent(timing_event);
        timing_violation_count_++;
    }

    if (fep_update_time > MAX_FEP_RESPONSE_TIME_MS) {
        CoordinationEvent timing_event;
        timing_event.type = CoordinationEventType::TIMING_VIOLATION;
        timing_event.initiating_system = ProtectionSystem::OVERSPEED_PROTECTION;
        timing_event.description = "FEP update exceeded " +
            std::to_string(MAX_FEP_RESPONSE_TIME_MS) + "ms limit";
        timing_event.violation_detected = true;
        recordEvent(timing_event);
        timing_violation_count_++;
    }

    // Get protection status from both systems
    // IR SP 06: Provide stall protection status to the Flight Envelope Protection system
    ProtectionStatus sps_protection = sps_->getProtectionStatus();
    ProtectionStatus fep_protection = fep_->getProtectionStatus(LimitType::MAX_AOA);

    // Apply protections to commands
    // IR-SP-05/IR-SP-06: Coordinate SPS and FEP protection commands
    ControlCommands fep_protected = fep_->protectCommands(input_commands);
    ControlCommands sps_protected = sps_->protectCommands(fep_protected);

    // Check for command conflicts
    auto conflict = checkCommandConflicts(
        sps_->protectCommands(input_commands),  // SPS-only protection
        fep_protected);                          // FEP-only protection

    if (conflict.has_value()) {
        command_conflicts_.push_back(conflict.value());
        conflict_count_++;

        CoordinationEvent conflict_event;
        conflict_event.type = CoordinationEventType::PRIORITY_CONFLICT;
        conflict_event.initiating_system = sps_protection.system;
        conflict_event.affected_system = fep_protection.system;
        conflict_event.description = conflict.value().conflict_description;
        conflict_event.violation_detected = false;
        recordEvent(conflict_event);

        // Check if conflict was resolved properly
        const bool priority_resolved = verifyPriorityResolution(sps_protection, fep_protection);
        if (priority_resolved) {
            resolution_count_++;

            CoordinationEvent resolution_event;
            resolution_event.type = CoordinationEventType::PRIORITY_RESOLVED;
            resolution_event.timestamp = std::chrono::steady_clock::now();
            resolution_event.description = "Priority conflict resolved correctly";
            resolution_event.violation_detected = false;
            recordEvent(resolution_event);
        } else {
            violations_.push_back("Priority conflict not resolved correctly");
        }
    }

    // Analyze state changes
    analyzeStateChanges(
        initial_sps_state,
        sps_->getState(),
        initial_fep_active,
        fep_->isProtectionActive());

    // Verify command blending
    if (!verifyCommandBlending(input_commands, fep_protected, sps_protected)) {
        violations_.push_back("Command blending verification failed");
    }

    // Calculate coordination latency
    auto cycle_end = std::chrono::steady_clock::now();
    auto coordination_time = std::chrono::duration_cast<std::chrono::milliseconds>(
        cycle_end - cycle_start);

    total_coordination_time_ += coordination_time;
    if (coordination_time > max_coordination_latency_) {
        max_coordination_latency_ = coordination_time;
    }

    if (coordination_time.count() > MAX_COORDINATION_LATENCY_MS) {
        CoordinationEvent latency_event;
        latency_event.type = CoordinationEventType::TIMING_VIOLATION;
        latency_event.description = "Coordination latency exceeded " +
            std::to_string(MAX_COORDINATION_LATENCY_MS) + "ms limit";
        latency_event.coordination_latency = coordination_time;
        latency_event.violation_detected = true;
        recordEvent(latency_event);
        timing_violation_count_++;
    }

    total_cycles_++;
    return StatusCode::OK;
}

std::optional<CommandConflict> SPSFEPCoordinationVerifier::checkCommandConflicts(
    const ControlCommands& sps_commands,
    const ControlCommands& fep_commands) const {

    CommandConflict conflict;
    conflict.sps_command = sps_commands;
    conflict.fep_command = fep_commands;
    conflict.conflicting_elevator = false;
    conflict.conflicting_aileron = false;
    conflict.conflicting_rudder = false;

    // Check elevator conflict
    double elevator_diff = std::abs(sps_commands.elevator - fep_commands.elevator);
    if (elevator_diff > ELEVATOR_CONFLICT_THRESHOLD) {
        // Check if commands are in opposite directions
        if ((sps_commands.elevator > 0 && fep_commands.elevator < 0) ||
            (sps_commands.elevator < 0 && fep_commands.elevator > 0)) {
            conflict.conflicting_elevator = true;
            conflict.conflict_description += "Conflicting elevator commands: SPS=" +
                std::to_string(sps_commands.elevator) + ", FEP=" +
                std::to_string(fep_commands.elevator) + "; ";
        }
    }

    // Check aileron conflict
    double aileron_diff = std::abs(sps_commands.aileron - fep_commands.aileron);
    if (aileron_diff > AILERON_CONFLICT_THRESHOLD) {
        if ((sps_commands.aileron > 0 && fep_commands.aileron < 0) ||
            (sps_commands.aileron < 0 && fep_commands.aileron > 0)) {
            conflict.conflicting_aileron = true;
            conflict.conflict_description += "Conflicting aileron commands: SPS=" +
                std::to_string(sps_commands.aileron) + ", FEP=" +
                std::to_string(fep_commands.aileron) + "; ";
        }
    }

    // Check rudder conflict
    double rudder_diff = std::abs(sps_commands.rudder - fep_commands.rudder);
    if (rudder_diff > RUDDER_CONFLICT_THRESHOLD) {
        if ((sps_commands.rudder > 0 && fep_commands.rudder < 0) ||
            (sps_commands.rudder < 0 && fep_commands.rudder > 0)) {
            conflict.conflicting_rudder = true;
            conflict.conflict_description += "Conflicting rudder commands: SPS=" +
                std::to_string(sps_commands.rudder) + ", FEP=" +
                std::to_string(fep_commands.rudder) + "; ";
        }
    }

    // Return conflict only if actual conflicts exist
    if (conflict.conflicting_elevator || conflict.conflicting_aileron ||
        conflict.conflicting_rudder) {
        return conflict;
    }

    return std::nullopt;
}

bool SPSFEPCoordinationVerifier::verifyPriorityResolution(
    const ProtectionStatus& sps_status,
    const ProtectionStatus& fep_status) const {

    // If both systems are inactive, no resolution needed
    if (!sps_status.active && !fep_status.active) {
        return true;
    }

    // If only one is active, that one has priority
    if (sps_status.active && !fep_status.active) {
        return true;
    }
    if (!sps_status.active && fep_status.active) {
        return true;
    }

    // Both active - check priority levels
    // Stall protection (EMERGENCY) should have highest priority
    if (sps_status.priority == ProtectionPriority::EMERGENCY) {
        return true;  // SPS should override
    }

    // If priorities are equal, check activation time
    if (sps_status.priority == fep_status.priority) {
        // Earlier activation has priority
        return sps_status.activation_time <= fep_status.activation_time;
    }

    // Otherwise, higher priority wins
    return static_cast<int>(sps_status.priority) > static_cast<int>(fep_status.priority);
}

bool SPSFEPCoordinationVerifier::verifyTimingRequirements(
    const CoordinationEvent& event) const {

    // Check coordination latency
    if (event.coordination_latency.count() > MAX_COORDINATION_LATENCY_MS) {
        return false;
    }

    // Check system-specific timing based on event type
    switch (event.initiating_system) {
        case ProtectionSystem::STALL_PROTECTION:
            // SPS should respond within 100ms
            return event.coordination_latency.count() <= MAX_SPS_RESPONSE_TIME_MS;

        case ProtectionSystem::OVERSPEED_PROTECTION:
        case ProtectionSystem::UNDERSPEED_PROTECTION:
        case ProtectionSystem::BANK_ANGLE_PROTECTION:
        case ProtectionSystem::PITCH_PROTECTION:
            // FEP should respond within 200ms
            return event.coordination_latency.count() <= MAX_FEP_RESPONSE_TIME_MS;

        default:
            return true;
    }
}

std::vector<CoordinationEvent> SPSFEPCoordinationVerifier::getCoordinationEvents() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return events_;
}

std::vector<std::string> SPSFEPCoordinationVerifier::getViolations() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return violations_;
}

StatusCode SPSFEPCoordinationVerifier::generateVerificationReport(const std::string& output_path) {
    std::ofstream report(output_path);
    if (!report.is_open()) {
        return StatusCode::FILE_ERROR;
    }

    report << "SPS-FEP Coordination Verification Report\n";
    report << "========================================\n\n";

    report << "Test: " << current_test_name_ << "\n";
    auto now = std::chrono::system_clock::now();
    std::time_t now_time = std::chrono::system_clock::to_time_t(now);
    report << "Date: " << std::ctime(&now_time) << "\n";

    // Overall results
    CoordinationVerificationResult result = stopVerification();

    report << "Verification Result: " << (result.passed ? "PASSED" : "FAILED") << "\n\n";

    report << "Summary Statistics:\n";
    report << "------------------\n";
    report << "Total Coordination Cycles: " << total_cycles_ << "\n";
    report << "Total Events Recorded: " << result.total_events << "\n";
    report << "Conflicts Detected: " << result.conflicts_detected << "\n";
    report << "Conflicts Resolved: " << result.conflicts_resolved << "\n";
    report << "Timing Violations: " << result.timing_violations << "\n";
    report << "Command Conflicts: " << result.command_conflicts << "\n";
    report << "Max Coordination Latency: " << result.max_coordination_latency.count() << " ms\n";
    report << "Avg Coordination Latency: " << result.avg_coordination_latency.count() << " ms\n\n";

    // Violations
    if (!violations_.empty()) {
        report << "Violations Detected:\n";
        report << "-------------------\n";
        for (const auto& violation : violations_) {
            report << "- " << violation << "\n";
        }
        report << "\n";
    }

    // Command conflicts
    if (!command_conflicts_.empty()) {
        report << "Command Conflicts:\n";
        report << "-----------------\n";
        for (const auto& conflict : command_conflicts_) {
            report << "Conflict: " << conflict.conflict_description << "\n";
            report << "  SPS Command - Elevator: " << conflict.sps_command.elevator
                   << ", Aileron: " << conflict.sps_command.aileron
                   << ", Rudder: " << conflict.sps_command.rudder << "\n";
            report << "  FEP Command - Elevator: " << conflict.fep_command.elevator
                   << ", Aileron: " << conflict.fep_command.aileron
                   << ", Rudder: " << conflict.fep_command.rudder << "\n";
            report << "  Resolution: " << conflict.resolution_method << "\n\n";
        }
    }

    // Callback mechanism verification
    report << "Callback Mechanism Verification:\n";
    report << "-------------------------------\n";
    report << "SPS Callback Registered: " << (sps_callback_registered_ ? "YES" : "NO") << "\n";
    report << "Callback Invocations: " << callback_invocation_count_ << "\n";
    report << "Callback Statuses Recorded: " << callback_statuses_.size() << "\n\n";

    // Integration requirements
    report << "Integration Requirements:\n";
    report << "------------------------\n";
    report << "DO-178C Section 4.3 Compliance: "
           << (verifyIntegrationRequirements() ? "PASS" : "FAIL") << "\n";
    report << "No Conflicting Commands: "
           << (verifyNoConflictingCommands() ? "PASS" : "FAIL") << "\n";
    report << "Proper Callback Mechanism: "
           << (verifyCallbackMechanism() ? "PASS" : "FAIL") << "\n";

    report.close();

    // Restart verification for continued testing
    startVerification(current_test_name_);

    return StatusCode::OK;
}

bool SPSFEPCoordinationVerifier::verifyNoConflictingCommands() const {
    // Check that no critical conflicting commands were issued
    for (const auto& conflict : command_conflicts_) {
        // Critical conflicts are those affecting elevator in opposite directions
        if (conflict.conflicting_elevator) {
            // Check if the conflict was properly resolved
            bool resolved = false;
            for (const auto& event : events_) {
                if (event.type == CoordinationEventType::PRIORITY_RESOLVED &&
                    event.timestamp > std::chrono::steady_clock::now() - std::chrono::seconds(1)) {
                    resolved = true;
                    break;
                }
            }
            if (!resolved) {
                return false;
            }
        }
    }
    return true;
}

bool SPSFEPCoordinationVerifier::verifyCallbackMechanism() const {
    // Callback should be registered
    if (!sps_callback_registered_) {
        return false;
    }

    // Callbacks should have been invoked when protection activated
    size_t expected_callbacks = 0;
    for (const auto& event : events_) {
        if (event.type == CoordinationEventType::PROTECTION_ACTIVATED &&
            event.initiating_system == ProtectionSystem::STALL_PROTECTION &&
            event.description.rfind("SPS state changed from ", 0) == 0) {
            expected_callbacks++;
        }
    }

    return callback_invocation_count_ >= expected_callbacks;
}

bool SPSFEPCoordinationVerifier::verifyIntegrationRequirements() const {
    // Verify all DO-178C Section 4.3 requirements

    // 1. Systems must coordinate without conflicts
    if (!verifyNoConflictingCommands()) {
        return false;
    }

    // 2. Timing requirements must be met
    if (timing_violation_count_ > 0) {
        return false;
    }

    // 3. Priority resolution must work correctly
    if (conflict_count_ > 0 && resolution_count_ < conflict_count_) {
        return false;
    }

    // 4. Callback mechanism must function
    if (!verifyCallbackMechanism()) {
        return false;
    }

    // 5. No critical violations
    for (const auto& violation : violations_) {
        if (violation.find("critical") != std::string::npos ||
            violation.find("Priority conflict not resolved") != std::string::npos) {
            return false;
        }
    }

    return true;
}

void SPSFEPCoordinationVerifier::recordEvent(const CoordinationEvent& event) {
    events_.push_back(event);

    if (event.violation_detected) {
        violations_.push_back(event.description);
    }
}

void SPSFEPCoordinationVerifier::analyzeStateChanges(
    StallProtectionState old_sps_state,
    StallProtectionState new_sps_state,
    bool old_fep_active,
    bool new_fep_active) {

    // Record SPS state changes
    if (old_sps_state != new_sps_state) {
        CoordinationEvent state_event;

        if (new_sps_state > old_sps_state) {
            state_event.type = CoordinationEventType::PROTECTION_ACTIVATED;
        } else {
            state_event.type = CoordinationEventType::PROTECTION_DEACTIVATED;
        }

        state_event.initiating_system = ProtectionSystem::STALL_PROTECTION;
        state_event.timestamp = std::chrono::steady_clock::now();
        state_event.description = "SPS state changed from " +
            std::to_string(static_cast<int>(old_sps_state)) + " to " +
            std::to_string(static_cast<int>(new_sps_state));
        state_event.violation_detected = false;

        recordEvent(state_event);
    }

    // Record FEP state changes
    if (old_fep_active != new_fep_active) {
        CoordinationEvent fep_event;
        fep_event.type = new_fep_active ?
            CoordinationEventType::PROTECTION_ACTIVATED :
            CoordinationEventType::PROTECTION_DEACTIVATED;
        fep_event.initiating_system = ProtectionSystem::OVERSPEED_PROTECTION;
        fep_event.timestamp = std::chrono::steady_clock::now();
        fep_event.description = "FEP protection " +
            std::string(new_fep_active ? "activated" : "deactivated");
        fep_event.violation_detected = false;

        recordEvent(fep_event);
    }
}

bool SPSFEPCoordinationVerifier::checkTimingViolation(
    std::chrono::steady_clock::time_point start_time,
    std::chrono::steady_clock::time_point end_time,
    int max_allowed_ms) const {

    auto duration = std::chrono::duration_cast<std::chrono::milliseconds>(
        end_time - start_time).count();

    return duration > max_allowed_ms;
}

bool SPSFEPCoordinationVerifier::verifyCommandBlending(
    const ControlCommands& input,
    const ControlCommands& sps_protected,
    const ControlCommands& final_output) const {

    // Verify that protection never makes the situation worse
    // i.e., if input would increase angle of attack, protection should not increase it further

    // Negative FEP elevator commands request pitch up.
    if (input.elevator < 0.0) {
        if (final_output.elevator < input.elevator) {
            return false;  // Protection increased the pitch up command
        }
    }

    // For large bank angles, protection should limit
    if (std::abs(input.aileron) > 0.5) {
        if (std::abs(final_output.aileron) > std::abs(input.aileron)) {
            return false;  // Protection increased bank
        }
    }

    return true;
}

void SPSFEPCoordinationVerifier::calculateMetrics() {
    // Additional metric calculations if needed
    // Current metrics are calculated incrementally during verification
}

std::unique_ptr<SPSFEPCoordinationVerifier> createSPSFEPCoordinationVerifier() {
    return std::make_unique<SPSFEPCoordinationVerifier>();
}

bool runCoordinationVerificationSuite(
    StallProtectionSystem* sps,
    FlightEnvelopeProtection* fep,
    const std::string& output_dir) {

    auto verifier = createSPSFEPCoordinationVerifier();

    StatusCode status = verifier->initialize(sps, fep);
    if (status != StatusCode::OK) {
        return false;
    }

    // Test scenario 1: Normal coordination
    verifier->startVerification("Normal Coordination Test");

    // Simulate various flight conditions
    std::vector<AircraftState> test_states;

    // Normal flight state
    AircraftState normal_state;
    normal_state.airspeed = 250.0;
    normal_state.angle_of_attack = 5.0;
    normal_state.altitude = 10000.0;
    test_states.push_back(normal_state);

    // Approaching stall state
    AircraftState approaching_stall;
    approaching_stall.airspeed = 150.0;
    approaching_stall.angle_of_attack = 12.0;
    approaching_stall.altitude = 5000.0;
    test_states.push_back(approaching_stall);

    // Overspeed state
    AircraftState overspeed;
    overspeed.airspeed = 400.0;
    overspeed.angle_of_attack = 2.0;
    overspeed.altitude = 20000.0;
    test_states.push_back(overspeed);

    // Multiple threat state
    AircraftState multiple_threat;
    multiple_threat.airspeed = 380.0;
    multiple_threat.angle_of_attack = 10.0;
    multiple_threat.altitude = 15000.0;
    test_states.push_back(multiple_threat);

    for (const auto& state : test_states) {
        ControlCommands test_commands;
        test_commands.elevator = 0.3;
        test_commands.aileron = 0.1;
        test_commands.rudder = 0.0;

        status = verifier->verifyCoordinationCycle(state, test_commands);
        if (status != StatusCode::OK) {
            return false;
        }
    }

    // Generate report
    std::string report_path = output_dir + "/coordination_verification_report.txt";
    verifier->generateVerificationReport(report_path);

    auto result = verifier->stopVerification();
    return result.passed;
}

} // namespace ap
