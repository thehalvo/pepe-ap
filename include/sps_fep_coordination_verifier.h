#ifndef SPS_FEP_COORDINATION_VERIFIER_H
#define SPS_FEP_COORDINATION_VERIFIER_H

#include "ap_types.h"
#include "stall_protection.h"
#include "flight_envelope_protection.h"
#include <string>
#include <vector>
#include <map>
#include <chrono>
#include <mutex>
#include <atomic>

namespace ap {

/**
 * @brief Coordination event types between SPS and FEP
 */
enum class CoordinationEventType {
    PROTECTION_ACTIVATED,      // Protection system activated
    PROTECTION_DEACTIVATED,   // Protection system deactivated
    PRIORITY_CONFLICT,        // Priority conflict detected
    PRIORITY_RESOLVED,        // Priority conflict resolved
    COMMAND_OVERRIDE,         // Command overridden by higher priority
    COMMAND_BLENDED,          // Commands blended between systems
    COORDINATION_FAILURE,     // Coordination mechanism failure
    TIMING_VIOLATION          // Timing requirement violated
};

/**
 * @brief Coordination event data
 */
struct CoordinationEvent {
    CoordinationEventType type;
    ProtectionSystem initiating_system;
    ProtectionSystem affected_system;
    ProtectionPriority initiating_priority;
    ProtectionPriority affected_priority;
    std::chrono::steady_clock::time_point timestamp;
    std::chrono::milliseconds coordination_latency;
    std::string description;
    bool violation_detected;
};

/**
 * @brief Coordination verification result
 */
struct CoordinationVerificationResult {
    bool passed;
    size_t total_events;
    size_t conflicts_detected;
    size_t conflicts_resolved;
    size_t timing_violations;
    size_t command_conflicts;
    std::chrono::milliseconds max_coordination_latency;
    std::chrono::milliseconds avg_coordination_latency;
    std::vector<std::string> violations;
};

/**
 * @brief Command conflict detection data
 */
struct CommandConflict {
    ControlCommands sps_command;
    ControlCommands fep_command;
    ControlCommands resolved_command;
    bool conflicting_elevator;
    bool conflicting_aileron;
    bool conflicting_rudder;
    std::string conflict_description;
    std::string resolution_method;
};

/**
 * @brief Stall Protection and FEP Coordination Verifier
 *
 * Provides formal verification of coordination between the Stall Protection
 * System (SPS) and Flight Envelope Protection (FEP) system. Ensures that
 * both systems work together without conflicts according to DO-178C and
 * ARP4754A requirements.
 *
 * Requirements addressed:
 * - @requirement [IR-SP-06] Provide stall protection status to the Flight Envelope Protection system
 * - @requirement [SR-SP-03] Coordinate with or embed within the broader Envelope Protection system
 * - ARP4754A: System level safety assessment for integrated protection systems
 * - DO-178C Section 4.3: Integration with broader FEP system
 *
 * DAL: A (catastrophic failure condition)
 */
class SPSFEPCoordinationVerifier {
public:
    SPSFEPCoordinationVerifier();
    ~SPSFEPCoordinationVerifier();

    /**
     * @brief Initialize the coordination verifier
     * @param sps Stall protection system instance
     * @param fep Flight envelope protection instance
     * @return Status code
     */
    StatusCode initialize(StallProtectionSystem* sps, FlightEnvelopeProtection* fep);

    /**
     * @brief Start coordination verification
     * @param test_name Name of the test scenario
     * @return Status code
     */
    StatusCode startVerification(const std::string& test_name);

    /**
     * @brief Stop verification and generate results
     * @return Verification results
     */
    CoordinationVerificationResult stopVerification();

    /**
     * @brief Verify coordination for a single update cycle
     * @param state Current aircraft state
     * @param input_commands Input control commands
     * @return Status code
     */
    StatusCode verifyCoordinationCycle(
        const AircraftState& state,
        const ControlCommands& input_commands);

    /**
     * @brief Check for command conflicts between systems
     * @param sps_commands Commands from SPS
     * @param fep_commands Commands from FEP
     * @return Command conflict data if conflicts exist
     */
    std::optional<CommandConflict> checkCommandConflicts(
        const ControlCommands& sps_commands,
        const ControlCommands& fep_commands) const;

    /**
     * @brief Verify priority resolution mechanism
     * @param sps_status SPS protection status
     * @param fep_status FEP protection status
     * @return true if priority correctly resolved
     */
    bool verifyPriorityResolution(
        const ProtectionStatus& sps_status,
        const ProtectionStatus& fep_status) const;

    /**
     * @brief Verify timing requirements for coordination
     * @param event Coordination event to verify
     * @return true if timing requirements met
     */
    bool verifyTimingRequirements(const CoordinationEvent& event) const;

    /**
     * @brief Get recorded coordination events
     * @return Vector of coordination events
     */
    std::vector<CoordinationEvent> getCoordinationEvents() const;

    /**
     * @brief Get detected violations
     * @return Vector of violation descriptions
     */
    std::vector<std::string> getViolations() const;

    /**
     * @brief Generate formal verification report
     * @param output_path Path for report file
     * @return Status code
     */
    StatusCode generateVerificationReport(const std::string& output_path);

    /**
     * @brief Verify no conflicting commands scenario
     * Ensures that SPS and FEP never issue conflicting critical commands
     * @return true if no conflicts detected
     */
    bool verifyNoConflictingCommands() const;

    /**
     * @brief Verify proper callback mechanism
     * Ensures coordination callbacks are properly invoked
     * @return true if callback mechanism works correctly
     */
    bool verifyCallbackMechanism() const;

    /**
     * @brief Verify system integration requirements
     * Checks DO-178C Section 4.3 and ARP4754A requirements
     * @return true if all integration requirements met
     */
    bool verifyIntegrationRequirements() const;

private:
    /**
     * @brief Record a coordination event
     * @param event Event to record
     */
    void recordEvent(const CoordinationEvent& event);

    /**
     * @brief Analyze protection state changes
     * @param old_sps_state Previous SPS state
     * @param new_sps_state Current SPS state
     * @param old_fep_active Previous FEP active status
     * @param new_fep_active Current FEP active status
     */
    void analyzeStateChanges(
        StallProtectionState old_sps_state,
        StallProtectionState new_sps_state,
        bool old_fep_active,
        bool new_fep_active);

    /**
     * @brief Check for timing violations
     * @param start_time Operation start time
     * @param end_time Operation end time
     * @param max_allowed_ms Maximum allowed time in milliseconds
     * @return true if timing violation detected
     */
    bool checkTimingViolation(
        std::chrono::steady_clock::time_point start_time,
        std::chrono::steady_clock::time_point end_time,
        int max_allowed_ms) const;

    /**
     * @brief Verify command blending logic
     * @param input Input commands
     * @param sps_protected SPS protected commands
     * @param final_output Final blended commands
     * @return true if blending is correct
     */
    bool verifyCommandBlending(
        const ControlCommands& input,
        const ControlCommands& sps_protected,
        const ControlCommands& final_output) const;

    /**
     * @brief Calculate coordination metrics
     */
    void calculateMetrics();

private:
    StallProtectionSystem* sps_;
    FlightEnvelopeProtection* fep_;
    bool initialized_;
    bool verification_active_;
    std::string current_test_name_;

    // Verification state
    std::vector<CoordinationEvent> events_;
    std::vector<std::string> violations_;
    std::vector<CommandConflict> command_conflicts_;

    // Metrics
    std::atomic<size_t> total_cycles_;
    std::atomic<size_t> conflict_count_;
    std::atomic<size_t> resolution_count_;
    std::atomic<size_t> timing_violation_count_;
    std::chrono::milliseconds total_coordination_time_;
    std::chrono::milliseconds max_coordination_latency_;

    // Coordination callback tracking
    bool sps_callback_registered_;
    bool fep_callback_registered_;
    size_t callback_invocation_count_;
    std::vector<ProtectionStatus> callback_statuses_;

    // Thread safety
    mutable std::mutex mutex_;

    // Timing requirements (milliseconds)
    static constexpr int MAX_COORDINATION_LATENCY_MS = 50;   // Maximum allowed coordination time
    static constexpr int MAX_FEP_RESPONSE_TIME_MS = 200;     // FEP 200ms requirement
    static constexpr int MAX_SPS_RESPONSE_TIME_MS = 100;     // SPS faster response needed

    // Command conflict thresholds
    static constexpr double ELEVATOR_CONFLICT_THRESHOLD = 0.2;  // 20% difference
    static constexpr double AILERON_CONFLICT_THRESHOLD = 0.15;   // 15% difference
    static constexpr double RUDDER_CONFLICT_THRESHOLD = 0.1;     // 10% difference
};

/**
 * @brief Factory function to create coordination verifier
 * @return Unique pointer to verifier instance
 */
std::unique_ptr<SPSFEPCoordinationVerifier> createSPSFEPCoordinationVerifier();

/**
 * @brief Integration test helper for coordination verification
 * Runs a comprehensive set of coordination scenarios
 * @param sps Stall protection system
 * @param fep Flight envelope protection
 * @param output_dir Directory for test results
 * @return true if all tests pass
 */
bool runCoordinationVerificationSuite(
    StallProtectionSystem* sps,
    FlightEnvelopeProtection* fep,
    const std::string& output_dir);

} // namespace ap

#endif // SPS_FEP_COORDINATION_VERIFIER_H