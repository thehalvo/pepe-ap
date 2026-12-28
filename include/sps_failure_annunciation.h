/**
 * @file sps_failure_annunciation.h
 * @brief SPS Failure Mode Detection and Crew Annunciation System
 *
 * @requirement [SR-SP-06] SPS failure annunciation for all failure modes
 *
 * This module provides detection and crew annunciation for all possible
 * Stall Protection System failure modes including:
 * - Stick shaker failure (motor, sensor, wiring)
 * - Stick pusher failure (actuator, servo, hydraulic)
 * - AOA sensor failure (single, dual, all sensors)
 * - Computation failure (processor, algorithm, timing)
 * - Power supply failure
 * - Communication bus failure
 * - Self-test failure
 *
 * Annunciation types include visual (PFD, EICAS), aural (voice, tones),
 * and tactile feedback where applicable.
 *
 * DAL: A (safety-critical annunciation of protection system failures)
 *
 * DO-178C Verification Requirements:
 * - [VR-SP-06]: Tests shall verify proper crew annunciation for all SPS failure modes
 *
 * Functional Requirements:
 * - [FR-SP-10]: System shall detect and annunciate stick shaker failures
 * - [FR-SP-11]: System shall detect and annunciate stick pusher failures
 * - [FR-SP-12]: System shall detect and annunciate AOA sensor failures
 * - [FR-SP-13]: System shall detect and annunciate SPS computation failures
 *
 * Safety Requirements:
 * - [SR-SP-06]: System shall detect and annunciate stall protection system failures
 */

#ifndef SPS_FAILURE_ANNUNCIATION_H
#define SPS_FAILURE_ANNUNCIATION_H

#include "ap_types.h"
#include "warning_system.h"
#include "subsystem_errors.h"
#include <chrono>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <unordered_map>
#include <vector>

namespace ap {

/**
 * @brief Enumeration of all possible SPS failure modes
 * @requirement [SR-SP-06] Detection and annunciation of all SPS failure modes
 */
enum class SPSFailureMode {
    NONE = 0,

    // Stick Shaker Failures [FR-SP-10]
    STICK_SHAKER_MOTOR_FAILURE,           // Shaker motor not responding
    STICK_SHAKER_SENSOR_FAILURE,          // Position/speed sensor failed
    STICK_SHAKER_WIRING_FAULT,            // Open/short circuit detected
    STICK_SHAKER_POWER_FAILURE,           // No power to shaker unit
    STICK_SHAKER_EXCESSIVE_CURRENT,       // Overcurrent condition
    STICK_SHAKER_SELF_TEST_FAILURE,       // Built-in test failed

    // Stick Pusher Failures [FR-SP-11]
    STICK_PUSHER_ACTUATOR_FAILURE,        // Actuator not responding
    STICK_PUSHER_SERVO_FAILURE,           // Servo valve malfunction
    STICK_PUSHER_HYDRAULIC_FAILURE,       // Hydraulic pressure loss
    STICK_PUSHER_POSITION_SENSOR_FAILURE, // Position feedback lost
    STICK_PUSHER_FORCE_SENSOR_FAILURE,    // Force feedback lost
    STICK_PUSHER_WIRING_FAULT,            // Open/short circuit detected
    STICK_PUSHER_POWER_FAILURE,           // No power to pusher unit
    STICK_PUSHER_SELF_TEST_FAILURE,       // Built-in test failed
    STICK_PUSHER_MECHANICAL_JAM,          // Mechanical obstruction detected
    STICK_PUSHER_OVERRIDE_ENGAGED,        // Pilot override switch engaged

    // AOA Sensor Failures [FR-SP-12]
    AOA_SENSOR_1_FAILURE,                 // Primary AOA sensor failed
    AOA_SENSOR_2_FAILURE,                 // Secondary AOA sensor failed
    AOA_SENSOR_3_FAILURE,                 // Tertiary AOA sensor failed
    AOA_SENSOR_DISAGREEMENT,              // Sensors disagree beyond tolerance
    AOA_ALL_SENSORS_FAILED,               // All AOA sensors invalid
    AOA_HEATER_FAILURE,                   // AOA vane heater failed
    AOA_VANE_STUCK,                       // AOA vane mechanically stuck
    AOA_CALIBRATION_INVALID,              // Calibration data corrupted

    // Computation Failures [FR-SP-13]
    SPS_PROCESSOR_FAILURE,                // Main SPS processor fault
    SPS_WATCHDOG_TIMEOUT,                 // Watchdog timer expired
    SPS_ALGORITHM_DIVERGENCE,             // Stall prediction algorithm diverged
    SPS_TIMING_VIOLATION,                 // Real-time timing constraint violated
    SPS_MEMORY_FAILURE,                   // RAM/ROM error detected
    SPS_CONFIGURATION_INVALID,            // Configuration data corrupted
    SPS_CHANNEL_A_FAILURE,                // Redundant channel A failed
    SPS_CHANNEL_B_FAILURE,                // Redundant channel B failed
    SPS_CROSS_CHANNEL_DISAGREEMENT,       // Channels disagree beyond tolerance

    // Communication Failures
    SPS_ARINC_429_RX_FAILURE,             // ARINC 429 receive bus failed
    SPS_ARINC_429_TX_FAILURE,             // ARINC 429 transmit bus failed
    SPS_CAN_BUS_FAILURE,                  // CAN bus communication lost
    SPS_DISCRETE_INPUT_FAILURE,           // Discrete signal interface failed

    // Power Supply Failures
    SPS_PRIMARY_POWER_FAILURE,            // Primary power supply failed
    SPS_BACKUP_POWER_FAILURE,             // Backup power supply failed
    SPS_POWER_MONITOR_FAILURE,            // Power monitoring circuit failed

    // System-Level Failures
    SPS_COMPLETE_SYSTEM_FAILURE,          // Total SPS failure
    SPS_DEGRADED_MODE_ACTIVE,             // SPS operating in degraded mode
    SPS_INITIALIZATION_FAILURE,           // SPS failed to initialize
    SPS_WARNING_OUTPUT_FAILURE            // Stall warning delivery failed
};

/**
 * @brief Severity classification for SPS failures
 */
enum class SPSFailureSeverity {
    ADVISORY,      // Informational, no immediate action required
    CAUTION,       // Degraded capability, crew awareness required
    WARNING,       // Significant degradation, crew action recommended
    ALERT          // Critical failure, immediate crew action required
};

/**
 * @brief Annunciation type for crew alerting
 */
enum class SPSAnnunciationType {
    VISUAL_ONLY,           // PFD/EICAS text message only
    VISUAL_WITH_TONE,      // Visual plus single chime/tone
    VISUAL_WITH_VOICE,     // Visual plus voice callout
    VISUAL_AURAL_TACTILE,  // Visual, voice/tone, and tactile (if applicable)
    MASTER_WARNING,        // Red master warning light plus aural
    MASTER_CAUTION         // Amber master caution light plus tone
};

/**
 * @brief Display location for visual annunciation
 */
enum class SPSDisplayLocation {
    PFD,                   // Primary Flight Display
    EICAS,                 // Engine Indication and Crew Alerting System
    MFD,                   // Multi-Function Display
    FMA,                   // Flight Mode Annunciator
    SYSTEM_STATUS_PAGE,    // System status/synoptic page
    OVERHEAD_PANEL         // Overhead annunciator panel
};

/**
 * @brief Aural alert type for SPS failures
 */
enum class SPSAuralAlertType {
    NONE,
    SINGLE_CHIME,          // Single attention-getting tone
    TRIPLE_CHIME,          // Triple chime for caution
    CONTINUOUS_TONE,       // Continuous tone for warning
    VOICE_CALLOUT,         // Synthesized voice message
    WAILER                 // Wailer siren for critical
};

/**
 * @brief SPS failure event details
 */
struct SPSFailureEvent {
    SPSFailureMode mode;
    SPSFailureSeverity severity;
    std::chrono::steady_clock::time_point detection_time;
    std::chrono::steady_clock::time_point annunciation_time;
    std::chrono::milliseconds detection_to_annunciation_latency;
    bool annunciated;
    bool acknowledged;
    std::string message;
    std::string detail_message;
    std::vector<SPSDisplayLocation> display_locations;
    SPSAuralAlertType aural_type;
    int aural_frequency_hz;
    std::string voice_message;
    double confidence;         // Detection confidence (0.0-1.0)
    uint32_t occurrence_count; // Number of times this failure occurred
};

/**
 * @brief Configuration for a specific failure mode annunciation
 */
struct SPSFailureAnnunciationConfig {
    SPSFailureMode mode;
    SPSFailureSeverity default_severity;
    SPSAnnunciationType annunciation_type;
    std::vector<SPSDisplayLocation> display_locations;
    SPSAuralAlertType aural_type;
    int aural_frequency_hz;
    std::string voice_message;
    std::string pfd_message;          // Short message for PFD
    std::string eicas_message;        // Message for EICAS
    std::string detail_message;       // Detailed explanation
    std::chrono::milliseconds max_annunciation_latency; // DO-178C timing requirement
    bool requires_acknowledgment;
    bool inhibit_during_takeoff;      // Some annunciations inhibited during takeoff roll
    bool inhibit_during_landing;      // Some annunciations inhibited during landing
    std::vector<SPSFailureMode> supersedes; // Other modes this failure supersedes
};

/**
 * @brief Callback for crew annunciation events
 */
using SPSAnnunciationCallback = std::function<void(const SPSFailureEvent&)>;

/**
 * @brief SPS Failure Annunciation Controller
 *
 * @requirement [SR-SP-06] SPS failure annunciation for all failure modes
 *
 * Manages detection, classification, and crew annunciation of all SPS
 * failure modes. Ensures proper prioritization and timing of alerts
 * per DO-178C requirements.
 *
 * DAL: A (safety-critical annunciation system)
 */
class SPSFailureAnnunciationController {
public:
    /**
     * @brief Constructor
     * @param warning_system Pointer to the warning system for integration
     */
    explicit SPSFailureAnnunciationController(WarningSystem* warning_system = nullptr);

    ~SPSFailureAnnunciationController() = default;

    /**
     * @brief Initialize the failure annunciation controller
     * @return Status code indicating success or failure
     */
    StatusCode initialize();

    /**
     * @brief Report a detected SPS failure
     * @param mode The failure mode detected
     * @param confidence Detection confidence (0.0-1.0)
     * @param detail_message Optional detailed message
     * @return Status code indicating success or failure
     */
    StatusCode reportFailure(SPSFailureMode mode,
                            double confidence = 1.0,
                            const std::string& detail_message = "");

    /**
     * @brief Clear a previously reported failure
     * @param mode The failure mode to clear
     * @return Status code indicating success or failure
     */
    StatusCode clearFailure(SPSFailureMode mode);

    /**
     * @brief Acknowledge a failure (silences repeating aural)
     * @param mode The failure mode to acknowledge
     * @return Status code indicating success or failure
     */
    StatusCode acknowledgeFailure(SPSFailureMode mode);

    /**
     * @brief Check if a specific failure mode is active
     * @param mode The failure mode to check
     * @return true if failure is active
     */
    bool isFailureActive(SPSFailureMode mode) const;

    /**
     * @brief Get all currently active failures
     * @return Vector of active failure events
     */
    std::vector<SPSFailureEvent> getActiveFailures() const;

    /**
     * @brief Get the highest severity active failure
     * @return Highest severity failure event, or NONE if no failures
     */
    SPSFailureEvent getHighestSeverityFailure() const;

    /**
     * @brief Get failure event details for a specific mode
     * @param mode The failure mode
     * @return Failure event details (mode will be NONE if not active)
     */
    SPSFailureEvent getFailureEvent(SPSFailureMode mode) const;

    /**
     * @brief Update annunciation state (call periodically)
     * @param dt Time delta in seconds
     * @return Status code indicating success or failure
     */
    StatusCode update(double dt);

    /**
     * @brief Set flight phase for annunciation inhibit logic
     * @param phase Current flight phase
     */
    void setFlightPhase(FlightPhase phase);

    /**
     * @brief Register callback for annunciation events
     * @param callback Function to call when annunciation occurs
     * @return Callback ID for later unregistration
     */
    int registerAnnunciationCallback(SPSAnnunciationCallback callback);

    /**
     * @brief Unregister a previously registered callback
     * @param callback_id ID returned from registerAnnunciationCallback
     * @return true if callback was found and removed
     */
    bool unregisterAnnunciationCallback(int callback_id);

    /**
     * @brief Get timing compliance status for DO-178C
     * @return true if all annunciation timing requirements met
     */
    bool isTimingCompliant() const;

    /**
     * @brief Get detailed timing metrics
     * @return Vector of timing metrics for certification evidence
     */
    std::vector<std::pair<SPSFailureMode, std::chrono::milliseconds>> getTimingMetrics() const;

    /**
     * @brief Get configuration for a specific failure mode
     * @param mode The failure mode
     * @return Configuration for the mode
     */
    SPSFailureAnnunciationConfig getFailureConfig(SPSFailureMode mode) const;

    /**
     * @brief Run built-in self-test of annunciation system
     * @return Status code indicating test result
     */
    StatusCode runSelfTest();

    /**
     * @brief Get human-readable name for failure mode
     * @param mode The failure mode
     * @return String name of the failure mode
     */
    static std::string getFailureModeName(SPSFailureMode mode);

    /**
     * @brief Get human-readable name for severity
     * @param severity The severity level
     * @return String name of the severity
     */
    static std::string getSeverityName(SPSFailureSeverity severity);

    /**
     * @brief Generate certification report for failure annunciation testing
     * @return String containing formatted certification report
     */
    std::string generateCertificationReport() const;

private:
    /**
     * @brief Initialize default configurations for all failure modes
     */
    void initializeFailureConfigs();

    /**
     * @brief Register warning configurations with warning system
     * @return Status code indicating success or failure
     */
    StatusCode registerWarnings();

    /**
     * @brief Process annunciation for a failure event
     * @param event The failure event to annunciate
     * @return Status code indicating success or failure
     */
    StatusCode processAnnunciation(SPSFailureEvent& event);

    /**
     * @brief Check if annunciation is inhibited for current flight phase
     * @param mode The failure mode
     * @return true if annunciation should be inhibited
     */
    bool isAnnunciationInhibited(SPSFailureMode mode) const;

    /**
     * @brief Determine if a failure supersedes other active failures
     * @param mode The failure mode
     * @return Vector of modes that are superseded
     */
    std::vector<SPSFailureMode> getSupersededFailures(SPSFailureMode mode) const;

    /**
     * @brief Notify registered callbacks of annunciation event
     * @param event The failure event
     */
    void notifyCallbacks(const SPSFailureEvent& event);

    /**
     * @brief Convert failure mode to warning system ID
     * @param mode The failure mode
     * @return Warning ID string
     */
    static std::string failureModeToWarningId(SPSFailureMode mode);

    WarningSystem* warning_system_;
    bool initialized_;
    FlightPhase current_flight_phase_;

    std::unordered_map<SPSFailureMode, SPSFailureAnnunciationConfig> failure_configs_;
    std::unordered_map<SPSFailureMode, SPSFailureEvent> active_failures_;
    std::unordered_map<int, SPSAnnunciationCallback> callbacks_;
    int next_callback_id_;

    // Timing compliance tracking
    bool all_timing_compliant_;
    std::vector<std::pair<SPSFailureMode, std::chrono::milliseconds>> timing_records_;

    // Self-test results
    bool self_test_passed_;
    std::string self_test_results_;

    mutable std::mutex mutex_;

    // DO-178C timing requirements
    static constexpr std::chrono::milliseconds MAX_ALERT_ANNUNCIATION_LATENCY{100};
    static constexpr std::chrono::milliseconds MAX_WARNING_ANNUNCIATION_LATENCY{200};
    static constexpr std::chrono::milliseconds MAX_CAUTION_ANNUNCIATION_LATENCY{500};
    static constexpr std::chrono::milliseconds MAX_ADVISORY_ANNUNCIATION_LATENCY{1000};
};

/**
 * @brief Factory function to create SPS failure annunciation controller
 * @param warning_system Pointer to warning system
 * @return Unique pointer to controller instance
 */
std::unique_ptr<SPSFailureAnnunciationController> createSPSFailureAnnunciationController(
    WarningSystem* warning_system = nullptr);

} // namespace ap

#endif // SPS_FAILURE_ANNUNCIATION_H
