#ifndef SPS_FLIGHT_DATA_RECORDER_INTEGRATION_H
#define SPS_FLIGHT_DATA_RECORDER_INTEGRATION_H

#include "ap_types.h"
#include "flight_data_recorder_interface.h"
#include <chrono>
#include <condition_variable>
#include <memory>
#include <mutex>
#include <atomic>
#include <limits>
#include <vector>
#include <string>
#include <thread>

namespace ap {

enum class StallProtectionState;
enum class ProtectionPriority;
enum class SPSOverrideAuthority;
struct AoASensorVotingResult;
class StallProtectionSystem;

/**
 * @brief SPS FDR parameter identifiers
 *
 * Unique parameter IDs for stall protection telemetry recording.
 * IDs 300 to 331 are reserved for SPS parameters per ARINC 767.
 *
 * @requirement [DR-SP-03] Log all stall warning and stick pusher activations
 * @requirement [IR-SP-06] Provide stall protection status to the FEP system
 */
namespace SPSFDRParameters {
    constexpr uint16_t SPS_STATE = 300;
    constexpr uint16_t AOA_MARGIN = 301;
    constexpr uint16_t CURRENT_AOA = 302;
    constexpr uint16_t STALL_AOA = 303;
    constexpr uint16_t STICK_SHAKER_ACTIVE = 304;
    constexpr uint16_t STICK_SHAKER_INTENSITY = 305;
    constexpr uint16_t STICK_PUSHER_ACTIVE = 306;
    constexpr uint16_t STICK_PUSHER_FORCE = 307;
    constexpr uint16_t PREDICTED_STALL = 308;
    constexpr uint16_t TIME_TO_STALL = 309;
    constexpr uint16_t PREDICTION_CONFIDENCE = 310;
    constexpr uint16_t AOA_RATE = 311;
    constexpr uint16_t PITCH_RATE = 312;
    constexpr uint16_t AIRSPEED = 313;
    constexpr uint16_t STALL_SPEED = 314;
    constexpr uint16_t SPEED_MARGIN = 315;
    constexpr uint16_t FLAP_POSITION = 316;
    constexpr uint16_t LANDING_GEAR_DOWN = 317;
    constexpr uint16_t ICE_CONTAMINATION = 318;
    constexpr uint16_t AUTOPILOT_OVERRIDE_ACTIVE = 319;
    constexpr uint16_t SPS_OVERRIDE_AUTHORITY = 320;
    constexpr uint16_t AOA_SENSOR_VOTING_VALID = 321;
    constexpr uint16_t AOA_SENSOR_COUNT = 322;
    constexpr uint16_t AOA_SENSOR_DISAGREEMENT = 323;
    constexpr uint16_t NUISANCE_PREVENTION_ACTIVE = 324;
    constexpr uint16_t PROTECTION_PRIORITY = 325;
    constexpr uint16_t WARNING_DURATION = 326;
    constexpr uint16_t PUSHER_ACTIVATION_LATENCY = 327;
    constexpr uint16_t AOA_REDUCTION_RATE = 328;
    constexpr uint16_t RESPONSE_TIME_MS = 329;
    constexpr uint16_t CERTIFICATION_COMPLIANT = 330;
    constexpr uint16_t STICK_PUSHER_FORCE_NEWTONS = 331;
}

/**
 * @brief SPS FDR event types
 */
enum class SPSFDREventType {
    STATE_TRANSITION,
    STICK_SHAKER_ACTIVATION,
    STICK_SHAKER_DEACTIVATION,
    STICK_PUSHER_ACTIVATION,
    STICK_PUSHER_DEACTIVATION,
    STALL_DETECTED,
    STALL_RECOVERY,
    AUTOPILOT_OVERRIDE_START,
    AUTOPILOT_OVERRIDE_END,
    AUTOPILOT_DISCONNECT_REQUEST,
    SENSOR_FAULT_DETECTED,
    SENSOR_DEGRADED_MODE,
    NUISANCE_ACTIVATION_PREVENTED,
    WARNING_MARGIN_VIOLATION,
    TIMING_REQUIREMENT_VIOLATION,
    CERTIFICATION_EVENT,
    PILOT_OVERRIDE,
    CONFIGURATION_CHANGE
};

/**
 * @brief SPS FDR recording configuration
 */
struct SPSFDRConfig {
    bool enabled = true;
    FDRRecordingRate state_recording_rate = FDRRecordingRate::RATE_16HZ;
    FDRRecordingRate aoa_recording_rate = FDRRecordingRate::RATE_64HZ;
    FDRRecordingRate actuator_recording_rate = FDRRecordingRate::RATE_16HZ;
    FDRRecordingRate certification_recording_rate = FDRRecordingRate::RATE_4HZ;
    bool record_certification_data = true;
    bool record_sensor_voting_details = true;
    bool record_timing_metrics = true;
    double max_stick_pusher_force_newtons = 1.0; // Physical scale used for the force telemetry parameter.
    std::chrono::microseconds max_recording_latency{5000};
    bool background_recording = false;
};

/**
 * @brief SPS FDR telemetry snapshot
 *
 * Contains all SPS parameters for a single FDR recording cycle.
 */
struct SPSTelemetrySnapshot {
    TimePoint timestamp{};

    StallProtectionState state{};
    double aoa_margin_deg = std::numeric_limits<double>::quiet_NaN();
    double current_aoa_deg = std::numeric_limits<double>::quiet_NaN();
    double stall_aoa_deg = std::numeric_limits<double>::quiet_NaN();
    double aoa_rate_deg_per_sec = std::numeric_limits<double>::quiet_NaN();
    double pitch_rate_deg_per_sec = std::numeric_limits<double>::quiet_NaN();

    bool stick_shaker_active = false;
    double stick_shaker_intensity = 0.0;
    bool stick_pusher_active = false;
    double stick_pusher_force = 0.0;
    double stick_pusher_force_newtons = 0.0;

    bool predicted_stall = false;
    double time_to_stall_sec = std::numeric_limits<double>::quiet_NaN();
    double prediction_confidence = std::numeric_limits<double>::quiet_NaN();

    double airspeed_kts = std::numeric_limits<double>::quiet_NaN();
    double stall_speed_kts = std::numeric_limits<double>::quiet_NaN();
    double speed_margin_kts = std::numeric_limits<double>::quiet_NaN();

    double flap_position_deg = std::numeric_limits<double>::quiet_NaN();
    bool landing_gear_down = false;
    double ice_contamination_factor = std::numeric_limits<double>::quiet_NaN();

    bool autopilot_override_active = false;
    SPSOverrideAuthority override_authority{};

    bool aoa_voting_valid = false;
    int valid_aoa_sensor_count = 0;
    double aoa_sensor_disagreement_deg = std::numeric_limits<double>::quiet_NaN();
    bool degraded_sensor_mode = false;

    bool nuisance_prevention_active = false;
    ProtectionPriority protection_priority{};

    double warning_duration_sec = std::numeric_limits<double>::quiet_NaN();
    double pusher_activation_latency_ms = std::numeric_limits<double>::quiet_NaN();
    double aoa_reduction_rate_deg_per_sec = std::numeric_limits<double>::quiet_NaN();
    double response_time_ms = std::numeric_limits<double>::quiet_NaN();
    bool certification_compliant = false;
};

/**
 * @brief SPS FDR integration metrics
 */
struct SPSFDRMetrics {
    uint64_t snapshots_recorded = 0;
    uint64_t events_recorded = 0;
    uint64_t state_transitions_logged = 0;
    uint64_t stick_shaker_activations = 0;
    uint64_t stick_pusher_activations = 0;
    uint64_t certification_events = 0;
    uint64_t recording_errors = 0;
    double average_recording_latency_us = 0.0;
    double max_recording_latency_us = 0.0;
    bool timing_compliant = true;
    bool fdr_interface_healthy = true;
};

/**
 * @brief Flight Data Recorder integration for Stall Protection System
 *
 * Provides direct telemetry recording from SPS to the aircraft FDR,
 * enabling post flight analysis, certification compliance, and
 * incident investigation for stall protection events.
 *
 * @requirement [DR-SP-03] Log all stall warning and stick pusher activations
 *              with timestamps and aircraft state
 * @requirement [SR-SP-01] DAL A stall protection logic
 * @requirement [VR-SP-01] Flight test recording for stall condition verification
 *
 * DAL: A (catastrophic failure condition)
 */
class SPSFlightDataRecorderIntegration {
public:
    SPSFlightDataRecorderIntegration();
    ~SPSFlightDataRecorderIntegration();

    /**
     * @brief Initialize FDR integration
     * @param fdr_interface Pointer to FDR interface (uses singleton if null)
     * @param config Configuration parameters
     * @return Status code indicating success or failure
     */
    StatusCode initialize(FlightDataRecorderInterface* fdr_interface = nullptr,
                         const SPSFDRConfig& config = SPSFDRConfig());

    /**
     * @brief Shutdown FDR integration
     * @return Status code indicating success or failure
     */
    StatusCode shutdown();

    /**
     * @brief Register SPS parameters with FDR
     * @return Status code indicating success or failure
     */
    StatusCode registerSPSParameters();

    /**
     * @brief Record current SPS telemetry snapshot
     * @param sps Pointer to stall protection system
     * @param state Current aircraft state
     * @return Status code indicating success or failure
     */
    StatusCode recordTelemetry(const StallProtectionSystem* sps, const AircraftState& state);
    StatusCode recordTelemetry(const SPSTelemetrySnapshot& snapshot, const AircraftState& state);
    StatusCode submitTelemetry(const SPSTelemetrySnapshot& snapshot, const AircraftState& state);

    /**
     * @brief Record SPS event to FDR
     * @param event_type Type of event
     * @param description Event description
     * @param metadata Additional event metadata
     * @return Status code indicating success or failure
     */
    StatusCode recordEvent(SPSFDREventType event_type,
                          const std::string& description,
                          const std::map<std::string, std::string>& metadata = {});

    /**
     * @brief Record state transition event
     * @param previous_state Previous SPS state
     * @param new_state New SPS state
     * @param aoa_margin AoA margin at transition
     * @return Status code indicating success or failure
     */
    StatusCode recordStateTransition(StallProtectionState previous_state,
                                     StallProtectionState new_state,
                                     double aoa_margin,
                                     const AircraftState* state = nullptr);

    /**
     * @brief Record stick shaker activation
     * @param intensity Shaker intensity (0.0 to 1.0)
     * @param aoa_margin AoA margin at activation
     * @param airspeed Airspeed at activation
     * @return Status code indicating success or failure
     */
    StatusCode recordStickShakerActivation(double intensity,
                                           double aoa_margin,
                                           double airspeed,
                                           const AircraftState* state = nullptr);

    /**
     * @brief Record stick pusher activation
     * @param force Pusher force (0.0 to 1.0)
     * @param aoa_margin AoA margin at activation
     * @param response_time_ms Response time in milliseconds
     * @return Status code indicating success or failure
     */
    StatusCode recordStickPusherActivation(double force,
                                           double aoa_margin,
                                           double response_time_ms,
                                           const AircraftState* state = nullptr);

    /**
     * @brief Record certification test data
     * @param test_id Test identifier
     * @param test_phase Test phase (ground, flight, HIL)
     * @param test_passed Whether test passed
     * @param results Test results map
     * @return Status code indicating success or failure
     */
    StatusCode recordCertificationTestData(const std::string& test_id,
                                           const std::string& test_phase,
                                           bool test_passed,
                                           const std::map<std::string, double>& results);

    /**
     * @brief Record timing compliance data
     * @param requirement_id Requirement being validated
     * @param measured_time_ms Measured time in milliseconds
     * @param required_time_ms Required time limit in milliseconds
     * @param compliant Whether requirement was met
     * @return Status code indicating success or failure
     */
    StatusCode recordTimingCompliance(const std::string& requirement_id,
                                      double measured_time_ms,
                                      double required_time_ms,
                                      bool compliant);

    /**
     * @brief Record sensor voting data
     * @param voting_result AoA sensor voting result
     * @return Status code indicating success or failure
     */
    StatusCode recordSensorVotingData(const AoASensorVotingResult& voting_result);

    /**
     * @brief Check if FDR integration is enabled and healthy
     * @return true if operational
     */
    bool isOperational() const;

    /**
     * @brief Get FDR integration metrics
     * @return Current metrics
     */
    SPSFDRMetrics getMetrics() const;

    /**
     * @brief Generate DO-178C compliance report for FDR data
     * @param filepath Path to save report
     * @return Status code indicating success or failure
     */
    StatusCode generateComplianceReport(const std::string& filepath) const;

    /**
     * @brief Get last recorded telemetry snapshot
     * @return Last telemetry snapshot
     */
    SPSTelemetrySnapshot getLastSnapshot() const;

    /**
     * @brief Force transmission of current FDR frame
     * @return Status code indicating success or failure
     */
    StatusCode flushToFDR();

    /**
     * @brief Enable or disable FDR recording
     * @param enabled true to enable, false to disable
     */
    void setEnabled(bool enabled);

    /**
     * @brief Check if FDR recording is enabled
     * @return true if enabled
     */
    bool isEnabled() const;

private:
    /**
     * @brief Build telemetry snapshot from SPS state
     */
    SPSTelemetrySnapshot buildSnapshot(const StallProtectionSystem* sps,
                                       const AircraftState& state) const;

    /**
     * @brief Record snapshot parameters to FDR
     */
    StatusCode recordSnapshotParameters(const SPSTelemetrySnapshot& snapshot);

    /**
     * @brief Get event severity for event type
     */
    uint8_t getEventSeverity(SPSFDREventType event_type) const;

    /**
     * @brief Get event type string
     */
    std::string getEventTypeString(SPSFDREventType event_type) const;

    /**
     * @brief Get state string
     */
    std::string getStateString(StallProtectionState state) const;

    /**
     * @brief Update metrics after recording
     */
    void updateMetrics(const std::chrono::steady_clock::time_point& start_time,
                      bool success);

    /**
     * @brief Register individual parameter
     */
    StatusCode registerParameter(uint16_t id, const std::string& name,
                                const std::string& units,
                                FDRParameterType type,
                                FDRRecordingRate rate,
                                float min_val, float max_val,
                                float resolution, uint8_t bits,
                                bool is_signed,
                                const std::string& requirement_id,
                                bool safety_critical);

    FlightDataRecorderInterface* fdr_interface_;
    bool owns_fdr_interface_;
    SPSFDRConfig config_;

    mutable std::mutex mutex_;
    std::mutex telemetry_mutex_;
    std::atomic<bool> initialized_{false};
    std::atomic<bool> enabled_{true};

    struct PendingTelemetry {
        SPSTelemetrySnapshot snapshot;
        AircraftState state;
        TimePoint submitted;
    };
    static constexpr size_t queue_capacity = 64;
    std::unique_ptr<PendingTelemetry[]> pending_;
    std::mutex lifecycle_mutex_;
    std::mutex queue_mutex_;
    std::condition_variable queue_changed_;
    std::thread writer_;
    uint64_t submitted_ = 0;
    uint64_t completed_ = 0;
    bool closing_ = false;
    bool accepting_ = false;
    std::atomic<bool> background_recording_{false};
    std::atomic<uint64_t> dropped_{0};
    std::atomic<StatusCode> writer_status_{StatusCode::OK};
    void writePendingTelemetry();
    StatusCode writeTelemetry(const SPSTelemetrySnapshot& snapshot,
                              const AircraftState& state, TimePoint submitted);

    SPSTelemetrySnapshot last_snapshot_;
    SPSFDRMetrics metrics_;

    StallProtectionState last_recorded_state_;
    bool shaker_activation_logged_ = false;
    bool pusher_activation_logged_ = false;
    TimePoint last_recording_time_;

    std::vector<FDRParameter> registered_parameters_;
};

/**
 * @brief Factory function to create SPS FDR integration
 * @return Unique pointer to integration instance
 */
std::unique_ptr<SPSFlightDataRecorderIntegration> createSPSFlightDataRecorderIntegration();

} // namespace ap

#endif // SPS_FLIGHT_DATA_RECORDER_INTEGRATION_H
