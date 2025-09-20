#ifndef FMS_WAYPOINT_SEQUENCING_H
#define FMS_WAYPOINT_SEQUENCING_H

#include "ap_types.h"
#include "fms_interface.h"
#include <memory>
#include <mutex>
#include <thread>
#include <atomic>
#include <vector>
#include <map>
#include <chrono>

namespace ap {

// Forward declarations
class AutopilotFlightDirector;
class TimingRequirementsVerification;

/**
 * @brief Waypoint sequencing state machine states
 */
enum class SequenceState : uint8_t {
    TRACKING_TO_WAYPOINT = 0,   // Normal tracking to waypoint
    TURN_ANTICIPATION = 1,      // In turn anticipation phase
    CAPTURING_WAYPOINT = 2,     // Within capture radius
    OVERFLY_WAYPOINT = 3        // Overflying waypoint (if required)
};

/**
 * @brief Waypoint sequence reason codes
 */
enum class SequenceReason : uint8_t {
    NONE = 0,                   // No sequencing
    CAPTURE_RADIUS = 1,         // Within capture radius
    ABEAM_WAYPOINT = 2,        // Abeam waypoint position
    TURN_ANTICIPATION = 3,      // Turn anticipation triggered
    OVERFLY_COMPLETE = 4,       // Overfly waypoint completed
    MANUAL_SEQUENCE = 5         // Manual sequence command
};

/**
 * @brief Parameters calculated for waypoint sequencing decisions
 */
struct SequencingParameters {
    double distance_to_waypoint = 0.0;         // Distance to active waypoint (nm)
    double bearing_to_waypoint = 0.0;          // Bearing to active waypoint (degrees)
    double cross_track_distance = 0.0;         // Cross-track distance (nm)
    double along_track_distance = 0.0;         // Along-track distance (nm)
    double ground_speed = 0.0;                 // Current ground speed (knots)
    double current_track = 0.0;                // Current ground track (degrees)
    double track_angle_error = 0.0;            // Track angle error (degrees)
    double time_to_waypoint = 0.0;             // Time to waypoint (seconds)
    double turn_anticipation_distance = 0.0;   // Turn anticipation distance (nm)
    bool is_abeam_waypoint = false;            // True if abeam waypoint
};

/**
 * @brief Waypoint sequence event record for history tracking
 */
struct WaypointSequenceEvent {
    std::chrono::steady_clock::time_point timestamp;
    std::string waypoint_id;                  // Waypoint identifier
    SequenceReason sequence_reason;            // Reason for sequencing
    Position aircraft_position;                // Aircraft position at sequence
    double ground_speed = 0.0;                 // Ground speed at sequence
    double capture_distance = 0.0;             // Distance when sequenced
    bool sequence_successful = false;          // Sequence success flag
    std::string error_message;                 // Error message if failed
};

/**
 * @brief FMS Waypoint Sequencing Manager
 *
 * Implements complete waypoint sequencing logic for FMS navigation including:
 * - Turn anticipation calculation
 * - Dynamic capture radius based on speed
 * - Abeam waypoint detection
 * - Overfly waypoint handling
 * - Manual sequence capability
 * - Performance monitoring and metrics
 *
 * DO-178C DAL B Compliance:
 * - Deterministic sequencing algorithms
 * - Comprehensive sequence history logging
 * - Real-time timing verification
 * - Thread-safe operation
 *
 * Requirements addressed:
 * - 2.1: FMS waypoint navigation support
 * - 2.2: Mode transition timing < 1 second
 * - 3.2: Sensor data processing at 40 Hz minimum
 * - 6.0: Certification evidence generation
 */
class FMSWaypointSequencing {
public:
    /**
     * @brief Constructor
     * @param fms_interface Shared pointer to FMS interface
     * @param timing_verifier Shared pointer to timing verification system
     */
    FMSWaypointSequencing(std::shared_ptr<FMSInterface> fms_interface,
                         std::shared_ptr<TimingRequirementsVerification> timing_verifier);

    /**
     * @brief Destructor
     */
    ~FMSWaypointSequencing();

    /**
     * @brief Initialize waypoint sequencing system
     * @return StatusCode indicating success or failure
     */
    StatusCode initialize();

    /**
     * @brief Start waypoint sequencing processing
     * @return StatusCode indicating success or failure
     */
    StatusCode start();

    /**
     * @brief Stop waypoint sequencing processing
     * @return StatusCode indicating success or failure
     */
    StatusCode stop();

    /**
     * @brief Process waypoint sequencing logic
     * @param aircraft_state Current aircraft state
     * @param autopilot Reference to autopilot flight director
     * @return StatusCode indicating processing result
     */
    StatusCode processWaypointSequencing(const AircraftState& aircraft_state,
                                       AutopilotFlightDirector& autopilot);

    /**
     * @brief Calculate sequencing parameters for current situation
     * @param aircraft_state Current aircraft state
     * @param flight_plan Active flight plan
     * @param active_waypoint Current active waypoint
     * @param params Output sequencing parameters
     * @return StatusCode indicating calculation result
     */
    StatusCode calculateSequencingParameters(const AircraftState& aircraft_state,
                                           const FlightPlan& flight_plan,
                                           const Waypoint& active_waypoint,
                                           SequencingParameters& params);

    /**
     * @brief Evaluate waypoint sequencing criteria
     * @param aircraft_state Current aircraft state
     * @param params Calculated sequencing parameters
     * @param should_sequence Output flag indicating if sequencing required
     * @param reason Output reason for sequencing
     * @return StatusCode indicating evaluation result
     */
    StatusCode evaluateSequencingCriteria(const AircraftState& aircraft_state,
                                        const SequencingParameters& params,
                                        bool& should_sequence,
                                        SequenceReason& reason);

    /**
     * @brief Execute waypoint sequence
     * @param aircraft_state Current aircraft state
     * @param flight_plan Active flight plan
     * @param reason Reason for sequencing
     * @param autopilot Reference to autopilot flight director
     * @return StatusCode indicating sequence result
     */
    StatusCode executeWaypointSequence(const AircraftState& aircraft_state,
                                     const FlightPlan& flight_plan,
                                     SequenceReason reason,
                                     AutopilotFlightDirector& autopilot);

    /**
     * @brief Manually sequence to next waypoint
     * @return StatusCode indicating command result
     */
    StatusCode manualWaypointSequence();

    /**
     * @brief Enable or disable automatic sequencing
     * @param enabled True to enable auto-sequencing
     * @return StatusCode indicating configuration result
     */
    StatusCode setAutoSequencing(bool enabled);

    /**
     * @brief Check if auto-sequencing is enabled
     * @return True if auto-sequencing is enabled
     */
    bool isAutoSequencingEnabled() const;

    /**
     * @brief Get current sequence state
     * @return Current sequence state
     */
    SequenceState getCurrentSequenceState() const;

    /**
     * @brief Get waypoint sequence history
     * @return Vector of sequence events
     */
    std::vector<WaypointSequenceEvent> getSequenceHistory() const;

    /**
     * @brief Get performance metrics
     * @return Map of performance metric names to values
     */
    std::map<std::string, double> getPerformanceMetrics() const;

protected:
    /**
     * @brief Calculate turn anticipation distance
     * @param aircraft_state Current aircraft state
     * @param flight_plan Active flight plan
     * @param active_waypoint Current active waypoint
     * @return Turn anticipation distance in nautical miles
     */
    double calculateTurnAnticipationDistance(const AircraftState& aircraft_state,
                                           const FlightPlan& flight_plan,
                                           const Waypoint& active_waypoint);

    /**
     * @brief Calculate dynamic capture radius based on conditions
     * @param aircraft_state Current aircraft state
     * @return Capture radius in nautical miles
     */
    double calculateDynamicCaptureRadius(const AircraftState& aircraft_state);

    /**
     * @brief Check if aircraft is abeam the waypoint
     * @param aircraft_pos Current aircraft position
     * @param waypoint_pos Waypoint position
     * @param current_track Current ground track
     * @return True if abeam waypoint
     */
    bool isAbeamWaypoint(const Position& aircraft_pos,
                        const Position& waypoint_pos,
                        double current_track);

    /**
     * @brief Update sequence state machine
     * @param params Current sequencing parameters
     * @param sequenced True if waypoint was just sequenced
     */
    void updateSequenceState(const SequencingParameters& params, bool sequenced);

    /**
     * @brief Update performance metrics
     * @param params Sequencing parameters at sequence time
     */
    void updatePerformanceMetrics(const SequencingParameters& params);

    /**
     * @brief Compute great circle distance between two positions
     * @param pos1 First position
     * @param pos2 Second position
     * @return Distance in nautical miles
     */
    double computeGreatCircleDistance(const Position& pos1, const Position& pos2) const;

    /**
     * @brief Compute bearing from one position to another
     * @param from_pos Starting position
     * @param to_pos Target position
     * @return Bearing in degrees (0-360)
     */
    double computeBearing(const Position& from_pos, const Position& to_pos) const;

    /**
     * @brief Compute cross-track distance from aircraft to leg
     * @param aircraft_pos Current aircraft position
     * @param leg_start Start of flight plan leg
     * @param leg_end End of flight plan leg
     * @return Cross-track distance in nautical miles (positive = right)
     */
    double computeCrossTrackDistance(const Position& aircraft_pos,
                                   const Position& leg_start,
                                   const Position& leg_end) const;

    /**
     * @brief Compute along-track distance on current leg
     * @param aircraft_pos Current aircraft position
     * @param leg_start Start of flight plan leg
     * @param leg_end End of flight plan leg
     * @return Along-track distance in nautical miles
     */
    double computeAlongTrackDistance(const Position& aircraft_pos,
                                   const Position& leg_start,
                                   const Position& leg_end) const;

private:
    /**
     * @brief Background processing thread function
     */
    void sequencingThreadFunction();

    /**
     * @brief Log certification event
     * @param event_type Type of event
     * @param details Event details
     */
    void logCertificationEvent(const std::string& event_type,
                              const std::string& details);

    /**
     * @brief Convert sequence reason to string
     * @param reason Sequence reason
     * @return String representation
     */
    std::string sequenceReasonToString(SequenceReason reason) const;

    // System components
    std::shared_ptr<FMSInterface> fms_interface_;
    std::shared_ptr<TimingRequirementsVerification> timing_verifier_;

    // Thread management
    std::thread sequence_thread_;
    std::atomic<bool> sequencing_active_;

    // Configuration
    std::atomic<bool> auto_sequence_enabled_;
    std::atomic<bool> manual_sequence_pending_;

    // State tracking
    SequenceState current_sequence_state_;
    std::chrono::steady_clock::time_point last_sequence_time_;

    // Performance metrics
    std::atomic<uint32_t> waypoint_sequence_count_;
    std::atomic<uint32_t> missed_sequence_count_;
    std::map<std::string, double> performance_metrics_;

    // Sequence history
    std::vector<WaypointSequenceEvent> sequence_history_;

    // Thread safety
    mutable std::mutex mutex_;
    mutable std::mutex state_mutex_;
    mutable std::mutex metrics_mutex_;
};

} // namespace ap

#endif // FMS_WAYPOINT_SEQUENCING_H