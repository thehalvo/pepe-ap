#ifndef FCC_FMS_NAVIGATION_INTERFACE_H
#define FCC_FMS_NAVIGATION_INTERFACE_H

#include "ap_types.h"
#include "fms_interface.h"
#include "arinc_429_interface.h"
#include <array>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <vector>

namespace ap {

/**
 * @brief FCC-FMS Navigation Data validity status
 *
 * Represents the validity state of navigation data received from FMS.
 */
enum class FCCFMSDataStatus : uint8_t {
    VALID,              // All FMS navigation data valid and current
    PARTIAL,            // Some data valid, operating in degraded mode
    STALE,              // Data valid but exceeds maximum age
    INVALID,            // Data failed validation checks
    NO_DATA,            // No FMS data received
    INITIALIZING        // FMS interface initializing
};

/**
 * @brief Navigation waypoint data received from FMS
 *
 * Simplified waypoint structure for FCC use containing essential
 * navigation parameters needed for control law guidance.
 */
struct FCCNavigationWaypoint {
    std::string identifier;                 // Waypoint identifier (5 chars max)
    double latitude_deg = 0.0;              // Latitude in degrees (WGS-84)
    double longitude_deg = 0.0;             // Longitude in degrees (WGS-84)
    Feet target_altitude = 0.0;             // Target altitude at waypoint
    Knots target_speed = 0.0;               // Target speed at waypoint
    Degrees course_to_waypoint = 0.0;       // Magnetic course to waypoint
    double distance_nm = 0.0;               // Distance to waypoint (NM)
    bool altitude_constraint = false;       // True if altitude is mandatory
    bool speed_constraint = false;          // True if speed is mandatory
    bool is_active = false;                 // True if this is active waypoint
    std::chrono::steady_clock::time_point timestamp; // When data was received
};

/**
 * @brief FMS lateral guidance data for FCC control laws
 */
struct FCCLateralGuidance {
    Degrees desired_track = 0.0;            // Desired ground track (magnetic)
    Degrees target_heading = 0.0;           // Target magnetic heading
    double cross_track_error_nm = 0.0;      // Cross-track error (+ = right of course)
    double track_angle_error_deg = 0.0;     // Track angle error
    double roll_steering_command_deg = 0.0; // FMS roll steering command
    Degrees waypoint_bearing = 0.0;         // Bearing to active waypoint
    double waypoint_distance_nm = 0.0;      // Distance to active waypoint
    bool guidance_valid = false;            // True if guidance is valid
    bool capture_mode = false;              // True if in capture mode
    std::chrono::steady_clock::time_point timestamp;
};

/**
 * @brief FMS vertical guidance data for FCC control laws
 */
struct FCCVerticalGuidance {
    Feet target_altitude = 0.0;             // Target altitude
    double target_vertical_speed_fpm = 0.0; // Target vertical speed
    double vertical_deviation_ft = 0.0;     // Deviation from vertical path
    double flight_path_angle_deg = 0.0;     // Commanded flight path angle
    double pitch_steering_command_deg = 0.0;// FMS pitch steering command
    bool top_of_descent_reached = false;    // Past T/D point
    double distance_to_tod_nm = 0.0;        // Distance to top of descent
    bool guidance_valid = false;            // True if guidance is valid
    bool vnav_path_mode = false;            // True if in path mode
    bool vnav_altitude_mode = false;        // True if in altitude mode
    std::chrono::steady_clock::time_point timestamp;
};

struct FCCFMSGuidanceSnapshot {
    std::optional<FCCLateralGuidance> lateral;
    std::optional<FCCVerticalGuidance> vertical;
};

/**
 * @brief Flight plan summary data from FMS
 */
struct FCCFlightPlanData {
    std::string flight_plan_id;             // Flight plan identifier
    std::string departure_airport;          // Departure airport ICAO
    std::string arrival_airport;            // Arrival airport ICAO
    uint32_t total_waypoints = 0;           // Total waypoints in plan
    uint32_t active_waypoint_index = 0;     // Current active waypoint index
    double total_distance_nm = 0.0;         // Total remaining distance
    double remaining_distance_nm = 0.0;     // Distance to destination
    std::chrono::milliseconds estimated_time_remaining; // ETE to destination
    bool plan_active = false;               // True if flight plan is active
    bool plan_valid = false;                // True if plan passes validation
    std::chrono::steady_clock::time_point timestamp;
};

/**
 * @brief FMS data reception statistics for certification evidence
 */
struct FCCFMSReceptionStats {
    uint64_t total_messages_received = 0;   // Total FMS messages received
    uint64_t valid_messages = 0;            // Messages passing validation
    uint64_t invalid_messages = 0;          // Messages failing validation
    uint64_t stale_messages = 0;            // Messages exceeding age limit
    uint64_t sequence_errors = 0;           // Out-of-sequence messages
    double average_latency_ms = 0.0;        // Average message latency
    double max_latency_ms = 0.0;            // Maximum observed latency
    double min_update_rate_hz = 0.0;        // Minimum update rate observed
    std::chrono::steady_clock::time_point last_valid_reception;
    std::chrono::steady_clock::time_point stats_reset_time;
};

/**
 * @brief FCC FMS Navigation Interface
 *
 * Provides direct interface between the Flight Control Computer and
 * Flight Management System for receiving flight plan and navigation data
 * per requirement IR-FCC-06: "The system shall interface with the Flight
 * Management System (FMS) to receive flight plan and navigation data."
 *
 * This interface operates independently from the AFD-FMS integration,
 * allowing the FCC to receive raw navigation data directly for:
 * - Cross-checking AFD guidance commands
 * - Direct LNAV/VNAV guidance when FCC has authority
 * - Navigation data logging for certification evidence
 * - Redundant navigation path for fault tolerance
 *
 * DO-178C DAL B Compliance Features:
 * - Input validation for all navigation data
 * - Data freshness monitoring with configurable timeout
 * - Error detection and handling
 * - Comprehensive logging for certification evidence
 * - Thread-safe operations with mutex protection
 *
 * Interface Methods:
 * - ARINC 429 data bus for real-time navigation data
 * - Direct memory interface for flight plan data
 * - Health monitoring and status reporting
 *
 * DAL: B (hazardous failure condition) - FMS navigation errors affect flight path
 */
class FCCFMSNavigationInterface {
public:
    static constexpr size_t MAX_EXTERNAL_WORD_BATCH = 64;
    /**
     * @brief Configuration for FMS interface
     */
    struct Config {
        std::chrono::milliseconds max_data_age;
        std::chrono::milliseconds guidance_update_timeout;
        std::chrono::milliseconds max_plan_transfer_duration;
        double max_cross_track_error_nm;
        double max_vertical_deviation_ft;
        bool enable_arinc429_interface;
        bool external_guidance_required;
        bool enable_process_word_transport;
        bool enable_validation;
        bool enable_logging;
        uint32_t max_waypoints_cached;

        Config()
            : max_data_age(100)
            , guidance_update_timeout(100)
            , max_plan_transfer_duration(10000)
            , max_cross_track_error_nm(2.0)
            , max_vertical_deviation_ft(500.0)
            , enable_arinc429_interface(true)
            , external_guidance_required(false)
            , enable_process_word_transport(false)
            , enable_validation(true)
            , enable_logging(true)
            , max_waypoints_cached(20) {}
    };

    /**
     * @brief Default constructor
     */
    FCCFMSNavigationInterface();

    /**
     * @brief Constructor
     * @param config Interface configuration
     */
    explicit FCCFMSNavigationInterface(const Config& config);

    /**
     * @brief Destructor
     */
    ~FCCFMSNavigationInterface();

    /**
     * @brief Initialize the FMS navigation interface
     * @return Status code indicating success or failure
     */
    StatusCode initialize();

    /**
     * @brief Shutdown the FMS navigation interface
     * @return Status code indicating success or failure
     */
    StatusCode shutdown();

    /**
     * @brief Check if interface is initialized and operational
     * @return True if interface is ready for use
     */
    bool isOperational() const;

    /**
     * @brief Connect to FMS via ARINC 429 interface
     * @param arinc429_interface ARINC 429 interface for FMS communication
     * @return Status code indicating success or failure
     */
    StatusCode connectARINC429(std::shared_ptr<avionics::ARINC429Interface> arinc429_interface);

    /**
     * @brief Connect to FMS interface directly
     * @param fms_interface FMS interface instance
     * @return Status code indicating success or failure
     */
    StatusCode connectFMSInterface(std::shared_ptr<FMSInterface> fms_interface);

    // Accept a bounded ordered batch from a trusted process transport. The
    // words retain their ARINC timestamps and use the same queue and decoder
    // as the physical bus path.
    StatusCode receiveExternalARINC429Words(
        const std::vector<avionics::ARINC429Word>& words,
        bool stream_gap_before = false);

    void notifyExternalReceptionGap();

    /**
     * @brief Process incoming FMS navigation data
     *
     * Called by the FCC control loop to process any pending FMS data.
     * Updates internal guidance and flight plan caches.
     *
     * @param current_state Current aircraft state for validation
     * @return Status code indicating success or failure
     */
    StatusCode processNavigationData(
        const AircraftState& current_state,
        TimePoint deadline = TimePoint::max());

    // Read both axes at the same instant and on the same side of a route commit.
    FCCFMSGuidanceSnapshot getGuidanceSnapshot() const;
    bool tryGetGuidanceSnapshot(FCCFMSGuidanceSnapshot& snapshot) const;
    std::optional<ApproachGuidanceSample> tryGetApproachGuidance(
        TimePoint deadline) const;
    bool isApproachGuidanceCurrent(
        const FMSPlanVersion& version,
        TimePoint sampled_at,
        TimePoint deadline) const;

    /**
     * @brief Get current lateral guidance from FMS
     * @return Lateral guidance data, or empty optional if invalid
     */
    std::optional<FCCLateralGuidance> getLateralGuidance() const;

    /**
     * @brief Get current vertical guidance from FMS
     * @return Vertical guidance data, or empty optional if invalid
     */
    std::optional<FCCVerticalGuidance> getVerticalGuidance() const;

    /**
     * @brief Get current flight plan summary
     * @return Flight plan data, or empty optional if no plan active
     */
    std::optional<FCCFlightPlanData> getFlightPlanData() const;

    /**
     * @brief Get active waypoint navigation data
     * @return Active waypoint data, or empty optional if none active
     */
    std::optional<FCCNavigationWaypoint> getActiveWaypoint() const;

    /**
     * @brief Get next waypoint in flight plan
     * @return Next waypoint data, or empty optional if none
     */
    std::optional<FCCNavigationWaypoint> getNextWaypoint() const;

    /**
     * @brief Get cached waypoints (current and upcoming)
     * @return Vector of cached waypoints
     */
    std::vector<FCCNavigationWaypoint> getCachedWaypoints() const;

    /**
     * @brief Get current FMS data status
     * @return Current status of FMS data
     */
    FCCFMSDataStatus getDataStatus() const;

    /**
     * @brief Check if lateral guidance is valid and current
     * @return True if lateral guidance can be used
     */
    bool isLateralGuidanceValid() const;

    /**
     * @brief Check if vertical guidance is valid and current
     * @return True if vertical guidance can be used
     */
    bool isVerticalGuidanceValid() const;

    /**
     * @brief Check if flight plan data is valid
     * @return True if flight plan data can be used
     */
    bool isFlightPlanValid() const;

    bool isExternalGuidanceRequired() const noexcept;

    bool hasFreshExternalGuidance() const;

    /**
     * @brief Get reception statistics for certification
     * @return Reception statistics
     */
    FCCFMSReceptionStats getReceptionStats() const;

    /**
     * @brief Reset reception statistics
     */
    void resetReceptionStats();

    /**
     * @brief Register callback for FMS data updates
     * @param callback Function to call when new FMS data arrives
     */
    void registerDataUpdateCallback(std::function<void(FCCFMSDataStatus)> callback);

    /**
     * @brief Register callback for navigation alerts
     * @param callback Function to call when navigation alert occurs
     */
    void registerAlertCallback(std::function<void(const std::string&)> callback);

    /**
     * @brief Get timing metrics for certification evidence
     * @return Map of timing metric names to values
     */
    std::map<std::string, double> getTimingMetrics() const;

    /**
     * @brief Generate certification compliance report
     * @param filename Output filename for report
     * @return True if report generated successfully
     */
    bool generateComplianceReport(const std::string& filename) const;

    /**
     * @brief Validate FMS guidance against flight envelope
     * @param lateral_guidance Lateral guidance to validate
     * @param vertical_guidance Vertical guidance to validate
     * @param current_state Current aircraft state
     * @return Status code indicating validation result
     */
    StatusCode validateGuidance(
        const FCCLateralGuidance& lateral_guidance,
        const FCCVerticalGuidance& vertical_guidance,
        const AircraftState& current_state) const;

    /**
     * @brief Get cross-track error for monitoring
     * @return Cross-track error in nautical miles
     */
    double getCrossTrackError() const;

    /**
     * @brief Get vertical deviation for monitoring
     * @return Vertical deviation in feet
     */
    double getVerticalDeviation() const;

    /**
     * @brief Check if waypoint sequencing is imminent
     * @param distance_threshold_nm Distance threshold for alert
     * @return True if approaching active waypoint
     */
    bool isWaypointSequencingImminent(double distance_threshold_nm = 2.0) const;

private:
    /**
     * @brief Register ARINC 429 label handlers for FMS data
     * @return Status code indicating success or failure
     */
    StatusCode registerARINC429Handlers();
    void unregisterARINC429Handlers();
    StatusCode startExternalReceiver();

    StatusCode enqueueExternalWords(
        const avionics::ARINC429Word* words, size_t count, bool stream_gap_before);

    void receiveExternalWords();

    void processExternalPlanWord(const avionics::ARINC429Word& word);

    void handleExternalGuidanceWord(const avionics::ARINC429Word& word);

    void commitExternalGuidance(
        const std::vector<avionics::ARINC429Word>& words);

    /**
     * @brief Handle received ARINC 429 word for desired track
     * @param word Received ARINC 429 word
     */
    void handleDesiredTrack(const avionics::ARINC429Word& word);

    /**
     * @brief Handle received ARINC 429 word for cross-track deviation
     * @param word Received ARINC 429 word
     */
    void handleCrossTrackDeviation(const avionics::ARINC429Word& word);

    /**
     * @brief Handle received ARINC 429 word for track angle error
     * @param word Received ARINC 429 word
     */
    void handleTrackAngleError(const avionics::ARINC429Word& word);

    /**
     * @brief Handle received ARINC 429 word for along-track distance
     * @param word Received ARINC 429 word
     */
    void handleAlongTrackDistance(const avionics::ARINC429Word& word);

    /**
     * @brief Handle received ARINC 429 word for waypoint bearing
     * @param word Received ARINC 429 word
     */
    void handleWaypointBearing(const avionics::ARINC429Word& word);

    /**
     * @brief Handle received ARINC 429 word for waypoint distance
     * @param word Received ARINC 429 word
     */
    void handleWaypointDistance(const avionics::ARINC429Word& word);

    /**
     * @brief Handle received ARINC 429 word for selected altitude
     * @param word Received ARINC 429 word
     */
    void handleSelectedAltitude(const avionics::ARINC429Word& word);

    /**
     * @brief Handle received ARINC 429 word for selected heading
     * @param word Received ARINC 429 word
     */
    void handleSelectedHeading(const avionics::ARINC429Word& word);

    void updateLateralGuidanceUnlocked(const LateralGuidanceCommand& lateral);
    void updateVerticalGuidanceUnlocked(const AircraftState& state,
                                        const VerticalGuidanceCommand& vertical);
    void updateFlightPlanCacheUnlocked(const FlightPlan& plan);

    /**
     * @brief Validate received navigation data
     * @param lateral Lateral guidance to validate
     * @param vertical Vertical guidance to validate
     * @return True if data passes validation
     */
    bool validateNavigationData(
        const FCCLateralGuidance& lateral,
        const FCCVerticalGuidance& vertical) const;

    /**
     * @brief Check data freshness against configured timeout
     * @param timestamp Timestamp to check
     * @return True if data is fresh (within timeout)
     */
    bool isDataFresh(
        const std::chrono::steady_clock::time_point& timestamp,
        std::chrono::steady_clock::time_point now = std::chrono::steady_clock::now()) const;

    /**
     * @brief Update data status based on current state
     */
    void updateDataStatusUnlocked();

    /**
     * @brief Log operation for certification evidence
     * @param operation Operation description
     * @param result Operation result
     * @param details Additional details
     */
    void logOperation(
        const std::string& operation,
        StatusCode result,
        const std::string& details = "") const;

    /**
     * @brief Update reception statistics
     * @param valid True if message was valid
     * @param latency_ms Message latency in milliseconds
     */
    void updateReceptionStats(bool valid, double latency_ms, TimePoint deadline = TimePoint::max());

    // Configuration
    Config config_;

    // Interface state
    std::atomic<bool> initialized_{false};
    std::atomic<bool> operational_{false};
    std::atomic<FCCFMSDataStatus> data_status_{FCCFMSDataStatus::NO_DATA};

    // Connected interfaces
    std::shared_ptr<avionics::ARINC429Interface> arinc429_interface_;
    std::shared_ptr<FMSInterface> fms_interface_;

    // Plans and guidance share one queue so a revision always precedes its guidance.
    static constexpr size_t EXTERNAL_WORD_QUEUE_CAPACITY = 4096;
    std::array<avionics::ARINC429Word,
               EXTERNAL_WORD_QUEUE_CAPACITY> external_word_queue_{};
    size_t external_queue_head_{0};
    size_t external_queue_tail_{0};
    size_t external_queue_size_{0};
    bool external_queue_overflow_{false};
    std::mutex external_queue_mutex_;
    std::condition_variable external_queue_cv_;
    std::thread external_receiver_;
    std::atomic<bool> external_receiver_stopping_{false};
    std::vector<avionics::ARINC429Word> external_plan_assembly_;
    std::chrono::steady_clock::time_point external_plan_deadline_{};
    uint16_t last_external_plan_revision_{0};
    std::atomic<bool> external_plan_fault_{false};

    mutable std::mutex external_guidance_mutex_;
    std::vector<avionics::ARINC429Word> external_guidance_assembly_;
    uint16_t last_external_guidance_sequence_{0};
    uint16_t last_external_guidance_revision_{0};
    std::chrono::steady_clock::time_point last_external_guidance_reception_{};
    std::atomic<bool> external_guidance_seen_{false};
    std::atomic<bool> external_guidance_fault_{false};

    // Cached navigation data
    FCCLateralGuidance lateral_guidance_;
    FCCVerticalGuidance vertical_guidance_;
    FCCFlightPlanData flight_plan_data_;
    std::vector<FCCNavigationWaypoint> waypoint_cache_;
    FlightPlan plan_snapshot_;

    // Reception statistics
    FCCFMSReceptionStats reception_stats_;

    // Timing metrics for certification
    mutable std::map<std::string, double> timing_metrics_;

    // Callbacks
    std::function<void(FCCFMSDataStatus)> data_update_callback_;
    std::function<void(const std::string&)> alert_callback_;

    // Thread safety
    mutable std::mutex navigation_processing_mutex_;
    mutable std::mutex data_mutex_;
    mutable std::mutex stats_mutex_;
    mutable std::mutex callback_mutex_;

    // Certification logging
    mutable std::vector<std::string> operation_log_;
    static constexpr size_t MAX_LOG_ENTRIES = 10000;
};

/**
 * @brief Validation constants for FMS navigation data
 */
namespace FCCFMSValidation {
    // Data age limits
    static constexpr std::chrono::milliseconds MAX_GUIDANCE_AGE{500};
    static constexpr std::chrono::milliseconds MAX_WAYPOINT_AGE{1000};
    static constexpr std::chrono::milliseconds MAX_FLIGHT_PLAN_AGE{5000};

    // Navigation limits
    static constexpr double MAX_CROSS_TRACK_ERROR_NM = 5.0;        // Alert threshold
    static constexpr double CRITICAL_CROSS_TRACK_ERROR_NM = 0.3;   // RNP containment
    static constexpr double MAX_VERTICAL_DEVIATION_FT = 500.0;     // Alert threshold
    static constexpr double CRITICAL_VERTICAL_DEVIATION_FT = 100.0;// Path deviation

    // Rate limits
    static constexpr double MIN_UPDATE_RATE_HZ = 10.0;  // Minimum acceptable rate
    static constexpr double NOMINAL_UPDATE_RATE_HZ = 20.0; // Expected rate

    // Heading/track limits
    static constexpr double MAX_HEADING_RATE_DEG_SEC = 3.0; // Max heading rate
    static constexpr double MAX_TRACK_ERROR_DEG = 45.0;     // Max track angle error

    // Altitude limits
    static constexpr double MAX_VERTICAL_SPEED_FPM = FMSValidationCriteria::MAX_VERTICAL_SPEED_FPM;
    static constexpr double MAX_FLIGHT_PATH_ANGLE_DEG = FMSValidationCriteria::MAX_FLIGHT_PATH_ANGLE_DEG;
}

} // namespace ap

#endif // FCC_FMS_NAVIGATION_INTERFACE_H
