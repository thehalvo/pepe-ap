#ifndef FMS_INTERFACE_H
#define FMS_INTERFACE_H

#include "ap_types.h"
#include "aircraft_configuration.h"
#include <atomic>
#include <chrono>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <vector>
#include <cstdint>
#include <functional>
#include <optional>

namespace ap {

/**
 * @brief FMS navigation mode types for lateral and vertical guidance
 */
enum class FMSNavigationMode : uint8_t {
    LNAV = 0,           // Lateral Navigation - follows flight plan laterally
    VNAV = 1,           // Vertical Navigation - follows flight plan vertically
    LNAV_VNAV = 2,      // Combined lateral and vertical navigation
    APPROACH_LNAV = 3,  // Approach mode with lateral navigation
    APPROACH_VNAV = 4,  // Approach mode with vertical navigation
    NONE = 5            // No FMS navigation active
};

/**
 * @brief Waypoint types according to ARINC-424 navigation database standard
 */
enum class WaypointType : uint8_t {
    AIRPORT = 0,        // Airport waypoint
    RUNWAY = 1,         // Runway waypoint
    VOR = 2,            // VOR navigation aid
    NDB = 3,            // NDB navigation aid
    GPS = 4,            // GPS waypoint
    INTERSECTION = 5,   // Named intersection
    USER_DEFINED = 6,   // Pilot-defined waypoint
    MISSED_APPROACH = 7, // Missed approach waypoint
    HOLDING = 8         // Holding pattern waypoint
};

/**
 * @brief Flight plan leg types per ARINC-424
 */
enum class LegType : uint8_t {
    TRACK_TO_FIX = 0,          // TF - Track to Fix
    DIRECT_TO_FIX = 1,         // DF - Direct to Fix
    COURSE_TO_FIX = 2,         // CF - Course to Fix
    INITIAL_FIX = 3,           // IF - Initial Fix
    ARC_TO_FIX = 4,            // AF - Arc to Fix
    RADIUS_TO_FIX = 5,         // RF - Radius to Fix
    HOLD_TO_ALTITUDE = 6,      // HA - Hold to Altitude
    HOLD_TO_MANUAL = 7,        // HM - Hold to Manual termination
    COURSE_TO_ALTITUDE = 8,    // CA - Course to Altitude
    COURSE_TO_DME = 9,         // CD - Course to DME distance
    VECTORS_TO_FINAL = 10      // VM - Vectors to Final approach
};

/**
 * @brief Geographic position with high precision for navigation
 */
struct Position {
    double latitude_degrees = 0.0;     // Latitude in decimal degrees (WGS-84)
    double longitude_degrees = 0.0;    // Longitude in decimal degrees (WGS-84)
    Feet altitude_msl = 0.0;           // Altitude above mean sea level in feet
    bool position_valid = false;       // True if position data is valid

    Position() = default;
    Position(double lat, double lon, Feet alt = 0.0)
        : latitude_degrees(lat), longitude_degrees(lon), altitude_msl(alt), position_valid(true) {}
    Position(double lat, double lon, Feet alt, bool valid)
        : latitude_degrees(lat), longitude_degrees(lon), altitude_msl(alt), position_valid(valid) {}
};

/**
 * @brief Navigation waypoint with all required flight plan data
 */
struct Waypoint {
    std::string identifier;            // Waypoint identifier (up to 5 characters per ARINC-424)
    Position position;                 // Geographic position
    WaypointType type;                // Type of waypoint
    LegType leg_type;                 // How to navigate to this waypoint
    Knots target_speed = 0.0;         // Target speed at waypoint (0 = no restriction)
    Feet target_altitude = 0.0;       // Target altitude at waypoint (0 = no restriction)
    Degrees course_to_waypoint = 0.0; // Magnetic course to reach waypoint
    double distance_nm = 0.0;          // Distance to waypoint in nautical miles
    std::chrono::steady_clock::time_point eta; // Estimated time of arrival
    bool altitude_constraint = false;  // True if altitude is a hard constraint
    bool speed_constraint = false;     // True if speed is a hard constraint
    std::string procedure_name;        // Associated procedure name (SID, STAR, approach)
};

/**
 * @brief Complete flight plan with route information
 */
struct FlightPlan {
    std::string flight_plan_id;       // Unique flight plan identifier
    std::vector<Waypoint> waypoints;  // Ordered list of waypoints
    uint32_t active_waypoint_index = 0; // Index of currently active waypoint
    std::string departure_airport;    // ICAO code of departure airport
    std::string arrival_airport;      // ICAO code of arrival airport
    std::string alternate_airport;    // ICAO code of alternate airport
    std::chrono::steady_clock::time_point creation_time; // When flight plan was created
    std::chrono::steady_clock::time_point modification_time; // Last modification time
    bool is_active = false;           // True if this flight plan is active
    bool is_valid = false;            // True if flight plan passes validation
    std::string validation_errors;    // Validation error messages if invalid
    double total_distance_nm = 0.0;   // Total flight plan distance in nautical miles
    std::chrono::milliseconds total_flight_time; // Estimated total flight time
};

enum class FMSGuidanceAxis { LATERAL, VERTICAL };

struct FMSPlanVersion {
    uint16_t revision = 0;
    uint32_t active_waypoint_index = 0;
    // A local reload or guidance withdrawal can reuse the same bus identifiers.
    uint64_t generation = 0;

    bool operator==(const FMSPlanVersion& other) const noexcept {
        return generation == other.generation && revision == other.revision &&
               active_waypoint_index == other.active_waypoint_index;
    }

    bool operator!=(const FMSPlanVersion& other) const noexcept {
        return !(*this == other);
    }
};

struct ApproachGuidanceSample {
    FMSPlanVersion plan_version{};
    TimePoint timestamp{};
    double cross_track_error_nm{};
    double track_angle_error_deg{};
    double vertical_deviation_ft{};
    double flight_path_angle_deg{};
    bool capture_mode{};
    bool vnav_path_mode{};
    bool vnav_altitude_mode{};
    double target_heading_deg{};
    double desired_track_deg{};
    double roll_steering_command_deg{};
    double target_altitude_ft{};
    double target_vertical_speed_fpm{};
    double pitch_steering_command_deg{};
};

/**
 * @brief FMS lateral guidance command for autopilot
 */
struct LateralGuidanceCommand {
    Degrees target_heading = 0.0;     // Target magnetic heading
    Degrees target_track = 0.0;       // Target ground track
    double cross_track_error_nm = 0.0; // Cross-track error in nautical miles
    double track_angle_error_deg = 0.0; // Track angle error in degrees
    bool guidance_valid = false;       // True if guidance is valid
    bool capture_mode = false;
    FMSNavigationMode active_mode;     // Currently active navigation mode
    std::string active_waypoint_id;    // ID of waypoint being navigated to
    double distance_to_waypoint_nm = 0.0; // Distance to active waypoint
    double waypoint_bearing_deg = 0.0;
    double roll_steering_command_deg = 0.0;
    bool external_source = false;
    std::chrono::steady_clock::time_point timestamp{};
    std::optional<FMSPlanVersion> plan_version;
};

/**
 * @brief FMS vertical guidance command for autopilot
 */
struct VerticalGuidanceCommand {
    Feet target_altitude = 0.0;       // Target altitude
    double target_vertical_speed = 0.0; // Target vertical speed (ft/min)
    double altitude_error_ft = 0.0;    // Altitude error from flight plan
    double vertical_deviation_ft = 0.0; // Vertical deviation from planned path
    bool guidance_valid = false;       // True if guidance is valid
    FMSNavigationMode active_mode;     // Currently active vertical navigation mode
    bool top_of_descent_reached = false; // True if at or past top of descent
    double distance_to_tod_nm = 0.0;   // Distance to top of descent
    double flight_path_angle_deg = 0.0;
    double pitch_steering_command_deg = 0.0;
    bool vnav_path_mode = false;
    bool vnav_altitude_mode = false;
    bool external_source = false;
    std::chrono::steady_clock::time_point timestamp{};
    std::optional<FMSPlanVersion> plan_version;
};

/**
 * @brief FMS performance data for flight planning optimization
 */
struct PerformanceData {
    Knots cruise_speed = 0.0;          // Planned cruise speed
    Feet cruise_altitude = 0.0;        // Planned cruise altitude
    double fuel_flow_gph = 0.0;        // Current fuel flow (gallons per hour)
    double remaining_fuel_lbs = 0.0;   // Remaining fuel in pounds
    double cost_index = 0.0;           // Cost index for speed/fuel optimization
    std::chrono::milliseconds time_to_destination; // Estimated time to destination
    double distance_to_destination_nm = 0.0; // Distance to destination
};

/**
 * @brief FMS system status and health monitoring
 */
struct FMSStatus {
    bool system_operational = false;   // True if FMS is operational
    bool navigation_database_valid = false; // True if nav database is current
    bool flight_plan_active = false;   // True if flight plan is loaded and active
    bool gps_primary = false;          // True if GPS is primary navigation source
    bool position_valid = false;       // True if current position is valid
    uint32_t database_cycle = 0;       // Navigation database cycle number
    std::chrono::steady_clock::time_point database_expiry; // Database expiration date
    std::vector<std::string> active_alerts; // Active FMS alerts and messages
    double horizontal_accuracy_nm = 0.0; // Horizontal position accuracy
    double vertical_accuracy_ft = 0.0; // Vertical position accuracy
};

/**
 * @brief FMS data validation requirements per DO-178C
 */
struct FMSValidationCriteria {
    static constexpr double MAX_VERTICAL_SPEED_FPM = 6000.0;
    static constexpr double MAX_FLIGHT_PATH_ANGLE_DEG = 6.0;
    static constexpr double MAX_TRACKING_ANGLE_ERROR_DEG = 5.0; // Larger errors require an intercept
    static constexpr double MAX_CROSS_TRACK_ERROR_NM = 0.3;     // Maximum allowable cross-track error
    static constexpr double MAX_ALTITUDE_DEVIATION_FT = 100.0;   // Maximum altitude deviation
    static constexpr double MAX_SPEED_DEVIATION_KNOTS = 10.0;    // Maximum speed deviation
    static constexpr double MIN_WAYPOINT_DISTANCE_NM = 0.05;     // Minimum distance between waypoints
    static constexpr uint32_t MAX_WAYPOINTS_PER_PLAN = 99;       // Maximum waypoints per flight plan
    static constexpr auto MAX_GUIDANCE_AGE = std::chrono::milliseconds(500); // Maximum age of guidance data
    static constexpr auto MAX_POSITION_AGE = std::chrono::milliseconds(1000); // Maximum age of position data
};

/**
 * @brief FMS Interface for Flight Management System integration with Autopilot Flight Director
 * 
 * Provides comprehensive flight management capabilities including:
 * - Flight plan management and validation
 * - Lateral and vertical navigation guidance
 * - Performance optimization and monitoring
 * - Navigation database management
 * - Integration with autopilot modes (LNAV/VNAV)
 * 
 * DO-178C DAL B Compliance Features:
 * - Input validation for all flight plan data
 * - Real-time guidance computation with timing constraints
 * - Comprehensive error detection and reporting
 * - Data integrity validation for navigation database
 * - Thread-safe operations with mutex protection
 * - Comprehensive logging for certification evidence
 * 
 * Safety Features:
 * - Flight plan validation against aircraft performance limits
 * - Cross-track and altitude deviation monitoring
 * - Navigation database currency validation
 * - Graceful degradation when navigation sources fail
 * - Integration with Flight Envelope Protection
 * 
 * DAL: B (hazardous failure condition) - FMS failures can lead to navigation errors
 */
class FMSInterface {
public:
    /**
     * @brief Constructor
     * @param config Aircraft configuration for performance calculations
     */
    explicit FMSInterface(const AircraftConfiguration& config);
    
    virtual ~FMSInterface();
    
    /**
     * @brief Initialize the FMS interface
     * @return Status code indicating success or failure
     */
    virtual StatusCode initialize();
    
    /**
     * @brief Load and validate a flight plan
     * @param flight_plan Flight plan to load
     * @return Status code indicating success or failure
     */
    virtual StatusCode loadFlightPlan(const FlightPlan& flight_plan);

    virtual StatusCode loadExternalFlightPlan(
        const FlightPlan& flight_plan,
        uint16_t revision);

    virtual StatusCode configureExternalNavigationGuidance(
        bool enabled,
        std::chrono::milliseconds maximum_age = std::chrono::milliseconds(100));

    virtual StatusCode publishExternalNavigationGuidance(
        const LateralGuidanceCommand& lateral,
        const VerticalGuidanceCommand& vertical,
        uint16_t plan_revision,
        uint8_t active_waypoint_index,
        std::chrono::steady_clock::time_point received_at);

    virtual StatusCode invalidateExternalNavigationGuidance();

    bool isExternalNavigationGuidanceEnabled() const;
    
    /**
     * @brief Get the currently active flight plan
     * @return Current flight plan (empty if none active)
     */
    virtual FlightPlan getActiveFlightPlan() const;

    // Publish both axes and the corresponding plan from a single FMS revision.
    virtual StatusCode sampleNavigation(const AircraftState& state, TimePoint deadline,
                                        LateralGuidanceCommand& lateral,
                                        VerticalGuidanceCommand& vertical, FlightPlan& plan);

    virtual std::optional<FMSPlanVersion> getActivePlanVersion() const;

    virtual std::optional<ApproachGuidanceSample> getApproachGuidance(
        bool& external_guidance_enabled) const;

    std::optional<ApproachGuidanceSample> tryGetApproachGuidance(
        TimePoint deadline) const;

    bool isApproachGuidanceCurrent(
        const FMSPlanVersion& version,
        TimePoint sampled_at,
        TimePoint deadline) const;

    virtual bool hasRequiredExternalGuidance(bool lateral, bool vertical) const;

    virtual bool isGuidanceCurrent(
        const FMSPlanVersion& version,
        FMSGuidanceAxis axis,
        TimePoint sampled_at) const;
    
    /**
     * @brief Update current aircraft position for navigation calculations
     * @param current_position Current aircraft position
     * @return Status code indicating success or failure
     */
    virtual StatusCode updateCurrentPosition(const Position& current_position);
    
    /**
     * @brief Compute lateral guidance for LNAV mode
     * @param current_state Current aircraft state
     * @return Lateral guidance command for autopilot
     */
    virtual LateralGuidanceCommand computeLateralGuidance(const AircraftState& current_state);
    
    /**
     * @brief Compute vertical guidance for VNAV mode
     * @param current_state Current aircraft state
     * @return Vertical guidance command for autopilot
     */
    virtual VerticalGuidanceCommand computeVerticalGuidance(const AircraftState& current_state);
    
    /**
     * @brief Activate FMS navigation mode
     * @param mode Navigation mode to activate (LNAV, VNAV, or both)
     * @return Status code indicating success or failure
     */
    virtual StatusCode activateNavigationMode(FMSNavigationMode mode);
    
    /**
     * @brief Deactivate FMS navigation mode
     * @param mode Navigation mode to deactivate
     * @return Status code indicating success or failure
     */
    virtual StatusCode deactivateNavigationMode(FMSNavigationMode mode);
    
    /**
     * @brief Check if specific navigation mode is active
     * @param mode Navigation mode to check
     * @return True if mode is active, false otherwise
     */
    virtual bool isNavigationModeActive(FMSNavigationMode mode) const;
    
    /**
     * @brief Get current active waypoint information
     * @return Active waypoint, or empty waypoint if none active
     */
    virtual Waypoint getActiveWaypoint() const;
    
    /**
     * @brief Proceed to next waypoint in flight plan
     * @return Status code indicating success or failure
     */
    virtual StatusCode proceedToNextWaypoint();
    
    /**
     * @brief Insert new waypoint into active flight plan
     * @param waypoint Waypoint to insert
     * @param insert_index Index where to insert waypoint
     * @return Status code indicating success or failure
     */
    virtual StatusCode insertWaypoint(const Waypoint& waypoint, uint32_t insert_index);
    
    /**
     * @brief Delete waypoint from active flight plan
     * @param waypoint_index Index of waypoint to delete
     * @return Status code indicating success or failure
     */
    virtual StatusCode deleteWaypoint(uint32_t waypoint_index);
    
    /**
     * @brief Validate flight plan against aircraft performance and regulatory constraints
     * @param flight_plan Flight plan to validate
     * @return Status code indicating validation result
     */
    virtual StatusCode validateFlightPlan(const FlightPlan& flight_plan);
    
    /**
     * @brief Get current FMS system status
     * @return Current FMS status and health information
     */
    virtual FMSStatus getFMSStatus() const;
    
    /**
     * @brief Get current performance data and estimates
     * @return Performance data including fuel, time, and distance information
     */
    virtual PerformanceData getPerformanceData() const;
    
    /**
     * @brief Update navigation database
     * @param database_path Path to new navigation database
     * @param cycle_number Database cycle number
     * @return Status code indicating success or failure
     */
    virtual StatusCode updateNavigationDatabase(const std::string& database_path, uint32_t cycle_number);
    
    /**
     * @brief Validate navigation database currency and integrity
     * @return Status code indicating validation result
     */
    virtual StatusCode validateNavigationDatabase();
    
    /**
     * @brief Process FMS updates and guidance computations
     * @param current_state Current aircraft state
     * @return Status code indicating success or failure
     */
    virtual StatusCode processUpdates(const AircraftState& current_state);
    
    /**
     * @brief Get timing performance metrics for certification
     * @return Map of timing metrics for validation
     */
    virtual std::map<std::string, double> getTimingMetrics() const;
    
    /**
     * @brief Generate certification evidence for FMS operations
     * @return Map of certification evidence and compliance data
     */
    virtual std::map<std::string, std::string> generateCertificationEvidence() const;
    
    /**
     * @brief Handle emergency navigation mode (direct-to-nearest)
     * @param emergency_airport Target emergency airport ICAO code
     * @return Status code indicating success or failure
     */
    virtual StatusCode activateEmergencyNavigation(const std::string& emergency_airport);
    
    /**
     * @brief Calculate direct-to navigation to specified waypoint
     * @param target_waypoint Target waypoint for direct navigation
     * @return Status code indicating success or failure
     */
    virtual StatusCode activateDirectToNavigation(const Waypoint& target_waypoint);
    
    /**
     * @brief Get cross-track error for current navigation
     * @return Cross-track error in nautical miles (positive = right of course)
     */
    virtual double getCrossTrackError() const;
    
    /**
     * @brief Get along-track distance to active waypoint
     * @return Along-track distance in nautical miles
     */
    virtual double getAlongTrackDistance() const;
    
    /**
     * @brief Check if flight plan modification is allowed in current phase
     * @param current_phase Current flight phase
     * @return True if modification is allowed, false otherwise
     */
    virtual bool isFlightPlanModificationAllowed(FlightPhase current_phase) const;

private:
    /**
     * @brief Validate individual waypoint data
     * @param waypoint Waypoint to validate
     * @return Status code indicating validation result
     */
    StatusCode validateWaypoint(const Waypoint& waypoint);
    
    /**
     * @brief Compute great circle distance between two positions
     * @param pos1 First position
     * @param pos2 Second position
     * @return Distance in nautical miles
     */
    double computeDistance(const Position& pos1, const Position& pos2) const;
    
    /**
     * @brief Compute magnetic bearing from one position to another
     * @param from_pos Starting position
     * @param to_pos Target position
     * @return Magnetic bearing in degrees
     */
    double computeBearing(const Position& from_pos, const Position& to_pos) const;
    
    /**
     * @brief Compute cross-track error from aircraft position to flight plan leg
     * @param aircraft_pos Current aircraft position
     * @param leg_start Start position of flight plan leg
     * @param leg_end End position of flight plan leg
     * @return Cross-track error in nautical miles
     */
    double computeCrossTrackError(const Position& aircraft_pos, 
                                 const Position& leg_start, 
                                 const Position& leg_end) const;
    
    /**
     * @brief Update waypoint estimates (ETA, distance, etc.)
     * @param current_state Current aircraft state
     */
    void updateWaypointEstimates(const AircraftState& current_state);
    
    /**
     * @brief Check if waypoint sequence is reached
     * @param current_pos Current aircraft position
     * @return True if should sequence to next waypoint
     */
    bool checkWaypointSequencing(const Position& current_pos);
    
    /**
     * @brief Initialize navigation database validation
     */
    void initializeNavigationDatabase();

    StatusCode loadFlightPlanUnlocked(
        const FlightPlan& flight_plan,
        uint16_t external_revision);

    bool externalGuidanceCurrentUnlocked(
        FMSGuidanceAxis axis, TimePoint sampled_at, TimePoint now) const;

    std::optional<ApproachGuidanceSample> approachGuidanceUnlocked(
        TimePoint now) const;

    bool hasActivePlanUnlocked() const {
        return system_status_.flight_plan_active && active_flight_plan_.is_active &&
               active_flight_plan_.is_valid &&
               active_flight_plan_.active_waypoint_index < active_flight_plan_.waypoints.size();
    }

    FMSPlanVersion activePlanVersionUnlocked() const {
        return {active_external_plan_revision_, active_flight_plan_.active_waypoint_index,
                guidance_generation_};
    }

    bool routeControlledExternallyUnlocked() const {
        return external_navigation_guidance_enabled_ && active_plan_is_external_;
    }
    
    /**
     * @brief Validate flight plan waypoint sequence
     * @param waypoints Vector of waypoints to validate
     * @return Status code indicating validation result
     */
    StatusCode validateWaypointSequence(const std::vector<Waypoint>& waypoints);
    
    /**
     * @brief Compute optimal vertical profile for flight plan
     * @param flight_plan Flight plan to compute profile for
     */
    void computeVerticalProfile(FlightPlan& flight_plan);

    StatusCode processUpdatesUnlocked(const AircraftState& state);
    LateralGuidanceCommand computeLateralGuidanceUnlocked(const AircraftState& state);
    VerticalGuidanceCommand computeVerticalGuidanceUnlocked(const AircraftState& state);
    StatusCode updateCurrentPositionUnlocked(const Position& current_position);
    StatusCode proceedToNextWaypointUnlocked();
    
    /**
     * @brief Handle navigation source failure
     * @param failed_source Name of failed navigation source
     */
    void handleNavigationSourceFailure(const std::string& failed_source);
    
    /**
     * @brief Log FMS operation for certification audit trail
     * @param operation Operation description
     * @param result Operation result
     * @param additional_data Additional data for audit
     */
    void logFMSOperation(const std::string& operation, 
                        StatusCode result, 
                        const std::string& additional_data = "");

    // Current state
    FlightPlan active_flight_plan_;
    Position current_position_;
    FMSNavigationMode active_nav_mode_;
    
    // Guidance computation results
    LateralGuidanceCommand current_lateral_guidance_;
    VerticalGuidanceCommand current_vertical_guidance_;
    
    // System status
    FMSStatus system_status_;
    PerformanceData performance_data_;
    
    // Navigation database
    std::string nav_database_path_;
    uint32_t nav_database_cycle_;
    std::chrono::steady_clock::time_point nav_database_expiry_;
    
    // Timing and performance metrics
    mutable std::map<std::string, double> timing_metrics_;
    std::vector<std::string> certification_log_;
    
    // Aircraft configuration
    AircraftConfiguration aircraft_config_;
    
    // Thread safety
    mutable std::mutex mutex_;
    
    // Validation state
    std::chrono::steady_clock::time_point last_position_update_;
    std::chrono::steady_clock::time_point last_guidance_computation_;
    
    // Emergency navigation state
    bool emergency_navigation_active_;
    std::string emergency_target_;
    
    // Performance optimization
    double cost_index_;
    bool performance_optimization_enabled_;

    bool external_navigation_guidance_enabled_{false};
    std::chrono::milliseconds external_navigation_guidance_max_age_{100};
    bool external_lateral_guidance_received_{false};
    bool external_vertical_guidance_received_{false};
    bool active_plan_is_external_{false};
    uint64_t guidance_generation_{0};
    uint16_t active_external_plan_revision_{0};
    uint16_t external_guidance_plan_revision_{0};
    uint8_t external_guidance_waypoint_index_{0};
    LateralGuidanceCommand external_lateral_guidance_;
    VerticalGuidanceCommand external_vertical_guidance_;
    std::chrono::steady_clock::time_point external_guidance_received_at_{};
};

/**
 * @brief FMS Integration Manager for coordinating FMS with Autopilot Flight Director
 * 
 * Manages the integration between FMS navigation guidance and autopilot modes.
 * Handles mode transitions, guidance validation, and error recovery.
 * 
 * DAL: B (hazardous failure condition)
 */
class FMSIntegrationManager {
public:
    /**
     * @brief Constructor
     * @param fms_interface FMS interface instance
     */
    explicit FMSIntegrationManager(std::shared_ptr<FMSInterface> fms_interface);
    
    ~FMSIntegrationManager() = default;
    
    /**
     * @brief Initialize integration manager
     * @return Status code indicating success or failure
     */
    StatusCode initialize();
    
    /**
     * @brief Process FMS integration with autopilot flight director
     * @param current_state Current aircraft state
     * @param active_ap_mode Current autopilot mode
     * @return Status code indicating success or failure
     */
    StatusCode processIntegration(const AircraftState& current_state, AutopilotMode active_ap_mode);
    
    /**
     * @brief Get FMS-derived autopilot target values
     * @param mode Autopilot mode to get targets for
     * @return Target value for specified mode (0.0 if not applicable)
     */
    double getFMSTarget(AutopilotMode mode) const;
    
    /**
     * @brief Check if FMS guidance is available for specified autopilot mode
     * @param mode Autopilot mode to check
     * @return True if FMS can provide guidance for this mode
     */
    bool isFMSGuidanceAvailable(AutopilotMode mode) const;
    
    /**
     * @brief Validate FMS guidance against flight envelope constraints
     * @param lateral_guidance Lateral guidance to validate
     * @param vertical_guidance Vertical guidance to validate
     * @param current_state Current aircraft state
     * @return Status code indicating validation result
     */
    StatusCode validateFMSGuidance(const LateralGuidanceCommand& lateral_guidance,
                                  const VerticalGuidanceCommand& vertical_guidance,
                                  const AircraftState& current_state);

private:
    std::shared_ptr<FMSInterface> fms_interface_;
    mutable std::mutex mutex_;
};

} // namespace ap

#endif // FMS_INTERFACE_H
