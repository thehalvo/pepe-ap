#ifndef VNAV_PATH_FOLLOWING_H
#define VNAV_PATH_FOLLOWING_H

#include "ap_types.h"
#include "aircraft_configuration.h"
#include "fms_interface.h"
#include <atomic>
#include <chrono>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <vector>
#include <optional>

namespace ap {

/**
 * @brief VNAV path computation mode
 */
enum class VNAVPathMode : uint8_t {
    IDLE = 0,                    // No active path computation
    CLIMB = 1,                   // Climb path computation
    CRUISE = 2,                  // Cruise level computation
    DESCENT_PLANNING = 3,        // Descent path planning
    DESCENT_EXECUTION = 4,       // Active descent path following
    APPROACH = 5,                // Approach path computation
    EMERGENCY_DESCENT = 6        // Emergency descent path
};

/**
 * @brief Vertical path segment types
 */
enum class VerticalPathSegmentType : uint8_t {
    LEVEL_FLIGHT = 0,           // Level flight segment
    CONSTANT_CLIMB = 1,         // Constant rate climb
    CONSTANT_DESCENT = 2,       // Constant rate descent
    ACCELERATING_CLIMB = 3,     // Climb with acceleration
    DECELERATING_DESCENT = 4,   // Descent with deceleration
    PATH_CAPTURE = 5,           // Path capture segment
    ALTITUDE_CONSTRAINT = 6     // Altitude constraint segment
};

/**
 * @brief VNAV altitude constraint types per ARINC 424
 */
enum class AltitudeConstraintType : uint8_t {
    AT_ALTITUDE = 0,            // Cross at exact altitude
    AT_OR_ABOVE = 1,           // Cross at or above altitude
    AT_OR_BELOW = 2,           // Cross at or below altitude
    BETWEEN = 3,               // Cross between two altitudes
    NONE = 4                   // No altitude constraint
};

/**
 * @brief VNAV speed constraint types
 */
enum class SpeedConstraintType : uint8_t {
    AT_SPEED = 0,              // Cross at exact speed
    AT_OR_ABOVE = 1,          // Cross at or above speed
    AT_OR_BELOW = 2,          // Cross at or below speed
    BETWEEN = 3,              // Cross between two speeds
    NONE = 4                  // No speed constraint
};

/**
 * @brief Vertical path constraint at waypoint
 */
struct VerticalPathConstraint {
    std::string waypoint_id;                // Waypoint identifier
    AltitudeConstraintType altitude_type;   // Type of altitude constraint
    Feet target_altitude = 0.0;             // Target altitude
    Feet min_altitude = 0.0;                // Minimum altitude (for BETWEEN type)
    Feet max_altitude = 0.0;                // Maximum altitude (for BETWEEN type)
    SpeedConstraintType speed_type;         // Type of speed constraint
    Knots target_speed = 0.0;               // Target speed
    Knots min_speed = 0.0;                  // Minimum speed (for BETWEEN type)
    Knots max_speed = 0.0;                  // Maximum speed (for BETWEEN type)
    double distance_nm = 0.0;                // Distance along path to constraint
    bool is_mandatory = false;               // True if constraint is mandatory
};

/**
 * @brief Vertical path segment definition
 */
struct VerticalPathSegment {
    VerticalPathSegmentType type;           // Segment type
    double start_distance_nm = 0.0;         // Start distance along path
    double end_distance_nm = 0.0;           // End distance along path
    Feet start_altitude = 0.0;              // Start altitude
    Feet end_altitude = 0.0;                // End altitude
    double vertical_speed_fpm = 0.0;        // Target vertical speed
    double flight_path_angle_deg = 0.0;     // Flight path angle
    Knots target_speed = 0.0;               // Target speed for segment
    std::string associated_waypoint;        // Associated waypoint ID
    bool speed_managed = false;             // True if speed is managed by FMS
};

/**
 * @brief Complete vertical navigation path
 */
struct VerticalNavigationPath {
    std::vector<VerticalPathSegment> segments;     // Path segments
    std::vector<VerticalPathConstraint> constraints; // Path constraints
    double total_path_distance_nm = 0.0;            // Total path distance
    std::chrono::steady_clock::time_point computed_time; // When path was computed
    bool is_valid = false;                          // Path validity flag
    std::string validation_errors;                  // Validation error messages
};

/**
 * @brief VNAV performance computation result
 */
struct VNAVPerformanceData {
    Feet top_of_descent_altitude = 0.0;    // Computed TOD altitude
    double distance_to_tod_nm = 0.0;       // Distance to top of descent
    double time_to_tod_sec = 0.0;          // Time to top of descent
    Feet required_altitude_now = 0.0;      // Required altitude at current position
    double vertical_deviation_ft = 0.0;     // Current vertical deviation
    double required_vs_now_fpm = 0.0;      // Required VS to regain path
    bool path_achievable = true;           // Can path be achieved from current state
    std::string limiting_factor;           // What limits performance
};

/**
 * @brief VNAV energy state for path management
 */
struct VNAVEnergyState {
    double total_energy = 0.0;             // Total energy (kinetic + potential)
    double kinetic_energy = 0.0;           // Kinetic energy component
    double potential_energy = 0.0;         // Potential energy component
    double energy_error = 0.0;             // Energy error from target
    double energy_rate = 0.0;              // Energy rate of change
    bool energy_excessive = false;         // Too much energy for path
    bool energy_insufficient = false;      // Not enough energy for path
};

/**
 * @brief VNAV Path Following System
 * 
 * Implements complete vertical navigation path computation and following
 * functionality per DO-178C DAL B requirements. Provides:
 * 
 * - Vertical flight path computation based on performance and constraints
 * - Real-time path deviation monitoring and correction
 * - Top of descent calculation and alerting
 * - Altitude and speed constraint management
 * - Energy management for optimal path following
 * - Integration with FMS for waypoint constraints
 * - Compliance with flight envelope protection
 * 
 * Performance Requirements:
 * - Path computation within 200ms
 * - Vertical deviation accuracy ±50ft
 * - TOD calculation accuracy within 2nm
 * - Constraint satisfaction rate >99%
 * 
 * Safety Features:
 * - Continuous path validation
 * - Envelope protection integration
 * - Energy state monitoring
 * - Automatic path recalculation on deviations
 * 
 * DAL: B (hazardous failure condition)
 */
class VNAVPathFollowing {
public:
    /**
     * @brief Constructor
     * @param config Aircraft configuration for performance calculations
     */
    explicit VNAVPathFollowing(const AircraftConfiguration& config);
    
    ~VNAVPathFollowing();
    
    /**
     * @brief Initialize VNAV path following system
     * @return Status code
     */
    StatusCode initialize();
    
    /**
     * @brief Compute vertical navigation path from flight plan
     * @param flight_plan Active flight plan with waypoints
     * @param current_state Current aircraft state
     * @return Status code
     */
    StatusCode computeVerticalPath(const FlightPlan& flight_plan, 
                                  const AircraftState& current_state);
    
    /**
     * @brief Update path following and compute guidance
     * @param current_state Current aircraft state
     * @return Vertical guidance command
     */
    VerticalGuidanceCommand updatePathFollowing(const AircraftState& current_state);
    
    /**
     * @brief Add or update altitude constraint
     * @param constraint Vertical path constraint to add
     * @return Status code
     */
    StatusCode addAltitudeConstraint(const VerticalPathConstraint& constraint);
    
    /**
     * @brief Remove altitude constraint
     * @param waypoint_id Waypoint ID of constraint to remove
     * @return Status code
     */
    StatusCode removeAltitudeConstraint(const std::string& waypoint_id);
    
    /**
     * @brief Get current VNAV mode
     * @return Current VNAV path mode
     */
    VNAVPathMode getCurrentMode() const;
    
    /**
     * @brief Get active vertical path
     * @return Current vertical navigation path
     */
    VerticalNavigationPath getActivePath() const;
    
    /**
     * @brief Get VNAV performance data
     * @return Current performance computation
     */
    VNAVPerformanceData getPerformanceData() const;
    
    /**
     * @brief Get energy state
     * @return Current energy state
     */
    VNAVEnergyState getEnergyState() const;
    
    /**
     * @brief Check if at or past top of descent
     * @return True if at/past TOD
     */
    bool isAtTopOfDescent() const;
    
    /**
     * @brief Get vertical deviation from path
     * @return Deviation in feet (positive = above path)
     */
    double getVerticalDeviation() const;
    
    /**
     * @brief Force path recalculation
     * @param reason Reason for recalculation
     * @return Status code
     */
    StatusCode recalculatePath(const std::string& reason);
    
    /**
     * @brief Validate path against performance limits
     * @param path Path to validate
     * @param current_state Current aircraft state
     * @return Status code
     */
    StatusCode validatePath(const VerticalNavigationPath& path,
                           const AircraftState& current_state);
    
    /**
     * @brief Get timing metrics for certification
     * @return Map of timing metrics
     */
    std::map<std::string, double> getTimingMetrics() const;
    
    /**
     * @brief Generate certification evidence
     * @return Map of certification data
     */
    std::map<std::string, std::string> generateCertificationEvidence() const;
    
    /**
     * @brief Set VNAV mode
     * @param mode VNAV path mode to set
     * @return Status code
     */
    StatusCode setMode(VNAVPathMode mode);
    
    /**
     * @brief Enable/disable speed management
     * @param enable True to enable FMS speed management
     * @return Status code
     */
    StatusCode setSpeedManaged(bool enable);
    
    /**
     * @brief Get path segment at current position
     * @param distance_along_path Distance in nm
     * @return Path segment or nullopt if not found
     */
    std::optional<VerticalPathSegment> getSegmentAtDistance(double distance_along_path) const;

private:
    /**
     * @brief Compute climb path segments
     * @param flight_plan Flight plan data
     * @param current_state Current aircraft state
     * @param path Output path structure
     * @return Status code
     */
    StatusCode computeClimbPath(const FlightPlan& flight_plan,
                               const AircraftState& current_state,
                               VerticalNavigationPath& path);
    
    /**
     * @brief Compute descent path segments
     * @param flight_plan Flight plan data
     * @param current_state Current aircraft state
     * @param path Output path structure
     * @return Status code
     */
    StatusCode computeDescentPath(const FlightPlan& flight_plan,
                                 const AircraftState& current_state,
                                 VerticalNavigationPath& path);
    
    /**
     * @brief Calculate top of descent point
     * @param flight_plan Flight plan data
     * @param current_state Current aircraft state
     * @return Distance to TOD in nm
     */
    double calculateTopOfDescent(const FlightPlan& flight_plan,
                                const AircraftState& current_state);
    
    /**
     * @brief Apply altitude constraints to path
     * @param path Path to modify
     * @param constraints Constraints to apply
     * @return Status code
     */
    StatusCode applyAltitudeConstraints(VerticalNavigationPath& path,
                                       const std::vector<VerticalPathConstraint>& constraints);
    
    /**
     * @brief Compute required vertical speed
     * @param current_altitude Current altitude
     * @param target_altitude Target altitude
     * @param distance_nm Distance to target
     * @param ground_speed_kts Ground speed
     * @return Required vertical speed in fpm
     */
    double computeRequiredVerticalSpeed(Feet current_altitude,
                                       Feet target_altitude,
                                       double distance_nm,
                                       Knots ground_speed_kts) const;
    
    /**
     * @brief Update energy state calculations
     * @param current_state Current aircraft state
     */
    void updateEnergyState(const AircraftState& current_state);
    
    /**
     * @brief Check path achievability
     * @param current_state Current aircraft state
     * @param required_vs Required vertical speed
     * @return True if path is achievable
     */
    bool checkPathAchievability(const AircraftState& current_state,
                               double required_vs) const;
    
    /**
     * @brief Smooth path transitions
     * @param path Path to smooth
     * @return Status code
     */
    StatusCode smoothPathTransitions(VerticalNavigationPath& path);
    
    /**
     * @brief Log VNAV operation
     * @param operation Operation description
     * @param details Additional details
     */
    void logVNAVOperation(const std::string& operation,
                         const std::string& details);
    
    // Configuration and state
    AircraftConfiguration aircraft_config_;
    VNAVPathMode current_mode_;
    VerticalNavigationPath active_path_;
    
    // Performance data
    VNAVPerformanceData performance_data_;
    VNAVEnergyState energy_state_;
    
    // Path following state
    double current_vertical_deviation_ft_;
    double distance_along_path_nm_;
    std::optional<size_t> current_segment_index_;
    
    // Constraints
    std::vector<VerticalPathConstraint> active_constraints_;
    std::map<std::string, VerticalPathConstraint> constraint_map_;
    
    // Timing and metrics
    mutable std::map<std::string, double> timing_metrics_;
    std::chrono::steady_clock::time_point last_computation_time_;
    std::chrono::steady_clock::time_point last_update_time_;
    
    // Certification data
    std::vector<std::string> certification_log_;
    std::atomic<uint32_t> path_computation_count_{0};
    std::atomic<uint32_t> constraint_violation_count_{0};
    
    // Configuration
    std::atomic<bool> speed_managed_{true};
    std::atomic<bool> path_recalculation_required_{false};
    
    // Thread safety
    mutable std::mutex path_mutex_;
    mutable std::mutex metrics_mutex_;
};

} // namespace ap

#endif // VNAV_PATH_FOLLOWING_H