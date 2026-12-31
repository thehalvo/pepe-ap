#ifndef FMS_AUTOPILOT_INTEGRATION_H
#define FMS_AUTOPILOT_INTEGRATION_H

#include "ap_types.h"
#include "fms_interface.h"
#include "navigation_database.h"
#include <chrono>
#include <map>
#include <memory>
#include <mutex>
#include <atomic>
#include <optional>
#include <string>

namespace ap {

class AutopilotFlightDirector;

/**
 * @brief FMS data validity status
 */
enum class FMSDataValidity : uint8_t {
    VALID,                  // All FMS data valid
    PARTIAL_VALID,         // Some data valid (degraded mode)
    INVALID,               // FMS data invalid/unavailable
    INITIALIZING,          // FMS initializing
    FAILED                 // FMS failure
};

/**
 * @brief Navigation performance metrics
 */
struct NavigationPerformanceMetrics {
    double cross_track_error_nm;        // Current cross-track error
    double along_track_error_nm;        // Along-track position error
    double vertical_deviation_ft;       // Vertical path deviation
    double time_to_waypoint_sec;        // Time to next waypoint
    double distance_to_waypoint_nm;     // Distance to next waypoint
    double required_navigation_performance; // RNP value
    bool rnp_containment_assured;      // Within RNP limits
};

/**
 * @brief FMS command validation result
 */
struct FMSCommandValidation {
    bool lateral_command_valid;
    bool vertical_command_valid;
    bool speed_command_valid;
    std::string validation_failure_reason;
    double lateral_command_limit_deg;
    double vertical_command_limit_fpm;
    double speed_command_limit_kts;
};

/**
 * @brief FMS-Autopilot Integration Manager
 * 
 * Provides seamless integration between Flight Management System and
 * Autopilot Flight Director for VNAV/LNAV operations. Implements
 * DO-178C compliant command validation and performance monitoring.
 * 
 * Key Features:
 * - Real-time FMS command translation to autopilot modes
 * - Navigation database integration for terrain awareness
 * - Flight plan following with performance monitoring
 * - Command validation against flight envelope
 * - Automatic reversion on FMS failures
 * 
 * DAL: B (hazardous failure condition) - incorrect FMS integration affects navigation
 */
class FMSAutopilotIntegration {
public:
    FMSAutopilotIntegration(
        std::shared_ptr<FMSInterface> fms,
        std::shared_ptr<NavigationDatabaseManager> nav_db);
    ~FMSAutopilotIntegration();

    /**
     * @brief Initialize FMS-autopilot integration
     * @return Status code
     */
    StatusCode initialize();

    /**
     * @brief Update FMS guidance and compute autopilot commands
     * @param state Current aircraft state
     * @param autopilot Reference to autopilot system
     * @return Status code
     */
    StatusCode updateGuidance(
        const AircraftState& state,
        AutopilotFlightDirector& autopilot);

    /**
     * @brief Get current FMS data validity status
     * @return FMS data validity
     */
    FMSDataValidity getFMSDataValidity() const;

    /**
     * @brief Get navigation performance metrics
     * @return Current navigation performance
     */
    NavigationPerformanceMetrics getNavigationPerformance() const;

    /**
     * @brief Enable/disable LNAV mode with FMS guidance
     * @param enable True to enable LNAV
     * @return Status code
     */
    StatusCode setLNAVEnabled(bool enable);

    /**
     * @brief Enable/disable VNAV mode with FMS guidance
     * @param enable True to enable VNAV
     * @return Status code
     */
    StatusCode setVNAVEnabled(bool enable);

    std::optional<LateralGuidanceCommand> getCurrentLateralGuidance() const;

    std::optional<VerticalGuidanceCommand> getCurrentVerticalGuidance() const;

    std::optional<FMSPlanVersion> getActivePlanVersion() const;

    std::optional<ApproachGuidanceSample> getApproachGuidance(bool& external_enabled) const;

    bool hasRequiredExternalGuidance(bool lateral, bool vertical) const;

    bool isGuidanceCurrent(
        const FMSPlanVersion& version,
        FMSGuidanceAxis axis,
        TimePoint sampled_at) const;

    bool isLNAVEnabled() const noexcept;

    bool isVNAVEnabled() const noexcept;

    /**
     * @brief Check if waypoint sequencing is required
     * @param state Current aircraft state
     * @return True if waypoint should be sequenced
     */
    bool checkWaypointSequencing(const AircraftState& state);

    /**
     * @brief Validate FMS commands against flight envelope
     * @param lateral_cmd Lateral guidance command
     * @param vertical_cmd Vertical guidance command
     * @param state Current aircraft state
     * @return Validation result
     */
    FMSCommandValidation validateFMSCommands(
        const LateralGuidanceCommand& lateral_cmd,
        const VerticalGuidanceCommand& vertical_cmd,
        const AircraftState& state);

    /**
     * @brief Get current flight plan from FMS
     * @return Current flight plan or nullopt if unavailable
     */
    std::optional<FlightPlan> getCurrentFlightPlan() const;

    /**
     * @brief Get terrain clearance at current position
     * @param state Current aircraft state
     * @return Terrain clearance in feet
     */
    double getTerrainClearance(const AircraftState& state) const;

    /**
     * @brief Monitor FMS-autopilot synchronization
     * @return True if properly synchronized
     */
    bool isSynchronized() const;

    /**
     * @brief Force resynchronization with FMS
     * @return Status code
     */
    StatusCode resynchronize();

    /**
     * @brief Get certification metrics for DO-178C compliance
     * @return Map of certification metrics
     */
    std::map<std::string, double> getCertificationMetrics() const;

private:
    /**
     * @brief Process lateral navigation guidance
     * @param state Current aircraft state
     * @param autopilot Autopilot reference
     * @return Status code
     */
    StatusCode processLateralGuidance(
        const AircraftState& state,
        AutopilotFlightDirector& autopilot);

    /**
     * @brief Process vertical navigation guidance
     * @param state Current aircraft state
     * @param autopilot Autopilot reference
     * @return Status code
     */
    StatusCode processVerticalGuidance(
        const AircraftState& state,
        AutopilotFlightDirector& autopilot);

    /**
     * @brief Update navigation performance metrics
     * @param state Current aircraft state
     */
    void updateNavigationMetrics(const AircraftState& state);

    /**
     * @brief Check FMS data validity
     * @return True if FMS data is valid
     */
    bool checkFMSDataValidity();

    void clearGuidanceState();

    /**
     * @brief Convert FMS heading to autopilot target
     * @param fms_heading FMS commanded heading
     * @param current_heading Current aircraft heading
     * @return Autopilot heading target
     */
    double convertFMSHeadingToAutopilot(
        double fms_heading,
        double current_heading) const;

    /**
     * @brief Convert FMS altitude to autopilot target
     * @param fms_altitude FMS commanded altitude
     * @param current_altitude Current aircraft altitude
     * @return Autopilot altitude target
     */
    double convertFMSAltitudeToAutopilot(
        double fms_altitude,
        double current_altitude) const;

    /**
     * @brief Compute great circle distance between two positions
     * @param pos1 First position
     * @param pos2 Second position
     * @return Distance in nautical miles
     */
    double computeDistance(const Position& pos1, const Position& pos2) const;

    /**
     * @brief Compute bearing from one position to another
     * @param from_pos Starting position
     * @param to_pos Destination position
     * @return Bearing in degrees (0 to 360)
     */
    double computeBearing(const Position& from_pos, const Position& to_pos) const;

    /**
     * @brief Compute cross track error from a flight path leg
     * @param aircraft_pos Current aircraft position
     * @param leg_start Start of flight path leg
     * @param leg_end End of flight path leg
     * @return Cross track error in nautical miles (positive = right of track)
     */
    double computeCrossTrackError(
        const Position& aircraft_pos,
        const Position& leg_start,
        const Position& leg_end) const;

    // FMS and navigation database interfaces
    std::shared_ptr<FMSInterface> fms_interface_;
    std::shared_ptr<NavigationDatabaseManager> nav_database_;
    
    // State tracking
    std::atomic<FMSDataValidity> fms_validity_;
    NavigationPerformanceMetrics nav_metrics_;
    mutable std::mutex metrics_mutex_;
    
    // Mode states
    std::atomic<bool> lnav_enabled_{false};
    std::atomic<bool> vnav_enabled_{false};
    std::atomic<bool> synchronized_{false};
    
    // Performance monitoring
    std::chrono::steady_clock::time_point last_update_time_;
    std::atomic<uint32_t> guidance_update_count_{0};
    std::atomic<uint32_t> validation_failure_count_{0};
    
    // Current guidance commands
    std::optional<LateralGuidanceCommand> current_lateral_cmd_;
    std::optional<VerticalGuidanceCommand> current_vertical_cmd_;
    
    // Waypoint sequencing
    std::optional<size_t> current_waypoint_index_;
    double waypoint_capture_radius_nm_{0.5};
};

} // namespace ap

#endif // FMS_AUTOPILOT_INTEGRATION_H
