#ifndef RNP_RNAV_APPROACH_SYSTEM_H
#define RNP_RNAV_APPROACH_SYSTEM_H

#include "ap_types.h"
#include "aircraft_configuration.h"
#include "autopilot_flight_director.h"
#include "fms_interface.h"
#include "navigation_database.h"
#include "sensors/gps_ins_integration.h"
#include <memory>
#include <atomic>
#include <mutex>
#include <chrono>
#include <vector>
#include <map>
#include <optional>

namespace ap {

/**
 * @brief RNP (Required Navigation Performance) values in nautical miles
 * Standard RNP values for different flight phases per ICAO PBN Manual
 */
enum class RNPValue : uint8_t {
    RNP_10 = 0,      // Oceanic and remote continental
    RNP_4 = 1,       // Continental en-route
    RNP_2 = 2,       // Terminal area
    RNP_1 = 3,       // Terminal area precision
    RNP_0_3 = 4,     // RNP APCH without RF legs
    RNP_0_1 = 5,     // RNP AR APCH (Authorization Required)
    RNP_CUSTOM = 6   // Custom RNP value
};

/**
 * @brief RNAV approach types
 */
enum class RNAVApproachType : uint8_t {
    LNAV = 0,           // Lateral navigation only
    LNAV_VNAV = 1,      // Lateral and barometric vertical navigation
    LPV = 2,            // Localizer performance with vertical guidance
    LP = 3,             // Localizer performance (lateral only)
    RNP_AR = 4          // RNP Authorization Required
};

/**
 * @brief RNP/RNAV approach phase
 */
enum class RNPApproachPhase : uint8_t {
    INACTIVE = 0,
    ARMED = 1,
    INITIAL_APPROACH = 2,
    INTERMEDIATE_APPROACH = 3,
    FINAL_APPROACH = 4,
    MISSED_APPROACH = 5,
    COMPLETE = 6
};

/**
 * @brief RNP containment monitoring status
 */
enum class RNPContainmentStatus : uint8_t {
    NORMAL = 0,          // Within RNP limits
    CAUTION = 1,         // Approaching RNP limit (>0.75 RNP)
    WARNING = 2,         // Near RNP limit (>0.9 RNP)
    EXCEEDED = 3,        // RNP limit exceeded
    NOT_MONITORED = 4    // RNP monitoring not available
};

/**
 * @brief Navigation performance monitoring data
 */
struct NavigationPerformance {
    // Actual Navigation Performance (ANP)
    double horizontal_anp_nm;        // Horizontal ANP in nautical miles
    double vertical_anp_ft;          // Vertical ANP in feet
    
    // Required Navigation Performance
    double required_rnp_nm;          // Current RNP requirement
    RNPValue rnp_level;              // RNP level for current phase
    
    // Error components
    double flight_technical_error_nm;   // FTE - path following error
    double path_definition_error_nm;    // PDE - database/computation error
    double navigation_system_error_nm;  // NSE - position estimation error
    double total_system_error_nm;       // TSE = sqrt(FTE² + PDE² + NSE²)
    
    // Containment monitoring
    RNPContainmentStatus containment_status;
    double containment_ratio;           // ANP/RNP ratio (should be < 1.0)
    double time_to_alert_seconds;       // Time before RNP alert required
    
    // Integrity monitoring
    double horizontal_integrity_limit_nm;  // HIL
    double vertical_integrity_limit_ft;    // VIL
    double horizontal_protection_level_nm; // HPL
    double vertical_protection_level_ft;   // VPL
    bool integrity_available;
    
    // Performance history
    double max_lateral_deviation_nm;    // Maximum deviation this approach
    double max_vertical_deviation_ft;   // Maximum vertical deviation
    std::chrono::steady_clock::time_point last_update;
};

/**
 * @brief RNP/RNAV approach procedure data
 */
struct RNPApproachProcedure {
    std::string procedure_id;           // Procedure identifier
    std::string airport_icao;           // Airport ICAO code
    std::string runway_id;              // Runway identifier
    RNAVApproachType approach_type;     // Type of RNAV approach
    
    // Approach segments with RNP requirements
    struct ApproachSegment {
        std::string segment_name;       // IAF, IF, FAF, MAP, etc.
        std::vector<Waypoint> waypoints;
        RNPValue required_rnp;          // RNP for this segment
        double custom_rnp_value;        // If RNP_CUSTOM
        Feet minimum_altitude;          // Minimum altitude for segment
        bool rf_leg_required;           // Radius-to-Fix leg capability required
    };
    
    std::vector<ApproachSegment> segments;
    
    // Vertical guidance parameters
    Degrees vertical_path_angle;        // Nominal vertical path angle
    Feet threshold_crossing_height;     // TCH in feet
    GeoPosition final_approach_point;   // FAF position
    GeoPosition missed_approach_point;  // MAP position
    
    // Approach minimums
    Feet decision_altitude;             // DA/DH for approach
    Feet minimum_descent_altitude;      // MDA if applicable
    double required_visibility_nm;      // Required visibility
    
    // Authorization requirements
    bool authorization_required;        // RNP AR approach
    std::vector<std::string> required_equipment;
    std::vector<std::string> required_crew_quals;
    
    // Database validity
    std::chrono::steady_clock::time_point effective_date;
    std::chrono::steady_clock::time_point expiry_date;
    uint32_t database_cycle;
};

/**
 * @brief RNP/RNAV approach guidance data
 */
struct RNPApproachGuidance {
    // Lateral guidance
    double cross_track_error_nm;        // Current XTK error
    double track_angle_error_deg;       // Track angle error
    Degrees desired_track;              // Desired ground track
    Degrees command_heading;            // Commanded heading
    double turn_radius_nm;              // Current turn radius (for RF legs)
    
    // Vertical guidance (if available)
    double vertical_deviation_ft;       // Deviation from vertical path
    double vertical_path_angle_deg;     // Current VPA
    Feet target_altitude;               // Target altitude
    double sink_rate_fpm;              // Commanded sink rate
    bool vertical_guidance_available;
    
    // Path predictions
    double distance_to_waypoint_nm;     // Distance to active waypoint
    double time_to_waypoint_sec;        // Time to active waypoint
    double distance_to_threshold_nm;    // Distance to runway threshold
    
    // Guidance validity
    bool lateral_guidance_valid;
    bool guidance_coupled_to_autopilot;
    RNPApproachPhase current_phase;
    std::string active_waypoint_id;
    
    std::chrono::steady_clock::time_point timestamp;
};

/**
 * @brief RNP/RNAV approach system configuration
 */
struct RNPApproachConfig {
    // Performance thresholds
    double rnp_alert_threshold = 0.9;      // Alert when ANP > threshold * RNP
    double rnp_caution_threshold = 0.75;   // Caution when ANP > threshold * RNP
    
    // Time to alert requirements (seconds)
    double terminal_area_tta = 10.0;       // Time to alert in terminal area
    double approach_tta = 6.0;             // Time to alert during approach
    
    // Monitoring parameters
    double performance_update_rate_hz = 1.0;
    double max_allowed_fsd_nm = 1.0;       // Maximum full-scale deflection
    
    // RF leg capability
    bool rf_leg_capable = true;            // Aircraft can fly RF legs
    double max_rf_turn_radius_nm = 15.0;   // Maximum radius for RF legs
    
    // Vertical guidance capability
    bool vnav_capable = true;              // Barometric VNAV available
    bool sbas_capable = false;             // SBAS (WAAS/EGNOS) available
    
    // DO-178C compliance parameters
    static constexpr double MAX_PROCESSING_LATENCY_MS = 100.0;
    static constexpr double MIN_GPS_UPDATE_RATE_HZ = 1.0;
    static constexpr double MAX_POSITION_AGE_MS = 1000.0;
};

/**
 * @brief RNP/RNAV Approach System
 * 
 * Implements Required Navigation Performance (RNP) and Area Navigation (RNAV)
 * approach capabilities per ICAO PBN Manual and FAA AC 90-105A.
 * 
 * Key Features:
 * - RNP containment monitoring with real-time ANP calculation
 * - Support for LNAV, LNAV/VNAV, LPV, and RNP AR approaches
 * - Radius-to-Fix (RF) leg capability for RNP AR approaches
 * - Integration with GPS/INS for high-precision navigation
 * - Performance monitoring and alerting per DO-236C
 * - Seamless integration with existing autopilot modes
 * 
 * Safety Features:
 * - Continuous RNP containment monitoring
 * - Automatic reversion on RNP exceedance
 * - Integrity monitoring for approach operations
 * - Missed approach guidance and automatic sequencing
 * 
 * DAL: A (catastrophic failure condition) - Loss of approach guidance can lead
 * to controlled flight into terrain during low visibility approaches
 */
class RNPRNAVApproachSystem {
public:
    RNPRNAVApproachSystem(const RNPApproachConfig& config);
    ~RNPRNAVApproachSystem();
    
    /**
     * @brief Initialize the RNP/RNAV approach system
     * @param nav_database Navigation database manager
     * @param fms_interface FMS interface
     * @param gps_ins GPS/INS integration system
     * @return Status code
     */
    StatusCode initialize(
        std::shared_ptr<NavigationDatabaseManager> nav_database,
        std::shared_ptr<FMSInterface> fms_interface,
        std::shared_ptr<autopilot::sensors::GPSINSTightlyCoupledIntegration> gps_ins);
    
    /**
     * @brief Load RNP/RNAV approach procedure
     * @param procedure Approach procedure to load
     * @return Status code
     */
    StatusCode loadApproachProcedure(const RNPApproachProcedure& procedure);
    
    /**
     * @brief Arm RNP/RNAV approach mode
     * @param approach_type Type of approach to arm
     * @return Status code
     */
    StatusCode armApproach(RNAVApproachType approach_type);
    
    /**
     * @brief Activate RNP/RNAV approach mode
     * @return Status code
     */
    StatusCode activateApproach();
    
    /**
     * @brief Update approach guidance
     * @param state Current aircraft state
     * @return Status code
     */
    StatusCode updateGuidance(const AircraftState& state);
    
    /**
     * @brief Get current approach guidance
     * @return Current guidance data
     */
    RNPApproachGuidance getGuidance() const;
    
    /**
     * @brief Get navigation performance metrics
     * @return Current performance data
     */
    NavigationPerformance getPerformanceMetrics() const;
    
    /**
     * @brief Check if approach is active
     * @return True if approach mode is active
     */
    bool isApproachActive() const;
    
    /**
     * @brief Get current approach phase
     * @return Current phase of approach
     */
    RNPApproachPhase getCurrentPhase() const;
    
    /**
     * @brief Execute missed approach
     * @return Status code
     */
    StatusCode executeMissedApproach();
    
    /**
     * @brief Get loaded approach procedure
     * @return Currently loaded procedure
     */
    std::optional<RNPApproachProcedure> getLoadedProcedure() const;
    
    /**
     * @brief Couple approach guidance to autopilot
     * @param autopilot Autopilot flight director reference
     * @return Status code
     */
    StatusCode coupleToAutopilot(AutopilotFlightDirector& autopilot);
    
    /**
     * @brief Decouple from autopilot
     * @return Status code
     */
    StatusCode decoupleFromAutopilot();
    
    /**
     * @brief Check if RF leg capability is required
     * @return True if current segment requires RF capability
     */
    bool isRFLegRequired() const;
    
    /**
     * @brief Get approach deviation for display
     * @param lateral_deviation Lateral deviation in dots (-2 to +2)
     * @param vertical_deviation Vertical deviation in dots (-2 to +2)
     * @return Status code
     */
    StatusCode getDeviationDisplay(
        double& lateral_deviation,
        double& vertical_deviation) const;
    
    /**
     * @brief Perform built-in test
     * @return Status code
     */
    StatusCode performBuiltInTest();
    
    /**
     * @brief Get certification evidence
     * @return Map of certification metrics
     */
    std::map<std::string, std::string> getCertificationEvidence() const;
    
private:
    /**
     * @brief Calculate Actual Navigation Performance
     * @param state Current aircraft state
     * @return Calculated ANP value
     */
    double calculateANP(const AircraftState& state);
    
    /**
     * @brief Monitor RNP containment
     * @param anp Current ANP value
     * @param rnp Required RNP value
     */
    void monitorRNPContainment(double anp, double rnp);
    
    /**
     * @brief Update approach phase based on position
     * @param state Current aircraft state
     */
    void updateApproachPhase(const AircraftState& state);
    
    /**
     * @brief Calculate lateral guidance
     * @param state Current aircraft state
     * @param guidance Output guidance data
     * @return Status code
     */
    StatusCode calculateLateralGuidance(
        const AircraftState& state,
        RNPApproachGuidance& guidance);
    
    /**
     * @brief Calculate vertical guidance
     * @param state Current aircraft state
     * @param guidance Output guidance data
     * @return Status code
     */
    StatusCode calculateVerticalGuidance(
        const AircraftState& state,
        RNPApproachGuidance& guidance);
    
    /**
     * @brief Calculate RF leg guidance
     * @param state Current aircraft state
     * @param rf_waypoint RF waypoint
     * @param guidance Output guidance data
     * @return Status code
     */
    StatusCode calculateRFLegGuidance(
        const AircraftState& state,
        const Waypoint& rf_waypoint,
        RNPApproachGuidance& guidance);
    
    /**
     * @brief Validate approach procedure
     * @param procedure Procedure to validate
     * @return Status code
     */
    StatusCode validateProcedure(const RNPApproachProcedure& procedure);
    
    /**
     * @brief Check transition conditions
     * @param state Current aircraft state
     * @return True if transition should occur
     */
    bool checkPhaseTransition(const AircraftState& state);
    
    /**
     * @brief Log performance data for certification
     * @param performance Current performance metrics
     */
    void logPerformanceData(const NavigationPerformance& performance);
    
    // Configuration
    RNPApproachConfig config_;
    
    // External interfaces
    std::shared_ptr<NavigationDatabaseManager> nav_database_;
    std::shared_ptr<FMSInterface> fms_interface_;
    std::shared_ptr<autopilot::sensors::GPSINSTightlyCoupledIntegration> gps_ins_;
    
    // State management
    std::atomic<RNPApproachPhase> current_phase_{RNPApproachPhase::INACTIVE};
    std::atomic<bool> approach_armed_{false};
    std::atomic<bool> approach_active_{false};
    std::atomic<bool> coupled_to_autopilot_{false};
    
    // Loaded procedure
    std::optional<RNPApproachProcedure> loaded_procedure_;
    size_t active_segment_index_{0};
    size_t active_waypoint_index_{0};
    
    // Performance monitoring
    NavigationPerformance current_performance_;
    std::vector<NavigationPerformance> performance_history_;
    std::chrono::steady_clock::time_point last_performance_update_;
    
    // Guidance data
    RNPApproachGuidance current_guidance_;
    mutable std::mutex guidance_mutex_;
    
    // RNP monitoring
    std::atomic<RNPContainmentStatus> containment_status_{RNPContainmentStatus::NOT_MONITORED};
    std::chrono::steady_clock::time_point last_rnp_alert_;
    uint32_t consecutive_rnp_exceedances_{0};
    
    // Performance metrics for certification
    std::map<std::string, double> timing_metrics_;
    std::map<std::string, uint32_t> event_counters_;
    std::vector<std::string> certification_log_;
};

/**
 * @brief RNP approach monitoring and alerting system
 * 
 * Provides real-time monitoring of RNP containment and performance alerting
 * per DO-236C and DO-283B requirements.
 * 
 * DAL: A (catastrophic failure condition)
 */
class RNPMonitoringSystem {
public:
    struct AlertThresholds {
        double caution_ratio = 0.75;    // ANP/RNP ratio for caution
        double warning_ratio = 0.9;     // ANP/RNP ratio for warning
        double alert_ratio = 1.0;       // ANP/RNP ratio for alert
        double time_to_alert_sec = 6.0; // Required time to alert
    };
    
    RNPMonitoringSystem(const AlertThresholds& thresholds);
    
    /**
     * @brief Update monitoring with current performance
     * @param performance Current navigation performance
     * @return Containment status
     */
    RNPContainmentStatus updateMonitoring(const NavigationPerformance& performance);
    
    /**
     * @brief Predict time to RNP exceedance
     * @param current_anp Current ANP value
     * @param anp_rate Rate of ANP change
     * @param rnp_limit RNP limit
     * @return Predicted time to exceedance in seconds
     */
    double predictTimeToExceedance(
        double current_anp,
        double anp_rate,
        double rnp_limit) const;
    
    /**
     * @brief Check if immediate alert is required
     * @return True if alert should be issued
     */
    bool isAlertRequired() const;
    
    /**
     * @brief Get alert message for current status
     * @return Alert message string
     */
    std::string getAlertMessage() const;
    
private:
    AlertThresholds thresholds_;
    RNPContainmentStatus current_status_;
    std::chrono::steady_clock::time_point status_timestamp_;
    std::deque<std::pair<double, std::chrono::steady_clock::time_point>> anp_history_;
};

} // namespace ap

#endif // RNP_RNAV_APPROACH_SYSTEM_H