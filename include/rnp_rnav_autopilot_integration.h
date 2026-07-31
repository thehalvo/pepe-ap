#ifndef RNP_RNAV_AUTOPILOT_INTEGRATION_H
#define RNP_RNAV_AUTOPILOT_INTEGRATION_H

#include "rnp_rnav_approach_system.h"
#include "autopilot_flight_director.h"
#include "fms_autopilot_integration.h"
#include "flight_control_computer.h"
#include "pilot_interfaces/primary_flight_display.h"
#include <memory>
#include <atomic>
#include <mutex>

namespace ap {

/**
 * @brief RNP/RNAV autopilot integration status
 */
enum class RNPIntegrationStatus : uint8_t {
    DISCONNECTED = 0,
    STANDBY = 1,
    ARMED = 2,
    ACTIVE = 3,
    DEGRADED = 4,
    FAILED = 5
};

/**
 * @brief RNP/RNAV mode selection
 */
struct RNPModeSelection {
    bool rnp_approach_armed = false;
    bool vnav_enabled = false;
    RNAVApproachType selected_approach_type = RNAVApproachType::LNAV;
    RNPValue minimum_rnp = RNPValue::RNP_1;
    bool auto_sequencing_enabled = true;
    bool rf_leg_enabled = false;
};

/**
 * @brief Integrated RNP/RNAV guidance for autopilot
 */
struct IntegratedRNPGuidance {
    // Lateral guidance
    Degrees heading_command;
    Degrees bank_angle_command;
    double lateral_deviation_dots;
    bool lateral_valid;
    
    // Vertical guidance  
    Feet altitude_command;
    double vertical_speed_command;
    Degrees pitch_command;
    double vertical_deviation_dots;
    bool vertical_valid;
    
    // Speed guidance
    Knots speed_command;
    bool speed_valid;
    
    // Status
    RNPApproachPhase approach_phase;
    RNPContainmentStatus containment_status;
    double anp_to_rnp_ratio;
    bool guidance_degraded;
    std::string status_message;
};

/**
 * @brief Approach data for primary flight display
 */
struct ApproachDisplayData {
    std::string approach_type;
    std::string approach_id;
    std::string runway;
    bool approach_active = false;
    double lateral_deviation = 0.0;
    double vertical_deviation = 0.0;
    std::string lateral_scale;
    std::string vertical_scale;
    std::string performance_scale;
};

/**
 * @brief RNP/RNAV Autopilot Integration Manager
 * 
 * Manages the integration between RNP/RNAV approach system and the
 * autopilot flight director. Handles mode transitions, guidance
 * command generation, and safety monitoring.
 * 
 * Key Features:
 * - Seamless mode transitions between FMS and RNP approach modes
 * - Guidance command translation and validation
 * - Automatic reversion on RNP exceedance or system failures
 * - Display integration for approach deviation indicators
 * - Certification logging and monitoring
 * 
 * DAL: A (catastrophic failure condition) - Integration failures can
 * lead to loss of approach guidance
 */
class RNPRNAVAutopilotIntegration {
public:
    RNPRNAVAutopilotIntegration();
    ~RNPRNAVAutopilotIntegration();
    
    /**
     * @brief Initialize the integration system
     * @param rnp_system RNP/RNAV approach system
     * @param autopilot Autopilot flight director
     * @param fms_integration FMS integration manager
     * @param fcc Flight control computer
     * @return Status code
     */
    StatusCode initialize(
        std::shared_ptr<RNPRNAVApproachSystem> rnp_system,
        std::shared_ptr<AutopilotFlightDirector> autopilot,
        std::shared_ptr<FMSAutopilotIntegration> fms_integration,
        std::shared_ptr<FlightControlComputer> fcc);
    
    /**
     * @brief Process integration updates
     * @param state Current aircraft state
     * @return Status code
     */
    StatusCode processIntegration(const AircraftState& state);
    
    /**
     * @brief Arm RNP/RNAV approach mode
     * @param mode_selection Mode selection parameters
     * @return Status code
     */
    StatusCode armRNPApproach(const RNPModeSelection& mode_selection);
    
    /**
     * @brief Activate RNP/RNAV approach mode
     * @return Status code
     */
    StatusCode activateRNPApproach();
    
    /**
     * @brief Deactivate RNP/RNAV approach mode
     * @return Status code
     */
    StatusCode deactivateRNPApproach();
    
    /**
     * @brief Get integrated guidance commands
     * @return Current guidance commands
     */
    IntegratedRNPGuidance getIntegratedGuidance() const;
    
    /**
     * @brief Get integration status
     * @return Current integration status
     */
    RNPIntegrationStatus getIntegrationStatus() const;
    
    /**
     * @brief Check if RNP approach is available
     * @return True if RNP approach can be armed
     */
    bool isRNPApproachAvailable() const;
    
    /**
     * @brief Handle pilot override
     * @return Status code
     */
    StatusCode handlePilotOverride();
    
    /**
     * @brief Get display data for PFD
     * @param display_data Output display data
     * @return Status code
     */
    StatusCode getDisplayData(ApproachDisplayData& display_data) const;
    
    /**
     * @brief Perform integration self-test
     * @return Status code
     */
    StatusCode performSelfTest();
    
    /**
     * @brief Get certification metrics
     * @return Map of certification data
     */
    std::map<std::string, std::string> getCertificationMetrics() const;
    
private:
    /**
     * @brief Validate RNP guidance before sending to autopilot
     * @param guidance RNP guidance to validate
     * @param state Current aircraft state
     * @return True if guidance is valid
     */
    bool validateGuidance(
        const RNPApproachGuidance& guidance,
        const AircraftState& state);
    
    /**
     * @brief Convert RNP guidance to autopilot commands
     * @param rnp_guidance RNP approach guidance
     * @param state Current aircraft state
     * @param integrated_guidance Output integrated guidance
     * @return Status code
     */
    StatusCode convertGuidance(
        const RNPApproachGuidance& rnp_guidance,
        const AircraftState& state,
        IntegratedRNPGuidance& integrated_guidance);
    
    /**
     * @brief Monitor approach progress and handle transitions
     * @param state Current aircraft state
     */
    void monitorApproachProgress(const AircraftState& state);
    
    /**
     * @brief Handle RNP containment alerts
     * @param containment_status Current containment status
     */
    void handleContainmentAlert(RNPContainmentStatus containment_status);
    
    /**
     * @brief Check for automatic mode reversion conditions
     * @param state Current aircraft state
     * @return True if reversion is required
     */
    bool checkReversionConditions(const AircraftState& state);
    
    /**
     * @brief Execute automatic mode reversion
     * @param reason Reason for reversion
     * @return Status code
     */
    StatusCode executeReversion(const std::string& reason);
    
    /**
     * @brief Update integration status
     * @param new_status New integration status
     */
    void updateIntegrationStatus(RNPIntegrationStatus new_status);
    
    /**
     * @brief Log integration event for certification
     * @param event Event description
     * @param severity Event severity
     */
    void logIntegrationEvent(const std::string& event, const std::string& severity);
    
    // System components
    std::shared_ptr<RNPRNAVApproachSystem> rnp_system_;
    std::shared_ptr<AutopilotFlightDirector> autopilot_;
    std::shared_ptr<FMSAutopilotIntegration> fms_integration_;
    std::shared_ptr<FlightControlComputer> fcc_;
    
    // Integration state
    std::atomic<RNPIntegrationStatus> integration_status_{RNPIntegrationStatus::DISCONNECTED};
    std::atomic<bool> rnp_mode_active_{false};
    RNPModeSelection current_mode_selection_;
    
    // Guidance data
    IntegratedRNPGuidance current_guidance_;
    mutable std::mutex guidance_mutex_;
    
    // Monitoring state
    std::chrono::steady_clock::time_point last_update_time_;
    std::chrono::steady_clock::time_point mode_activation_time_;
    uint32_t consecutive_invalid_updates_{0};
    uint32_t total_integration_cycles_{0};
    
    // Performance metrics
    std::map<std::string, double> performance_metrics_;
    std::vector<std::string> integration_log_;
    
    // Safety monitoring
    bool pilot_override_active_{false};
    std::chrono::steady_clock::time_point last_containment_alert_;
    uint32_t containment_alert_count_{0};
};

/**
 * @brief RNP/RNAV approach procedure loader
 * 
 * Loads and validates RNP/RNAV approach procedures from the navigation
 * database and prepares them for use by the approach system.
 * 
 * DAL: B (hazardous failure condition)
 */
class RNPProcedureLoader {
public:
    RNPProcedureLoader(std::shared_ptr<NavigationDatabaseManager> nav_database);
    
    /**
     * @brief Load approach procedure by ID
     * @param procedure_id Procedure identifier
     * @param airport_icao Airport ICAO code
     * @param runway_id Runway identifier
     * @param procedure Output procedure data
     * @return Status code
     */
    StatusCode loadProcedure(
        const std::string& procedure_id,
        const std::string& airport_icao,
        const std::string& runway_id,
        RNPApproachProcedure& procedure);
    
    /**
     * @brief Find available RNP/RNAV procedures for airport
     * @param airport_icao Airport ICAO code
     * @param procedures Output list of procedures
     * @return Status code
     */
    StatusCode findAvailableProcedures(
        const std::string& airport_icao,
        std::vector<RNPApproachProcedure>& procedures);
    
    /**
     * @brief Validate procedure against aircraft capability
     * @param procedure Procedure to validate
     * @param aircraft_config Aircraft configuration
     * @return True if aircraft can fly the procedure
     */
    bool validateAircraftCapability(
        const RNPApproachProcedure& procedure,
        const AircraftConfiguration& aircraft_config);
    
private:
    std::shared_ptr<NavigationDatabaseManager> nav_database_;
    
    /**
     * @brief Convert navigation procedure to RNP approach procedure
     * @param nav_proc Navigation procedure from database
     * @param rnp_proc Output RNP procedure
     * @return Status code
     */
    StatusCode convertProcedure(
        const NavigationProcedure& nav_proc,
        RNPApproachProcedure& rnp_proc);
    
    /**
     * @brief Determine RNP requirements for procedure segment
     * @param segment_name Segment identifier
     * @param approach_type Type of approach
     * @return Required RNP value
     */
    RNPValue determineSegmentRNP(
        const std::string& segment_name,
        RNAVApproachType approach_type);
};

/**
 * @brief RNP/RNAV system health monitor
 * 
 * Monitors the health and performance of the integrated RNP/RNAV
 * system and provides diagnostics for maintenance.
 * 
 * DAL: B (hazardous failure condition)
 */
class RNPSystemHealthMonitor {
public:
    struct HealthStatus {
        bool system_healthy = false;
        bool gps_healthy = false;
        bool fms_healthy = false;
        bool database_current = false;
        bool performance_nominal = false;
        double system_availability_percent = 0.0;
        std::vector<std::string> active_faults;
        std::chrono::steady_clock::time_point last_check;
    };
    
    RNPSystemHealthMonitor();
    
    /**
     * @brief Update system health status
     * @param rnp_system RNP/RNAV approach system
     * @param integration Integration manager
     * @return Current health status
     */
    HealthStatus updateHealthStatus(
        const RNPRNAVApproachSystem& rnp_system,
        const RNPRNAVAutopilotIntegration& integration);
    
    /**
     * @brief Get system availability
     * @return Availability percentage (0-100)
     */
    double getSystemAvailability() const;
    
    /**
     * @brief Get fault history
     * @return List of historical faults
     */
    std::vector<std::pair<std::string, std::chrono::steady_clock::time_point>> 
        getFaultHistory() const;
    
    /**
     * @brief Clear fault history
     */
    void clearFaultHistory();
    
private:
    HealthStatus current_status_;
    std::vector<std::pair<std::string, std::chrono::steady_clock::time_point>> fault_history_;
    std::chrono::steady_clock::time_point system_start_time_;
    std::chrono::duration<double> total_available_time_;
    std::chrono::duration<double> total_operating_time_;
};

} // namespace ap

#endif // RNP_RNAV_AUTOPILOT_INTEGRATION_H