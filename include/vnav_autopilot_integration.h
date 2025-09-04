#ifndef VNAV_AUTOPILOT_INTEGRATION_H
#define VNAV_AUTOPILOT_INTEGRATION_H

#include "ap_types.h"
#include "vnav_path_following.h"
#include "autopilot_flight_director.h"
#include "flight_control_computer.h"
#include "flight_envelope_protection.h"
#include <memory>
#include <mutex>
#include <atomic>
#include <chrono>

namespace ap {

/**
 * @brief VNAV integration status
 */
enum class VNAVIntegrationStatus : uint8_t {
    DISCONNECTED = 0,        // VNAV not connected
    INITIALIZING = 1,        // VNAV initializing
    READY = 2,              // VNAV ready but not engaged
    ENGAGED = 3,            // VNAV actively controlling
    SUSPENDED = 4,          // VNAV temporarily suspended
    FAILED = 5              // VNAV failed
};

/**
 * @brief VNAV mode transition validation result
 */
struct VNAVModeTransitionValidation {
    bool transition_allowed;
    std::string denial_reason;
    FlightPhase required_phase;
    std::vector<std::string> missing_conditions;
    bool envelope_protection_active;
    bool performance_adequate;
};

/**
 * @brief VNAV system integration metrics
 */
struct VNAVIntegrationMetrics {
    uint32_t mode_engagements;
    uint32_t mode_disengagements;
    uint32_t path_recalculations;
    uint32_t constraint_violations;
    uint32_t envelope_interventions;
    double avg_vertical_tracking_error_ft;
    double max_vertical_tracking_error_ft;
    double tod_capture_success_rate;
    double constraint_compliance_rate;
    std::chrono::steady_clock::time_point last_engagement_time;
};

/**
 * @brief VNAV Autopilot Integration Module
 * 
 * Provides complete integration between VNAV path following system and
 * autopilot flight director/FCC. Implements DO-178C DAL B compliant
 * mode management, command generation, and safety monitoring.
 * 
 * Key Features:
 * - Seamless VNAV mode engagement/disengagement
 * - Real-time path following command generation
 * - Flight envelope protection coordination
 * - Performance monitoring and certification metrics
 * - Automatic reversion on failures
 * - Smooth transitions between manual and VNAV control
 * 
 * Safety Features:
 * - Mode transition validation
 * - Command limiting for envelope protection
 * - Stall protection coordination
 * - Energy state monitoring
 * - Pilot override handling
 * 
 * DAL: B (hazardous failure condition)
 */
class VNAVAutopilotIntegration {
public:
    /**
     * @brief Constructor
     * @param vnav_system VNAV path following system
     * @param fcc Flight control computer
     */
    VNAVAutopilotIntegration(
        std::shared_ptr<VNAVPathFollowing> vnav_system,
        std::shared_ptr<FlightControlComputer> fcc);
    
    ~VNAVAutopilotIntegration();
    
    /**
     * @brief Initialize VNAV integration
     * @return Status code
     */
    StatusCode initialize();
    
    /**
     * @brief Process VNAV integration cycle
     * @param state Current aircraft state
     * @param autopilot Autopilot flight director reference
     * @return Status code
     */
    StatusCode processIntegration(
        const AircraftState& state,
        AutopilotFlightDirector& autopilot);
    
    /**
     * @brief Engage VNAV mode
     * @param autopilot Autopilot flight director reference
     * @return Status code
     */
    StatusCode engageVNAV(AutopilotFlightDirector& autopilot);
    
    /**
     * @brief Disengage VNAV mode
     * @param autopilot Autopilot flight director reference
     * @param reason Disengagement reason
     * @return Status code
     */
    StatusCode disengageVNAV(
        AutopilotFlightDirector& autopilot,
        const std::string& reason);
    
    /**
     * @brief Validate VNAV mode transition
     * @param from_mode Current autopilot mode
     * @param current_state Current aircraft state
     * @return Validation result
     */
    VNAVModeTransitionValidation validateModeTransition(
        AutopilotMode from_mode,
        const AircraftState& current_state);
    
    /**
     * @brief Generate VNAV control commands
     * @param state Current aircraft state
     * @param vnav_guidance VNAV guidance command
     * @return Control commands for FCC
     */
    ControlCommands generateVNAVCommands(
        const AircraftState& state,
        const VerticalGuidanceCommand& vnav_guidance);
    
    /**
     * @brief Check if VNAV is available
     * @return True if VNAV can be engaged
     */
    bool isVNAVAvailable() const;
    
    /**
     * @brief Get current integration status
     * @return VNAV integration status
     */
    VNAVIntegrationStatus getStatus() const;
    
    /**
     * @brief Get integration metrics
     * @return Current metrics
     */
    VNAVIntegrationMetrics getMetrics() const;
    
    /**
     * @brief Handle pilot override
     * @param override_active True if pilot is overriding
     * @return Status code
     */
    StatusCode handlePilotOverride(bool override_active);
    
    /**
     * @brief Coordinate with envelope protection
     * @param fep Flight envelope protection system
     * @param current_state Current aircraft state
     * @return Status code
     */
    StatusCode coordinateWithEnvelopeProtection(
        std::shared_ptr<FlightEnvelopeProtection> fep,
        const AircraftState& current_state);
    
    /**
     * @brief Update flight plan for VNAV
     * @param flight_plan New flight plan
     * @return Status code
     */
    StatusCode updateFlightPlan(const FlightPlan& flight_plan);
    
    /**
     * @brief Handle altitude constraint
     * @param constraint Altitude constraint to apply
     * @return Status code
     */
    StatusCode handleAltitudeConstraint(const VerticalPathConstraint& constraint);
    
    /**
     * @brief Get certification evidence
     * @return Map of certification data
     */
    std::map<std::string, std::string> generateCertificationEvidence() const;
    
    /**
     * @brief Force VNAV disconnect (emergency)
     * @return Status code
     */
    StatusCode forceDisconnect();
    
    /**
     * @brief Check TOD alerting conditions
     * @param state Current aircraft state
     * @param autopilot Autopilot reference
     * @return Status code
     */
    StatusCode checkTODAlerts(
        const AircraftState& state,
        AutopilotFlightDirector& autopilot);

private:
    /**
     * @brief Validate VNAV guidance
     * @param guidance VNAV guidance to validate
     * @param state Current aircraft state
     * @return True if guidance is valid
     */
    bool validateVNAVGuidance(
        const VerticalGuidanceCommand& guidance,
        const AircraftState& state);
    
    /**
     * @brief Apply command limits
     * @param commands Commands to limit
     * @param state Current aircraft state
     * @return Limited commands
     */
    ControlCommands applyCommandLimits(
        const ControlCommands& commands,
        const AircraftState& state);
    
    /**
     * @brief Monitor vertical tracking performance
     * @param state Current aircraft state
     * @param vnav_performance VNAV performance data
     */
    void monitorTrackingPerformance(
        const AircraftState& state,
        const VNAVPerformanceData& vnav_performance);
    
    /**
     * @brief Update integration metrics
     * @param event_type Type of event to record
     */
    void updateMetrics(const std::string& event_type);
    
    /**
     * @brief Check system health
     * @return True if systems are healthy
     */
    bool checkSystemHealth() const;
    
    /**
     * @brief Handle mode transition
     * @param autopilot Autopilot reference
     * @param to_mode Target mode
     * @return Status code
     */
    StatusCode handleModeTransition(
        AutopilotFlightDirector& autopilot,
        AutopilotMode to_mode);
    
    /**
     * @brief Generate smooth transition commands
     * @param current_cmd Current commands
     * @param target_cmd Target commands
     * @param blend_factor Blending factor (0-1)
     * @return Blended commands
     */
    ControlCommands generateTransitionCommands(
        const ControlCommands& current_cmd,
        const ControlCommands& target_cmd,
        double blend_factor);
    
    /**
     * @brief Log integration event
     * @param event Event description
     * @param details Event details
     */
    void logIntegrationEvent(
        const std::string& event,
        const std::string& details);
    
    // System components
    std::shared_ptr<VNAVPathFollowing> vnav_system_;
    std::shared_ptr<FlightControlComputer> fcc_;
    std::shared_ptr<FlightEnvelopeProtection> fep_;
    
    // State tracking
    VNAVIntegrationStatus status_;
    std::atomic<bool> vnav_engaged_{false};
    std::atomic<bool> pilot_override_active_{false};
    std::atomic<bool> tod_alert_issued_{false};
    
    // Performance monitoring
    VNAVIntegrationMetrics metrics_;
    std::vector<double> vertical_tracking_errors_;
    std::chrono::steady_clock::time_point last_update_time_;
    
    // Command generation
    ControlCommands last_vnav_commands_;
    double command_blend_factor_{0.0};
    bool transition_in_progress_{false};
    
    // Flight plan
    std::optional<FlightPlan> current_flight_plan_;
    
    // Certification logging
    std::vector<std::string> certification_log_;
    
    // Thread safety
    mutable std::mutex integration_mutex_;
    mutable std::mutex metrics_mutex_;
};

} // namespace ap

#endif // VNAV_AUTOPILOT_INTEGRATION_H