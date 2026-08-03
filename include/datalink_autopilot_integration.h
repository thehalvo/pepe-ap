/*
 * Datalink-Autopilot Integration
 * 
 * DO-178C DAL B compliant integration layer between datalink systems
 * (ACARS/CPDLC) and autopilot for automated ATC clearance execution.
 * 
 * @file datalink_autopilot_integration.h
 * @date 2025-08-30
 * @version 1.0
 */

#pragma once

#include <memory>
#include <vector>
#include <map>
#include <chrono>
#include <functional>
#include <atomic>
#include <mutex>

#include "acars_interface.h"
#include "cpdlc_interface.h"
#include "autopilot_interface.h"
#include "flight_control_computer.h"
#include "certification.h"

namespace gpws {
class TAWSSystem;
}

namespace tcas {
class TCASInterface;
}

namespace autopilot {
namespace integration {

using ap::StatusCode;
using ap::AircraftState;
using ap::Feet;
using ap::Knots;
using ap::Degrees;
using ap::FeetPerMinute;
using ap::certification::CertificationManager;

/**
 * @brief Clearance execution status
 */
enum class ClearanceExecutionStatus : uint8_t {
    PENDING = 0,
    VALIDATING = 1,
    ARMED = 2,
    EXECUTING = 3,
    COMPLETED = 4,
    FAILED = 5,
    CANCELLED = 6
};

/**
 * @brief Clearance execution mode
 */
enum class ClearanceExecutionMode : uint8_t {
    MANUAL = 0,         // Pilot must manually execute
    SEMI_AUTO = 1,      // Pilot must arm, then auto-execute
    AUTOMATIC = 2       // Fully automatic execution
};

/**
 * @brief Clearance validation result
 */
struct ClearanceValidationResult {
    bool is_valid;
    bool is_safe;
    bool within_performance;
    std::vector<std::string> issues;
    std::map<std::string, double> performance_margins;
    std::chrono::seconds estimated_compliance_time;
};

/**
 * @brief Active clearance tracking
 */
struct ActiveClearance {
    datalink::CPDLCClearance clearance;
    uint32_t message_id;
    std::string atc_center;
    ClearanceExecutionStatus status;
    ClearanceExecutionMode mode;
    std::chrono::system_clock::time_point received_time;
    std::chrono::system_clock::time_point armed_time;
    std::chrono::system_clock::time_point execution_start_time;
    std::chrono::system_clock::time_point completion_time;
    ClearanceValidationResult validation_result;
    std::vector<AutopilotCommand> autopilot_commands;
};

/**
 * @brief Integration configuration
 */
struct DatalinkIntegrationConfig {
    // Execution modes
    ClearanceExecutionMode default_mode{ClearanceExecutionMode::SEMI_AUTO};
    bool require_pilot_confirmation{true};
    bool allow_automatic_altitude_changes{false};
    bool allow_automatic_heading_changes{true};
    bool allow_automatic_speed_changes{true};
    bool allow_automatic_route_changes{false};
    
    // Safety limits
    Feet max_altitude_change_auto{2000};
    Degrees max_heading_change_auto{90};
    Knots max_speed_change_auto{50};
    
    // Timing
    std::chrono::seconds clearance_arm_timeout{120};
    std::chrono::seconds execution_monitoring_interval{1};
    std::chrono::seconds compliance_warning_time{30};
    
    // DO-178C compliance
    bool enable_redundant_validation{true};
    bool log_all_clearances{true};
    std::chrono::milliseconds watchdog_timeout{5000};
};

/**
 * @brief Integration status
 */
struct DatalinkIntegrationStatus {
    bool acars_connected;
    bool cpdlc_connected;
    bool autopilot_connected;
    uint32_t active_clearances;
    uint32_t pending_clearances;
    uint32_t executed_clearances;
    uint32_t failed_clearances;
    std::chrono::system_clock::time_point last_clearance_time;
    std::string current_atc_center;
};

/**
 * @brief Datalink-Autopilot Integration Manager
 * 
 * Manages the integration between datalink systems and autopilot
 * for automated ATC clearance execution with DO-178C compliance.
 */
class DatalinkAutopilotIntegration {
public:
    DatalinkAutopilotIntegration();
    virtual ~DatalinkAutopilotIntegration();
    
    /**
     * @brief Initialize integration system
     * 
     * @param config Integration configuration
     * @param acars ACARS interface
     * @param cpdlc CPDLC interface
     * @param autopilot Autopilot interface
     * @return StatusCode indicating initialization result
     */
    StatusCode initialize(
        const DatalinkIntegrationConfig& config,
        std::shared_ptr<datalink::ACARSInterface> acars,
        std::shared_ptr<datalink::CPDLCInterface> cpdlc,
        std::shared_ptr<AutopilotInterface> autopilot
    );
    
    /**
     * @brief Start integration services
     * 
     * @return StatusCode indicating start result
     */
    StatusCode start();
    
    /**
     * @brief Stop integration services
     * 
     * @return StatusCode indicating stop result
     */
    StatusCode stop();
    
    /**
     * @brief Process incoming CPDLC clearance
     * 
     * @param message CPDLC message containing clearance
     * @return StatusCode indicating processing result
     */
    StatusCode processClearance(const datalink::CPDLCMessage& message);
    
    /**
     * @brief Arm clearance for execution
     * 
     * @param clearance_id Clearance identifier
     * @return StatusCode indicating arm result
     */
    StatusCode armClearance(uint32_t clearance_id);
    
    /**
     * @brief Cancel clearance execution
     * 
     * @param clearance_id Clearance identifier
     * @param reason Cancellation reason
     * @return StatusCode indicating cancellation result
     */
    StatusCode cancelClearance(uint32_t clearance_id, const std::string& reason);
    
    /**
     * @brief Get active clearances
     * 
     * @param clearances Vector to receive active clearances
     * @return StatusCode indicating retrieval result
     */
    StatusCode getActiveClearances(std::vector<ActiveClearance>& clearances) const;
    
    /**
     * @brief Get integration status
     * 
     * @param status Status structure to populate
     * @return StatusCode indicating retrieval result
     */
    StatusCode getStatus(DatalinkIntegrationStatus& status) const;
    
    /**
     * @brief Set clearance notification callback
     * 
     * @param callback Function called when clearance received
     * @return StatusCode indicating callback registration
     */
    StatusCode setClearanceCallback(
        std::function<void(const ActiveClearance&)> callback
    );
    
    /**
     * @brief Update configuration
     * 
     * @param config New configuration
     * @return StatusCode indicating update result
     */
    StatusCode updateConfiguration(const DatalinkIntegrationConfig& config);
    
    /**
     * @brief Perform self test
     * 
     * @return StatusCode indicating test result
     */
    StatusCode performSelfTest();
    
private:
    // Configuration
    DatalinkIntegrationConfig config_;
    mutable std::mutex config_mutex_;
    
    // System state
    std::atomic<bool> initialized_{false};
    std::atomic<bool> running_{false};
    
    // Interfaces
    std::shared_ptr<datalink::ACARSInterface> acars_;
    std::shared_ptr<datalink::CPDLCInterface> cpdlc_;
    std::shared_ptr<AutopilotInterface> autopilot_;
    
    // Active clearances
    std::map<uint32_t, ActiveClearance> active_clearances_;
    mutable std::mutex clearance_mutex_;
    
    // Statistics
    std::atomic<uint32_t> executed_clearances_{0};
    std::atomic<uint32_t> failed_clearances_{0};
    
    // Processing thread
    std::unique_ptr<std::thread> processing_thread_;
    std::atomic<bool> processing_active_{false};
    std::condition_variable processing_cv_;
    
    // Callbacks
    std::function<void(const ActiveClearance&)> clearance_callback_;
    
    // Certification
    ap::certification::CertificationManager* certification_manager_ = nullptr;
    
    // Internal methods
    void processingThreadMain();
    
    StatusCode validateClearance(
        const datalink::CPDLCClearance& clearance,
        ClearanceValidationResult& result
    );
    
    StatusCode convertToAutopilotCommands(
        const datalink::CPDLCClearance& clearance,
        std::vector<AutopilotCommand>& commands
    );
    
    StatusCode executeClearance(ActiveClearance& clearance);
    
    StatusCode monitorClearanceExecution(ActiveClearance& clearance);
    
    bool checkSafetyLimits(const datalink::CPDLCClearance& clearance);
    
    StatusCode sendClearanceResponse(
        uint32_t message_id,
        datalink::CPDLCMessageType response,
        const std::string& reason = ""
    );
    
    void handleACARSMessage(const datalink::ACARSMessage& message);
    void handleCPDLCMessage(const datalink::CPDLCMessage& message);
    
    StatusCode reportClearanceStatus(const ActiveClearance& clearance);
};

/**
 * @brief Clearance executor
 * 
 * Handles the actual execution of clearances through the autopilot
 */
class ClearanceExecutor {
public:
    /**
     * @brief Execute altitude clearance
     * 
     * @param autopilot Autopilot interface
     * @param target_altitude Target altitude
     * @param vertical_speed Optional vertical speed
     * @return StatusCode indicating execution result
     */
    static StatusCode executeAltitudeClearance(
        std::shared_ptr<AutopilotInterface> autopilot,
        Feet target_altitude,
        std::optional<FeetPerMinute> vertical_speed = std::nullopt
    );
    
    /**
     * @brief Execute heading clearance
     * 
     * @param autopilot Autopilot interface
     * @param target_heading Target heading
     * @param turn_direction Optional turn direction
     * @return StatusCode indicating execution result
     */
    static StatusCode executeHeadingClearance(
        std::shared_ptr<AutopilotInterface> autopilot,
        Degrees target_heading,
        std::optional<TurnDirection> turn_direction = std::nullopt
    );
    
    /**
     * @brief Execute speed clearance
     * 
     * @param autopilot Autopilot interface
     * @param target_speed Target speed (knots or mach)
     * @param is_mach Whether speed is mach number
     * @return StatusCode indicating execution result
     */
    static StatusCode executeSpeedClearance(
        std::shared_ptr<AutopilotInterface> autopilot,
        double target_speed,
        bool is_mach = false
    );
    
    /**
     * @brief Execute direct-to clearance
     * 
     * @param autopilot Autopilot interface
     * @param waypoint Target waypoint
     * @return StatusCode indicating execution result
     */
    static StatusCode executeDirectToClearance(
        std::shared_ptr<AutopilotInterface> autopilot,
        const std::string& waypoint
    );
    
    /**
     * @brief Monitor clearance compliance
     * 
     * @param autopilot Autopilot interface
     * @param clearance Clearance being executed
     * @param compliance_status Output compliance status
     * @return StatusCode indicating monitoring result
     */
    static StatusCode monitorCompliance(
        std::shared_ptr<AutopilotInterface> autopilot,
        const datalink::CPDLCClearance& clearance,
        std::map<std::string, bool>& compliance_status
    );
};

/**
 * @brief Clearance safety monitor
 * 
 * Monitors clearance execution for safety violations
 */
class ClearanceSafetyMonitor {
public:
    /**
     * @brief Check if clearance violates safety constraints
     * 
     * @param clearance Clearance to check
     * @param current_state Current aircraft state
     * @param config Integration configuration
     * @return true if clearance is safe
     */
    static bool isClearanceSafe(
        const datalink::CPDLCClearance& clearance,
        const AircraftState& current_state,
        const DatalinkIntegrationConfig& config
    );
    
    /**
     * @brief Monitor for terrain conflicts
     * 
     * @param clearance Active clearance
     * @param current_state Current aircraft state
     * @param terrain_system Terrain awareness system
     * @return true if no terrain conflicts
     */
    static bool checkTerrainClearance(
        const datalink::CPDLCClearance& clearance,
        const AircraftState& current_state,
        std::shared_ptr<gpws::TAWSSystem> terrain_system
    );
    
    /**
     * @brief Monitor for traffic conflicts
     * 
     * @param clearance Active clearance
     * @param tcas_system TCAS system
     * @return true if no traffic conflicts
     */
    static bool checkTrafficClearance(
        const datalink::CPDLCClearance& clearance,
        std::shared_ptr<tcas::TCASInterface> tcas_system
    );
};

/**
 * @brief Integration factory
 */
class DatalinkIntegrationFactory {
public:
    /**
     * @brief Create integration manager
     * 
     * @return Unique pointer to integration manager
     */
    static std::unique_ptr<DatalinkAutopilotIntegration> createIntegrationManager();
};

} // namespace integration
} // namespace autopilot