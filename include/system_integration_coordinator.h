#ifndef SYSTEM_INTEGRATION_COORDINATOR_H
#define SYSTEM_INTEGRATION_COORDINATOR_H

#include <memory>
#include <vector>
#include <map>
#include <chrono>
#include <functional>
#include <string>

// Core autopilot interfaces
#include "ap_types.h"
#include "flight_control_computer.h"
#include "autopilot_flight_director.h"
#include "sensor_interface.h"
#include "flight_envelope_protection.h"
#include "stall_protection.h"

// System integration interfaces
#include "fadec_interface.h"
#include "hydraulic_system_interface.h"
#include "electrical_bus_interface.h"
#include "cabin_pressure_interface.h"

// Safety monitoring interfaces
#include "safety_monitor_coordinator.h"
#include "control_surface_feedback_monitor.h"
#include "actuator_health_monitor.h"
#include "power_supply_fault_monitor.h"
#include "environmental_conditions_monitor.h"
#include "fcc_safe_state.h"

// External interfaces
#include "fms_interface.h"
#include "external_warning_interface.h"
#include "flight_data_recorder_interface.h"
#include "maintenance_computer_interface.h"

namespace ap {

/**
 * @brief Integrated system status
 */
struct IntegratedSystemStatus {
    // Core autopilot status
    bool autopilot_engaged;
    AutopilotMode active_mode;
    bool flight_director_active;
    
    // Flight envelope status
    bool envelope_protection_active;
    bool stall_protection_active;
    float margin_to_stall_percent;
    float margin_to_overspeed_percent;
    
    // Engine status
    uint32_t engines_running;
    float total_thrust_percent;
    bool fadec_normal;
    bool thrust_symmetric;
    
    // Hydraulic status
    uint32_t hydraulic_systems_available;
    bool primary_flight_controls_powered;
    bool backup_hydraulics_available;
    
    // Electrical status
    bool essential_buses_powered;
    bool normal_electrical_config;
    uint32_t generators_online;
    float electrical_load_percent;
    
    // Environmental status
    float cabin_altitude_ft;
    bool cabin_pressure_normal;
    bool air_quality_good;
    
    // Overall safety status
    SystemSafetyStatus overall_safety_status;
    uint32_t active_warnings;
    uint32_t active_cautions;
    
    std::chrono::steady_clock::time_point timestamp;
};

/**
 * @brief System integration event types
 */
enum class SystemIntegrationEvent {
    ENGINE_FAILURE,
    HYDRAULIC_FAILURE,
    ELECTRICAL_FAILURE,
    PRESSURIZATION_FAILURE,
    MULTIPLE_SYSTEM_FAILURE,
    EMERGENCY_DESCENT_REQUIRED,
    CONFIGURATION_CHANGE,
    REDUNDANCY_DEGRADED
};

/**
 * @brief System integration coordinator
 * 
 * Central coordinator for all aircraft systems integration
 * Ensures proper interaction between autopilot, engines, hydraulics,
 * electrical, and environmental systems following DO-178C DAL A requirements
 */
class SystemIntegrationCoordinator {
public:
    SystemIntegrationCoordinator();
    virtual ~SystemIntegrationCoordinator() = default;
    
    // System registration
    virtual bool registerAutopilotSystem(
        std::shared_ptr<FlightControlComputer> fcc,
        std::shared_ptr<AutopilotFlightDirector> afdm) = 0;
        
    virtual bool registerFADECSystem(
        std::shared_ptr<avionics::systems::FADECSystemManager> fadec_manager) = 0;
        
    virtual bool registerHydraulicSystem(
        std::shared_ptr<avionics::systems::HydraulicSystemCoordinator> hydraulic_coord) = 0;
        
    virtual bool registerElectricalSystem(
        std::shared_ptr<avionics::systems::ElectricalPowerManager> electrical_manager) = 0;
        
    virtual bool registerCabinPressureSystem(
        std::shared_ptr<avionics::systems::CabinPressureCoordinator> cabin_coord) = 0;
        
    virtual bool registerSafetyMonitor(
        std::shared_ptr<SafetyMonitorCoordinator> safety_coord) = 0;
    
    // System initialization and configuration
    virtual bool initialize() = 0;
    virtual bool performSystemTest() = 0;
    virtual bool configureForFlight() = 0;
    
    // Integrated system control
    virtual bool coordinateTakeoffConfiguration() = 0;
    virtual bool coordinateCruiseConfiguration() = 0;
    virtual bool coordinateApproachConfiguration() = 0;
    virtual bool coordinateLandingConfiguration() = 0;
    
    // Emergency coordination
    virtual bool coordinateEngineFailure(avionics::systems::EnginePosition failed_engine) = 0;
    virtual bool coordinateHydraulicFailure(avionics::systems::HydraulicSystem failed_system) = 0;
    virtual bool coordinateElectricalFailure(avionics::systems::BusType failed_bus) = 0;
    virtual bool coordinateRapidDepressurization() = 0;
    virtual bool coordinateEmergencyDescent() = 0;
    virtual bool coordinateDitching() = 0;
    
    // Cross-system monitoring
    virtual IntegratedSystemStatus getIntegratedStatus() const = 0;
    virtual bool isConfigurationSafe() const = 0;
    virtual std::vector<std::string> getSystemAnomalies() const = 0;
    
    // Autopilot integration
    virtual bool updateAutopilotLimitations() = 0;
    virtual bool notifyAutopilotOfSystemFailure(SystemIntegrationEvent event) = 0;
    virtual bool requestAutopilotModeChange(AutopilotMode mode) = 0;
    
    // Power management
    virtual bool optimizePowerDistribution() = 0;
    virtual bool performLoadShedding(float required_reduction_kw) = 0;
    virtual bool activateEmergencyPower() = 0;
    
    // Environmental control
    virtual bool coordinateEnvironmentalControl() = 0;
    virtual bool optimizeCabinPressurization(float current_altitude_ft, float target_altitude_ft) = 0;
    
    // System redundancy management
    virtual float getSystemRedundancyLevel() const = 0;
    virtual bool reconfigureForFailure(SystemIntegrationEvent failure_type) = 0;
    virtual std::map<std::string, float> getSystemHealthScores() const = 0;
    
    // Maintenance and diagnostics
    virtual bool performIntegratedDiagnostics() = 0;
    virtual std::vector<std::string> getMaintenanceRecommendations() const = 0;
    virtual bool logSystemEvent(SystemIntegrationEvent event, const std::string& details) = 0;
    
    // Callbacks for system events
    using SystemEventCallback = std::function<void(SystemIntegrationEvent, const IntegratedSystemStatus&)>;
    virtual void registerSystemEventCallback(SystemEventCallback callback) = 0;

    // Performance metrics
    virtual float getIntegrationLatency() const = 0;
    virtual uint32_t getCrossSystemCommands() const = 0;
    virtual void resetPerformanceMetrics() = 0;

    // Safe state management [SR-FCC-09]
    /**
     * @brief Register safe state manager for multiple channel failure handling
     * @param safe_state_manager Safe state manager instance
     * @return true if registration successful
     */
    virtual bool registerSafeStateManager(
        std::shared_ptr<FCCSafeStateManager> safe_state_manager) = 0;

    /**
     * @brief Check if system is currently in safe state
     * @return true if in safe state due to multiple channel failures
     */
    virtual bool isInSafeState() const = 0;

    /**
     * @brief Get the current safe state phase
     * @return Current SafeStatePhase
     */
    virtual SafeStatePhase getSafeStatePhase() const = 0;

    /**
     * @brief Trigger safe state entry (for external triggering)
     * @param condition Entry condition triggering safe state
     * @return true if safe state was entered
     */
    virtual bool triggerSafeState(SafeStateEntryCondition condition) = 0;

    /**
     * @brief Attempt recovery from safe state
     * @return true if recovery was successful
     */
    virtual bool attemptSafeStateRecovery() = 0;

    /**
     * @brief Get safe state certification report
     * @return SafeStateCertificationReport for DO-178C compliance
     */
    virtual SafeStateCertificationReport getSafeStateCertificationReport() const = 0;
};

/**
 * @brief Configuration validator for integrated systems
 */
class SystemConfigurationValidator {
public:
    struct ValidationResult {
        bool is_valid;
        std::vector<std::string> errors;
        std::vector<std::string> warnings;
        float safety_margin_percent;
    };
    
    virtual ~SystemConfigurationValidator() = default;
    
    // Validate system configurations
    virtual ValidationResult validateTakeoffConfiguration(
        const IntegratedSystemStatus& status) const = 0;
        
    virtual ValidationResult validateFlightConfiguration(
        const IntegratedSystemStatus& status,
        float altitude_ft,
        float airspeed_kts) const = 0;
        
    virtual ValidationResult validateLandingConfiguration(
        const IntegratedSystemStatus& status) const = 0;
        
    virtual ValidationResult validateEmergencyConfiguration(
        const IntegratedSystemStatus& status,
        SystemIntegrationEvent emergency_type) const = 0;
    
    // Check specific system interactions
    virtual bool validatePowerToFlightControls(
        const IntegratedSystemStatus& status) const = 0;
        
    virtual bool validateHydraulicRedundancy(
        const IntegratedSystemStatus& status) const = 0;
        
    virtual bool validateEnvironmentalLimits(
        const IntegratedSystemStatus& status,
        float altitude_ft) const = 0;
};

/**
 * @brief System integration performance monitor
 */
class SystemIntegrationPerformanceMonitor {
public:
    struct PerformanceMetrics {
        // Timing metrics
        float avg_integration_cycle_ms;
        float max_integration_cycle_ms;
        float cross_system_latency_ms;
        
        // Reliability metrics
        uint32_t successful_reconfigurations;
        uint32_t failed_reconfigurations;
        float system_availability_percent;
        
        // Resource metrics
        float cpu_usage_percent;
        float memory_usage_mb;
        uint32_t active_monitors;
        
        std::chrono::steady_clock::time_point last_update;
    };
    
    virtual ~SystemIntegrationPerformanceMonitor() = default;
    
    virtual PerformanceMetrics getMetrics() const = 0;
    virtual bool isPerformanceNominal() const = 0;
    virtual std::vector<std::string> getPerformanceIssues() const = 0;
    virtual void reset() = 0;
};

std::unique_ptr<SystemIntegrationCoordinator> createSystemIntegrationCoordinator();

} // namespace ap

#endif // SYSTEM_INTEGRATION_COORDINATOR_H
