#ifndef AIRCRAFT_SYSTEM_INTEGRATION_H
#define AIRCRAFT_SYSTEM_INTEGRATION_H

#include <memory>
#include <vector>
#include <map>
#include <string>
#include <functional>
#include <chrono>
#include "hydraulic_system_interface.h"
#include "electrical_bus_interface.h"
#include "fadec_interface.h"
#include "cabin_pressure_interface.h"
#include "system_safety_assessment.h"
#include "ap_types.h"

namespace ap {
namespace integration {

using namespace avionics::systems;

/**
 * @brief Aircraft System Integration Coordinator
 * 
 * This class provides centralized integration between the autopilot system
 * and other aircraft systems (hydraulic, electrical, engine, environmental).
 * It ensures proper coordination, monitors cross-system dependencies, and
 * manages failure propagation between systems per ARP4754A requirements.
 */

// System health status
enum class SystemHealthStatus {
    NORMAL,
    DEGRADED,
    FAILED,
    UNKNOWN
};

// Cross-system dependency types
enum class DependencyType {
    POWER_SUPPLY,
    HYDRAULIC_PRESSURE,
    DATA_EXCHANGE,
    COOLING,
    PHYSICAL_ACTUATION,
    SENSOR_INPUT
};

/**
 * @brief System dependency definition
 */
struct SystemDependency {
    std::string source_system;
    std::string target_system;
    DependencyType type;
    bool is_critical;  // Loss would affect safety
    std::string description;
    safety::FailureConditionCategory impact_if_lost;
};

/**
 * @brief Cross-system failure propagation path
 */
struct FailurePropagation {
    std::string initiating_system;
    std::string initiating_failure;
    std::vector<std::string> affected_systems;
    std::vector<std::string> propagation_path;
    safety::FailureConditionCategory worst_case_effect;
    double propagation_time_s;
    std::vector<std::string> barriers;  // Barriers preventing propagation
};

/**
 * @brief Integrated system status
 */
struct IntegratedSystemStatus {
    // Individual system health
    std::map<std::string, SystemHealthStatus> system_health;
    
    // Cross-system impacts
    std::vector<std::string> degraded_functions;
    std::vector<std::string> lost_functions;
    
    // Resource availability
    double electrical_power_margin_percent;
    double hydraulic_pressure_margin_percent;
    double cooling_capacity_margin_percent;
    
    // Overall assessment
    bool autopilot_fully_operational;
    bool manual_reversion_available;
    std::vector<std::string> active_limitations;
    
    std::chrono::steady_clock::time_point timestamp;
};

/**
 * @brief Aircraft resource allocation
 */
struct ResourceAllocation {
    // Electrical power
    std::map<std::string, double> power_allocation_kw;
    double total_power_available_kw;
    double total_power_consumed_kw;
    
    // Hydraulic resources
    std::map<std::string, double> hydraulic_flow_gpm;
    double total_flow_available_gpm;
    double total_flow_consumed_gpm;
    
    // Cooling resources
    std::map<std::string, double> cooling_allocation_kw;
    double total_cooling_available_kw;
    double total_cooling_required_kw;
};

/**
 * @brief System integration monitoring
 */
class SystemIntegrationMonitor {
public:
    SystemIntegrationMonitor();
    ~SystemIntegrationMonitor();
    
    // System registration
    void registerHydraulicSystem(std::shared_ptr<HydraulicSystemInterface> hydraulic);
    void registerElectricalSystem(std::shared_ptr<ElectricalBusInterface> electrical);
    void registerEngineSystem(std::shared_ptr<FADECInterface> fadec);
    void registerEnvironmentalSystem(std::shared_ptr<CabinPressureInterface> cabin);
    
    // Dependency management
    void defineDependency(const SystemDependency& dependency);
    std::vector<SystemDependency> getDependencies() const;
    std::vector<SystemDependency> getCriticalDependencies() const;
    std::vector<SystemDependency> getDependenciesForSystem(const std::string& system) const;
    
    // Health monitoring
    IntegratedSystemStatus getIntegratedStatus() const;
    SystemHealthStatus getSystemHealth(const std::string& system) const;
    bool isAutopilotFullyOperational() const;
    std::vector<std::string> getActiveFailures() const;
    
    // Resource monitoring
    ResourceAllocation getCurrentResourceAllocation() const;
    bool checkResourceAvailability(const std::string& system, 
                                  double power_kw, 
                                  double hydraulic_gpm) const;
    
    // Failure analysis
    std::vector<FailurePropagation> analyzeFailurePropagation(
        const std::string& failed_system) const;
    
    std::vector<std::string> getAffectedSystems(
        const std::string& failed_system) const;
    
    safety::FailureConditionCategory assessIntegratedFailureEffect(
        const std::vector<std::string>& failed_systems) const;
    
    // Cross-system coordination
    bool requestPowerForAutopilot(double required_kw);
    bool requestHydraulicPressure(HydraulicSystem system, double required_psi);
    bool coordinateEmergencyResponse();
    
    // System reconfiguration
    bool reconfigureForFailure(const std::string& failed_system);
    bool activateBackupSystems();
    bool shedNonEssentialLoads();
    
    // Monitoring callbacks
    using SystemFailureCallback = std::function<void(const std::string& system, 
                                                    const std::string& failure)>;
    using ResourceWarningCallback = std::function<void(const std::string& resource, 
                                                      double margin_percent)>;
    
    void registerSystemFailureCallback(SystemFailureCallback callback);
    void registerResourceWarningCallback(ResourceWarningCallback callback);

private:
    // Registered systems
    std::shared_ptr<HydraulicSystemInterface> hydraulic_system_;
    std::shared_ptr<ElectricalBusInterface> electrical_system_;
    std::shared_ptr<FADECInterface> engine_system_;
    std::shared_ptr<CabinPressureInterface> environmental_system_;
    
    // Dependencies and relationships
    std::vector<SystemDependency> dependencies_;
    std::map<std::string, std::vector<std::string>> dependency_graph_;
    
    // Monitoring data
    mutable std::map<std::string, SystemHealthStatus> system_health_cache_;
    mutable std::chrono::steady_clock::time_point last_update_;
    
    // Callbacks
    std::vector<SystemFailureCallback> failure_callbacks_;
    std::vector<ResourceWarningCallback> resource_callbacks_;
    
    // Helper methods
    void updateSystemHealth() const;
    void buildDependencyGraph();
    std::vector<std::string> findDependentSystems(const std::string& system) const;
    bool checkElectricalHealth() const;
    bool checkHydraulicHealth() const;
    bool checkEngineHealth() const;
    void notifySystemFailure(const std::string& system, const std::string& failure);
    void notifyResourceWarning(const std::string& resource, double margin);
};

/**
 * @brief Autopilot system interface requirements coordinator
 */
class AutopilotInterfaceCoordinator {
public:
    /**
     * @brief Interface requirement specification
     */
    struct InterfaceSpec {
        std::string interface_id;
        std::string source_system;
        std::string target_system;
        std::string data_type;
        double update_rate_hz;
        double latency_max_ms;
        bool is_critical;
        std::string validation_method;
    };
    
    /**
     * @brief Interface health monitoring
     */
    struct InterfaceHealth {
        std::string interface_id;
        bool is_active;
        double actual_rate_hz;
        double actual_latency_ms;
        double data_quality_percent;
        std::chrono::steady_clock::time_point last_update;
        std::vector<std::string> active_faults;
    };
    
    AutopilotInterfaceCoordinator();
    ~AutopilotInterfaceCoordinator();
    
    // Interface management
    void defineInterface(const InterfaceSpec& spec);
    std::vector<InterfaceSpec> getInterfaces() const;
    std::vector<InterfaceSpec> getCriticalInterfaces() const;
    
    // Health monitoring
    InterfaceHealth getInterfaceHealth(const std::string& interface_id) const;
    std::vector<InterfaceHealth> getAllInterfaceHealth() const;
    bool areAllCriticalInterfacesHealthy() const;
    
    // Data validation
    bool validateSensorData(const AircraftState& state) const;
    bool validateActuatorCommands(const ControlCommands& commands) const;
    bool validatePowerStatus() const;
    bool validateHydraulicStatus() const;
    
    // Interface requirements verification
    bool verifyInterfaceRequirements() const;
    std::vector<std::string> getInterfaceViolations() const;
    
    // Synchronization with SSA
    void syncWithSSA(std::shared_ptr<safety::SystemSafetyAssessment> ssa);
    
private:
    std::vector<InterfaceSpec> interfaces_;
    mutable std::map<std::string, InterfaceHealth> interface_health_;
    
    bool checkDataFreshness(const std::string& interface_id) const;
    bool checkDataRate(const std::string& interface_id) const;
    bool checkDataQuality(const std::string& interface_id) const;
};

/**
 * @brief System mode compatibility checker
 */
class SystemModeCompatibility {
public:
    enum class AircraftMode {
        GROUND,
        TAXI,
        TAKEOFF,
        CLIMB,
        CRUISE,
        DESCENT,
        APPROACH,
        LANDING,
        AUTOLAND,
        GO_AROUND,
        EMERGENCY
    };
    
    struct ModeRestriction {
        AircraftMode mode;
        std::string restricted_function;
        std::string reason;
        std::vector<std::string> required_systems;
    };
    
    void defineModeRestriction(const ModeRestriction& restriction);
    
    std::vector<std::string> getAvailableFunctions(
        AircraftMode mode,
        const IntegratedSystemStatus& system_status) const;
    
    std::vector<std::string> getRestrictedFunctions(
        AircraftMode mode,
        const IntegratedSystemStatus& system_status) const;
    
    bool isAutopilotAllowedInMode(
        AircraftMode mode,
        const IntegratedSystemStatus& system_status) const;
    
    std::vector<std::string> getModeTransitionRequirements(
        AircraftMode from,
        AircraftMode to) const;
    
private:
    std::vector<ModeRestriction> restrictions_;
    
    bool checkSystemRequirements(
        const std::vector<std::string>& required_systems,
        const IntegratedSystemStatus& status) const;
};

/**
 * @brief Factory for creating standard integration configurations
 */
class IntegrationConfigurationFactory {
public:
    static std::unique_ptr<SystemIntegrationMonitor> createStandardIntegration();
    
    static std::unique_ptr<SystemIntegrationMonitor> createMinimalIntegration();
    
    static std::unique_ptr<SystemIntegrationMonitor> createFullIntegration(
        std::shared_ptr<HydraulicSystemCoordinator> hydraulic_coord,
        std::shared_ptr<ElectricalPowerManager> power_manager);
    
    static void defineStandardDependencies(SystemIntegrationMonitor& monitor);
    
    static void defineStandardInterfaces(AutopilotInterfaceCoordinator& coordinator);
    
    static void defineStandardModeRestrictions(SystemModeCompatibility& compatibility);
};

} // namespace integration
} // namespace ap

#endif // AIRCRAFT_SYSTEM_INTEGRATION_H
