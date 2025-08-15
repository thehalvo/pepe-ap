#include "aircraft_system_integration.h"
#include "logger.h"
#include <algorithm>
#include <sstream>

namespace ap {
namespace integration {

// SystemIntegrationMonitor implementation
SystemIntegrationMonitor::SystemIntegrationMonitor()
    : last_update_(std::chrono::steady_clock::now())
{
    Logger::info("SystemIntegrationMonitor initialized");
}

SystemIntegrationMonitor::~SystemIntegrationMonitor() {
}

void SystemIntegrationMonitor::registerHydraulicSystem(std::shared_ptr<HydraulicSystemInterface> hydraulic) {
    hydraulic_system_ = hydraulic;
    Logger::info("Hydraulic system registered with integration monitor");
}

void SystemIntegrationMonitor::registerElectricalSystem(std::shared_ptr<ElectricalBusInterface> electrical) {
    electrical_system_ = electrical;
    Logger::info("Electrical system registered with integration monitor");
}

void SystemIntegrationMonitor::registerEngineSystem(std::shared_ptr<FADECInterface> fadec) {
    engine_system_ = fadec;
    Logger::info("Engine system (FADEC) registered with integration monitor");
}

void SystemIntegrationMonitor::registerEnvironmentalSystem(std::shared_ptr<CabinPressureInterface> cabin) {
    environmental_system_ = cabin;
    Logger::info("Environmental system registered with integration monitor");
}

void SystemIntegrationMonitor::defineDependency(const SystemDependency& dependency) {
    dependencies_.push_back(dependency);
    
    // Update dependency graph
    dependency_graph_[dependency.target_system].push_back(dependency.source_system);
    
    Logger::debug("Defined dependency: " + dependency.target_system + " depends on " + 
                 dependency.source_system + " for " + dependency.description);
}

std::vector<SystemDependency> SystemIntegrationMonitor::getDependencies() const {
    return dependencies_;
}

std::vector<SystemDependency> SystemIntegrationMonitor::getCriticalDependencies() const {
    std::vector<SystemDependency> critical;
    for (const auto& dep : dependencies_) {
        if (dep.is_critical) {
            critical.push_back(dep);
        }
    }
    return critical;
}

std::vector<SystemDependency> SystemIntegrationMonitor::getDependenciesForSystem(const std::string& system) const {
    std::vector<SystemDependency> system_deps;
    for (const auto& dep : dependencies_) {
        if (dep.target_system == system || dep.source_system == system) {
            system_deps.push_back(dep);
        }
    }
    return system_deps;
}

IntegratedSystemStatus SystemIntegrationMonitor::getIntegratedStatus() const {
    updateSystemHealth();
    
    IntegratedSystemStatus status;
    status.system_health = system_health_cache_;
    status.timestamp = std::chrono::steady_clock::now();
    
    // Check electrical system
    if (electrical_system_) {
        auto elec_health = electrical_system_->getHealthStatus();
        status.electrical_power_margin_percent = elec_health.load_margin_percent;
        
        if (!elec_health.all_essential_buses_powered) {
            status.degraded_functions.push_back("Essential bus power");
        }
    }
    
    // Check hydraulic system
    if (hydraulic_system_) {
        auto hyd_health = hydraulic_system_->getHealthStatus();
        if (hyd_health.pressure_normal) {
            status.hydraulic_pressure_margin_percent = 20.0;  // Simplified
        } else {
            status.hydraulic_pressure_margin_percent = 0.0;
            status.degraded_functions.push_back("Hydraulic pressure");
        }
    }
    
    // Check engine system
    if (engine_system_) {
        bool all_engines_running = true;
        for (int i = 1; i <= 2; i++) {
            auto engine_data = engine_system_->getEngineData(i);
            if (!engine_data.is_running) {
                all_engines_running = false;
                status.degraded_functions.push_back("Engine " + std::to_string(i));
            }
        }
    }
    
    // Determine autopilot operational status
    status.autopilot_fully_operational = true;
    
    // Check critical dependencies
    for (const auto& dep : getCriticalDependencies()) {
        if (system_health_cache_[dep.source_system] != SystemHealthStatus::NORMAL) {
            status.autopilot_fully_operational = false;
            status.active_limitations.push_back(dep.description + " unavailable");
        }
    }
    
    // Manual reversion is always available unless multiple failures
    status.manual_reversion_available = true;
    if (status.electrical_power_margin_percent < 10.0 && 
        status.hydraulic_pressure_margin_percent < 10.0) {
        status.manual_reversion_available = false;
    }
    
    return status;
}

SystemHealthStatus SystemIntegrationMonitor::getSystemHealth(const std::string& system) const {
    updateSystemHealth();
    
    auto it = system_health_cache_.find(system);
    if (it != system_health_cache_.end()) {
        return it->second;
    }
    return SystemHealthStatus::UNKNOWN;
}

bool SystemIntegrationMonitor::isAutopilotFullyOperational() const {
    auto status = getIntegratedStatus();
    return status.autopilot_fully_operational;
}

std::vector<std::string> SystemIntegrationMonitor::getActiveFailures() const {
    std::vector<std::string> failures;
    
    updateSystemHealth();
    
    for (const auto& [system, health] : system_health_cache_) {
        if (health == SystemHealthStatus::FAILED) {
            failures.push_back(system + " failed");
        } else if (health == SystemHealthStatus::DEGRADED) {
            failures.push_back(system + " degraded");
        }
    }
    
    return failures;
}

ResourceAllocation SystemIntegrationMonitor::getCurrentResourceAllocation() const {
    ResourceAllocation allocation;
    
    // Get electrical allocation
    if (electrical_system_) {
        auto health = electrical_system_->getHealthStatus();
        allocation.total_power_available_kw = health.total_capacity_kw;
        allocation.total_power_consumed_kw = health.total_load_kw;
        
        // Simplified allocation
        allocation.power_allocation_kw["Autopilot"] = 2.0;
        allocation.power_allocation_kw["Flight Controls"] = 5.0;
        allocation.power_allocation_kw["Instruments"] = 3.0;
        allocation.power_allocation_kw["Navigation"] = 1.5;
    }
    
    // Get hydraulic allocation
    if (hydraulic_system_) {
        // Simplified - would query actual flow rates
        allocation.total_flow_available_gpm = 50.0;
        allocation.total_flow_consumed_gpm = 30.0;
        
        allocation.hydraulic_flow_gpm["Flight Controls"] = 20.0;
        allocation.hydraulic_flow_gpm["Landing Gear"] = 5.0;
        allocation.hydraulic_flow_gpm["Brakes"] = 5.0;
    }
    
    // Cooling allocation (simplified)
    allocation.total_cooling_available_kw = 20.0;
    allocation.total_cooling_required_kw = 12.0;
    allocation.cooling_allocation_kw["Avionics"] = 8.0;
    allocation.cooling_allocation_kw["Hydraulics"] = 4.0;
    
    return allocation;
}

bool SystemIntegrationMonitor::checkResourceAvailability(
    const std::string& system, 
    double power_kw, 
    double hydraulic_gpm) const {
    
    auto allocation = getCurrentResourceAllocation();
    
    // Check power availability
    double power_margin = allocation.total_power_available_kw - allocation.total_power_consumed_kw;
    if (power_kw > power_margin) {
        Logger::warning("Insufficient power for " + system + ": requested " + 
                       std::to_string(power_kw) + " kW, available " + 
                       std::to_string(power_margin) + " kW");
        return false;
    }
    
    // Check hydraulic availability
    double hydraulic_margin = allocation.total_flow_available_gpm - allocation.total_flow_consumed_gpm;
    if (hydraulic_gpm > hydraulic_margin) {
        Logger::warning("Insufficient hydraulic flow for " + system + ": requested " + 
                       std::to_string(hydraulic_gpm) + " GPM, available " + 
                       std::to_string(hydraulic_margin) + " GPM");
        return false;
    }
    
    return true;
}

std::vector<FailurePropagation> SystemIntegrationMonitor::analyzeFailurePropagation(
    const std::string& failed_system) const {
    
    std::vector<FailurePropagation> propagations;
    
    // Example: Electrical failure propagation
    if (failed_system == "Electrical_System") {
        FailurePropagation elec_prop;
        elec_prop.initiating_system = "Electrical_System";
        elec_prop.initiating_failure = "Essential bus loss";
        elec_prop.affected_systems = {"Autopilot", "Flight_Controls", "Instruments"};
        elec_prop.propagation_path = {"Essential Bus", "Avionics Power", "System Shutdown"};
        elec_prop.worst_case_effect = safety::FailureConditionCategory::HAZARDOUS;
        elec_prop.propagation_time_s = 0.1;
        elec_prop.barriers = {"Battery backup", "Emergency bus"};
        propagations.push_back(elec_prop);
    }
    
    // Example: Hydraulic failure propagation
    if (failed_system == "Hydraulic_System") {
        FailurePropagation hyd_prop;
        hyd_prop.initiating_system = "Hydraulic_System";
        hyd_prop.initiating_failure = "Primary system pressure loss";
        hyd_prop.affected_systems = {"Flight_Controls", "Landing_Gear", "Brakes"};
        hyd_prop.propagation_path = {"Pump Failure", "Pressure Loss", "Actuator Degradation"};
        hyd_prop.worst_case_effect = safety::FailureConditionCategory::HAZARDOUS;
        hyd_prop.propagation_time_s = 5.0;
        hyd_prop.barriers = {"Backup hydraulic system", "Manual reversion"};
        propagations.push_back(hyd_prop);
    }
    
    // Analyze dependencies
    auto affected = getAffectedSystems(failed_system);
    for (const auto& system : affected) {
        FailurePropagation dep_prop;
        dep_prop.initiating_system = failed_system;
        dep_prop.initiating_failure = "System failure";
        dep_prop.affected_systems = {system};
        dep_prop.propagation_path = {"Dependency loss"};
        dep_prop.worst_case_effect = safety::FailureConditionCategory::MAJOR;
        dep_prop.propagation_time_s = 1.0;
        propagations.push_back(dep_prop);
    }
    
    return propagations;
}

std::vector<std::string> SystemIntegrationMonitor::getAffectedSystems(
    const std::string& failed_system) const {
    
    return findDependentSystems(failed_system);
}

safety::FailureConditionCategory SystemIntegrationMonitor::assessIntegratedFailureEffect(
    const std::vector<std::string>& failed_systems) const {
    
    // Assess worst-case effect of multiple system failures
    safety::FailureConditionCategory worst_effect = safety::FailureConditionCategory::NO_SAFETY_EFFECT;
    
    // Check for catastrophic combinations
    bool has_flight_controls = std::find(failed_systems.begin(), failed_systems.end(), 
                                        "Flight_Controls") != failed_systems.end();
    bool has_all_hydraulics = std::find(failed_systems.begin(), failed_systems.end(), 
                                       "Hydraulic_System") != failed_systems.end();
    bool has_all_electrics = std::find(failed_systems.begin(), failed_systems.end(), 
                                      "Electrical_System") != failed_systems.end();
    
    if (has_flight_controls && (has_all_hydraulics || has_all_electrics)) {
        return safety::FailureConditionCategory::CATASTROPHIC;
    }
    
    // Check for hazardous combinations
    if (has_all_hydraulics || has_all_electrics) {
        worst_effect = safety::FailureConditionCategory::HAZARDOUS;
    }
    
    // Check individual system criticality
    for (const auto& system : failed_systems) {
        for (const auto& dep : dependencies_) {
            if (dep.source_system == system && dep.is_critical) {
                if (dep.impact_if_lost < worst_effect) {
                    worst_effect = dep.impact_if_lost;
                }
            }
        }
    }
    
    return worst_effect;
}

bool SystemIntegrationMonitor::requestPowerForAutopilot(double required_kw) {
    if (!electrical_system_) {
        Logger::error("No electrical system registered");
        return false;
    }
    
    // Check if power is available
    if (!checkResourceAvailability("Autopilot", required_kw, 0)) {
        // Try load shedding
        if (shedNonEssentialLoads()) {
            // Re-check after shedding
            return checkResourceAvailability("Autopilot", required_kw, 0);
        }
        return false;
    }
    
    Logger::info("Allocated " + std::to_string(required_kw) + " kW for autopilot");
    return true;
}

bool SystemIntegrationMonitor::requestHydraulicPressure(HydraulicSystem system, double required_psi) {
    if (!hydraulic_system_) {
        Logger::error("No hydraulic system registered");
        return false;
    }
    
    auto pressure = hydraulic_system_->getSystemPressure();
    if (pressure.supply_pressure_psi >= required_psi) {
        return true;
    }
    
    // Try to increase pressure by starting backup pump
    Logger::info("Starting backup hydraulic pump for system " + std::to_string(static_cast<int>(system)));
    return hydraulic_system_->startPump(2);  // Backup pump
}

bool SystemIntegrationMonitor::coordinateEmergencyResponse() {
    Logger::warning("Coordinating emergency response across all systems");
    
    bool success = true;
    
    // Electrical emergency configuration
    if (electrical_system_) {
        success &= electrical_system_->activateEmergencyConfiguration();
    }
    
    // Hydraulic emergency mode
    if (hydraulic_system_) {
        success &= hydraulic_system_->activateEmergencyMode();
    }
    
    // Notify all callbacks
    notifySystemFailure("Integrated_Systems", "Emergency response activated");
    
    return success;
}

bool SystemIntegrationMonitor::reconfigureForFailure(const std::string& failed_system) {
    Logger::info("Reconfiguring systems due to failure of: " + failed_system);
    
    // Get affected systems
    auto affected = getAffectedSystems(failed_system);
    
    // Activate backups where available
    bool success = activateBackupSystems();
    
    // Shed loads if needed
    if (failed_system == "Electrical_System" || failed_system == "Engine_System") {
        success &= shedNonEssentialLoads();
    }
    
    // Update system health
    updateSystemHealth();
    
    return success;
}

bool SystemIntegrationMonitor::activateBackupSystems() {
    bool success = true;
    
    // Activate electrical backups
    if (electrical_system_) {
        auto health = electrical_system_->getHealthStatus();
        if (!health.normal_configuration) {
            Logger::info("Activating battery backup power");
            success &= electrical_system_->activateBatteryOnly();
        }
    }
    
    // Activate hydraulic backups
    if (hydraulic_system_) {
        if (!hydraulic_system_->isPressureNormal()) {
            Logger::info("Activating emergency hydraulic pumps");
            success &= hydraulic_system_->activateEmergencyMode();
        }
    }
    
    return success;
}

bool SystemIntegrationMonitor::shedNonEssentialLoads() {
    if (!electrical_system_) {
        return false;
    }
    
    Logger::info("Shedding non-essential electrical loads");
    
    // Request 20% load reduction
    auto allocation = getCurrentResourceAllocation();
    double reduction_needed = allocation.total_power_consumed_kw * 0.2;
    
    return electrical_system_->performAutoLoadShedding(reduction_needed);
}

void SystemIntegrationMonitor::registerSystemFailureCallback(SystemFailureCallback callback) {
    failure_callbacks_.push_back(callback);
}

void SystemIntegrationMonitor::registerResourceWarningCallback(ResourceWarningCallback callback) {
    resource_callbacks_.push_back(callback);
}

// Private helper methods
void SystemIntegrationMonitor::updateSystemHealth() const {
    auto now = std::chrono::steady_clock::now();
    auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(now - last_update_);
    
    // Update every 100ms
    if (elapsed.count() < 100) {
        return;
    }
    
    last_update_ = now;
    
    // Check electrical health
    if (electrical_system_) {
        system_health_cache_["Electrical_System"] = checkElectricalHealth() ? 
            SystemHealthStatus::NORMAL : SystemHealthStatus::DEGRADED;
    }
    
    // Check hydraulic health
    if (hydraulic_system_) {
        system_health_cache_["Hydraulic_System"] = checkHydraulicHealth() ? 
            SystemHealthStatus::NORMAL : SystemHealthStatus::DEGRADED;
    }
    
    // Check engine health
    if (engine_system_) {
        system_health_cache_["Engine_System"] = checkEngineHealth() ? 
            SystemHealthStatus::NORMAL : SystemHealthStatus::DEGRADED;
    }
    
    // Check autopilot health (simplified)
    system_health_cache_["Autopilot"] = SystemHealthStatus::NORMAL;
    
    // Check for cascading failures
    for (const auto& [system, deps] : dependency_graph_) {
        bool has_failed_dependency = false;
        for (const auto& dep : deps) {
            if (system_health_cache_[dep] == SystemHealthStatus::FAILED) {
                has_failed_dependency = true;
                break;
            }
        }
        
        if (has_failed_dependency && system_health_cache_[system] == SystemHealthStatus::NORMAL) {
            system_health_cache_[system] = SystemHealthStatus::DEGRADED;
        }
    }
}

void SystemIntegrationMonitor::buildDependencyGraph() {
    dependency_graph_.clear();
    
    for (const auto& dep : dependencies_) {
        dependency_graph_[dep.target_system].push_back(dep.source_system);
    }
}

std::vector<std::string> SystemIntegrationMonitor::findDependentSystems(const std::string& system) const {
    std::vector<std::string> dependents;
    
    for (const auto& [target, sources] : dependency_graph_) {
        if (std::find(sources.begin(), sources.end(), system) != sources.end()) {
            dependents.push_back(target);
        }
    }
    
    return dependents;
}

bool SystemIntegrationMonitor::checkElectricalHealth() const {
    if (!electrical_system_) return false;
    
    auto health = electrical_system_->getHealthStatus();
    return health.all_essential_buses_powered && health.active_faults == 0;
}

bool SystemIntegrationMonitor::checkHydraulicHealth() const {
    if (!hydraulic_system_) return false;
    
    auto health = hydraulic_system_->getHealthStatus();
    return health.pressure_normal && health.system_available;
}

bool SystemIntegrationMonitor::checkEngineHealth() const {
    if (!engine_system_) return false;
    
    // Check if at least one engine is running
    for (int i = 1; i <= 2; i++) {
        auto engine_data = engine_system_->getEngineData(i);
        if (engine_data.is_running && engine_data.health_status == EngineHealthStatus::NORMAL) {
            return true;
        }
    }
    
    return false;
}

void SystemIntegrationMonitor::notifySystemFailure(const std::string& system, const std::string& failure) {
    for (const auto& callback : failure_callbacks_) {
        callback(system, failure);
    }
}

void SystemIntegrationMonitor::notifyResourceWarning(const std::string& resource, double margin) {
    for (const auto& callback : resource_callbacks_) {
        callback(resource, margin);
    }
}

// AutopilotInterfaceCoordinator implementation
AutopilotInterfaceCoordinator::AutopilotInterfaceCoordinator() {
    Logger::info("AutopilotInterfaceCoordinator initialized");
}

AutopilotInterfaceCoordinator::~AutopilotInterfaceCoordinator() {
}

void AutopilotInterfaceCoordinator::defineInterface(const InterfaceSpec& spec) {
    interfaces_.push_back(spec);
    
    // Initialize health monitoring
    InterfaceHealth health;
    health.interface_id = spec.interface_id;
    health.is_active = false;
    health.actual_rate_hz = 0;
    health.actual_latency_ms = 0;
    health.data_quality_percent = 0;
    health.last_update = std::chrono::steady_clock::now();
    
    interface_health_[spec.interface_id] = health;
    
    Logger::debug("Defined interface: " + spec.interface_id + " from " + 
                 spec.source_system + " to " + spec.target_system);
}

std::vector<AutopilotInterfaceCoordinator::InterfaceSpec> 
AutopilotInterfaceCoordinator::getInterfaces() const {
    return interfaces_;
}

std::vector<AutopilotInterfaceCoordinator::InterfaceSpec> 
AutopilotInterfaceCoordinator::getCriticalInterfaces() const {
    std::vector<InterfaceSpec> critical;
    for (const auto& spec : interfaces_) {
        if (spec.is_critical) {
            critical.push_back(spec);
        }
    }
    return critical;
}

AutopilotInterfaceCoordinator::InterfaceHealth 
AutopilotInterfaceCoordinator::getInterfaceHealth(const std::string& interface_id) const {
    auto it = interface_health_.find(interface_id);
    if (it != interface_health_.end()) {
        return it->second;
    }
    return InterfaceHealth{};
}

std::vector<AutopilotInterfaceCoordinator::InterfaceHealth> 
AutopilotInterfaceCoordinator::getAllInterfaceHealth() const {
    std::vector<InterfaceHealth> all_health;
    for (const auto& [id, health] : interface_health_) {
        all_health.push_back(health);
    }
    return all_health;
}

bool AutopilotInterfaceCoordinator::areAllCriticalInterfacesHealthy() const {
    for (const auto& spec : getCriticalInterfaces()) {
        auto health = getInterfaceHealth(spec.interface_id);
        if (!health.is_active || !health.active_faults.empty()) {
            return false;
        }
        
        // Check performance requirements
        if (health.actual_rate_hz < spec.update_rate_hz * 0.9 ||
            health.actual_latency_ms > spec.latency_max_ms * 1.1) {
            return false;
        }
    }
    
    return true;
}

bool AutopilotInterfaceCoordinator::validateSensorData(const AircraftState& state) const {
    // Validate sensor data ranges and consistency
    
    // Altitude checks
    if (state.altitude_ft < -1000 || state.altitude_ft > 60000) {
        Logger::warning("Invalid altitude: " + std::to_string(state.altitude_ft));
        return false;
    }
    
    // Airspeed checks
    if (state.indicated_airspeed_knots < 0 || state.indicated_airspeed_knots > 600) {
        Logger::warning("Invalid airspeed: " + std::to_string(state.indicated_airspeed_knots));
        return false;
    }
    
    // Attitude checks
    if (std::abs(state.roll_angle_deg) > 180 || 
        std::abs(state.pitch_angle_deg) > 90) {
        Logger::warning("Invalid attitude angles");
        return false;
    }
    
    // Cross-check consistency
    // Example: Ground speed should be reasonable given airspeed
    double max_wind = 200;  // knots
    if (std::abs(state.ground_speed_knots - state.true_airspeed_knots) > max_wind) {
        Logger::warning("Inconsistent speed data");
        return false;
    }
    
    return true;
}

bool AutopilotInterfaceCoordinator::validateActuatorCommands(const ActuatorCommands& commands) const {
    // Validate actuator command ranges
    
    // Elevator limits
    if (std::abs(commands.elevator_deflection_deg) > 30) {
        Logger::warning("Elevator command exceeds limits: " + 
                       std::to_string(commands.elevator_deflection_deg));
        return false;
    }
    
    // Aileron limits
    if (std::abs(commands.aileron_deflection_deg) > 25) {
        Logger::warning("Aileron command exceeds limits: " + 
                       std::to_string(commands.aileron_deflection_deg));
        return false;
    }
    
    // Rudder limits
    if (std::abs(commands.rudder_deflection_deg) > 30) {
        Logger::warning("Rudder command exceeds limits: " + 
                       std::to_string(commands.rudder_deflection_deg));
        return false;
    }
    
    // Rate limits (simplified)
    // In real implementation would check against previous commands
    double max_rate = 60.0;  // deg/s
    if (std::abs(commands.elevator_rate_deg_per_s) > max_rate ||
        std::abs(commands.aileron_rate_deg_per_s) > max_rate ||
        std::abs(commands.rudder_rate_deg_per_s) > max_rate) {
        Logger::warning("Actuator rate exceeds limits");
        return false;
    }
    
    return true;
}

bool AutopilotInterfaceCoordinator::validatePowerStatus() const {
    auto power_interface = getInterfaceHealth("PWR_STATUS");
    
    if (!power_interface.is_active) {
        return false;
    }
    
    return power_interface.data_quality_percent > 90.0;
}

bool AutopilotInterfaceCoordinator::validateHydraulicStatus() const {
    auto hyd_interface = getInterfaceHealth("HYD_STATUS");
    
    if (!hyd_interface.is_active) {
        return false;
    }
    
    return hyd_interface.data_quality_percent > 90.0;
}

bool AutopilotInterfaceCoordinator::verifyInterfaceRequirements() const {
    for (const auto& spec : interfaces_) {
        auto health = getInterfaceHealth(spec.interface_id);
        
        // Check update rate
        if (health.actual_rate_hz < spec.update_rate_hz * 0.95) {
            return false;
        }
        
        // Check latency
        if (health.actual_latency_ms > spec.latency_max_ms) {
            return false;
        }
        
        // Check data quality
        if (health.data_quality_percent < 95.0) {
            return false;
        }
    }
    
    return true;
}

std::vector<std::string> AutopilotInterfaceCoordinator::getInterfaceViolations() const {
    std::vector<std::string> violations;
    
    for (const auto& spec : interfaces_) {
        auto health = getInterfaceHealth(spec.interface_id);
        
        if (!health.is_active) {
            violations.push_back(spec.interface_id + ": Interface not active");
            continue;
        }
        
        if (health.actual_rate_hz < spec.update_rate_hz * 0.95) {
            violations.push_back(spec.interface_id + ": Update rate " + 
                               std::to_string(health.actual_rate_hz) + " Hz < required " + 
                               std::to_string(spec.update_rate_hz) + " Hz");
        }
        
        if (health.actual_latency_ms > spec.latency_max_ms) {
            violations.push_back(spec.interface_id + ": Latency " + 
                               std::to_string(health.actual_latency_ms) + " ms > max " + 
                               std::to_string(spec.latency_max_ms) + " ms");
        }
    }
    
    return violations;
}

void AutopilotInterfaceCoordinator::syncWithSSA(std::shared_ptr<safety::SystemSafetyAssessment> ssa) {
    if (!ssa) return;
    
    // Add interface requirements to SSA
    for (const auto& spec : interfaces_) {
        safety::InterfaceRequirement req;
        req.id = spec.interface_id;
        req.source_system = spec.source_system;
        req.target_system = spec.target_system;
        req.interface_type = spec.data_type;
        req.requirement_text = "Data rate >= " + std::to_string(spec.update_rate_hz) + 
                             " Hz, Latency <= " + std::to_string(spec.latency_max_ms) + " ms";
        req.verification_method = spec.validation_method;
        req.verified = verifyInterfaceRequirements();
        req.impact_if_failed = spec.is_critical ? 
            safety::FailureConditionCategory::HAZARDOUS : 
            safety::FailureConditionCategory::MAJOR;
        
        ssa->addInterfaceRequirement(req);
    }
    
    Logger::info("Synchronized " + std::to_string(interfaces_.size()) + " interfaces with SSA");
}

// Private helper methods
bool AutopilotInterfaceCoordinator::checkDataFreshness(const std::string& interface_id) const {
    auto health = getInterfaceHealth(interface_id);
    auto now = std::chrono::steady_clock::now();
    auto age = std::chrono::duration_cast<std::chrono::milliseconds>(now - health.last_update);
    
    // Data should be updated within 2x the expected period
    auto spec_it = std::find_if(interfaces_.begin(), interfaces_.end(),
                                [&](const InterfaceSpec& spec) { 
                                    return spec.interface_id == interface_id; 
                                });
    
    if (spec_it != interfaces_.end()) {
        double expected_period_ms = 1000.0 / spec_it->update_rate_hz;
        return age.count() < expected_period_ms * 2;
    }
    
    return false;
}

bool AutopilotInterfaceCoordinator::checkDataRate(const std::string& interface_id) const {
    auto health = getInterfaceHealth(interface_id);
    
    auto spec_it = std::find_if(interfaces_.begin(), interfaces_.end(),
                                [&](const InterfaceSpec& spec) { 
                                    return spec.interface_id == interface_id; 
                                });
    
    if (spec_it != interfaces_.end()) {
        return health.actual_rate_hz >= spec_it->update_rate_hz * 0.95;
    }
    
    return false;
}

bool AutopilotInterfaceCoordinator::checkDataQuality(const std::string& interface_id) const {
    auto health = getInterfaceHealth(interface_id);
    return health.data_quality_percent >= 95.0;
}

// SystemModeCompatibility implementation
void SystemModeCompatibility::defineModeRestriction(const ModeRestriction& restriction) {
    restrictions_.push_back(restriction);
}

std::vector<std::string> SystemModeCompatibility::getAvailableFunctions(
    AircraftMode mode,
    const IntegratedSystemStatus& system_status) const {
    
    std::vector<std::string> available;
    
    // Start with all functions
    std::vector<std::string> all_functions = {
        "Altitude_Hold", "Heading_Hold", "Speed_Hold", 
        "LNAV", "VNAV", "Approach", "Autoland", "Go_Around"
    };
    
    // Remove restricted functions
    auto restricted = getRestrictedFunctions(mode, system_status);
    
    for (const auto& func : all_functions) {
        if (std::find(restricted.begin(), restricted.end(), func) == restricted.end()) {
            available.push_back(func);
        }
    }
    
    return available;
}

std::vector<std::string> SystemModeCompatibility::getRestrictedFunctions(
    AircraftMode mode,
    const IntegratedSystemStatus& system_status) const {
    
    std::vector<std::string> restricted;
    
    for (const auto& restriction : restrictions_) {
        if (restriction.mode == mode) {
            // Check if required systems are available
            if (!checkSystemRequirements(restriction.required_systems, system_status)) {
                restricted.push_back(restriction.restricted_function);
            }
        }
    }
    
    return restricted;
}

bool SystemModeCompatibility::isAutopilotAllowedInMode(
    AircraftMode mode,
    const IntegratedSystemStatus& system_status) const {
    
    // Basic autopilot availability rules
    switch (mode) {
        case AircraftMode::GROUND:
        case AircraftMode::TAXI:
            return false;  // No autopilot on ground
            
        case AircraftMode::TAKEOFF:
            // Autopilot allowed above 400 ft AGL
            return system_status.autopilot_fully_operational;
            
        case AircraftMode::EMERGENCY:
            // Only if manual reversion available
            return system_status.manual_reversion_available;
            
        default:
            return system_status.autopilot_fully_operational;
    }
}

std::vector<std::string> SystemModeCompatibility::getModeTransitionRequirements(
    AircraftMode from,
    AircraftMode to) const {
    
    std::vector<std::string> requirements;
    
    // Example transition requirements
    if (from == AircraftMode::CRUISE && to == AircraftMode::APPROACH) {
        requirements.push_back("ILS frequency tuned");
        requirements.push_back("Approach mode armed");
        requirements.push_back("Landing gear hydraulics available");
    }
    
    if (to == AircraftMode::AUTOLAND) {
        requirements.push_back("Dual autopilot engaged");
        requirements.push_back("ILS signal valid");
        requirements.push_back("All hydraulic systems normal");
        requirements.push_back("Electrical system normal");
    }
    
    return requirements;
}

bool SystemModeCompatibility::checkSystemRequirements(
    const std::vector<std::string>& required_systems,
    const IntegratedSystemStatus& status) const {
    
    for (const auto& system : required_systems) {
        auto it = status.system_health.find(system);
        if (it == status.system_health.end() || 
            it->second != SystemHealthStatus::NORMAL) {
            return false;
        }
    }
    
    return true;
}

// IntegrationConfigurationFactory implementation
std::unique_ptr<SystemIntegrationMonitor> 
IntegrationConfigurationFactory::createStandardIntegration() {
    auto monitor = std::make_unique<SystemIntegrationMonitor>();
    
    defineStandardDependencies(*monitor);
    
    return monitor;
}

std::unique_ptr<SystemIntegrationMonitor> 
IntegrationConfigurationFactory::createMinimalIntegration() {
    auto monitor = std::make_unique<SystemIntegrationMonitor>();
    
    // Define only critical dependencies
    SystemDependency power_dep;
    power_dep.source_system = "Electrical_System";
    power_dep.target_system = "Autopilot";
    power_dep.type = DependencyType::POWER_SUPPLY;
    power_dep.is_critical = true;
    power_dep.description = "Essential bus power";
    power_dep.impact_if_lost = safety::FailureConditionCategory::HAZARDOUS;
    monitor->defineDependency(power_dep);
    
    SystemDependency hydraulic_dep;
    hydraulic_dep.source_system = "Hydraulic_System";
    hydraulic_dep.target_system = "Flight_Controls";
    hydraulic_dep.type = DependencyType::HYDRAULIC_PRESSURE;
    hydraulic_dep.is_critical = true;
    hydraulic_dep.description = "Control surface actuation";
    hydraulic_dep.impact_if_lost = safety::FailureConditionCategory::HAZARDOUS;
    monitor->defineDependency(hydraulic_dep);
    
    return monitor;
}

std::unique_ptr<SystemIntegrationMonitor> 
IntegrationConfigurationFactory::createFullIntegration(
    std::shared_ptr<HydraulicSystemCoordinator> hydraulic_coord,
    std::shared_ptr<ElectricalPowerManager> power_manager) {
    
    auto monitor = createStandardIntegration();
    
    // Register actual system interfaces
    // Note: Would need actual interface implementations
    
    return monitor;
}

void IntegrationConfigurationFactory::defineStandardDependencies(SystemIntegrationMonitor& monitor) {
    // Electrical dependencies
    SystemDependency ap_power;
    ap_power.source_system = "Electrical_System";
    ap_power.target_system = "Autopilot";
    ap_power.type = DependencyType::POWER_SUPPLY;
    ap_power.is_critical = true;
    ap_power.description = "Autopilot power supply";
    ap_power.impact_if_lost = safety::FailureConditionCategory::HAZARDOUS;
    monitor.defineDependency(ap_power);
    
    SystemDependency fcc_power;
    fcc_power.source_system = "Electrical_System";
    fcc_power.target_system = "Flight_Control_Computer";
    fcc_power.type = DependencyType::POWER_SUPPLY;
    fcc_power.is_critical = true;
    fcc_power.description = "FCC power supply";
    fcc_power.impact_if_lost = safety::FailureConditionCategory::CATASTROPHIC;
    monitor.defineDependency(fcc_power);
    
    // Hydraulic dependencies
    SystemDependency control_hydraulics;
    control_hydraulics.source_system = "Hydraulic_System";
    control_hydraulics.target_system = "Flight_Controls";
    control_hydraulics.type = DependencyType::HYDRAULIC_PRESSURE;
    control_hydraulics.is_critical = true;
    control_hydraulics.description = "Flight control actuation";
    control_hydraulics.impact_if_lost = safety::FailureConditionCategory::HAZARDOUS;
    monitor.defineDependency(control_hydraulics);
    
    // Data dependencies
    SystemDependency sensor_data;
    sensor_data.source_system = "Air_Data_System";
    sensor_data.target_system = "Autopilot";
    sensor_data.type = DependencyType::SENSOR_INPUT;
    sensor_data.is_critical = true;
    sensor_data.description = "Airspeed and altitude data";
    sensor_data.impact_if_lost = safety::FailureConditionCategory::HAZARDOUS;
    monitor.defineDependency(sensor_data);
    
    SystemDependency engine_data;
    engine_data.source_system = "Engine_System";
    engine_data.target_system = "Autopilot";
    engine_data.type = DependencyType::DATA_EXCHANGE;
    engine_data.is_critical = false;
    engine_data.description = "Engine parameters for autothrottle";
    engine_data.impact_if_lost = safety::FailureConditionCategory::MAJOR;
    monitor.defineDependency(engine_data);
    
    // Cooling dependencies
    SystemDependency avionics_cooling;
    avionics_cooling.source_system = "Environmental_System";
    avionics_cooling.target_system = "Autopilot";
    avionics_cooling.type = DependencyType::COOLING;
    avionics_cooling.is_critical = false;
    avionics_cooling.description = "Avionics bay cooling";
    avionics_cooling.impact_if_lost = safety::FailureConditionCategory::MAJOR;
    monitor.defineDependency(avionics_cooling);
}

void IntegrationConfigurationFactory::defineStandardInterfaces(AutopilotInterfaceCoordinator& coordinator) {
    // Air data interface
    AutopilotInterfaceCoordinator::InterfaceSpec air_data;
    air_data.interface_id = "AIR_DATA";
    air_data.source_system = "Air_Data_Computer";
    air_data.target_system = "Autopilot";
    air_data.data_type = "ARINC_429";
    air_data.update_rate_hz = 50;
    air_data.latency_max_ms = 20;
    air_data.is_critical = true;
    air_data.validation_method = "Checksum and range validation";
    coordinator.defineInterface(air_data);
    
    // Attitude interface
    AutopilotInterfaceCoordinator::InterfaceSpec attitude;
    attitude.interface_id = "ATTITUDE";
    attitude.source_system = "AHRS";
    attitude.target_system = "Autopilot";
    attitude.data_type = "ARINC_429";
    attitude.update_rate_hz = 100;
    attitude.latency_max_ms = 10;
    attitude.is_critical = true;
    attitude.validation_method = "Quaternion normalization check";
    coordinator.defineInterface(attitude);
    
    // FMS interface
    AutopilotInterfaceCoordinator::InterfaceSpec fms;
    fms.interface_id = "FMS_DATA";
    fms.source_system = "Flight_Management_System";
    fms.target_system = "Autopilot";
    fms.data_type = "ARINC_429";
    fms.update_rate_hz = 10;
    fms.latency_max_ms = 100;
    fms.is_critical = false;
    fms.validation_method = "Waypoint sequence validation";
    coordinator.defineInterface(fms);
    
    // Power status
    AutopilotInterfaceCoordinator::InterfaceSpec power;
    power.interface_id = "PWR_STATUS";
    power.source_system = "Electrical_System";
    power.target_system = "Autopilot";
    power.data_type = "Discrete";
    power.update_rate_hz = 10;
    power.latency_max_ms = 50;
    power.is_critical = true;
    power.validation_method = "Voltage range check";
    coordinator.defineInterface(power);
    
    // Hydraulic status
    AutopilotInterfaceCoordinator::InterfaceSpec hydraulic;
    hydraulic.interface_id = "HYD_STATUS";
    hydraulic.source_system = "Hydraulic_System";
    hydraulic.target_system = "Flight_Controls";
    hydraulic.data_type = "Analog";
    hydraulic.update_rate_hz = 20;
    hydraulic.latency_max_ms = 50;
    hydraulic.is_critical = true;
    hydraulic.validation_method = "Pressure range validation";
    coordinator.defineInterface(hydraulic);
}

void IntegrationConfigurationFactory::defineStandardModeRestrictions(SystemModeCompatibility& compatibility) {
    // Ground mode restrictions
    SystemModeCompatibility::ModeRestriction ground_restriction;
    ground_restriction.mode = SystemModeCompatibility::AircraftMode::GROUND;
    ground_restriction.restricted_function = "All_Autopilot_Functions";
    ground_restriction.reason = "Autopilot inhibited on ground";
    ground_restriction.required_systems = {};
    compatibility.defineModeRestriction(ground_restriction);
    
    // Takeoff restrictions
    SystemModeCompatibility::ModeRestriction takeoff_restriction;
    takeoff_restriction.mode = SystemModeCompatibility::AircraftMode::TAKEOFF;
    takeoff_restriction.restricted_function = "Autoland";
    takeoff_restriction.reason = "Autoland not available during takeoff";
    takeoff_restriction.required_systems = {};
    compatibility.defineModeRestriction(takeoff_restriction);
    
    // Approach restrictions
    SystemModeCompatibility::ModeRestriction approach_restriction;
    approach_restriction.mode = SystemModeCompatibility::AircraftMode::APPROACH;
    approach_restriction.restricted_function = "Go_Around";
    approach_restriction.reason = "Requires all hydraulics";
    approach_restriction.required_systems = {"Hydraulic_System", "Engine_System"};
    compatibility.defineModeRestriction(approach_restriction);
    
    // Emergency restrictions
    SystemModeCompatibility::ModeRestriction emergency_restriction;
    emergency_restriction.mode = SystemModeCompatibility::AircraftMode::EMERGENCY;
    emergency_restriction.restricted_function = "Autoland";
    emergency_restriction.reason = "Manual control preferred in emergency";
    emergency_restriction.required_systems = {};
    compatibility.defineModeRestriction(emergency_restriction);
}

} // namespace integration
} // namespace ap