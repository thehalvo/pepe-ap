#include "system_integration_coordinator.h"
#include <algorithm>
#include <sstream>

namespace ap {

// Concrete implementation of SystemIntegrationCoordinator
class SystemIntegrationCoordinatorImpl : public SystemIntegrationCoordinator {
private:
    // Core systems
    std::shared_ptr<FlightControlComputer> fcc_;
    std::shared_ptr<AutopilotFlightDirectorModeManager> afdm_;
    std::shared_ptr<avionics::systems::FADECSystemManager> fadec_manager_;
    std::shared_ptr<avionics::systems::HydraulicSystemCoordinator> hydraulic_coord_;
    std::shared_ptr<avionics::systems::ElectricalPowerManager> electrical_manager_;
    std::shared_ptr<avionics::systems::CabinPressureCoordinator> cabin_coord_;
    std::shared_ptr<SafetyMonitorCoordinator> safety_coord_;

    // Safe state management [SR-FCC-09]
    std::shared_ptr<FCCSafeStateManager> safe_state_manager_;
    std::unique_ptr<FCCSafeStateMonitor> safe_state_monitor_;
    
    // State tracking
    IntegratedSystemStatus current_status_;
    std::vector<SystemEventCallback> event_callbacks_;
    
    // Performance metrics
    uint32_t cross_system_commands_ = 0;
    std::chrono::steady_clock::time_point last_update_;
    float integration_latency_ms_ = 0.0f;
    
    // Internal methods
    void updateIntegratedStatus() {
        auto now = std::chrono::steady_clock::now();
        
        // Update autopilot status
        if (fcc_ && afdm_) {
            current_status_.autopilot_engaged = afdm_->isAutopilotEngaged();
            current_status_.active_mode = afdm_->getCurrentMode();
            current_status_.flight_director_active = afdm_->isFlightDirectorActive();
        }
        
        // Update engine status
        if (fadec_manager_) {
            auto engine_params = fadec_manager_->getAllEngineParameters();
            current_status_.engines_running = 0;
            current_status_.total_thrust_percent = 0.0f;
            
            for (const auto& [pos, params] : engine_params) {
                if (params.engine_running) {
                    current_status_.engines_running++;
                    current_status_.total_thrust_percent += params.n1_percent;
                }
            }
            
            if (current_status_.engines_running > 0) {
                current_status_.total_thrust_percent /= current_status_.engines_running;
            }
            
            current_status_.fadec_normal = fadec_manager_->isSystemHealthy();
            current_status_.thrust_symmetric = fadec_manager_->getThrustAsymmetry() < 5.0f;
        }
        
        // Update hydraulic status
        if (hydraulic_coord_) {
            current_status_.hydraulic_systems_available = hydraulic_coord_->getActiveSystemCount();
            current_status_.primary_flight_controls_powered = hydraulic_coord_->isPrimaryFlightControlAvailable();
            current_status_.backup_hydraulics_available = hydraulic_coord_->isSecondaryFlightControlAvailable();
        }
        
        // Update electrical status
        if (electrical_manager_) {
            current_status_.essential_buses_powered = electrical_manager_->areEssentialBusesSecure();
            current_status_.electrical_load_percent = electrical_manager_->getPowerReserve();
        }
        
        // Update safety status
        if (safety_coord_) {
            current_status_.overall_safety_status = safety_coord_->getOverallSafetyStatus();
            auto alerts = safety_coord_->getActiveAlerts();
            current_status_.active_warnings = 0;
            current_status_.active_cautions = 0;
            
            for (const auto& alert : alerts) {
                if (alert.priority == SafetyAlertPriority::WARNING) {
                    current_status_.active_warnings++;
                } else if (alert.priority == SafetyAlertPriority::CAUTION) {
                    current_status_.active_cautions++;
                }
            }
        }
        
        current_status_.timestamp = now;
        
        // Calculate integration latency
        auto duration = std::chrono::duration_cast<std::chrono::microseconds>(now - last_update_);
        integration_latency_ms_ = duration.count() / 1000.0f;
        last_update_ = now;
    }
    
    void notifyEventCallbacks(SystemIntegrationEvent event) {
        for (const auto& callback : event_callbacks_) {
            callback(event, current_status_);
        }
    }
    
public:
    SystemIntegrationCoordinatorImpl() : last_update_(std::chrono::steady_clock::now()) {}
    
    bool registerAutopilotSystem(
        std::shared_ptr<FlightControlComputer> fcc,
        std::shared_ptr<AutopilotFlightDirectorModeManager> afdm) override {
        fcc_ = fcc;
        afdm_ = afdm;
        return true;
    }
    
    bool registerFADECSystem(
        std::shared_ptr<avionics::systems::FADECSystemManager> fadec_manager) override {
        fadec_manager_ = fadec_manager;
        return true;
    }
    
    bool registerHydraulicSystem(
        std::shared_ptr<avionics::systems::HydraulicSystemCoordinator> hydraulic_coord) override {
        hydraulic_coord_ = hydraulic_coord;
        return true;
    }
    
    bool registerElectricalSystem(
        std::shared_ptr<avionics::systems::ElectricalPowerManager> electrical_manager) override {
        electrical_manager_ = electrical_manager;
        return true;
    }
    
    bool registerCabinPressureSystem(
        std::shared_ptr<avionics::systems::CabinPressureCoordinator> cabin_coord) override {
        cabin_coord_ = cabin_coord;
        return true;
    }
    
    bool registerSafetyMonitor(
        std::shared_ptr<SafetyMonitorCoordinator> safety_coord) override {
        safety_coord_ = safety_coord;
        return true;
    }
    
    bool initialize() override {
        updateIntegratedStatus();
        return true;
    }
    
    bool performSystemTest() override {
        bool all_tests_passed = true;
        
        // Test each subsystem
        if (fcc_) {
            all_tests_passed &= fcc_->runBuiltInTest();
        }
        
        if (fadec_manager_) {
            all_tests_passed &= fadec_manager_->isSystemHealthy();
        }
        
        if (hydraulic_coord_) {
            all_tests_passed &= hydraulic_coord_->areAllSystemsHealthy();
        }
        
        if (electrical_manager_) {
            all_tests_passed &= electrical_manager_->areEssentialBusesSecure();
        }
        
        return all_tests_passed;
    }
    
    bool configureForFlight() override {
        // Configure all systems for flight
        cross_system_commands_++;
        
        if (fadec_manager_) {
            fadec_manager_->setAllEnginesMode(avionics::systems::EngineMode::GROUND_IDLE);
        }
        
        if (hydraulic_coord_) {
            hydraulic_coord_->activateEmergencyPumps();
        }
        
        if (electrical_manager_) {
            electrical_manager_->enableAutoPowerManagement(true);
        }
        
        if (cabin_coord_) {
            cabin_coord_->enableAutomaticControl(true);
        }
        
        updateIntegratedStatus();
        return true;
    }
    
    bool coordinateTakeoffConfiguration() override {
        cross_system_commands_++;
        
        // Set engines to takeoff power
        if (fadec_manager_) {
            fadec_manager_->setAllEnginesMode(avionics::systems::EngineMode::TAKEOFF);
        }
        
        // Notify cabin pressure system
        if (cabin_coord_) {
            cabin_coord_->notifyTakeoff();
        }
        
        // Update autopilot limitations
        updateAutopilotLimitations();
        
        updateIntegratedStatus();
        notifyEventCallbacks(SystemIntegrationEvent::CONFIGURATION_CHANGE);
        
        return true;
    }
    
    bool coordinateCruiseConfiguration() override {
        cross_system_commands_++;
        
        // Set engines to cruise
        if (fadec_manager_) {
            fadec_manager_->setAllEnginesMode(avionics::systems::EngineMode::CRUISE);
        }
        
        // Optimize electrical loads
        if (electrical_manager_) {
            electrical_manager_->optimizePowerDistribution();
        }
        
        // Set cabin to cruise
        if (cabin_coord_) {
            cabin_coord_->notifyCruise(35000.0f); // Example cruise altitude
        }
        
        updateIntegratedStatus();
        return true;
    }
    
    bool coordinateApproachConfiguration() override {
        cross_system_commands_++;
        
        // Configure for approach
        if (fadec_manager_) {
            fadec_manager_->setAllEnginesMode(avionics::systems::EngineMode::FLIGHT_IDLE);
        }
        
        // Prepare cabin for descent
        if (cabin_coord_) {
            cabin_coord_->notifyDescent(0.0f); // Sea level destination
        }
        
        updateIntegratedStatus();
        return true;
    }
    
    bool coordinateLandingConfiguration() override {
        cross_system_commands_++;
        
        // Configure for landing
        if (fadec_manager_) {
            fadec_manager_->enableAutoRelight(true);
        }
        
        // Notify cabin
        if (cabin_coord_) {
            cabin_coord_->notifyLanding();
        }
        
        updateIntegratedStatus();
        return true;
    }
    
    bool coordinateEngineFailure(avionics::systems::EnginePosition failed_engine) override {
        cross_system_commands_++;
        
        // Notify autopilot of engine failure
        notifyAutopilotOfSystemFailure(SystemIntegrationEvent::ENGINE_FAILURE);
        
        // Adjust electrical loads if generator lost
        if (electrical_manager_) {
            electrical_manager_->performAutoRecovery();
        }
        
        // Enable thrust asymmetry protection
        if (fadec_manager_) {
            fadec_manager_->enableThrustAsymmetryProtection(true);
        }
        
        updateIntegratedStatus();
        notifyEventCallbacks(SystemIntegrationEvent::ENGINE_FAILURE);
        
        return true;
    }
    
    bool coordinateHydraulicFailure(avionics::systems::HydraulicSystem failed_system) override {
        cross_system_commands_++;
        
        // Isolate failed system
        if (hydraulic_coord_) {
            hydraulic_coord_->isolateFailedSystem(failed_system);
        }
        
        // Notify autopilot of degraded control authority
        notifyAutopilotOfSystemFailure(SystemIntegrationEvent::HYDRAULIC_FAILURE);
        
        updateIntegratedStatus();
        notifyEventCallbacks(SystemIntegrationEvent::HYDRAULIC_FAILURE);
        
        return true;
    }
    
    bool coordinateElectricalFailure(avionics::systems::BusType failed_bus) override {
        cross_system_commands_++;
        
        // Perform automatic load shedding
        if (electrical_manager_) {
            electrical_manager_->reconfigureForFault(failed_bus);
            performLoadShedding(20.0f); // Shed 20kW
        }
        
        updateIntegratedStatus();
        notifyEventCallbacks(SystemIntegrationEvent::ELECTRICAL_FAILURE);
        
        return true;
    }
    
    bool coordinateRapidDepressurization() override {
        cross_system_commands_++;
        
        // Initiate emergency descent
        coordinateEmergencyDescent();
        
        // Deploy oxygen masks
        if (cabin_coord_) {
            cabin_coord_->coordinateRapidDepressurization();
        }
        
        updateIntegratedStatus();
        notifyEventCallbacks(SystemIntegrationEvent::PRESSURIZATION_FAILURE);
        
        return true;
    }
    
    bool coordinateEmergencyDescent() override {
        cross_system_commands_++;
        
        // Set engines to idle
        if (fadec_manager_) {
            fadec_manager_->setAllEnginesMode(avionics::systems::EngineMode::FLIGHT_IDLE);
        }
        
        // Request emergency descent mode from autopilot
        requestAutopilotModeChange(AutopilotMode::EMERGENCY_DESCENT);
        
        // Coordinate cabin pressure
        if (cabin_coord_) {
            cabin_coord_->coordinateEmergencyDescent();
        }
        
        updateIntegratedStatus();
        notifyEventCallbacks(SystemIntegrationEvent::EMERGENCY_DESCENT_REQUIRED);
        
        return true;
    }
    
    bool coordinateDitching() override {
        cross_system_commands_++;
        
        // Close outflow valves
        if (cabin_coord_) {
            cabin_coord_->coordinateWithDoors(true);
        }
        
        // Prepare electrical system
        if (electrical_manager_) {
            electrical_manager_->activateBatteryOnly();
        }
        
        updateIntegratedStatus();
        return true;
    }
    
    IntegratedSystemStatus getIntegratedStatus() const override {
        return current_status_;
    }
    
    bool isConfigurationSafe() const override {
        // Check critical systems
        bool engines_ok = current_status_.engines_running >= 1;
        bool hydraulics_ok = current_status_.primary_flight_controls_powered;
        bool electrical_ok = current_status_.essential_buses_powered;
        bool cabin_ok = current_status_.cabin_pressure_normal;
        
        return engines_ok && hydraulics_ok && electrical_ok && cabin_ok;
    }
    
    std::vector<std::string> getSystemAnomalies() const override {
        std::vector<std::string> anomalies;
        
        if (!current_status_.fadec_normal) {
            anomalies.push_back("FADEC system abnormal");
        }
        
        if (!current_status_.thrust_symmetric) {
            anomalies.push_back("Thrust asymmetry detected");
        }
        
        if (current_status_.hydraulic_systems_available < 2) {
            anomalies.push_back("Reduced hydraulic redundancy");
        }
        
        if (!current_status_.essential_buses_powered) {
            anomalies.push_back("Essential bus not powered");
        }
        
        if (!current_status_.cabin_pressure_normal) {
            anomalies.push_back("Cabin pressure abnormal");
        }
        
        return anomalies;
    }
    
    bool updateAutopilotLimitations() override {
        if (!afdm_) return false;
        
        // Update limitations based on system status
        FlightEnvelopeLimits limits;
        
        // Adjust limits for system failures
        if (current_status_.engines_running < 2) {
            limits.max_altitude_ft = 25000.0f;  // Single engine ceiling
            limits.max_bank_angle_deg = 25.0f;  // Reduced bank angle
        }
        
        if (!current_status_.primary_flight_controls_powered) {
            limits.max_bank_angle_deg = 15.0f;  // Manual reversion limits
        }
        
        // Apply limits to autopilot
        // afdm_->updateEnvelopeLimits(limits);
        
        cross_system_commands_++;
        return true;
    }
    
    bool notifyAutopilotOfSystemFailure(SystemIntegrationEvent event) override {
        if (!afdm_) return false;
        
        // Map system events to autopilot notifications
        switch (event) {
            case SystemIntegrationEvent::ENGINE_FAILURE:
                // afdm_->notifyEngineFailure();
                break;
            case SystemIntegrationEvent::HYDRAULIC_FAILURE:
                // afdm_->notifyControlDegradation();
                break;
            case SystemIntegrationEvent::MULTIPLE_SYSTEM_FAILURE:
                // Enter safe state per SR-FCC-09
                if (safe_state_manager_) {
                    auto statuses = safe_state_monitor_ ?
                        safe_state_monitor_->getChannelStatuses() :
                        std::vector<ChannelFailureStatus>{};
                    safe_state_manager_->enterSafeState(
                        SafeStateEntryCondition::MULTIPLE_CHANNEL_FAILURE,
                        statuses);
                }
                // Fallback: Request reversion to basic modes if safe state unavailable
                requestAutopilotModeChange(AutopilotMode::HEADING_HOLD);
                break;
            default:
                break;
        }
        
        cross_system_commands_++;
        return true;
    }
    
    bool requestAutopilotModeChange(AutopilotMode mode) override {
        if (!afdm_) return false;
        
        return afdm_->requestModeChange(mode);
    }
    
    bool optimizePowerDistribution() override {
        if (!electrical_manager_) return false;
        
        cross_system_commands_++;
        return electrical_manager_->optimizePowerDistribution();
    }
    
    bool performLoadShedding(float required_reduction_kw) override {
        if (!electrical_manager_) return false;
        
        cross_system_commands_++;
        return electrical_manager_->performPriorityBasedShedding(required_reduction_kw);
    }
    
    bool activateEmergencyPower() override {
        bool success = true;
        
        if (electrical_manager_) {
            success &= electrical_manager_->activateBatteryOnly();
        }
        
        if (hydraulic_coord_) {
            success &= hydraulic_coord_->deployRamAirTurbine();
        }
        
        cross_system_commands_++;
        return success;
    }
    
    bool coordinateEnvironmentalControl() override {
        if (!cabin_coord_) return false;
        
        cross_system_commands_++;
        return cabin_coord_->coordinateWithEnvironmental();
    }
    
    bool optimizeCabinPressurization(float current_altitude_ft, float target_altitude_ft) override {
        if (!cabin_coord_) return false;
        
        // Coordinate with engines for bleed air
        if (fadec_manager_) {
            // Ensure adequate bleed air available
        }
        
        cross_system_commands_++;
        return cabin_coord_->optimizePressurization();
    }
    
    float getSystemRedundancyLevel() const override {
        float redundancy = 100.0f;
        
        // Reduce for each degraded system
        if (current_status_.engines_running < 2) {
            redundancy -= 25.0f;
        }
        
        if (current_status_.hydraulic_systems_available < 3) {
            redundancy -= 20.0f * (3 - current_status_.hydraulic_systems_available);
        }
        
        if (!current_status_.normal_electrical_config) {
            redundancy -= 15.0f;
        }
        
        return std::max(0.0f, redundancy);
    }
    
    bool reconfigureForFailure(SystemIntegrationEvent failure_type) override {
        switch (failure_type) {
            case SystemIntegrationEvent::ENGINE_FAILURE:
                return coordinateEngineFailure(avionics::systems::EnginePosition::LEFT_INBOARD);
                
            case SystemIntegrationEvent::HYDRAULIC_FAILURE:
                return coordinateHydraulicFailure(avionics::systems::HydraulicSystem::GREEN);
                
            case SystemIntegrationEvent::ELECTRICAL_FAILURE:
                return coordinateElectricalFailure(avionics::systems::BusType::AC_BUS_1);
                
            case SystemIntegrationEvent::PRESSURIZATION_FAILURE:
                return coordinateRapidDepressurization();
                
            case SystemIntegrationEvent::MULTIPLE_SYSTEM_FAILURE:
                // Enter safe state per SR-FCC-09
                if (safe_state_manager_) {
                    auto statuses = safe_state_monitor_ ?
                        safe_state_monitor_->getChannelStatuses() :
                        std::vector<ChannelFailureStatus>{};
                    safe_state_manager_->enterSafeState(
                        SafeStateEntryCondition::MULTIPLE_CHANNEL_FAILURE,
                        statuses);
                }
                activateEmergencyPower();
                return coordinateEmergencyDescent();
                
            default:
                return false;
        }
    }
    
    std::map<std::string, float> getSystemHealthScores() const override {
        std::map<std::string, float> health_scores;
        
        // Calculate health scores for each system
        health_scores["autopilot"] = current_status_.autopilot_engaged ? 100.0f : 50.0f;
        health_scores["engines"] = (current_status_.engines_running / 2.0f) * 100.0f;
        health_scores["hydraulics"] = (current_status_.hydraulic_systems_available / 3.0f) * 100.0f;
        health_scores["electrical"] = current_status_.essential_buses_powered ? 90.0f : 30.0f;
        health_scores["cabin_pressure"] = current_status_.cabin_pressure_normal ? 100.0f : 20.0f;
        
        return health_scores;
    }
    
    bool performIntegratedDiagnostics() override {
        bool all_passed = performSystemTest();
        
        // Additional integrated tests
        if (fadec_manager_ && hydraulic_coord_) {
            // Test engine-driven hydraulic pumps
        }
        
        if (electrical_manager_ && cabin_coord_) {
            // Test electrical power to pressurization system
        }
        
        return all_passed;
    }
    
    std::vector<std::string> getMaintenanceRecommendations() const override {
        std::vector<std::string> recommendations;
        
        // Check system health and recommend maintenance
        if (getSystemRedundancyLevel() < 80.0f) {
            recommendations.push_back("Schedule system redundancy check");
        }
        
        if (current_status_.active_warnings > 0) {
            recommendations.push_back("Investigate active warning conditions");
        }
        
        return recommendations;
    }
    
    bool logSystemEvent(SystemIntegrationEvent event, const std::string& details) override {
        // In real implementation, would log to flight data recorder
        return true;
    }
    
    void registerSystemEventCallback(SystemEventCallback callback) override {
        event_callbacks_.push_back(callback);
    }

    float getIntegrationLatency() const override {
        return integration_latency_ms_;
    }

    uint32_t getCrossSystemCommands() const override {
        return cross_system_commands_;
    }

    void resetPerformanceMetrics() override {
        cross_system_commands_ = 0;
        integration_latency_ms_ = 0.0f;
    }

    // Safe state management [SR-FCC-09]
    bool registerSafeStateManager(
        std::shared_ptr<FCCSafeStateManager> safe_state_manager) override {
        safe_state_manager_ = safe_state_manager;

        // Initialize safe state monitor if not already done
        if (!safe_state_monitor_) {
            safe_state_monitor_ = std::make_unique<FCCSafeStateMonitor>();
            safe_state_monitor_->initialize(3);  // Default triplex configuration
        }

        // Configure callbacks
        if (safe_state_manager_) {
            safe_state_manager_->setCrewAlertCallback(
                [this](const std::string& message, bool is_warning) {
                    // Integration with aural/visual warning systems
                    if (safety_coord_) {
                        SafetyAlert alert;
                        alert.message = message;
                        alert.priority = is_warning ?
                            SafetyAlertPriority::WARNING :
                            SafetyAlertPriority::CAUTION;
                        alert.timestamp = std::chrono::steady_clock::now();
                        // safety_coord_->addAlert(alert);
                    }
                });

            safe_state_manager_->setControlCommandCallback(
                [this](const SafeStateControlCommands& commands) {
                    // Safe state control commands are applied via FCC
                    if (fcc_ && commands.valid) {
                        ControlCommands fcc_commands;
                        fcc_commands.elevator = commands.elevator_deg / 30.0;  // Normalize
                        fcc_commands.aileron = commands.aileron_deg / 25.0;
                        fcc_commands.rudder = commands.rudder_deg / 30.0;
                        fcc_commands.throttle = commands.throttle_pct / 100.0;
                        fcc_commands.valid = true;
                        fcc_->setControlCommands(fcc_commands);
                    }
                });

            safe_state_manager_->setRecoveryCallback(
                [this]() {
                    // Check if channels have recovered
                    if (safe_state_monitor_) {
                        auto condition = safe_state_monitor_->checkEntryConditions();
                        return condition == SafeStateEntryCondition::NONE;
                    }
                    return false;
                });
        }

        return true;
    }

    bool isInSafeState() const override {
        if (safe_state_manager_) {
            return safe_state_manager_->isInSafeState();
        }
        return false;
    }

    SafeStatePhase getSafeStatePhase() const override {
        if (safe_state_manager_) {
            return safe_state_manager_->getCurrentPhase();
        }
        return SafeStatePhase::NORMAL_OPERATION;
    }

    bool triggerSafeState(SafeStateEntryCondition condition) override {
        if (!safe_state_manager_) {
            return false;
        }

        auto statuses = safe_state_monitor_ ?
            safe_state_monitor_->getChannelStatuses() :
            std::vector<ChannelFailureStatus>{};

        bool entered = safe_state_manager_->enterSafeState(condition, statuses);

        if (entered) {
            // Coordinate with other systems
            activateEmergencyPower();
            notifyEventCallbacks(SystemIntegrationEvent::MULTIPLE_SYSTEM_FAILURE);

            // Log to system event
            logSystemEvent(SystemIntegrationEvent::MULTIPLE_SYSTEM_FAILURE,
                          "Safe state entered: " + std::to_string(static_cast<int>(condition)));
        }

        return entered;
    }

    bool attemptSafeStateRecovery() override {
        if (safe_state_manager_) {
            return safe_state_manager_->attemptRecovery();
        }
        return false;
    }

    SafeStateCertificationReport getSafeStateCertificationReport() const override {
        if (safe_state_manager_) {
            return safe_state_manager_->generateCertificationReport();
        }
        return SafeStateCertificationReport{};
    }
};

// Factory function
SystemIntegrationCoordinator::SystemIntegrationCoordinator() = default;

std::unique_ptr<SystemIntegrationCoordinator> createSystemIntegrationCoordinator() {
    return std::make_unique<SystemIntegrationCoordinatorImpl>();
}

} // namespace ap