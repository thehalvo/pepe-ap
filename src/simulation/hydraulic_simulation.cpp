#include "hydraulic_system_interface.h"
#include <random>
#include <cmath>
#include <algorithm>

namespace avionics {
namespace systems {
namespace simulation {

class HydraulicSystemSimulation : public HydraulicSystemInterface {
private:
    HydraulicSystemConfig config_;
    SystemPressure pressure_;
    std::vector<HydraulicPump> pumps_;
    HydraulicReservoir reservoir_;
    std::vector<ActuatorStatus> actuators_;
    std::vector<ValveStatus> valves_;
    HydraulicHealthStatus health_;
    HydraulicPerformanceMetrics metrics_;
    
    bool initialized_ = false;
    bool system_active_ = false;
    float current_pressure_ = 0.0f;
    float reservoir_level_ = 95.0f;
    
    std::vector<PressureCallback> pressure_callbacks_;
    std::vector<FaultCallback> fault_callbacks_;
    std::vector<StatusCallback> status_callbacks_;
    
    std::mt19937 rng_{std::random_device{}()};
    std::normal_distribution<float> noise_{0.0f, 2.0f};
    std::normal_distribution<float> small_noise_{0.0f, 0.5f};
    
    void updateSystemModel() {
        auto now = std::chrono::steady_clock::now();
        
        // Update system pressure based on pump status
        float target_pressure = 0.0f;
        int running_pumps = 0;
        
        for (auto& pump : pumps_) {
            if (pump.is_running) {
                running_pumps++;
                target_pressure = config_.normal_pressure_psi;
            }
        }
        
        // Simple pressure dynamics
        if (running_pumps > 0) {
            current_pressure_ += (target_pressure - current_pressure_) * 0.1f;
        } else {
            current_pressure_ *= 0.95f;  // Pressure decay
        }
        
        // Add noise
        current_pressure_ = std::max(0.0f, current_pressure_ + noise_(rng_));
        
        // Update pressure structure
        pressure_.system = config_.system;
        pressure_.supply_pressure_psi = current_pressure_;
        pressure_.return_pressure_psi = current_pressure_ * 0.1f;
        pressure_.accumulator_pressure_psi = current_pressure_ * 0.9f;
        pressure_.filter_delta_p_psi = 2.0f + small_noise_(rng_);
        pressure_.pressure_normal = (current_pressure_ > config_.min_pressure_psi && 
                                   current_pressure_ < config_.max_pressure_psi);
        pressure_.low_pressure_warning = current_pressure_ < config_.min_pressure_psi;
        pressure_.high_pressure_warning = current_pressure_ > config_.max_pressure_psi;
        pressure_.filter_clog_warning = pressure_.filter_delta_p_psi > config_.filter_clog_threshold_psi;
        pressure_.timestamp = now;
        
        // Update reservoir
        reservoir_.level_percent = reservoir_level_ + small_noise_(rng_);
        reservoir_.temperature_celsius = 50.0f + small_noise_(rng_) * 5.0f;
        reservoir_.pressure_psi = 50.0f + small_noise_(rng_);
        reservoir_.low_level_warning = reservoir_.level_percent < config_.low_level_threshold_percent;
        reservoir_.timestamp = now;
        
        // Update pump status
        for (auto& pump : pumps_) {
            if (pump.is_running) {
                pump.output_pressure_psi = current_pressure_;
                pump.flow_rate_gpm = 20.0f + small_noise_(rng_);
                pump.temperature_celsius = 60.0f + small_noise_(rng_) * 10.0f;
                pump.vibration_ips = 0.3f + std::abs(small_noise_(rng_)) * 0.2f;
            } else {
                pump.output_pressure_psi = 0.0f;
                pump.flow_rate_gpm = 0.0f;
            }
            pump.timestamp = now;
        }
        
        // Update health status
        health_.system = config_.system;
        health_.system_available = system_active_ && pressure_.pressure_normal;
        health_.pressure_normal = pressure_.pressure_normal;
        health_.temperature_normal = true;
        health_.fluid_level_normal = !reservoir_.low_level_warning;
        health_.pumps_normal = running_pumps > 0;
        health_.active_faults = 0;
        health_.overall_status = health_.system_available ? ComponentStatus::NORMAL : ComponentStatus::DEGRADED;
        health_.timestamp = now;
        
        // Update metrics
        metrics_.pressure_stability_psi = std::abs(noise_(rng_));
        metrics_.response_time_ms = 50.0f + small_noise_(rng_) * 10.0f;
        metrics_.efficiency_percent = 85.0f + small_noise_(rng_) * 5.0f;
        
        // Notify callbacks
        for (const auto& cb : pressure_callbacks_) {
            cb(pressure_);
        }
    }
    
public:
    bool initialize(const HydraulicSystemConfig& config) override {
        config_ = config;
        
        // Initialize pumps
        pumps_.clear();
        for (uint32_t i = 0; i < config.num_pumps; i++) {
            HydraulicPump pump;
            pump.type = (i == 0) ? PumpType::ENGINE_DRIVEN : PumpType::ELECTRIC_MOTOR;
            pump.pump_id = i + 1;
            pump.is_running = false;
            pump.is_available = true;
            pump.status = ComponentStatus::NORMAL;
            pump.operating_hours = 1000 + i * 100;
            pumps_.push_back(pump);
        }
        
        // Initialize actuators
        actuators_.clear();
        std::vector<ActuatorType> types = {
            ActuatorType::AILERON, ActuatorType::ELEVATOR, 
            ActuatorType::RUDDER, ActuatorType::LANDING_GEAR
        };
        
        for (size_t i = 0; i < types.size() && i < config.num_actuators; i++) {
            ActuatorStatus actuator;
            actuator.type = types[i];
            actuator.actuator_id = i + 1;
            actuator.powered_by = config.system;
            actuator.position_percent = 50.0f;
            actuator.status = ComponentStatus::NORMAL;
            actuators_.push_back(actuator);
        }
        
        // Initialize valves
        valves_.clear();
        std::vector<std::string> valve_names = {
            "Isolation Valve", "Shutoff Valve", "PTU Valve", "Filter Bypass"
        };
        
        for (size_t i = 0; i < valve_names.size(); i++) {
            ValveStatus valve;
            valve.valve_id = i + 1;
            valve.valve_name = valve_names[i];
            valve.is_open = (i == 0);  // Isolation valve normally open
            valve.is_powered = true;
            valve.position_feedback_valid = true;
            valve.transit_time_ms = 500.0f;
            valve.status = ComponentStatus::NORMAL;
            valves_.push_back(valve);
        }
        
        // Initialize reservoir
        reservoir_.reservoir_id = 1;
        reservoir_.level_percent = 95.0f;
        reservoir_.status = ComponentStatus::NORMAL;
        
        system_active_ = true;
        initialized_ = true;
        updateSystemModel();
        
        return true;
    }
    
    bool configure(const HydraulicSystemConfig& config) override {
        config_ = config;
        return true;
    }
    
    HydraulicSystemConfig getConfiguration() const override {
        return config_;
    }
    
    SystemPressure getSystemPressure() const override {
        return pressure_;
    }
    
    float getSupplyPressure() const override {
        return pressure_.supply_pressure_psi;
    }
    
    float getReturnPressure() const override {
        return pressure_.return_pressure_psi;
    }
    
    bool isPressureNormal() const override {
        return pressure_.pressure_normal;
    }
    
    std::vector<HydraulicPump> getPumpStatus() const override {
        return pumps_;
    }
    
    bool startPump(uint32_t pump_id) override {
        if (pump_id > 0 && pump_id <= pumps_.size()) {
            pumps_[pump_id - 1].is_running = true;
            updateSystemModel();
            return true;
        }
        return false;
    }
    
    bool stopPump(uint32_t pump_id) override {
        if (pump_id > 0 && pump_id <= pumps_.size()) {
            pumps_[pump_id - 1].is_running = false;
            updateSystemModel();
            return true;
        }
        return false;
    }
    
    bool isPumpRunning(uint32_t pump_id) const override {
        if (pump_id > 0 && pump_id <= pumps_.size()) {
            return pumps_[pump_id - 1].is_running;
        }
        return false;
    }
    
    HydraulicReservoir getReservoirStatus() const override {
        return reservoir_;
    }
    
    float getFluidLevel() const override {
        return reservoir_.level_percent;
    }
    
    float getFluidTemperature() const override {
        return reservoir_.temperature_celsius;
    }
    
    std::vector<ActuatorStatus> getActuatorStatus() const override {
        return actuators_;
    }
    
    ActuatorStatus getActuator(uint32_t actuator_id) const override {
        if (actuator_id > 0 && actuator_id <= actuators_.size()) {
            return actuators_[actuator_id - 1];
        }
        return ActuatorStatus{};
    }
    
    bool isActuatorNormal(uint32_t actuator_id) const override {
        if (actuator_id > 0 && actuator_id <= actuators_.size()) {
            return actuators_[actuator_id - 1].status == ComponentStatus::NORMAL;
        }
        return false;
    }
    
    std::vector<ValveStatus> getValveStatus() const override {
        return valves_;
    }
    
    bool openValve(uint32_t valve_id) override {
        if (valve_id > 0 && valve_id <= valves_.size()) {
            valves_[valve_id - 1].is_open = true;
            return true;
        }
        return false;
    }
    
    bool closeValve(uint32_t valve_id) override {
        if (valve_id > 0 && valve_id <= valves_.size()) {
            valves_[valve_id - 1].is_open = false;
            return true;
        }
        return false;
    }
    
    bool isValveOpen(uint32_t valve_id) const override {
        if (valve_id > 0 && valve_id <= valves_.size()) {
            return valves_[valve_id - 1].is_open;
        }
        return false;
    }
    
    bool activateSystem() override {
        system_active_ = true;
        updateSystemModel();
        return true;
    }
    
    bool deactivateSystem() override {
        system_active_ = false;
        for (auto& pump : pumps_) {
            pump.is_running = false;
        }
        updateSystemModel();
        return true;
    }
    
    bool activateEmergencyMode() override {
        // Start all available pumps in emergency
        for (auto& pump : pumps_) {
            if (pump.is_available) {
                pump.is_running = true;
            }
        }
        updateSystemModel();
        return true;
    }
    
    bool performPressureTest() override {
        metrics_.pressure_cycles++;
        return true;
    }
    
    HydraulicHealthStatus getHealthStatus() const override {
        return health_;
    }
    
    bool isSystemHealthy() const override {
        return health_.system_available && health_.active_faults == 0;
    }
    
    bool runBuiltInTest() override {
        // Simulate built-in test
        return true;
    }
    
    std::vector<std::string> getActiveFaults() const override {
        return health_.fault_descriptions;
    }
    
    void acknowledgeFault(uint32_t fault_id) override {
        // Clear fault from list
    }
    
    HydraulicPerformanceMetrics getPerformanceMetrics() const override {
        return metrics_;
    }
    
    float getLeakageRate() const override {
        return metrics_.leak_rate_gph;
    }
    
    void resetPerformanceMetrics() override {
        metrics_ = HydraulicPerformanceMetrics{};
    }
    
    void registerPressureCallback(PressureCallback callback) override {
        pressure_callbacks_.push_back(callback);
    }
    
    void registerFaultCallback(FaultCallback callback) override {
        fault_callbacks_.push_back(callback);
    }
    
    void registerStatusCallback(StatusCallback callback) override {
        status_callbacks_.push_back(callback);
    }
};

// Hydraulic System Coordinator implementation
class HydraulicSystemCoordinatorSimulation : public HydraulicSystemCoordinator {
private:
    std::map<HydraulicSystem, std::shared_ptr<HydraulicSystemInterface>> systems_;
    std::vector<HydraulicSystem> priority_order_;
    
public:
    bool registerSystem(HydraulicSystem system,
                       std::shared_ptr<HydraulicSystemInterface> interface) override {
        systems_[system] = interface;
        return true;
    }
    
    bool unregisterSystem(HydraulicSystem system) override {
        systems_.erase(system);
        return true;
    }
    
    std::map<HydraulicSystem, SystemPressure> getAllSystemPressures() const override {
        std::map<HydraulicSystem, SystemPressure> pressures;
        for (const auto& [sys, interface] : systems_) {
            pressures[sys] = interface->getSystemPressure();
        }
        return pressures;
    }
    
    std::map<HydraulicSystem, HydraulicHealthStatus> getAllSystemHealth() const override {
        std::map<HydraulicSystem, HydraulicHealthStatus> health;
        for (const auto& [sys, interface] : systems_) {
            health[sys] = interface->getHealthStatus();
        }
        return health;
    }
    
    bool transferLoad(HydraulicSystem from, HydraulicSystem to) override {
        // In simulation, just return success
        return true;
    }
    
    bool activatePowerTransferUnit(HydraulicSystem system1, HydraulicSystem system2) override {
        // PTU connects two systems
        return true;
    }
    
    bool configureRedundancy(const std::vector<HydraulicSystem>& priority_order) override {
        priority_order_ = priority_order;
        return true;
    }
    
    bool activateEmergencyPumps() override {
        for (auto& [sys, interface] : systems_) {
            interface->activateEmergencyMode();
        }
        return true;
    }
    
    bool isolateFailedSystem(HydraulicSystem system) override {
        if (systems_.count(system)) {
            systems_[system]->deactivateSystem();
            return true;
        }
        return false;
    }
    
    bool deployRamAirTurbine() override {
        // RAT deployment simulation
        return true;
    }
    
    bool areAllSystemsHealthy() const override {
        for (const auto& [sys, interface] : systems_) {
            if (!interface->isSystemHealthy()) return false;
        }
        return true;
    }
    
    uint32_t getActiveSystemCount() const override {
        uint32_t count = 0;
        for (const auto& [sys, interface] : systems_) {
            if (interface->getHealthStatus().system_available) {
                count++;
            }
        }
        return count;
    }
    
    std::vector<std::string> getAllSystemFaults() const override {
        std::vector<std::string> all_faults;
        for (const auto& [sys, interface] : systems_) {
            auto faults = interface->getActiveFaults();
            all_faults.insert(all_faults.end(), faults.begin(), faults.end());
        }
        return all_faults;
    }
    
    bool isPrimaryFlightControlAvailable() const override {
        // Check if at least one system can power flight controls
        return getActiveSystemCount() > 0;
    }
    
    bool isSecondaryFlightControlAvailable() const override {
        // Check if backup system is available
        return getActiveSystemCount() > 1;
    }
    
    float getFlightControlRedundancy() const override {
        // Return percentage of available systems
        return (float)getActiveSystemCount() / (float)systems_.size() * 100.0f;
    }
};

} // namespace simulation
} // namespace systems
} // namespace avionics