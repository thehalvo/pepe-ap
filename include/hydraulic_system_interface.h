#ifndef HYDRAULIC_SYSTEM_INTERFACE_H
#define HYDRAULIC_SYSTEM_INTERFACE_H

#include <cstdint>
#include <vector>
#include <chrono>
#include <string>
#include <memory>
#include <functional>
#include <map>

namespace avionics {
namespace systems {

// Hydraulic system interface for aircraft hydraulic monitoring and control
// DO-178C DAL A compliant for flight-critical hydraulic systems

// Hydraulic system identification
enum class HydraulicSystem {
    GREEN = 1,      // Primary system
    BLUE = 2,       // Secondary system
    YELLOW = 3,     // Tertiary system
    BACKUP = 4,     // Backup/Emergency system
    LEFT = 5,       // Left system (alternate naming)
    RIGHT = 6,      // Right system (alternate naming)
    CENTER = 7      // Center system (alternate naming)
};

// Pump types
enum class PumpType {
    ENGINE_DRIVEN = 1,
    ELECTRIC_MOTOR = 2,
    RAM_AIR_TURBINE = 3,
    POWER_TRANSFER_UNIT = 4,
    HAND_PUMP = 5
};

// Actuator types
enum class ActuatorType {
    AILERON = 1,
    ELEVATOR = 2,
    RUDDER = 3,
    SPOILER = 4,
    FLAP = 5,
    SLAT = 6,
    LANDING_GEAR = 7,
    WHEEL_BRAKE = 8,
    STEERING = 9,
    CARGO_DOOR = 10,
    THRUST_REVERSER = 11
};

// Hydraulic component status
enum class ComponentStatus {
    NORMAL = 0,
    DEGRADED = 1,
    FAILED = 2,
    BYPASSED = 3,
    MAINTENANCE = 4
};

// Pump status and parameters
struct HydraulicPump {
    PumpType type;
    uint32_t pump_id;
    bool is_running;
    bool is_available;
    float output_pressure_psi;
    float flow_rate_gpm;        // Gallons per minute
    float temperature_celsius;
    float vibration_ips;        // Inches per second
    uint32_t operating_hours;
    ComponentStatus status;
    uint32_t fault_flags;
    std::chrono::steady_clock::time_point timestamp;
};

// Reservoir status
struct HydraulicReservoir {
    uint32_t reservoir_id;
    float level_percent;        // 0-100%
    float temperature_celsius;
    float pressure_psi;         // Pressurization
    bool low_level_warning;
    bool low_pressure_warning;
    bool overheat_warning;
    ComponentStatus status;
    std::chrono::steady_clock::time_point timestamp;
};

// System pressure parameters
struct SystemPressure {
    HydraulicSystem system;
    float supply_pressure_psi;
    float return_pressure_psi;
    float accumulator_pressure_psi;
    float filter_delta_p_psi;   // Filter differential pressure
    bool pressure_normal;
    bool low_pressure_warning;
    bool high_pressure_warning;
    bool filter_clog_warning;
    std::chrono::steady_clock::time_point timestamp;
};

// Actuator status
struct ActuatorStatus {
    ActuatorType type;
    uint32_t actuator_id;
    HydraulicSystem powered_by;
    float position_percent;     // 0-100% of travel
    float force_lbs;           // Applied force
    float velocity_in_per_s;   // Movement velocity
    float pressure_psi;        // Operating pressure
    bool is_moving;
    bool is_loaded;
    bool position_valid;
    ComponentStatus status;
    uint32_t fault_flags;
    std::chrono::steady_clock::time_point timestamp;
};

// Valve status
struct ValveStatus {
    uint32_t valve_id;
    std::string valve_name;
    bool is_open;
    bool is_powered;
    bool position_feedback_valid;
    float transit_time_ms;      // Time to change state
    ComponentStatus status;
    std::chrono::steady_clock::time_point timestamp;
};

// System configuration
struct HydraulicSystemConfig {
    HydraulicSystem system;
    uint32_t normal_pressure_psi;
    uint32_t max_pressure_psi;
    uint32_t min_pressure_psi;
    float reservoir_capacity_gal;
    uint32_t num_pumps;
    uint32_t num_actuators;
    
    // Limits and thresholds
    float low_level_threshold_percent;
    float critical_level_percent;
    float overheat_threshold_c;
    float filter_clog_threshold_psi;
    
    // DO-178C parameters
    uint32_t dal_level;
    uint32_t update_rate_hz;
    uint32_t monitor_partition_id;
};

// System health summary
struct HydraulicHealthStatus {
    HydraulicSystem system;
    bool system_available;
    bool pressure_normal;
    bool temperature_normal;
    bool fluid_level_normal;
    bool pumps_normal;
    uint32_t active_faults;
    ComponentStatus overall_status;
    std::string status_message;
    std::vector<std::string> fault_descriptions;
    std::chrono::steady_clock::time_point timestamp;
};

// Performance metrics
struct HydraulicPerformanceMetrics {
    float pressure_stability_psi;       // Pressure variation
    float response_time_ms;             // System response time
    float efficiency_percent;           // Overall efficiency
    uint32_t pressure_cycles;           // Fatigue monitoring
    uint32_t pump_starts;
    float total_flow_gallons;
    float leak_rate_gph;               // Gallons per hour
    std::chrono::steady_clock::time_point timestamp;
};

// Abstract hydraulic system interface
class HydraulicSystemInterface {
public:
    virtual ~HydraulicSystemInterface() = default;
    
    // Initialization and configuration
    virtual bool initialize(const HydraulicSystemConfig& config) = 0;
    virtual bool configure(const HydraulicSystemConfig& config) = 0;
    virtual HydraulicSystemConfig getConfiguration() const = 0;
    
    // Pressure monitoring
    virtual SystemPressure getSystemPressure() const = 0;
    virtual float getSupplyPressure() const = 0;
    virtual float getReturnPressure() const = 0;
    virtual bool isPressureNormal() const = 0;
    
    // Pump control and monitoring
    virtual std::vector<HydraulicPump> getPumpStatus() const = 0;
    virtual bool startPump(uint32_t pump_id) = 0;
    virtual bool stopPump(uint32_t pump_id) = 0;
    virtual bool isPumpRunning(uint32_t pump_id) const = 0;
    
    // Reservoir monitoring
    virtual HydraulicReservoir getReservoirStatus() const = 0;
    virtual float getFluidLevel() const = 0;
    virtual float getFluidTemperature() const = 0;
    
    // Actuator monitoring
    virtual std::vector<ActuatorStatus> getActuatorStatus() const = 0;
    virtual ActuatorStatus getActuator(uint32_t actuator_id) const = 0;
    virtual bool isActuatorNormal(uint32_t actuator_id) const = 0;
    
    // Valve control
    virtual std::vector<ValveStatus> getValveStatus() const = 0;
    virtual bool openValve(uint32_t valve_id) = 0;
    virtual bool closeValve(uint32_t valve_id) = 0;
    virtual bool isValveOpen(uint32_t valve_id) const = 0;
    
    // System control
    virtual bool activateSystem() = 0;
    virtual bool deactivateSystem() = 0;
    virtual bool activateEmergencyMode() = 0;
    virtual bool performPressureTest() = 0;
    
    // Health and diagnostics
    virtual HydraulicHealthStatus getHealthStatus() const = 0;
    virtual bool isSystemHealthy() const = 0;
    virtual bool runBuiltInTest() = 0;
    virtual std::vector<std::string> getActiveFaults() const = 0;
    virtual void acknowledgeFault(uint32_t fault_id) = 0;
    
    // Performance monitoring
    virtual HydraulicPerformanceMetrics getPerformanceMetrics() const = 0;
    virtual float getLeakageRate() const = 0;
    virtual void resetPerformanceMetrics() = 0;
    
    // Callbacks
    using PressureCallback = std::function<void(const SystemPressure&)>;
    using FaultCallback = std::function<void(uint32_t fault_code, const std::string& description)>;
    using StatusCallback = std::function<void(const HydraulicHealthStatus&)>;
    
    virtual void registerPressureCallback(PressureCallback callback) = 0;
    virtual void registerFaultCallback(FaultCallback callback) = 0;
    virtual void registerStatusCallback(StatusCallback callback) = 0;
};

// Hydraulic system coordinator - manages multiple hydraulic systems
class HydraulicSystemCoordinator {
public:
    HydraulicSystemCoordinator() = default;
    virtual ~HydraulicSystemCoordinator() = default;
    
    // System registration
    virtual bool registerSystem(HydraulicSystem system,
                               std::shared_ptr<HydraulicSystemInterface> interface) = 0;
    virtual bool unregisterSystem(HydraulicSystem system) = 0;
    
    // Cross-system monitoring
    virtual std::map<HydraulicSystem, SystemPressure> getAllSystemPressures() const = 0;
    virtual std::map<HydraulicSystem, HydraulicHealthStatus> getAllSystemHealth() const = 0;
    
    // Load balancing and redundancy
    virtual bool transferLoad(HydraulicSystem from, HydraulicSystem to) = 0;
    virtual bool activatePowerTransferUnit(HydraulicSystem system1, HydraulicSystem system2) = 0;
    virtual bool configureRedundancy(const std::vector<HydraulicSystem>& priority_order) = 0;
    
    // Emergency procedures
    virtual bool activateEmergencyPumps() = 0;
    virtual bool isolateFailedSystem(HydraulicSystem system) = 0;
    virtual bool deployRamAirTurbine() = 0;
    
    // System-wide health
    virtual bool areAllSystemsHealthy() const = 0;
    virtual uint32_t getActiveSystemCount() const = 0;
    virtual std::vector<std::string> getAllSystemFaults() const = 0;
    
    // Flight control integration
    virtual bool isPrimaryFlightControlAvailable() const = 0;
    virtual bool isSecondaryFlightControlAvailable() const = 0;
    virtual float getFlightControlRedundancy() const = 0;
};

} // namespace systems
} // namespace avionics

#endif // HYDRAULIC_SYSTEM_INTERFACE_H