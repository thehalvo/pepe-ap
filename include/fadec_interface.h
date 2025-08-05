#ifndef FADEC_INTERFACE_H
#define FADEC_INTERFACE_H

#include <cstdint>
#include <vector>
#include <chrono>
#include <string>
#include <memory>
#include <functional>
#include <map>

namespace avionics {
namespace systems {

// FADEC (Full Authority Digital Engine Control) Interface
// DO-178C DAL A compliant interface for engine control systems
// Provides real-time monitoring and control of engine parameters

// Engine identification
enum class EnginePosition {
    LEFT_OUTBOARD = 1,
    LEFT_INBOARD = 2,
    RIGHT_INBOARD = 3,
    RIGHT_OUTBOARD = 4,
    CENTER = 5,
    APU = 6
};

// Engine operating modes
enum class EngineMode {
    SHUTDOWN = 0,
    STARTING = 1,
    GROUND_IDLE = 2,
    FLIGHT_IDLE = 3,
    CLIMB = 4,
    CRUISE = 5,
    MAX_CONTINUOUS = 6,
    TAKEOFF = 7,
    GO_AROUND = 8,
    REVERSE = 9,
    EMERGENCY = 10
};

// Thrust lever position
struct ThrustLeverPosition {
    float angle_deg;        // -20 to +90 degrees (reverse to TOGA)
    float resolver_1_deg;   // Primary resolver reading
    float resolver_2_deg;   // Secondary resolver reading
    bool detent_idle;       // At idle detent
    bool detent_climb;      // At climb detent
    bool detent_flex_mct;   // At FLEX/MCT detent
    bool detent_toga;       // At TOGA detent
    bool reverse_engaged;   // Reverse thrust engaged
    bool data_valid;
    std::chrono::steady_clock::time_point timestamp;
};

// Engine parameters
struct EngineParameters {
    // Primary parameters
    float n1_percent;           // Low pressure compressor speed
    float n2_percent;           // High pressure compressor speed
    float n3_percent;           // Free turbine speed (if applicable)
    float egt_celsius;          // Exhaust Gas Temperature
    float fuel_flow_kg_hr;      // Fuel flow rate
    float thrust_n;             // Computed thrust
    
    // Secondary parameters
    float oil_pressure_psi;
    float oil_temperature_c;
    float fuel_pressure_psi;
    float vibration_n1_ips;     // Inches per second
    float vibration_n2_ips;
    
    // Pressure parameters
    float p0_ambient_psi;       // Ambient pressure
    float p2_compressor_psi;    // Compressor discharge pressure
    float p3_combustor_psi;     // Combustor pressure
    
    // Temperature parameters
    float tat_celsius;          // Total Air Temperature
    float t2_compressor_c;      // Compressor inlet temperature
    float t3_combustor_c;       // Combustor temperature
    
    // Status flags
    bool engine_running;
    bool starter_engaged;
    bool ignition_on;
    bool fuel_valve_open;
    bool anti_ice_on;
    bool reverse_deployed;
    
    // Data validity
    bool data_valid;
    uint32_t fault_flags;
    std::chrono::steady_clock::time_point timestamp;
};

// Engine limits
struct EngineLimits {
    float n1_max_percent;
    float n2_max_percent;
    float egt_max_celsius;
    float egt_max_continuous_c;
    float oil_pressure_min_psi;
    float oil_pressure_max_psi;
    float oil_temp_max_celsius;
    float vibration_caution_ips;
    float vibration_warning_ips;
};

// FADEC command
struct FADECCommand {
    EngineMode requested_mode;
    float thrust_command_percent;   // 0-100% of available thrust
    float n1_target_percent;        // Target N1
    bool auto_throttle_engaged;
    bool continuous_ignition;
    bool engine_anti_ice;
    bool manual_start;
    bool abort_start;
    std::chrono::steady_clock::time_point timestamp;
};

// FADEC status
struct FADECStatus {
    EngineMode current_mode;
    bool fadec_operative;
    bool alternate_mode;        // Degraded/backup mode
    bool manual_mode;          // Manual thrust control
    bool thrust_locked;        // Thrust lever disagreement
    bool maintenance_required;
    uint32_t fault_code;
    std::string fault_description;
    std::chrono::steady_clock::time_point timestamp;
};

// FADEC configuration
struct FADECConfig {
    EnginePosition position;
    std::string engine_model;
    std::string fadec_software_version;
    
    // Control parameters
    float thrust_response_time_s;       // Time to reach commanded thrust
    float n1_dot_max_percent_per_s;     // Max N1 rate of change
    float egt_dot_max_c_per_s;          // Max EGT rate of change
    
    // Protection parameters
    bool surge_protection_enabled;
    bool flameout_protection_enabled;
    bool overtemp_protection_enabled;
    bool overspeed_protection_enabled;
    
    // DO-178C parameters
    uint32_t dal_level;                 // Design Assurance Level (1=A, 2=B, etc.)
    uint32_t partition_id;              // ARINC 653 partition ID
    uint32_t update_rate_hz;            // Control loop update rate
};

// Performance metrics for DO-178C compliance
struct FADECPerformanceMetrics {
    float command_latency_ms;
    float control_loop_time_ms;
    float sensor_read_time_us;
    float actuator_command_time_us;
    uint32_t missed_deadlines;
    uint32_t control_cycles;
    float cpu_usage_percent;
    float memory_usage_percent;
};

// Abstract FADEC interface
class FADECInterface {
public:
    virtual ~FADECInterface() = default;
    
    // Configuration
    virtual bool initialize(const FADECConfig& config) = 0;
    virtual bool configure(const FADECConfig& config) = 0;
    virtual FADECConfig getConfiguration() const = 0;
    
    // Engine control
    virtual bool sendCommand(const FADECCommand& command) = 0;
    virtual bool setEngineMode(EngineMode mode) = 0;
    virtual bool setThrustTarget(float thrust_percent) = 0;
    
    // Engine monitoring
    virtual EngineParameters getEngineParameters() const = 0;
    virtual FADECStatus getFADECStatus() const = 0;
    virtual ThrustLeverPosition getThrustLeverPosition() const = 0;
    virtual EngineLimits getEngineLimits() const = 0;
    
    // Start sequence
    virtual bool initiateStart() = 0;
    virtual bool abortStart() = 0;
    virtual bool confirmLightOff() = 0;
    
    // Shutdown
    virtual bool initiateShutdown() = 0;
    virtual bool emergencyShutdown() = 0;
    
    // Protection systems
    virtual bool enableSurgeProtection(bool enable) = 0;
    virtual bool enableOverspeedProtection(bool enable) = 0;
    virtual bool enableOvertempProtection(bool enable) = 0;
    
    // Thrust reverser
    virtual bool deployReverser() = 0;
    virtual bool stowReverser() = 0;
    virtual bool isReverserDeployed() const = 0;
    
    // Health monitoring
    virtual bool isHealthy() const = 0;
    virtual bool runBuiltInTest() = 0;
    virtual std::vector<std::string> getActiveFaults() const = 0;
    virtual void clearFault(uint32_t fault_code) = 0;
    
    // Performance metrics
    virtual FADECPerformanceMetrics getPerformanceMetrics() const = 0;
    virtual void resetPerformanceMetrics() = 0;
    
    // Callbacks
    using ParameterCallback = std::function<void(const EngineParameters&)>;
    using StatusCallback = std::function<void(const FADECStatus&)>;
    using FaultCallback = std::function<void(uint32_t fault_code, const std::string& description)>;
    
    virtual void registerParameterCallback(ParameterCallback callback) = 0;
    virtual void registerStatusCallback(StatusCallback callback) = 0;
    virtual void registerFaultCallback(FaultCallback callback) = 0;
};

// FADEC System Manager - manages multiple engines
class FADECSystemManager {
public:
    FADECSystemManager() = default;
    virtual ~FADECSystemManager() = default;
    
    // Engine registration
    virtual bool registerEngine(EnginePosition position, 
                               std::shared_ptr<FADECInterface> fadec) = 0;
    virtual bool unregisterEngine(EnginePosition position) = 0;
    
    // System-wide commands
    virtual bool setAllEnginesMode(EngineMode mode) = 0;
    virtual bool setSymmetricThrust(float thrust_percent) = 0;
    virtual bool performAutostart() = 0;
    virtual bool performAutoshutdown() = 0;
    
    // Monitoring
    virtual std::map<EnginePosition, EngineParameters> getAllEngineParameters() const = 0;
    virtual std::map<EnginePosition, FADECStatus> getAllFADECStatus() const = 0;
    
    // Cross-engine protection
    virtual bool enableThrustAsymmetryProtection(bool enable) = 0;
    virtual bool enableAutoRelight(bool enable) = 0;
    virtual float getThrustAsymmetry() const = 0;
    
    // System health
    virtual bool isSystemHealthy() const = 0;
    virtual std::vector<std::string> getSystemFaults() const = 0;
    
    // Auto-throttle interface
    virtual bool setAutothrottleActive(bool active) = 0;
    virtual bool setAutothrottleMode(const std::string& mode) = 0;
    virtual float getComputedThrustCommand() const = 0;
};

} // namespace systems
} // namespace avionics

#endif // FADEC_INTERFACE_H