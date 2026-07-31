#ifndef CABIN_PRESSURE_INTERFACE_H
#define CABIN_PRESSURE_INTERFACE_H

#include <cstdint>
#include <vector>
#include <chrono>
#include <string>
#include <memory>
#include <functional>
#include <map>

namespace avionics {
namespace systems {

// Cabin pressure control system interface
// DO-178C DAL A compliant for passenger safety
// Extends environmental monitoring capabilities

// Cabin zones
enum class CabinZone {
    COCKPIT = 1,
    FORWARD_CABIN = 2,
    MID_CABIN = 3,
    AFT_CABIN = 4,
    CARGO_FORWARD = 5,
    CARGO_AFT = 6,
    AVIONICS_BAY = 7,
    CREW_REST = 8
};

// Pressurization modes
enum class PressurizationMode {
    GROUND = 0,
    TAXI = 1,
    TAKEOFF = 2,
    CLIMB = 3,
    CRUISE = 4,
    DESCENT = 5,
    LANDING = 6,
    DITCHING = 7,           // Water landing mode
    EMERGENCY_DESCENT = 8,
    MANUAL = 9,
    TEST = 10
};

// Valve types
enum class PressureValveType {
    OUTFLOW_VALVE_FWD = 1,
    OUTFLOW_VALVE_AFT = 2,
    SAFETY_VALVE = 3,
    NEGATIVE_RELIEF_VALVE = 4,
    DUMP_VALVE = 5,
    AVIONICS_COOLING_VALVE = 6
};

// Warning levels
enum class PressureWarningLevel {
    NORMAL = 0,
    CAUTION = 1,
    WARNING = 2,
    EMERGENCY = 3
};

// Cabin pressure parameters
struct CabinPressureData {
    float cabin_altitude_ft;        // Equivalent altitude
    float cabin_pressure_psi;       // Absolute pressure
    float differential_pressure_psi; // Cabin vs outside
    float rate_of_change_fpm;       // Feet per minute
    float temperature_celsius;
    float humidity_percent;
    
    // Air quality
    float oxygen_percent;
    float co2_ppm;                  // Parts per million
    float co_ppm;
    
    // System parameters
    float inflow_rate_cfm;          // Cubic feet per minute
    float outflow_rate_cfm;
    float leak_rate_cfm;
    
    // Status
    bool pressure_normal;
    bool rate_normal;
    bool air_quality_good;
    PressureWarningLevel warning_level;
    
    std::chrono::steady_clock::time_point timestamp;
};

// Valve status
struct PressureValveStatus {
    PressureValveType type;
    float position_percent;         // 0=closed, 100=open
    float commanded_position;
    bool motor_running;
    bool position_valid;
    float motor_current_amps;
    float temperature_celsius;
    uint32_t cycle_count;
    bool manual_override_active;
    uint32_t fault_flags;
    std::chrono::steady_clock::time_point timestamp;
};

// Pressurization schedule
struct PressurizationSchedule {
    float takeoff_elevation_ft;
    float landing_elevation_ft;
    float cruise_altitude_ft;
    float max_cabin_altitude_ft;    // Typically 8000 ft
    float max_differential_psi;      // Typically 8.5-9.5 psi
    float normal_rate_fpm;          // Normal rate of change
    float max_rate_fpm;             // Maximum rate
    float emergency_descent_rate_fpm;
};

// System configuration
struct CabinPressureConfig {
    uint32_t num_outflow_valves;
    uint32_t num_safety_valves;
    float cabin_volume_cu_ft;
    float max_differential_pressure_psi;
    float max_negative_pressure_psi;
    float safety_valve_open_pressure_psi;
    float dump_valve_rate_cfm;

    // Control parameters
    float control_loop_rate_hz;
    float valve_response_time_s;
    float pressure_sensor_accuracy_psi;

    // Warning thresholds
    float high_altitude_warning_ft;     // e.g., 10000 ft
    float max_cabin_altitude_ft = 10000.0f;  // Maximum allowed cabin altitude
    float rapid_depress_rate_fpm;       // e.g., 2000 fpm
    float max_rate_fpm = 500.0f;        // Maximum rate of change
    float low_pressure_diff_psi;        // e.g., 0.1 psi

    // DO-178C parameters
    uint32_t dal_level;
    uint32_t partition_id;
};

// Controller status
struct PressureControllerStatus {
    PressurizationMode current_mode;
    bool auto_mode_active;
    bool manual_mode_active;
    uint32_t active_controller;     // 1 or 2 for redundancy
    bool controller_1_healthy;
    bool controller_2_healthy;
    PressurizationSchedule active_schedule;
    float target_cabin_altitude_ft;
    float target_rate_fpm;
    uint32_t fault_flags;
    std::string status_message;
    std::chrono::steady_clock::time_point timestamp;
};

// System health
struct CabinPressureHealth {
    bool system_operative;
    bool auto_control_available;
    bool manual_control_available;
    bool all_valves_operative;
    bool sensors_valid;
    bool within_limits;
    uint32_t active_warnings;
    uint32_t active_faults;
    std::vector<std::string> fault_descriptions;
    std::chrono::steady_clock::time_point timestamp;
};

// Performance metrics
struct PressureSystemMetrics {
    float control_accuracy_ft;      // Altitude control accuracy
    float rate_accuracy_fpm;        // Rate control accuracy
    float response_time_s;          // System response time
    uint32_t mode_changes;
    uint32_t manual_interventions;
    uint32_t pressure_excursions;
    uint32_t valve_cycles;
    float total_operation_hours;
    std::chrono::steady_clock::time_point timestamp;
};

// Abstract cabin pressure interface
class CabinPressureInterface {
public:
    virtual ~CabinPressureInterface() = default;
    
    // Initialization
    virtual bool initialize(const CabinPressureConfig& config) = 0;
    virtual bool configure(const CabinPressureConfig& config) = 0;
    virtual CabinPressureConfig getConfiguration() const = 0;
    
    // Pressure monitoring
    virtual CabinPressureData getPressureData(CabinZone zone) const = 0;
    virtual std::map<CabinZone, CabinPressureData> getAllZonePressures() const = 0;
    virtual float getCabinAltitude() const = 0;
    virtual float getDifferentialPressure() const = 0;
    virtual float getRateOfChange() const = 0;
    
    // Mode control
    virtual bool setMode(PressurizationMode mode) = 0;
    virtual PressurizationMode getCurrentMode() const = 0;
    virtual bool setAutoMode(bool enable) = 0;
    virtual bool isAutoModeActive() const = 0;
    
    // Schedule management
    virtual bool setPressurizationSchedule(const PressurizationSchedule& schedule) = 0;
    virtual PressurizationSchedule getActiveSchedule() const = 0;
    virtual bool updateFlightPlan(float takeoff_elev_ft, float landing_elev_ft, float cruise_alt_ft) = 0;
    
    // Valve control
    virtual std::vector<PressureValveStatus> getValveStatus() const = 0;
    virtual bool setOutflowValvePosition(PressureValveType valve, float position_percent) = 0;
    virtual bool openDumpValves() = 0;
    virtual bool closeDumpValves() = 0;
    virtual bool testSafetyValve() = 0;
    
    // Target control
    virtual bool setTargetAltitude(float altitude_ft) = 0;
    virtual bool setTargetRate(float rate_fpm) = 0;
    virtual float getTargetAltitude() const = 0;
    virtual float getTargetRate() const = 0;
    
    // Emergency procedures
    virtual bool initiateEmergencyDescent() = 0;
    virtual bool initiateDitchingMode() = 0;
    virtual bool performRapidDepressurization() = 0;
    virtual bool deployOxygenMasks() = 0;
    
    // Controller management
    virtual PressureControllerStatus getControllerStatus() const = 0;
    virtual bool switchController() = 0;
    virtual bool resetController() = 0;
    
    // Health and diagnostics
    virtual CabinPressureHealth getHealthStatus() const = 0;
    virtual bool isSystemHealthy() const = 0;
    virtual bool runBuiltInTest() = 0;
    virtual std::vector<std::string> getActiveWarnings() const = 0;
    virtual std::vector<std::string> getActiveFaults() const = 0;
    virtual void acknowledgeFault(uint32_t fault_id) = 0;
    
    // Performance monitoring
    virtual PressureSystemMetrics getPerformanceMetrics() const = 0;
    virtual void resetPerformanceMetrics() = 0;
    
    // Air quality
    virtual bool isAirQualityGood() const = 0;
    virtual float getOxygenLevel() const = 0;
    virtual float getCO2Level() const = 0;
    
    // Callbacks
    using PressureCallback = std::function<void(const CabinPressureData&)>;
    using WarningCallback = std::function<void(PressureWarningLevel level, const std::string& message)>;
    using ModeChangeCallback = std::function<void(PressurizationMode old_mode, PressurizationMode new_mode)>;
    
    virtual void registerPressureCallback(PressureCallback callback) = 0;
    virtual void registerWarningCallback(WarningCallback callback) = 0;
    virtual void registerModeChangeCallback(ModeChangeCallback callback) = 0;
};

// Cabin pressure system coordinator
class CabinPressureCoordinator {
public:
    CabinPressureCoordinator() = default;
    virtual ~CabinPressureCoordinator() = default;
    
    // System initialization
    virtual bool initialize(std::shared_ptr<CabinPressureInterface> pressure_interface) = 0;
    
    // Automatic pressure management
    virtual bool enableAutomaticControl(bool enable) = 0;
    virtual bool optimizePressurization() = 0;
    virtual bool coordinateWithEnvironmental() = 0;
    
    // Flight phase coordination
    virtual bool notifyTakeoff() = 0;
    virtual bool notifyClimb(float target_altitude_ft) = 0;
    virtual bool notifyCruise(float altitude_ft) = 0;
    virtual bool notifyDescent(float target_altitude_ft) = 0;
    virtual bool notifyLanding() = 0;
    
    // Integration with other systems
    virtual bool coordinateWithAirConditioning() = 0;
    virtual bool coordinateWithOxygenSystem() = 0;
    virtual bool coordinateWithDoors(bool doors_armed) = 0;
    
    // Passenger comfort
    virtual bool enableComfortMode(bool enable) = 0;
    virtual bool setComfortProfile(float max_rate_fpm) = 0;
    virtual float getPassengerComfortIndex() const = 0;
    
    // Emergency coordination
    virtual bool coordinateEmergencyDescent() = 0;
    virtual bool coordinateRapidDepressurization() = 0;
    virtual bool isEmergencyDescentRequired() const = 0;
};

} // namespace systems
} // namespace avionics

#endif // CABIN_PRESSURE_INTERFACE_H