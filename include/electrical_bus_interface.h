#ifndef ELECTRICAL_BUS_INTERFACE_H
#define ELECTRICAL_BUS_INTERFACE_H

#include <cstdint>
#include <vector>
#include <chrono>
#include <string>
#include <memory>
#include <functional>
#include <map>
#include <array>

namespace avionics {
namespace systems {

// Electrical bus monitoring interface
// DO-178C DAL A compliant for critical power distribution
// Integrates with existing power supply fault monitoring

// Bus types
enum class BusType {
    AC_BUS_1 = 1,
    AC_BUS_2 = 2,
    AC_ESS_BUS = 3,         // AC Essential Bus
    AC_EMER_BUS = 4,        // AC Emergency Bus
    DC_BUS_1 = 5,
    DC_BUS_2 = 6,
    DC_ESS_BUS = 7,         // DC Essential Bus
    DC_EMER_BUS = 8,        // DC Emergency Bus
    HOT_BATTERY_BUS = 9,    // Always powered
    GROUND_SERVICE_BUS = 10
};

// Power source types
enum class PowerSourceType {
    ENGINE_GENERATOR_1 = 1,
    ENGINE_GENERATOR_2 = 2,
    ENGINE_GENERATOR_3 = 3,
    ENGINE_GENERATOR_4 = 4,
    APU_GENERATOR = 5,
    EXTERNAL_POWER = 6,
    RAM_AIR_TURBINE = 7,
    BATTERY_1 = 8,
    BATTERY_2 = 9,
    EMERGENCY_BATTERY = 10,
    TRANSFORMER_RECTIFIER_1 = 11,
    TRANSFORMER_RECTIFIER_2 = 12,
    STATIC_INVERTER = 13
};

// Bus priority for load shedding
enum class BusPriority {
    ESSENTIAL = 1,      // Never shed
    EMERGENCY = 2,      // Shed only in extreme emergency
    NORMAL = 3,         // Normal operation
    NON_ESSENTIAL = 4,  // First to shed
    GALLEY = 5,        // Comfort loads
    UTILITY = 6        // Ground operations
};

// Electrical parameters
struct ElectricalParameters {
    // AC parameters
    float voltage_rms_v;
    float current_rms_a;
    float frequency_hz;
    float power_factor;
    float real_power_kw;
    float reactive_power_kvar;
    float apparent_power_kva;
    std::array<float, 3> phase_voltages_v;     // 3-phase systems
    std::array<float, 3> phase_currents_a;
    float voltage_imbalance_percent;
    float total_harmonic_distortion_percent;
    
    // DC parameters (also used for DC buses)
    float dc_voltage_v;
    float dc_current_a;
    float dc_power_kw;
    float ripple_voltage_v;
    
    // Quality indicators
    bool voltage_in_limits;
    bool frequency_in_limits;
    bool current_in_limits;
    bool power_quality_good;
    
    // Timestamp
    std::chrono::steady_clock::time_point timestamp;
};

// Bus status
struct BusStatus {
    BusType bus_type;
    bool is_powered;
    bool is_available;
    PowerSourceType active_source;
    std::vector<PowerSourceType> available_sources;
    ElectricalParameters parameters;
    BusPriority priority;
    float load_percent;         // 0-100% of rated capacity
    bool overload_warning;
    bool undervoltage_warning;
    bool overvoltage_warning;
    bool ground_fault_detected;
    uint32_t fault_flags;
    std::chrono::steady_clock::time_point timestamp;
};

// Power source status
struct PowerSourceStatus {
    PowerSourceType type;
    bool is_available;
    bool is_connected;
    bool is_synchronized;       // For AC sources
    ElectricalParameters output_parameters;
    float capacity_kva;         // Rated capacity
    float current_load_kva;     // Current load
    float temperature_celsius;
    uint32_t operating_hours;
    uint32_t fault_flags;
    std::string status_message;
    std::chrono::steady_clock::time_point timestamp;
};

// Contactor/breaker status
struct ContactorStatus {
    uint32_t contactor_id;
    std::string name;
    bool is_closed;
    bool is_commanded_closed;
    bool position_feedback_valid;
    float contact_resistance_mohm;
    float temperature_celsius;
    uint32_t operation_count;
    bool arc_fault_detected;
    bool welded_contacts;
    std::chrono::steady_clock::time_point timestamp;
};

// Load information
struct ElectricalLoad {
    uint32_t load_id;
    std::string name;
    BusType connected_bus;
    float rated_power_kw;
    float current_power_kw;
    float power_factor;
    BusPriority priority;
    bool is_shed_enabled;
    bool is_active;
    bool is_faulted;
};

// Bus tie configuration
struct BusTieConfig {
    BusType bus1;
    BusType bus2;
    uint32_t tie_contactor_id;
    bool auto_transfer_enabled;
    bool is_closed;
    float transfer_time_ms;
};

// Electrical system configuration
struct ElectricalSystemConfig {
    // System parameters
    float ac_nominal_voltage_v;     // e.g., 115V or 230V
    float ac_nominal_frequency_hz;  // e.g., 400Hz
    float dc_nominal_voltage_v;     // e.g., 28V
    
    // Limits
    float ac_voltage_tolerance_percent;
    float ac_frequency_tolerance_percent;
    float dc_voltage_tolerance_percent;
    float max_voltage_imbalance_percent;
    float max_thd_percent;
    
    // Protection settings
    float overcurrent_trip_percent;
    float undervoltage_trip_percent;
    float overvoltage_trip_percent;
    float ground_fault_threshold_ma;
    
    // DO-178C parameters
    uint32_t dal_level;
    uint32_t update_rate_hz;
    uint32_t monitor_partition_id;
};

// System health summary
struct ElectricalHealthStatus {
    bool all_essential_buses_powered;
    bool normal_configuration;
    bool emergency_configuration;
    uint32_t powered_bus_count;
    uint32_t available_sources;
    float total_load_kw;
    float total_capacity_kw;
    float load_margin_percent;
    bool load_shedding_active;
    uint32_t active_faults;
    std::vector<std::string> fault_descriptions;
    std::chrono::steady_clock::time_point timestamp;
};

// Performance metrics
struct ElectricalPerformanceMetrics {
    float power_quality_index;      // 0-100%
    float efficiency_percent;
    float power_factor_average;
    uint32_t bus_transfers;
    uint32_t source_transfers;
    uint32_t protection_trips;
    uint32_t load_shed_events;
    float total_energy_kwh;
    std::chrono::steady_clock::time_point timestamp;
};

// Abstract electrical bus interface
class ElectricalBusInterface {
public:
    virtual ~ElectricalBusInterface() = default;
    
    // Initialization
    virtual bool initialize(const ElectricalSystemConfig& config) = 0;
    virtual bool configure(const ElectricalSystemConfig& config) = 0;
    virtual ElectricalSystemConfig getConfiguration() const = 0;
    
    // Bus monitoring
    virtual BusStatus getBusStatus(BusType bus) const = 0;
    virtual std::map<BusType, BusStatus> getAllBusStatus() const = 0;
    virtual bool isBusPowered(BusType bus) const = 0;
    virtual ElectricalParameters getBusParameters(BusType bus) const = 0;
    
    // Power source monitoring
    virtual PowerSourceStatus getSourceStatus(PowerSourceType source) const = 0;
    virtual std::map<PowerSourceType, PowerSourceStatus> getAllSourceStatus() const = 0;
    virtual bool isSourceAvailable(PowerSourceType source) const = 0;
    
    // Contactor control
    virtual std::vector<ContactorStatus> getContactorStatus() const = 0;
    virtual bool closeContactor(uint32_t contactor_id) = 0;
    virtual bool openContactor(uint32_t contactor_id) = 0;
    virtual bool isContactorClosed(uint32_t contactor_id) const = 0;
    
    // Bus transfers
    virtual bool transferBusToSource(BusType bus, PowerSourceType source) = 0;
    virtual bool performAutoTransfer(BusType bus) = 0;
    virtual bool connectBusTie(BusType bus1, BusType bus2) = 0;
    virtual bool disconnectBusTie(BusType bus1, BusType bus2) = 0;
    
    // Load management
    virtual std::vector<ElectricalLoad> getConnectedLoads(BusType bus) const = 0;
    virtual bool shedLoad(uint32_t load_id) = 0;
    virtual bool restoreLoad(uint32_t load_id) = 0;
    virtual bool performAutoLoadShedding(float target_reduction_kw) = 0;
    
    // Protection functions
    virtual bool resetProtection(BusType bus) = 0;
    virtual bool testGroundFault(BusType bus) = 0;
    virtual bool isolateFault(BusType bus) = 0;
    
    // Emergency procedures
    virtual bool activateEmergencyConfiguration() = 0;
    virtual bool performEmergencyPowerTransfer() = 0;
    virtual bool connectRAT() = 0;  // Ram Air Turbine
    virtual bool activateBatteryOnly() = 0;
    
    // Health and diagnostics
    virtual ElectricalHealthStatus getHealthStatus() const = 0;
    virtual bool isSystemHealthy() const = 0;
    virtual bool runBuiltInTest() = 0;
    virtual std::vector<std::string> getActiveFaults() const = 0;
    virtual void acknowledgeFault(uint32_t fault_id) = 0;
    
    // Performance monitoring
    virtual ElectricalPerformanceMetrics getPerformanceMetrics() const = 0;
    virtual float getTotalPowerConsumption() const = 0;
    virtual void resetPerformanceMetrics() = 0;
    
    // Callbacks
    using BusStatusCallback = std::function<void(const BusStatus&)>;
    using SourceStatusCallback = std::function<void(const PowerSourceStatus&)>;
    using FaultCallback = std::function<void(uint32_t fault_code, const std::string& description)>;
    using LoadShedCallback = std::function<void(const std::vector<uint32_t>& shed_loads)>;
    
    virtual void registerBusStatusCallback(BusStatusCallback callback) = 0;
    virtual void registerSourceStatusCallback(SourceStatusCallback callback) = 0;
    virtual void registerFaultCallback(FaultCallback callback) = 0;
    virtual void registerLoadShedCallback(LoadShedCallback callback) = 0;
};

// Electrical Power Management System
class ElectricalPowerManager {
public:
    ElectricalPowerManager() = default;
    virtual ~ElectricalPowerManager() = default;
    
    // System management
    virtual bool initialize(std::shared_ptr<ElectricalBusInterface> bus_interface) = 0;
    
    // Automatic power management
    virtual bool enableAutoPowerManagement(bool enable) = 0;
    virtual bool optimizePowerDistribution() = 0;
    virtual bool balanceLoads() = 0;
    
    // Priority-based load management
    virtual bool setPriorityConfiguration(const std::map<BusType, BusPriority>& priorities) = 0;
    virtual bool performPriorityBasedShedding(float required_reduction_kw) = 0;
    
    // Generator management
    virtual bool synchronizeGenerators(PowerSourceType gen1, PowerSourceType gen2) = 0;
    virtual bool performGeneratorLoadSharing() = 0;
    virtual bool transferGeneratorLoad(PowerSourceType from, PowerSourceType to) = 0;
    
    // Fault recovery
    virtual bool performAutoRecovery() = 0;
    virtual bool reconfigureForFault(BusType faulted_bus) = 0;
    virtual std::vector<BusType> getAlternatePowerPaths(BusType bus) const = 0;
    
    // System status
    virtual float getSystemRedundancy() const = 0;
    virtual bool areEssentialBusesSecure() const = 0;
    virtual float getPowerReserve() const = 0;
};

} // namespace systems
} // namespace avionics

#endif // ELECTRICAL_BUS_INTERFACE_H