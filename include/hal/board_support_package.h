#pragma once

#include "hal_types.h"
#include "hal_base.h"
#include <memory>
#include <map>
#include <string>

namespace autopilot {
namespace hal {

class SensorConnector {
public:
    enum class ConnectorType {
        ARINC429,
        ARINC629,
        ARINC664,
        MIL_STD_1553,
        MILSTD1553 = MIL_STD_1553,
        ETHERNET,
        CAN_AEROSPACE,
        RS232,
        RS422,
        RS485,
        ANALOG,
        DISCRETE_IO,
        DISCRETE = DISCRETE_IO,
        SPI,
        I2C,
        AFDX,
        CANOPEN,
        ETHERNET_AFDX,
        USB_3_0,
        WIFI_80211AC,
        CELLULAR_LTE,
        ETHERNET_1000BASE_T
    };
    
    enum class SignalIntegrityLevel {
        EXCELLENT,
        GOOD,
        MARGINAL,
        POOR,
        FAILED
    };

    struct SignalIntegrity {
        double signal_quality{1.0};
        double snr_db{60.0};
        double bit_error_rate{1e-12};
        bool connection_stable{true};
        SignalIntegrityLevel level{SignalIntegrityLevel::EXCELLENT};
    };
    
    struct ConnectorConfig {
        ConnectorType type;
        uint32_t channel_id;
        std::string name;
        uintptr_t base_address;
        uint32_t irq_number;
        bool redundant_channel;
        uint32_t partner_channel_id;
    };
    
    virtual ~SensorConnector() = default;
    
    virtual HALResult configure(const ConnectorConfig& config) = 0;
    virtual HALResult enable() = 0;
    virtual HALResult disable() = 0;
    virtual HALResult reset() = 0;
    
    virtual ConnectorType get_type() const = 0;
    virtual SignalIntegrity get_signal_integrity() const = 0;
    virtual bool is_connected() const = 0;
    virtual HALResult perform_loopback_test() = 0;
    
    virtual HALResult read_raw(uint8_t* buffer, size_t size, size_t& bytes_read) = 0;
    virtual HALResult write_raw(const uint8_t* buffer, size_t size, size_t& bytes_written) = 0;
};

class PowerSupply {
public:
    enum class PowerRail {
        MAIN_3V3,
        MAIN_5V0,
        MAIN_12V0,
        AVIONICS_28V,
        SENSOR_3V3,
        SENSOR_5V0,
        ANALOG_POSITIVE,
        ANALOG_NEGATIVE,
        BACKUP_BATTERY
    };
    
    struct PowerStatus {
        float voltage_v;
        float current_a;
        float temperature_c;
        bool overcurrent_fault;
        bool overvoltage_fault;
        bool undervoltage_fault;
        bool overtemperature_fault;
    };
    
    virtual ~PowerSupply() = default;
    
    virtual HALResult enable_rail(PowerRail rail) = 0;
    virtual HALResult disable_rail(PowerRail rail) = 0;
    virtual PowerStatus get_rail_status(PowerRail rail) const = 0;
    virtual HALResult set_current_limit(PowerRail rail, float limit_a) = 0;
    virtual HALResult reset_fault(PowerRail rail) = 0;
};

class TemperatureMonitor {
public:
    enum class ThermalZone {
        CPU_CORE,
        POWER_SUPPLY,
        SENSOR_INTERFACE,
        ACTUATOR_DRIVER,
        AMBIENT,
        CUSTOM_1,
        CUSTOM_2
    };
    
    struct ThermalStatus {
        float temperature_c;
        float max_temperature_c;
        float min_temperature_c;
        bool overtemperature_warning;
        bool overtemperature_fault;
    };
    
    virtual ~TemperatureMonitor() = default;
    
    virtual ThermalStatus get_zone_temperature(ThermalZone zone) const = 0;
    virtual HALResult set_temperature_limits(ThermalZone zone, float warning_c, float fault_c) = 0;
    virtual HALResult enable_zone_monitoring(ThermalZone zone) = 0;
    virtual HALResult disable_zone_monitoring(ThermalZone zone) = 0;
};

class BoardSupportPackage {
public:
    struct BoardConfiguration {
        BoardType board_type;
        HardwareVersion hardware_version;
        std::string serial_number;
        std::string part_number;
        std::string manufacturer;
        std::chrono::system_clock::time_point manufacture_date;
        std::map<std::string, MemoryRegion> memory_map;
        std::vector<SensorConnector::ConnectorConfig> sensor_connectors;
        std::vector<PowerSupply::PowerRail> available_power_rails;
        std::vector<TemperatureMonitor::ThermalZone> thermal_zones;
    };
    
    virtual ~BoardSupportPackage() = default;
    
    virtual HALResult initialize() = 0;
    virtual HALResult shutdown() = 0;
    virtual HALResult reset() = 0;
    
    virtual BoardConfiguration get_configuration() const = 0;
    virtual HALResult perform_power_on_self_test() = 0;
    virtual HALResult perform_continuous_built_in_test() = 0;
    
    virtual std::shared_ptr<SensorConnector> get_sensor_connector(uint32_t channel_id) = 0;
    virtual std::shared_ptr<PowerSupply> get_power_supply() = 0;
    virtual std::shared_ptr<TemperatureMonitor> get_temperature_monitor() = 0;
    
    virtual HALResult configure_redundancy(uint32_t primary_channel, uint32_t backup_channel) = 0;
    virtual HALResult switch_to_backup_channel(uint32_t channel_id) = 0;
    
    virtual HALResult enable_hardware_watchdog(uint32_t timeout_ms) = 0;
    virtual HALResult kick_hardware_watchdog() = 0;
    virtual HALResult disable_hardware_watchdog() = 0;
    
    virtual HALResult get_unique_id(uint8_t* id_buffer, size_t buffer_size) const = 0;
    virtual HALResult get_boot_reason() const = 0;
    virtual uint32_t get_reset_count() const = 0;
    virtual uint32_t get_operating_hours() const = 0;
};

class BSPFactory {
public:
    static std::unique_ptr<BoardSupportPackage> create_bsp(BoardType board_type);
    static bool is_board_supported(BoardType board_type);
    static std::vector<BoardType> get_available_boards();
};

std::unique_ptr<BoardSupportPackage> createCollinsFccBSP();

} // namespace hal
} // namespace autopilot