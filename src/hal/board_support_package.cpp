#include "../../include/hal/board_support_package.h"
#include <stdexcept>

namespace autopilot {
namespace hal {

class SimulationBSP : public BoardSupportPackage {
public:
    SimulationBSP() {
        config_.board_type = BoardType::SIMULATION_BOARD;
        config_.hardware_version = {1, 0, 0, 1000, "SIM-BSP-1.0"};
        config_.serial_number = "SIM-12345678";
        config_.part_number = "BSP-SIM-001";
        config_.manufacturer = "Autopilot Simulation Inc.";
        config_.manufacture_date = std::chrono::system_clock::now();
        
        config_.memory_map["FLASH"] = {0x08000000, 2 * 1024 * 1024, false, true, false, "Flash Memory"};
        config_.memory_map["RAM"] = {0x20000000, 512 * 1024, true, false, true, "RAM"};
        config_.memory_map["PERIPHERAL"] = {0x40000000, 512 * 1024 * 1024, false, false, true, "Peripherals"};
        
        for (int i = 0; i < 8; ++i) {
            SensorConnector::ConnectorConfig conn_config;
            conn_config.type = SensorConnector::ConnectorType::ARINC429;
            conn_config.channel_id = i;
            conn_config.name = "ARINC429_CH" + std::to_string(i);
            conn_config.base_address = 0x40000000 + i * 0x1000;
            conn_config.irq_number = 32 + i;
            conn_config.redundant_channel = (i < 4);
            conn_config.partner_channel_id = (i < 4) ? i + 4 : i - 4;
            config_.sensor_connectors.push_back(conn_config);
        }
        
        config_.available_power_rails = {
            PowerSupply::PowerRail::MAIN_3V3,
            PowerSupply::PowerRail::MAIN_5V0,
            PowerSupply::PowerRail::SENSOR_3V3,
            PowerSupply::PowerRail::SENSOR_5V0,
            PowerSupply::PowerRail::AVIONICS_28V
        };
        
        config_.thermal_zones = {
            TemperatureMonitor::ThermalZone::CPU_CORE,
            TemperatureMonitor::ThermalZone::POWER_SUPPLY,
            TemperatureMonitor::ThermalZone::SENSOR_INTERFACE,
            TemperatureMonitor::ThermalZone::AMBIENT
        };
    }
    
    HALResult initialize() override {
        initialized_ = true;
        return HALResult::SUCCESS;
    }
    
    HALResult shutdown() override {
        initialized_ = false;
        return HALResult::SUCCESS;
    }
    
    HALResult reset() override {
        reset_count_++;
        return HALResult::SUCCESS;
    }
    
    BoardConfiguration get_configuration() const override {
        return config_;
    }
    
    HALResult perform_power_on_self_test() override {
        post_passed_ = true;
        return HALResult::SUCCESS;
    }
    
    HALResult perform_continuous_built_in_test() override {
        cbit_count_++;
        return HALResult::SUCCESS;
    }
    
    std::shared_ptr<SensorConnector> get_sensor_connector(uint32_t channel_id) override {
        if (channel_id >= config_.sensor_connectors.size()) {
            return nullptr;
        }
        
        return std::make_shared<SimulationSensorConnector>(config_.sensor_connectors[channel_id]);
    }
    
    std::shared_ptr<PowerSupply> get_power_supply() override {
        return std::make_shared<SimulationPowerSupply>();
    }
    
    std::shared_ptr<TemperatureMonitor> get_temperature_monitor() override {
        return std::make_shared<SimulationTemperatureMonitor>();
    }
    
    HALResult configure_redundancy(uint32_t primary_channel, uint32_t backup_channel) override {
        redundancy_pairs_[primary_channel] = backup_channel;
        return HALResult::SUCCESS;
    }
    
    HALResult switch_to_backup_channel(uint32_t channel_id) override {
        auto it = redundancy_pairs_.find(channel_id);
        if (it != redundancy_pairs_.end()) {
            active_channels_[channel_id] = it->second;
            return HALResult::SUCCESS;
        }
        return HALResult::ERROR_INVALID_PARAMETER;
    }
    
    HALResult enable_hardware_watchdog(uint32_t timeout_ms) override {
        watchdog_enabled_ = true;
        watchdog_timeout_ms_ = timeout_ms;
        return HALResult::SUCCESS;
    }
    
    HALResult kick_hardware_watchdog() override {
        last_watchdog_kick_ = std::chrono::steady_clock::now();
        return HALResult::SUCCESS;
    }
    
    HALResult disable_hardware_watchdog() override {
        watchdog_enabled_ = false;
        return HALResult::SUCCESS;
    }
    
    HALResult get_unique_id(uint8_t* id_buffer, size_t buffer_size) const override {
        if (buffer_size < 16) {
            return HALResult::ERROR_INVALID_PARAMETER;
        }
        
        const uint8_t sim_id[] = {0x01, 0x23, 0x45, 0x67, 0x89, 0xAB, 0xCD, 0xEF,
                                 0xFE, 0xDC, 0xBA, 0x98, 0x76, 0x54, 0x32, 0x10};
        std::memcpy(id_buffer, sim_id, 16);
        return HALResult::SUCCESS;
    }
    
    HALResult get_boot_reason() const override {
        return HALResult::SUCCESS;
    }
    
    uint32_t get_reset_count() const override {
        return reset_count_;
    }
    
    uint32_t get_operating_hours() const override {
        auto now = std::chrono::steady_clock::now();
        auto duration = std::chrono::duration_cast<std::chrono::hours>(now - start_time_);
        return static_cast<uint32_t>(duration.count());
    }
    
private:
    class SimulationSensorConnector : public SensorConnector {
    public:
        explicit SimulationSensorConnector(const ConnectorConfig& config) : config_(config) {}
        
        HALResult configure(const ConnectorConfig& config) override {
            config_ = config;
            return HALResult::SUCCESS;
        }
        
        HALResult enable() override {
            enabled_ = true;
            return HALResult::SUCCESS;
        }
        
        HALResult disable() override {
            enabled_ = false;
            return HALResult::SUCCESS;
        }
        
        HALResult reset() override {
            return HALResult::SUCCESS;
        }
        
        ConnectorType get_type() const override {
            return config_.type;
        }
        
        SignalIntegrity get_signal_integrity() const override {
            return SignalIntegrity{1.0, 60.0, 1e-12, true, SignalIntegrityLevel::EXCELLENT};
        }
        
        bool is_connected() const override {
            return enabled_;
        }
        
        HALResult perform_loopback_test() override {
            return HALResult::SUCCESS;
        }
        
        HALResult read_raw(uint8_t* buffer, size_t size, size_t& bytes_read) override {
            bytes_read = std::min(size, size_t(64));
            std::memset(buffer, 0xAA, bytes_read);
            return HALResult::SUCCESS;
        }
        
        HALResult write_raw(const uint8_t* buffer, size_t size, size_t& bytes_written) override {
            bytes_written = size;
            return HALResult::SUCCESS;
        }
        
    private:
        ConnectorConfig config_;
        bool enabled_{false};
    };
    
    class SimulationPowerSupply : public PowerSupply {
    public:
        HALResult enable_rail(PowerRail rail) override {
            rail_states_[rail] = true;
            return HALResult::SUCCESS;
        }
        
        HALResult disable_rail(PowerRail rail) override {
            rail_states_[rail] = false;
            return HALResult::SUCCESS;
        }
        
        PowerStatus get_rail_status(PowerRail rail) const override {
            PowerStatus status;
            
            switch (rail) {
                case PowerRail::MAIN_3V3:
                    status.voltage_v = 3.3f;
                    break;
                case PowerRail::MAIN_5V0:
                case PowerRail::SENSOR_5V0:
                    status.voltage_v = 5.0f;
                    break;
                case PowerRail::MAIN_12V0:
                    status.voltage_v = 12.0f;
                    break;
                case PowerRail::AVIONICS_28V:
                    status.voltage_v = 28.0f;
                    break;
                default:
                    status.voltage_v = 0.0f;
            }
            
            status.current_a = 0.5f;
            status.temperature_c = 25.0f;
            status.overcurrent_fault = false;
            status.overvoltage_fault = false;
            status.undervoltage_fault = false;
            status.overtemperature_fault = false;
            
            auto it = rail_states_.find(rail);
            if (it == rail_states_.end() || !it->second) {
                status.voltage_v = 0.0f;
                status.current_a = 0.0f;
            }
            
            return status;
        }
        
        HALResult set_current_limit(PowerRail rail, float limit_a) override {
            current_limits_[rail] = limit_a;
            return HALResult::SUCCESS;
        }
        
        HALResult reset_fault(PowerRail rail) override {
            return HALResult::SUCCESS;
        }
        
    private:
        std::map<PowerRail, bool> rail_states_;
        std::map<PowerRail, float> current_limits_;
    };
    
    class SimulationTemperatureMonitor : public TemperatureMonitor {
    public:
        ThermalStatus get_zone_temperature(ThermalZone zone) const override {
            ThermalStatus status;
            status.temperature_c = 25.0f + static_cast<float>(zone) * 5.0f;
            status.max_temperature_c = status.temperature_c + 10.0f;
            status.min_temperature_c = status.temperature_c - 10.0f;
            status.overtemperature_warning = false;
            status.overtemperature_fault = false;
            return status;
        }
        
        HALResult set_temperature_limits(ThermalZone zone, float warning_c, float fault_c) override {
            limits_[zone] = {warning_c, fault_c};
            return HALResult::SUCCESS;
        }
        
        HALResult enable_zone_monitoring(ThermalZone zone) override {
            monitoring_enabled_[zone] = true;
            return HALResult::SUCCESS;
        }
        
        HALResult disable_zone_monitoring(ThermalZone zone) override {
            monitoring_enabled_[zone] = false;
            return HALResult::SUCCESS;
        }
        
    private:
        std::map<ThermalZone, std::pair<float, float>> limits_;
        std::map<ThermalZone, bool> monitoring_enabled_;
    };
    
    BoardConfiguration config_;
    bool initialized_{false};
    bool post_passed_{false};
    uint32_t cbit_count_{0};
    uint32_t reset_count_{0};
    bool watchdog_enabled_{false};
    uint32_t watchdog_timeout_ms_{0};
    std::chrono::steady_clock::time_point last_watchdog_kick_;
    std::chrono::steady_clock::time_point start_time_{std::chrono::steady_clock::now()};
    std::map<uint32_t, uint32_t> redundancy_pairs_;
    std::map<uint32_t, uint32_t> active_channels_;
};

std::unique_ptr<BoardSupportPackage> BSPFactory::create_bsp(BoardType board_type) {
    switch (board_type) {
        case BoardType::SIMULATION_BOARD:
            return std::make_unique<SimulationBSP>();

        case BoardType::AVIONICS_FCC:
            return createCollinsFccBSP();

        default:
            throw std::runtime_error("Unsupported board type");
    }
}

bool BSPFactory::is_board_supported(BoardType board_type) {
    return board_type == BoardType::SIMULATION_BOARD ||
           board_type == BoardType::AVIONICS_FCC;
}

std::vector<BoardType> BSPFactory::get_available_boards() {
    return { BoardType::SIMULATION_BOARD, BoardType::AVIONICS_FCC };
}

} // namespace hal
} // namespace autopilot