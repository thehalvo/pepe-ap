#include "../../include/hal/board_support_package.h"
#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <limits>
#include <mutex>
#include <stdexcept>
#include <vector>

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

        for (const auto& connector_config : config_.sensor_connectors) {
            sensor_connectors_[connector_config.channel_id] =
                std::make_shared<SimulationSensorConnector>(connector_config);
        }
        power_supply_ = std::make_shared<SimulationPowerSupply>();
        temperature_monitor_ = std::make_shared<SimulationTemperatureMonitor>();
    }
    
    HALResult initialize() override {
        if (initialized_.exchange(true)) {
            return HALResult::ERROR_ALREADY_INITIALIZED;
        }

        for (const auto& connector : sensor_connectors_) {
            if (!connector.second || connector.second->enable() != HALResult::SUCCESS) {
                initialized_ = false;
                return HALResult::HARDWARE_INIT_ERROR;
            }
        }

        for (const auto rail : config_.available_power_rails) {
            if (!power_supply_ ||
                power_supply_->enable_rail(rail) != HALResult::SUCCESS) {
                initialized_ = false;
                return HALResult::HARDWARE_INIT_ERROR;
            }
        }

        for (const auto zone : config_.thermal_zones) {
            if (!temperature_monitor_ ||
                temperature_monitor_->enable_zone_monitoring(zone) !=
                    HALResult::SUCCESS) {
                initialized_ = false;
                return HALResult::HARDWARE_INIT_ERROR;
            }
        }

        start_time_ = std::chrono::steady_clock::now();
        initialized_ = true;
        return HALResult::SUCCESS;
    }
    
    HALResult shutdown() override {
        if (!initialized_.exchange(false)) {
            return HALResult::ERROR_NOT_INITIALIZED;
        }

        for (const auto& connector : sensor_connectors_) {
            if (connector.second) {
                connector.second->disable();
            }
        }
        for (const auto rail : config_.available_power_rails) {
            if (power_supply_) {
                power_supply_->disable_rail(rail);
            }
        }
        for (const auto zone : config_.thermal_zones) {
            if (temperature_monitor_) {
                temperature_monitor_->disable_zone_monitoring(zone);
            }
        }

        initialized_ = false;
        return HALResult::SUCCESS;
    }
    
    HALResult reset() override {
        reset_count_++;
        if (!initialized_) {
            return HALResult::SUCCESS;
        }
        const auto shutdown_result = shutdown();
        if (shutdown_result != HALResult::SUCCESS) {
            return shutdown_result;
        }
        return initialize();
    }
    
    BoardConfiguration get_configuration() const override {
        return config_;
    }
    
    HALResult perform_power_on_self_test() override {
        if (!initialized_) {
            post_passed_ = false;
            return HALResult::ERROR_NOT_INITIALIZED;
        }

        bool passed = true;
        for (const auto& connector : sensor_connectors_) {
            passed = connector.second && connector.second->is_connected() &&
                     connector.second->perform_loopback_test() == HALResult::SUCCESS &&
                     passed;
        }

        for (const auto rail : config_.available_power_rails) {
            const auto status = power_supply_->get_rail_status(rail);
            passed = std::isfinite(status.voltage_v) && status.voltage_v > 0.0f &&
                     std::isfinite(status.current_a) && status.current_a >= 0.0f &&
                     !status.overcurrent_fault && !status.overvoltage_fault &&
                     !status.undervoltage_fault && !status.overtemperature_fault &&
                     passed;
        }

        for (const auto zone : config_.thermal_zones) {
            const auto status = temperature_monitor_->get_zone_temperature(zone);
            passed = std::isfinite(status.temperature_c) &&
                     !status.overtemperature_fault && passed;
        }

        post_passed_ = passed;
        return passed ? HALResult::SUCCESS : HALResult::ERROR_SELF_TEST_FAILED;
    }
    
    HALResult perform_continuous_built_in_test() override {
        if (!initialized_) {
            return HALResult::ERROR_NOT_INITIALIZED;
        }

        cbit_count_++;
        for (const auto& connector : sensor_connectors_) {
            if (!connector.second || !connector.second->is_connected()) {
                return HALResult::ERROR_COMMUNICATION;
            }
            const auto integrity = connector.second->get_signal_integrity();
            if (!integrity.connection_stable || integrity.signal_quality < 0.8 ||
                integrity.bit_error_rate > 1.0e-6) {
                return HALResult::SIGNAL_INTEGRITY_ERROR;
            }
        }

        for (const auto rail : config_.available_power_rails) {
            const auto status = power_supply_->get_rail_status(rail);
            if (!std::isfinite(status.voltage_v) || status.voltage_v <= 0.0f ||
                status.overcurrent_fault || status.overvoltage_fault ||
                status.undervoltage_fault || status.overtemperature_fault) {
                return HALResult::ERROR_POWER_FAULT;
            }
        }

        for (const auto zone : config_.thermal_zones) {
            if (temperature_monitor_->get_zone_temperature(zone).overtemperature_fault) {
                return HALResult::ERROR_OVERTEMPERATURE;
            }
        }

        return HALResult::SUCCESS;
    }
    
    std::shared_ptr<SensorConnector> get_sensor_connector(uint32_t channel_id) override {
        const auto it = sensor_connectors_.find(channel_id);
        return it == sensor_connectors_.end() ? nullptr : it->second;
    }
    
    std::shared_ptr<PowerSupply> get_power_supply() override {
        return power_supply_;
    }
    
    std::shared_ptr<TemperatureMonitor> get_temperature_monitor() override {
        return temperature_monitor_;
    }
    
    HALResult configure_redundancy(uint32_t primary_channel, uint32_t backup_channel) override {
        if (sensor_connectors_.find(primary_channel) == sensor_connectors_.end() ||
            sensor_connectors_.find(backup_channel) == sensor_connectors_.end()) {
            return HALResult::ERROR_INVALID_PARAMETER;
        }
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
        if (!initialized_) {
            return HALResult::ERROR_NOT_INITIALIZED;
        }
        if (timeout_ms < 10 || timeout_ms > 10000) {
            return HALResult::ERROR_INVALID_PARAMETER;
        }
        watchdog_enabled_ = true;
        watchdog_timeout_ms_ = timeout_ms;
        return HALResult::SUCCESS;
    }
    
    HALResult kick_hardware_watchdog() override {
        if (!watchdog_enabled_) {
            return HALResult::ERROR_NOT_INITIALIZED;
        }
        last_watchdog_kick_ = std::chrono::steady_clock::now();
        return HALResult::SUCCESS;
    }
    
    HALResult disable_hardware_watchdog() override {
        watchdog_enabled_ = false;
        return HALResult::SUCCESS;
    }
    
    HALResult get_unique_id(uint8_t* id_buffer, size_t buffer_size) const override {
        if (id_buffer == nullptr || buffer_size < 16) {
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
            std::lock_guard<std::mutex> lock(mutex_);
            config_ = config;
            return HALResult::SUCCESS;
        }
        
        HALResult enable() override {
            std::lock_guard<std::mutex> lock(mutex_);
            enabled_ = true;
            return HALResult::SUCCESS;
        }
        
        HALResult disable() override {
            std::lock_guard<std::mutex> lock(mutex_);
            enabled_ = false;
            return HALResult::SUCCESS;
        }
        
        HALResult reset() override {
            std::lock_guard<std::mutex> lock(mutex_);
            loopback_frame_.clear();
            return HALResult::SUCCESS;
        }
        
        ConnectorType get_type() const override {
            std::lock_guard<std::mutex> lock(mutex_);
            return config_.type;
        }
        
        SignalIntegrity get_signal_integrity() const override {
            std::lock_guard<std::mutex> lock(mutex_);
            if (!enabled_) {
                return SignalIntegrity{0.0, 0.0, 1.0, false,
                                       SignalIntegrityLevel::FAILED};
            }
            return SignalIntegrity{1.0, 60.0, 1e-12, true,
                                   SignalIntegrityLevel::EXCELLENT};
        }
        
        bool is_connected() const override {
            std::lock_guard<std::mutex> lock(mutex_);
            return enabled_;
        }
        
        HALResult perform_loopback_test() override {
            {
                std::lock_guard<std::mutex> lock(mutex_);
                if (!enabled_) {
                    return HALResult::ERROR_NOT_INITIALIZED;
                }
            }

            constexpr std::array<uint8_t, 16> test_frame = {
                0x55, 0xAA, 0x12, 0x34, 0xDE, 0xAD, 0xBE, 0xEF,
                0x00, 0xFF, 0x5A, 0xA5, 0xC3, 0x3C, 0x69, 0x96};
            std::array<uint8_t, test_frame.size()> received{};
            size_t bytes_written = 0;
            size_t bytes_read = 0;
            if (write_raw(test_frame.data(), test_frame.size(), bytes_written) !=
                    HALResult::SUCCESS ||
                bytes_written != test_frame.size() ||
                read_raw(received.data(), received.size(), bytes_read) !=
                    HALResult::SUCCESS ||
                bytes_read != received.size() || received != test_frame) {
                return HALResult::ERROR_COMMUNICATION;
            }
            return HALResult::SUCCESS;
        }
        
        HALResult read_raw(uint8_t* buffer, size_t size, size_t& bytes_read) override {
            std::lock_guard<std::mutex> lock(mutex_);
            bytes_read = 0;
            if (!enabled_) {
                return HALResult::ERROR_NOT_INITIALIZED;
            }
            if (buffer == nullptr && size != 0) {
                return HALResult::NULL_POINTER_ERROR;
            }

            const size_t available = loopback_frame_.empty()
                ? std::min(size, size_t(64))
                : std::min(size, loopback_frame_.size());
            if (loopback_frame_.empty()) {
                if (available > 0) {
                    std::fill(buffer, buffer + available, 0xAA);
                }
            } else if (available > 0) {
                std::copy_n(loopback_frame_.begin(), available, buffer);
            }
            bytes_read = available;
            return HALResult::SUCCESS;
        }
        
        HALResult write_raw(const uint8_t* buffer, size_t size, size_t& bytes_written) override {
            std::lock_guard<std::mutex> lock(mutex_);
            bytes_written = 0;
            if (!enabled_) {
                return HALResult::ERROR_NOT_INITIALIZED;
            }
            if (buffer == nullptr && size != 0) {
                return HALResult::NULL_POINTER_ERROR;
            }
            if (size == 0) {
                loopback_frame_.clear();
            } else {
                loopback_frame_.assign(buffer, buffer + size);
            }
            bytes_written = size;
            return HALResult::SUCCESS;
        }
        
    private:
        ConnectorConfig config_;
        bool enabled_{false};
        std::vector<uint8_t> loopback_frame_;
        mutable std::mutex mutex_;
    };
    
    class SimulationPowerSupply : public PowerSupply {
    public:
        HALResult enable_rail(PowerRail rail) override {
            std::lock_guard<std::mutex> lock(mutex_);
            rail_states_[rail] = true;
            return HALResult::SUCCESS;
        }
        
        HALResult disable_rail(PowerRail rail) override {
            std::lock_guard<std::mutex> lock(mutex_);
            rail_states_[rail] = false;
            return HALResult::SUCCESS;
        }
        
        PowerStatus get_rail_status(PowerRail rail) const override {
            std::lock_guard<std::mutex> lock(mutex_);
            PowerStatus status{};
            
            switch (rail) {
                case PowerRail::MAIN_3V3:
                case PowerRail::SENSOR_3V3:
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
                case PowerRail::ANALOG_POSITIVE:
                    status.voltage_v = 5.0f;
                    break;
                case PowerRail::ANALOG_NEGATIVE:
                    status.voltage_v = -5.0f;
                    break;
                case PowerRail::BACKUP_BATTERY:
                    status.voltage_v = 24.0f;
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
            if (!std::isfinite(limit_a) || limit_a <= 0.0f) {
                return HALResult::ERROR_INVALID_PARAMETER;
            }
            std::lock_guard<std::mutex> lock(mutex_);
            current_limits_[rail] = limit_a;
            return HALResult::SUCCESS;
        }
        
        HALResult reset_fault(PowerRail rail) override {
            std::lock_guard<std::mutex> lock(mutex_);
            rail_states_[rail] = true;
            return HALResult::SUCCESS;
        }
        
    private:
        std::map<PowerRail, bool> rail_states_;
        std::map<PowerRail, float> current_limits_;
        mutable std::mutex mutex_;
    };
    
    class SimulationTemperatureMonitor : public TemperatureMonitor {
    public:
        ThermalStatus get_zone_temperature(ThermalZone zone) const override {
            std::lock_guard<std::mutex> lock(mutex_);
            ThermalStatus status{};
            status.temperature_c = 25.0f + static_cast<float>(zone) * 5.0f;
            status.max_temperature_c = status.temperature_c + 10.0f;
            status.min_temperature_c = status.temperature_c - 10.0f;
            const auto limit_it = limits_.find(zone);
            status.overtemperature_warning = limit_it != limits_.end() &&
                status.temperature_c >= limit_it->second.first;
            status.overtemperature_fault = limit_it != limits_.end() &&
                status.temperature_c >= limit_it->second.second;
            return status;
        }
        
        HALResult set_temperature_limits(ThermalZone zone, float warning_c, float fault_c) override {
            if (!std::isfinite(warning_c) || !std::isfinite(fault_c) ||
                warning_c >= fault_c) {
                return HALResult::ERROR_INVALID_PARAMETER;
            }
            std::lock_guard<std::mutex> lock(mutex_);
            limits_[zone] = {warning_c, fault_c};
            return HALResult::SUCCESS;
        }
        
        HALResult enable_zone_monitoring(ThermalZone zone) override {
            std::lock_guard<std::mutex> lock(mutex_);
            monitoring_enabled_[zone] = true;
            return HALResult::SUCCESS;
        }
        
        HALResult disable_zone_monitoring(ThermalZone zone) override {
            std::lock_guard<std::mutex> lock(mutex_);
            monitoring_enabled_[zone] = false;
            return HALResult::SUCCESS;
        }
        
    private:
        std::map<ThermalZone, std::pair<float, float>> limits_;
        std::map<ThermalZone, bool> monitoring_enabled_;
        mutable std::mutex mutex_;
    };
    
    BoardConfiguration config_;
    uint32_t watchdog_timeout_ms_{0};
    std::chrono::steady_clock::time_point last_watchdog_kick_;
    std::chrono::steady_clock::time_point start_time_{std::chrono::steady_clock::now()};
    std::map<uint32_t, uint32_t> redundancy_pairs_;
    std::map<uint32_t, uint32_t> active_channels_;
    std::map<uint32_t, std::shared_ptr<SensorConnector>> sensor_connectors_;
    std::shared_ptr<PowerSupply> power_supply_;
    std::shared_ptr<TemperatureMonitor> temperature_monitor_;
    std::atomic<bool> initialized_{false};
    std::atomic<bool> post_passed_{false};
    std::atomic<uint32_t> cbit_count_{0};
    std::atomic<uint32_t> reset_count_{0};
    std::atomic<bool> watchdog_enabled_{false};
    mutable std::mutex mutex_;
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
