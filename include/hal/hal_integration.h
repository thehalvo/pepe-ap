#pragma once

#include "hal_base.h"
#include "board_support_package.h"
#include "sensor_hal_interface.h"
#include "../sensor_interface.h"
#include "../flight_control_computer.h"
#include <memory>

namespace autopilot {
namespace hal {

class HALIntegration {
public:
    struct IntegrationConfig {
        HardwarePlatform platform;
        BoardType board_type;
        bool enable_redundancy;
        bool enable_hardware_monitoring;
        std::chrono::milliseconds watchdog_timeout{100};
    };
    
    HALIntegration() = default;
    ~HALIntegration() {
        shutdown();
    }
    
    HALResult initialize(const IntegrationConfig& config) {
        config_ = config;
        monitoring_enabled_.store(true);
        
        hal_ = HALFactory::create_hal(config.platform, config.board_type);
        if (!hal_) {
            return HALResult::ERROR_NOT_SUPPORTED;
        }
        
        auto result = hal_->initialize();
        if (result != HALResult::SUCCESS) {
            return result;
        }
        
        bsp_ = BSPFactory::create_bsp(config.board_type);
        if (!bsp_) {
            return HALResult::ERROR_NOT_SUPPORTED;
        }
        
        result = bsp_->initialize();
        if (result != HALResult::SUCCESS) {
            return result;
        }
        
        if (config.enable_hardware_monitoring) {
            result = enable_hardware_monitoring();
            if (result != HALResult::SUCCESS) {
                return result;
            }
        }
        
        initialized_ = true;
        return HALResult::SUCCESS;
    }
    
    HALResult shutdown() {
        monitoring_enabled_.store(false);
        if (monitoring_thread_.joinable()) {
            monitoring_thread_.join();
        }

        if (!initialized_) {
            return HALResult::ERROR_NOT_INITIALIZED;
        }
        
        for (auto& [id, sensor_hal] : sensor_interfaces_) {
            sensor_hal->shutdown();
        }
        sensor_interfaces_.clear();
        
        if (bsp_) {
            bsp_->disable_hardware_watchdog();
            bsp_->shutdown();
        }
        
        if (hal_) {
            hal_->shutdown();
        }
        
        initialized_ = false;
        return HALResult::SUCCESS;
    }
    
    HALResult connect_sensor(std::shared_ptr<Sensor> sensor, uint32_t channel_id) {
        if (!initialized_) {
            return HALResult::ERROR_NOT_INITIALIZED;
        }

        if (!sensor) {
            return HALResult::ERROR_INVALID_PARAMETER;
        }
        
        auto connector = bsp_->get_sensor_connector(channel_id);
        if (!connector) {
            return HALResult::ERROR_INVALID_PARAMETER;
        }
        
        SensorHALInterface::SensorHardwareConfig hal_config;
        hal_config.sensor_id = sensor->getName();
        hal_config.channel_id = channel_id;
        hal_config.sampling_rate_hz = 40;
        hal_config.enable_hardware_filtering = true;
        hal_config.enable_redundancy = config_.enable_redundancy;
        hal_config.timeout = std::chrono::milliseconds(50);
        hal_config.interrupt_priority = InterruptPriority::HIGH;

        // Convert sensor type string to enum
        SensorType sensor_type_enum = SensorType::UNKNOWN;
        auto sensor_type_str = sensor->getType();
        if (sensor_type_str == "AIR_DATA" || sensor_type_str == "air_data") {
            sensor_type_enum = SensorType::AIR_DATA;
        } else if (sensor_type_str == "INERTIAL" || sensor_type_str == "inertial") {
            sensor_type_enum = SensorType::INERTIAL;
        }
        auto sensor_hal = SensorHALFactory::create_sensor_hal(sensor_type_enum, hal_config);
        if (!sensor_hal) {
            return HALResult::ERROR_NOT_SUPPORTED;
        }
        
        auto result = sensor_hal->initialize(hal_config);
        if (result != HALResult::SUCCESS) {
            return result;
        }
        
        result = sensor_hal->configure_hardware_interface(connector);
        if (result != HALResult::SUCCESS) {
            return result;
        }
        
        result = sensor_hal->connect_sensor(sensor);
        if (result != HALResult::SUCCESS) {
            return result;
        }
        
        sensor_interfaces_[channel_id] = std::shared_ptr<SensorHALInterface>(std::move(sensor_hal));
        connected_sensors_[channel_id] = sensor;
        
        return HALResult::SUCCESS;
    }
    
    HALResult disconnect_sensor(uint32_t channel_id) {
        auto it = sensor_interfaces_.find(channel_id);
        if (it == sensor_interfaces_.end()) {
            return HALResult::ERROR_INVALID_PARAMETER;
        }
        
        it->second->disconnect_sensor();
        it->second->shutdown();
        sensor_interfaces_.erase(it);
        connected_sensors_.erase(channel_id);
        
        return HALResult::SUCCESS;
    }
    
    HALResult start_data_acquisition(uint32_t channel_id) {
        auto it = sensor_interfaces_.find(channel_id);
        if (it == sensor_interfaces_.end()) {
            return HALResult::ERROR_INVALID_PARAMETER;
        }
        
        return it->second->start_data_acquisition();
    }
    
    HALResult stop_data_acquisition(uint32_t channel_id) {
        auto it = sensor_interfaces_.find(channel_id);
        if (it == sensor_interfaces_.end()) {
            return HALResult::ERROR_INVALID_PARAMETER;
        }
        
        return it->second->stop_data_acquisition();
    }
    
    HALResult read_sensor_data(uint32_t channel_id, ap::SensorData& data) {
        auto it = sensor_interfaces_.find(channel_id);
        if (it == sensor_interfaces_.end()) {
            return HALResult::ERROR_INVALID_PARAMETER;
        }
        
        return it->second->read_sensor_data(data);
    }
    
    HALResult perform_system_test() {
        if (!initialized_) {
            return HALResult::ERROR_NOT_INITIALIZED;
        }
        
        auto result = hal_->perform_self_test();
        if (result != HALResult::SUCCESS) {
            return result;
        }
        
        result = bsp_->perform_power_on_self_test();
        if (result != HALResult::SUCCESS) {
            return result;
        }
        
        for (auto& [id, sensor_hal] : sensor_interfaces_) {
            result = sensor_hal->perform_hardware_self_test();
            if (result != HALResult::SUCCESS) {
                return result;
            }
        }
        
        return HALResult::SUCCESS;
    }
    
    HALResult configure_redundancy(uint32_t primary_channel, uint32_t backup_channel) {
        if (!bsp_) {
            return HALResult::ERROR_NOT_INITIALIZED;
        }
        
        return bsp_->configure_redundancy(primary_channel, backup_channel);
    }
    
    HALResult switch_to_backup(uint32_t channel_id) {
        if (!bsp_) {
            return HALResult::ERROR_NOT_INITIALIZED;
        }
        
        return bsp_->switch_to_backup_channel(channel_id);
    }
    
    std::shared_ptr<HALBase> get_hal() const { return hal_; }
    std::shared_ptr<BoardSupportPackage> get_bsp() const { return bsp_; }
    
    bool is_initialized() const { return initialized_; }
    
    HardwareVersion get_hardware_version() const {
        if (hal_) {
            return hal_->get_hardware_version();
        }
        return HardwareVersion{};
    }
    
    HardwareCapabilities get_capabilities() const {
        if (hal_) {
            return hal_->get_capabilities();
        }
        return HardwareCapabilities{};
    }
    
private:
    HALResult enable_hardware_monitoring() {
        if (!bsp_) {
            return HALResult::ERROR_NOT_INITIALIZED;
        }
        
        auto result = bsp_->enable_hardware_watchdog(config_.watchdog_timeout.count());
        if (result != HALResult::SUCCESS) {
            return result;
        }
        
        monitoring_thread_ = std::thread([this]() {
            while (monitoring_enabled_) {
                bsp_->kick_hardware_watchdog();
                bsp_->perform_continuous_built_in_test();
                
                auto power_supply = bsp_->get_power_supply();
                if (power_supply) {
                    for (auto rail : {PowerSupply::PowerRail::MAIN_3V3, 
                                     PowerSupply::PowerRail::MAIN_5V0,
                                     PowerSupply::PowerRail::SENSOR_3V3}) {
                        auto status = power_supply->get_rail_status(rail);
                        if (status.overvoltage_fault || status.undervoltage_fault || 
                            status.overcurrent_fault || status.overtemperature_fault) {
                            
                        }
                    }
                }
                
                std::this_thread::sleep_for(std::chrono::milliseconds(50));
            }
        });
        
        return HALResult::SUCCESS;
    }
    
    IntegrationConfig config_;
    std::shared_ptr<HALBase> hal_;
    std::shared_ptr<BoardSupportPackage> bsp_;
    std::map<uint32_t, std::shared_ptr<SensorHALInterface>> sensor_interfaces_;
    std::map<uint32_t, std::shared_ptr<Sensor>> connected_sensors_;
    bool initialized_{false};
    std::atomic<bool> monitoring_enabled_{true};
    std::thread monitoring_thread_;
};

} // namespace hal
} // namespace autopilot
