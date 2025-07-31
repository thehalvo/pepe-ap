#include "../../include/hal/sensor_hal_interface.h"
#include <stdexcept>
#include <cstring>

namespace autopilot {
namespace hal {

class SimulationSensorHAL : public SensorHALInterface {
public:
    SimulationSensorHAL() = default;
    ~SimulationSensorHAL() override = default;
    
    HALResult initialize(const SensorHardwareConfig& config) override {
        config_ = config;
        initialized_ = true;
        return HALResult::SUCCESS;
    }
    
    HALResult shutdown() override {
        if (acquiring_) {
            stop_data_acquisition();
        }
        initialized_ = false;
        return HALResult::SUCCESS;
    }
    
    HALResult reset() override {
        error_count_ = 0;
        sample_count_ = 0;
        return HALResult::SUCCESS;
    }
    
    HALResult connect_sensor(std::shared_ptr<Sensor> sensor) override {
        if (!initialized_) {
            return HALResult::ERROR_NOT_INITIALIZED;
        }
        sensor_ = sensor;
        return HALResult::SUCCESS;
    }
    
    HALResult disconnect_sensor() override {
        sensor_.reset();
        return HALResult::SUCCESS;
    }
    
    bool is_sensor_connected() const override {
        return sensor_ != nullptr;
    }
    
    HALResult configure_hardware_interface(std::shared_ptr<SensorConnector> connector) override {
        connector_ = connector;
        return connector_->enable();
    }
    
    SensorConnector::ConnectorType get_connector_type() const override {
        return config_.connector_type;
    }
    
    SensorConnector::SignalIntegrity get_signal_integrity() const override {
        if (connector_) {
            return connector_->get_signal_integrity();
        }
        return SensorConnector::SignalIntegrity::FAILED;
    }
    
    HALResult start_data_acquisition() override {
        if (!sensor_ || !connector_) {
            return HALResult::ERROR_NOT_INITIALIZED;
        }
        acquiring_ = true;
        return HALResult::SUCCESS;
    }
    
    HALResult stop_data_acquisition() override {
        acquiring_ = false;
        return HALResult::SUCCESS;
    }
    
    bool is_acquiring_data() const override {
        return acquiring_;
    }
    
    HALResult read_sensor_data(SensorData& data) override {
        if (!acquiring_ || !sensor_) {
            return HALResult::ERROR_NOT_INITIALIZED;
        }
        
        auto result = sensor_->read_data(data);
        if (result == HALResult::SUCCESS) {
            sample_count_++;
            if (calibration_.is_valid) {
                apply_calibration_to_data(data);
            }
        } else {
            error_count_++;
        }
        
        return result;
    }
    
    HALResult read_raw_data(uint8_t* buffer, size_t size, size_t& bytes_read) override {
        if (!connector_) {
            return HALResult::ERROR_NOT_INITIALIZED;
        }
        return connector_->read_raw(buffer, size, bytes_read);
    }
    
    HALResult apply_calibration(const SensorCalibrationData& calibration) override {
        calibration_ = calibration;
        return HALResult::SUCCESS;
    }
    
    SensorCalibrationData get_calibration() const override {
        return calibration_;
    }
    
    HALResult enable_hardware_fault_detection() override {
        fault_detection_enabled_ = true;
        return HALResult::SUCCESS;
    }
    
    HALResult disable_hardware_fault_detection() override {
        fault_detection_enabled_ = false;
        return HALResult::SUCCESS;
    }
    
    bool is_hardware_fault_detected() const override {
        return !hardware_faults_.empty();
    }
    
    std::vector<HardwareFault> get_hardware_faults() const override {
        return hardware_faults_;
    }
    
    HALResult perform_hardware_self_test() override {
        return HALResult::SUCCESS;
    }
    
    HALResult perform_signal_integrity_test() override {
        if (connector_) {
            return connector_->perform_loopback_test();
        }
        return HALResult::ERROR_NOT_INITIALIZED;
    }
    
    HALResult perform_continuity_test() override {
        return HALResult::SUCCESS;
    }
    
    uint32_t get_sample_count() const override {
        return sample_count_;
    }
    
    uint32_t get_error_count() const override {
        return error_count_;
    }
    
    std::chrono::microseconds get_average_latency() const override {
        return std::chrono::microseconds(25);
    }
    
protected:
    void apply_calibration_to_data(SensorData& data) {
        
    }
    
    SensorHardwareConfig config_;
    std::shared_ptr<Sensor> sensor_;
    std::shared_ptr<SensorConnector> connector_;
    SensorCalibrationData calibration_;
    std::vector<HardwareFault> hardware_faults_;
    bool initialized_{false};
    bool acquiring_{false};
    bool fault_detection_enabled_{false};
    uint32_t sample_count_{0};
    uint32_t error_count_{0};
};

class SimulationAirDataHAL : public AirDataSensorHAL, public SimulationSensorHAL {
public:
    HALResult configure_probe_heating(const AirDataHardwareConfig& config) override {
        heating_config_ = config;
        return HALResult::SUCCESS;
    }
    
    HALResult enable_probe_heating() override {
        probe_heating_enabled_ = true;
        return HALResult::SUCCESS;
    }
    
    HALResult disable_probe_heating() override {
        probe_heating_enabled_ = false;
        return HALResult::SUCCESS;
    }
    
    float get_probe_temperature() const override {
        return probe_heating_enabled_ ? heating_config_.target_temperature_c : 15.0f;
    }
    
    HALResult perform_pneumatic_test(uint32_t test_pressure_pa) override {
        last_test_pressure_ = test_pressure_pa;
        return HALResult::SUCCESS;
    }
    
    HALResult perform_leak_test() override {
        return HALResult::SUCCESS;
    }
    
    bool is_probe_blocked() const override {
        return false;
    }
    
    HALResult initialize(const SensorHardwareConfig& config) override {
        return SimulationSensorHAL::initialize(config);
    }
    
    HALResult shutdown() override {
        return SimulationSensorHAL::shutdown();
    }
    
    HALResult reset() override {
        return SimulationSensorHAL::reset();
    }
    
    HALResult connect_sensor(std::shared_ptr<Sensor> sensor) override {
        return SimulationSensorHAL::connect_sensor(sensor);
    }
    
    HALResult disconnect_sensor() override {
        return SimulationSensorHAL::disconnect_sensor();
    }
    
    bool is_sensor_connected() const override {
        return SimulationSensorHAL::is_sensor_connected();
    }
    
    HALResult configure_hardware_interface(std::shared_ptr<SensorConnector> connector) override {
        return SimulationSensorHAL::configure_hardware_interface(connector);
    }
    
    SensorConnector::ConnectorType get_connector_type() const override {
        return SimulationSensorHAL::get_connector_type();
    }
    
    SensorConnector::SignalIntegrity get_signal_integrity() const override {
        return SimulationSensorHAL::get_signal_integrity();
    }
    
    HALResult start_data_acquisition() override {
        return SimulationSensorHAL::start_data_acquisition();
    }
    
    HALResult stop_data_acquisition() override {
        return SimulationSensorHAL::stop_data_acquisition();
    }
    
    bool is_acquiring_data() const override {
        return SimulationSensorHAL::is_acquiring_data();
    }
    
    HALResult read_sensor_data(SensorData& data) override {
        return SimulationSensorHAL::read_sensor_data(data);
    }
    
    HALResult read_raw_data(uint8_t* buffer, size_t size, size_t& bytes_read) override {
        return SimulationSensorHAL::read_raw_data(buffer, size, bytes_read);
    }
    
    HALResult apply_calibration(const SensorCalibrationData& calibration) override {
        return SimulationSensorHAL::apply_calibration(calibration);
    }
    
    SensorCalibrationData get_calibration() const override {
        return SimulationSensorHAL::get_calibration();
    }
    
    HALResult enable_hardware_fault_detection() override {
        return SimulationSensorHAL::enable_hardware_fault_detection();
    }
    
    HALResult disable_hardware_fault_detection() override {
        return SimulationSensorHAL::disable_hardware_fault_detection();
    }
    
    bool is_hardware_fault_detected() const override {
        return SimulationSensorHAL::is_hardware_fault_detected();
    }
    
    std::vector<HardwareFault> get_hardware_faults() const override {
        return SimulationSensorHAL::get_hardware_faults();
    }
    
    HALResult perform_hardware_self_test() override {
        return SimulationSensorHAL::perform_hardware_self_test();
    }
    
    HALResult perform_signal_integrity_test() override {
        return SimulationSensorHAL::perform_signal_integrity_test();
    }
    
    HALResult perform_continuity_test() override {
        return SimulationSensorHAL::perform_continuity_test();
    }
    
    uint32_t get_sample_count() const override {
        return SimulationSensorHAL::get_sample_count();
    }
    
    uint32_t get_error_count() const override {
        return SimulationSensorHAL::get_error_count();
    }
    
    std::chrono::microseconds get_average_latency() const override {
        return SimulationSensorHAL::get_average_latency();
    }
    
private:
    AirDataHardwareConfig heating_config_;
    bool probe_heating_enabled_{false};
    uint32_t last_test_pressure_{0};
};

class SimulationInertialHAL : public InertialSensorHAL, public SimulationSensorHAL {
public:
    HALResult configure_gyro_range(InertialHardwareConfig::GyroRange range) override {
        gyro_range_ = range;
        return HALResult::SUCCESS;
    }
    
    HALResult configure_accel_range(InertialHardwareConfig::AccelRange range) override {
        accel_range_ = range;
        return HALResult::SUCCESS;
    }
    
    HALResult calibrate_gyro_bias() override {
        gyro_calibrated_ = true;
        return HALResult::SUCCESS;
    }
    
    HALResult calibrate_accel_bias() override {
        accel_calibrated_ = true;
        return HALResult::SUCCESS;
    }
    
    float get_gyro_temperature() const override {
        return 25.0f;
    }
    
    float get_accel_temperature() const override {
        return 25.5f;
    }
    
    HALResult perform_vibration_test() override {
        return HALResult::SUCCESS;
    }
    
    HALResult initialize(const SensorHardwareConfig& config) override {
        return SimulationSensorHAL::initialize(config);
    }
    
    HALResult shutdown() override {
        return SimulationSensorHAL::shutdown();
    }
    
    HALResult reset() override {
        return SimulationSensorHAL::reset();
    }
    
    HALResult connect_sensor(std::shared_ptr<Sensor> sensor) override {
        return SimulationSensorHAL::connect_sensor(sensor);
    }
    
    HALResult disconnect_sensor() override {
        return SimulationSensorHAL::disconnect_sensor();
    }
    
    bool is_sensor_connected() const override {
        return SimulationSensorHAL::is_sensor_connected();
    }
    
    HALResult configure_hardware_interface(std::shared_ptr<SensorConnector> connector) override {
        return SimulationSensorHAL::configure_hardware_interface(connector);
    }
    
    SensorConnector::ConnectorType get_connector_type() const override {
        return SimulationSensorHAL::get_connector_type();
    }
    
    SensorConnector::SignalIntegrity get_signal_integrity() const override {
        return SimulationSensorHAL::get_signal_integrity();
    }
    
    HALResult start_data_acquisition() override {
        return SimulationSensorHAL::start_data_acquisition();
    }
    
    HALResult stop_data_acquisition() override {
        return SimulationSensorHAL::stop_data_acquisition();
    }
    
    bool is_acquiring_data() const override {
        return SimulationSensorHAL::is_acquiring_data();
    }
    
    HALResult read_sensor_data(SensorData& data) override {
        return SimulationSensorHAL::read_sensor_data(data);
    }
    
    HALResult read_raw_data(uint8_t* buffer, size_t size, size_t& bytes_read) override {
        return SimulationSensorHAL::read_raw_data(buffer, size, bytes_read);
    }
    
    HALResult apply_calibration(const SensorCalibrationData& calibration) override {
        return SimulationSensorHAL::apply_calibration(calibration);
    }
    
    SensorCalibrationData get_calibration() const override {
        return SimulationSensorHAL::get_calibration();
    }
    
    HALResult enable_hardware_fault_detection() override {
        return SimulationSensorHAL::enable_hardware_fault_detection();
    }
    
    HALResult disable_hardware_fault_detection() override {
        return SimulationSensorHAL::disable_hardware_fault_detection();
    }
    
    bool is_hardware_fault_detected() const override {
        return SimulationSensorHAL::is_hardware_fault_detected();
    }
    
    std::vector<HardwareFault> get_hardware_faults() const override {
        return SimulationSensorHAL::get_hardware_faults();
    }
    
    HALResult perform_hardware_self_test() override {
        return SimulationSensorHAL::perform_hardware_self_test();
    }
    
    HALResult perform_signal_integrity_test() override {
        return SimulationSensorHAL::perform_signal_integrity_test();
    }
    
    HALResult perform_continuity_test() override {
        return SimulationSensorHAL::perform_continuity_test();
    }
    
    uint32_t get_sample_count() const override {
        return SimulationSensorHAL::get_sample_count();
    }
    
    uint32_t get_error_count() const override {
        return SimulationSensorHAL::get_error_count();
    }
    
    std::chrono::microseconds get_average_latency() const override {
        return SimulationSensorHAL::get_average_latency();
    }
    
private:
    InertialHardwareConfig::GyroRange gyro_range_{InertialHardwareConfig::GyroRange::RANGE_250_DPS};
    InertialHardwareConfig::AccelRange accel_range_{InertialHardwareConfig::AccelRange::RANGE_2G};
    bool gyro_calibrated_{false};
    bool accel_calibrated_{false};
};

std::unique_ptr<SensorHALInterface> SensorHALFactory::create_sensor_hal(
    SensorType sensor_type,
    const SensorHALInterface::SensorHardwareConfig& config) {
    
    switch (sensor_type) {
        case SensorType::AIR_DATA:
            return std::make_unique<SimulationAirDataHAL>();
            
        case SensorType::INERTIAL:
            return std::make_unique<SimulationInertialHAL>();
            
        default:
            return std::make_unique<SimulationSensorHAL>();
    }
}

std::unique_ptr<AirDataSensorHAL> SensorHALFactory::create_air_data_hal(
    const AirDataSensorHAL::AirDataHardwareConfig& config) {
    
    auto hal = std::make_unique<SimulationAirDataHAL>();
    hal->configure_probe_heating(config);
    return hal;
}

std::unique_ptr<InertialSensorHAL> SensorHALFactory::create_inertial_hal(
    const InertialSensorHAL::InertialHardwareConfig& config) {
    
    auto hal = std::make_unique<SimulationInertialHAL>();
    hal->configure_gyro_range(config.gyro_range);
    hal->configure_accel_range(config.accel_range);
    return hal;
}

bool SensorHALFactory::is_sensor_type_supported(SensorType type) {
    switch (type) {
        case SensorType::AIR_DATA:
        case SensorType::INERTIAL:
        case SensorType::WEATHER_RADAR:
        case SensorType::RADIO_ALTIMETER:
        case SensorType::WINDSHEAR_DETECTION:
            return true;
        default:
            return false;
    }
}

std::vector<SensorConnector::ConnectorType> SensorHALFactory::get_supported_connectors(SensorType type) {
    switch (type) {
        case SensorType::AIR_DATA:
            return {
                SensorConnector::ConnectorType::ARINC429,
                SensorConnector::ConnectorType::ANALOG,
                SensorConnector::ConnectorType::RS422
            };
            
        case SensorType::INERTIAL:
            return {
                SensorConnector::ConnectorType::ARINC429,
                SensorConnector::ConnectorType::ARINC629,
                SensorConnector::ConnectorType::SPI,
                SensorConnector::ConnectorType::RS422
            };
            
        default:
            return { SensorConnector::ConnectorType::ARINC429 };
    }
}

} // namespace hal
} // namespace autopilot