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
        return SensorConnector::SignalIntegrity{0.0, 0.0, 1.0, false, SensorConnector::SignalIntegrityLevel::FAILED};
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
    
    HALResult read_sensor_data(ap::SensorData& data) override {
        if (!acquiring_ || !sensor_) {
            return HALResult::ERROR_NOT_INITIALIZED;
        }

        auto result = sensor_->read();
        if (result == ap::StatusCode::OK) {
            sample_count_++;
            if (calibration_.is_valid) {
                apply_calibration_to_data(data);
            }
            return HALResult::SUCCESS;
        } else {
            error_count_++;
            return HALResult::ERROR_COMMUNICATION;
        }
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
    void apply_calibration_to_data(ap::SensorData& /* data */) {
        // Calibration application placeholder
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

class SimulationAirDataHAL : public AirDataSensorHAL {
public:
    SimulationAirDataHAL() = default;
    ~SimulationAirDataHAL() override = default;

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
        return SensorConnector::SignalIntegrity{0.0, 0.0, 1.0, false, SensorConnector::SignalIntegrityLevel::FAILED};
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

    HALResult read_sensor_data(ap::SensorData& data) override {
        if (!acquiring_ || !sensor_) {
            return HALResult::ERROR_NOT_INITIALIZED;
        }
        auto result = sensor_->read();
        if (result == ap::StatusCode::OK) {
            auto air_data_sensor = std::dynamic_pointer_cast<ap::AirDataSensor>(sensor_);
            if (!air_data_sensor || !air_data_sensor->isValid()) {
                error_count_++;
                return HALResult::ERROR_COMMUNICATION;
            }

            data.airspeed_knots = air_data_sensor->getAirspeed();
            data.altitude_ft = air_data_sensor->getAltitude();
            data.aoa_deg = air_data_sensor->getAngleOfAttack();
            data.airspeed_valid = true;
            data.altitude_valid = true;
            data.aoa_valid = true;
            data.sideslip_valid = true;
            data.state.airspeed = data.airspeed_knots;
            data.state.altitude = data.altitude_ft;
            data.state.angle_of_attack = data.aoa_deg;
            data.state.sideslip_angle = air_data_sensor->getSideslipAngle();
            data.state.timestamp = std::chrono::steady_clock::now();
            sample_count_++;
            return HALResult::SUCCESS;
        }
        error_count_++;
        return HALResult::ERROR_COMMUNICATION;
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

private:
    SensorHardwareConfig config_;
    std::shared_ptr<Sensor> sensor_;
    std::shared_ptr<SensorConnector> connector_;
    SensorCalibrationData calibration_;
    std::vector<HardwareFault> hardware_faults_;
    AirDataHardwareConfig heating_config_;
    bool initialized_{false};
    bool acquiring_{false};
    bool fault_detection_enabled_{false};
    bool probe_heating_enabled_{false};
    uint32_t sample_count_{0};
    uint32_t error_count_{0};
    uint32_t last_test_pressure_{0};
};

class SimulationInertialHAL : public InertialSensorHAL {
public:
    SimulationInertialHAL() = default;
    ~SimulationInertialHAL() override = default;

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
        return SensorConnector::SignalIntegrity{0.0, 0.0, 1.0, false, SensorConnector::SignalIntegrityLevel::FAILED};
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

    HALResult read_sensor_data(ap::SensorData& data) override {
        if (!acquiring_ || !sensor_) {
            return HALResult::ERROR_NOT_INITIALIZED;
        }
        auto result = sensor_->read();
        if (result == ap::StatusCode::OK) {
            auto inertial_sensor = std::dynamic_pointer_cast<ap::InertialSensor>(sensor_);
            if (!inertial_sensor || !inertial_sensor->isValid()) {
                error_count_++;
                return HALResult::ERROR_COMMUNICATION;
            }

            data.attitude = inertial_sensor->getAttitude();
            inertial_sensor->getAngularRates(
                data.state.pitch_rate,
                data.state.roll_rate,
                data.state.yaw_rate);
            inertial_sensor->getAccelerations(
                data.state.nx,
                data.state.ny,
                data.state.nz);
            data.attitude_valid = true;
            data.rates_valid = true;
            data.state.attitude = data.attitude;
            data.state.timestamp = std::chrono::steady_clock::now();
            sample_count_++;
            return HALResult::SUCCESS;
        }
        error_count_++;
        return HALResult::ERROR_COMMUNICATION;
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

private:
    SensorHardwareConfig config_;
    std::shared_ptr<Sensor> sensor_;
    std::shared_ptr<SensorConnector> connector_;
    SensorCalibrationData calibration_;
    std::vector<HardwareFault> hardware_faults_;
    InertialHardwareConfig::GyroRange gyro_range_{InertialHardwareConfig::GyroRange::RANGE_250_DPS};
    InertialHardwareConfig::AccelRange accel_range_{InertialHardwareConfig::AccelRange::RANGE_2G};
    bool initialized_{false};
    bool acquiring_{false};
    bool fault_detection_enabled_{false};
    bool gyro_calibrated_{false};
    bool accel_calibrated_{false};
    uint32_t sample_count_{0};
    uint32_t error_count_{0};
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
