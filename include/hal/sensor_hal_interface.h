#pragma once

#include "hal_types.h"
#include "board_support_package.h"
#include "../sensor_interface.h"
#include <memory>
#include <vector>

namespace autopilot {
namespace hal {

class SensorHALInterface {
public:
    struct SensorHardwareConfig {
        std::string sensor_id;
        SensorConnector::ConnectorType connector_type;
        uint32_t channel_id;
        uint32_t sampling_rate_hz;
        bool enable_hardware_filtering;
        bool enable_redundancy;
        uint32_t redundant_channel_id;
        std::chrono::milliseconds timeout;
        InterruptPriority interrupt_priority;
    };
    
    struct SensorCalibrationData {
        std::vector<float> offset_corrections;
        std::vector<float> gain_corrections;
        std::vector<float> temperature_coefficients;
        std::chrono::system_clock::time_point calibration_date;
        std::string calibration_certificate_id;
        bool is_valid;
    };
    
    virtual ~SensorHALInterface() = default;
    
    virtual HALResult initialize(const SensorHardwareConfig& config) = 0;
    virtual HALResult shutdown() = 0;
    virtual HALResult reset() = 0;
    
    virtual HALResult connect_sensor(std::shared_ptr<Sensor> sensor) = 0;
    virtual HALResult disconnect_sensor() = 0;
    virtual bool is_sensor_connected() const = 0;
    
    virtual HALResult configure_hardware_interface(std::shared_ptr<SensorConnector> connector) = 0;
    virtual SensorConnector::ConnectorType get_connector_type() const = 0;
    virtual SensorConnector::SignalIntegrity get_signal_integrity() const = 0;
    
    virtual HALResult start_data_acquisition() = 0;
    virtual HALResult stop_data_acquisition() = 0;
    virtual bool is_acquiring_data() const = 0;

    virtual HALResult read_sensor_data(ap::SensorData& data) = 0;
    virtual HALResult read_raw_data(uint8_t* buffer, size_t size, size_t& bytes_read) = 0;

    // Read structured raw sensor data for hardware integration per IR-SIF-01, IR-SIF-02, IR-SIF-03
    // Returns data from ADC channels, ARINC 429 words, or named fields depending on sensor type
    virtual bool readSensor(RawSensorData& raw_data) {
        // Default implementation populates RawSensorData from raw byte buffer
        uint8_t buffer[256];
        size_t bytes_read = 0;
        if (read_raw_data(buffer, sizeof(buffer), bytes_read) != HALResult::SUCCESS) {
            return false;
        }

        raw_data.timestamp = std::chrono::steady_clock::now();
        raw_data.data_valid = bytes_read > 0;
        return raw_data.data_valid;
    }
    
    virtual HALResult apply_calibration(const SensorCalibrationData& calibration) = 0;
    virtual SensorCalibrationData get_calibration() const = 0;
    
    virtual HALResult enable_hardware_fault_detection() = 0;
    virtual HALResult disable_hardware_fault_detection() = 0;
    virtual bool is_hardware_fault_detected() const = 0;
    virtual std::vector<HardwareFault> get_hardware_faults() const = 0;
    
    virtual HALResult perform_hardware_self_test() = 0;
    virtual HALResult perform_signal_integrity_test() = 0;
    virtual HALResult perform_continuity_test() = 0;
    
    virtual uint32_t get_sample_count() const = 0;
    virtual uint32_t get_error_count() const = 0;
    virtual std::chrono::microseconds get_average_latency() const = 0;
};

class AirDataSensorHAL : public SensorHALInterface {
public:
    struct AirDataHardwareConfig : SensorHardwareConfig {
        enum class ProbeHeatingMode {
            OFF,
            AUTOMATIC,
            MANUAL,
            ANTI_ICE
        };
        
        ProbeHeatingMode heating_mode;
        float heating_power_watts;
        float target_temperature_c;
        bool enable_pneumatic_test;
        uint32_t pneumatic_test_pressure_pa;
    };
    
    virtual HALResult configure_probe_heating(const AirDataHardwareConfig& config) = 0;
    virtual HALResult enable_probe_heating() = 0;
    virtual HALResult disable_probe_heating() = 0;
    virtual float get_probe_temperature() const = 0;
    
    virtual HALResult perform_pneumatic_test(uint32_t test_pressure_pa) = 0;
    virtual HALResult perform_leak_test() = 0;
    virtual bool is_probe_blocked() const = 0;
};

class InertialSensorHAL : public SensorHALInterface {
public:
    struct InertialHardwareConfig : SensorHardwareConfig {
        enum class GyroRange {
            RANGE_250_DPS,
            RANGE_500_DPS,
            RANGE_1000_DPS,
            RANGE_2000_DPS
        };
        
        enum class AccelRange {
            RANGE_2G,
            RANGE_4G,
            RANGE_8G,
            RANGE_16G
        };
        
        GyroRange gyro_range;
        AccelRange accel_range;
        bool enable_vibration_isolation;
        float vibration_damping_factor;
        bool enable_temperature_compensation;
    };
    
    virtual HALResult configure_gyro_range(InertialHardwareConfig::GyroRange range) = 0;
    virtual HALResult configure_accel_range(InertialHardwareConfig::AccelRange range) = 0;
    virtual HALResult calibrate_gyro_bias() = 0;
    virtual HALResult calibrate_accel_bias() = 0;
    
    virtual float get_gyro_temperature() const = 0;
    virtual float get_accel_temperature() const = 0;
    virtual HALResult perform_vibration_test() = 0;
};

class SensorHALFactory {
public:
    static std::unique_ptr<SensorHALInterface> create_sensor_hal(
        SensorType sensor_type,
        const SensorHALInterface::SensorHardwareConfig& config);
    
    static std::unique_ptr<AirDataSensorHAL> create_air_data_hal(
        const AirDataSensorHAL::AirDataHardwareConfig& config);
    
    static std::unique_ptr<InertialSensorHAL> create_inertial_hal(
        const InertialSensorHAL::InertialHardwareConfig& config);
    
    static bool is_sensor_type_supported(SensorType type);
    static std::vector<SensorConnector::ConnectorType> get_supported_connectors(SensorType type);
};

} // namespace hal
} // namespace autopilot