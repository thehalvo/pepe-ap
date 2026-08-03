#pragma once

// Weather Radar Production Hardware Driver
// Supports: Rockwell Collins WXR-2100, Honeywell RDR-4000, Collins WXR-840
// DO-178C DAL B Compliant Implementation for Flight Control Systems
// Requirement References: FR-SIF-01 through FR-SIF-08, SR-SIF-01 through SR-SIF-07
//
// DAL: B (hazardous failure condition as weather avoidance is safety critical)

#include "hal_types.h"
#include "hal_base.h"
#include "arinc_hal_interface.h"
#include "../sensor_interface.h"
#include "../ap_types.h"
#include <cstdint>
#include <atomic>
#include <chrono>
#include <array>
#include <mutex>
#include <functional>
#include <vector>

namespace autopilot {
namespace hal {

// Forward declarations
class DMAController;
class InterruptController;

// Rockwell Collins WXR-2100 Register Definitions
// Multi-scan weather radar with windshear detection
namespace wxr2100 {
    // Control Register Offsets
    constexpr uint32_t REG_CONTROL           = 0x000;
    constexpr uint32_t REG_STATUS            = 0x004;
    constexpr uint32_t REG_MODE_SELECT       = 0x008;
    constexpr uint32_t REG_ANTENNA_TILT      = 0x00C;
    constexpr uint32_t REG_RANGE_SELECT      = 0x010;
    constexpr uint32_t REG_GAIN_CONTROL      = 0x014;
    constexpr uint32_t REG_SCAN_AZIMUTH      = 0x018;
    constexpr uint32_t REG_SCAN_RATE         = 0x01C;

    // Data Registers
    constexpr uint32_t REG_RETURN_DATA_BASE  = 0x100;
    constexpr uint32_t REG_CELL_RANGE        = 0x104;
    constexpr uint32_t REG_CELL_AZIMUTH      = 0x108;
    constexpr uint32_t REG_CELL_ELEVATION    = 0x10C;
    constexpr uint32_t REG_CELL_INTENSITY    = 0x110;
    constexpr uint32_t REG_CELL_ALTITUDE_TOP = 0x114;
    constexpr uint32_t REG_CELL_ALTITUDE_BASE = 0x118;
    constexpr uint32_t REG_TURBULENCE_FLAG   = 0x11C;
    constexpr uint32_t REG_CELL_COUNT        = 0x0FC;

    // Windshear Detection Registers
    constexpr uint32_t REG_WINDSHEAR_STATUS  = 0x200;
    constexpr uint32_t REG_WINDSHEAR_RANGE   = 0x204;
    constexpr uint32_t REG_WINDSHEAR_AZIMUTH = 0x208;
    constexpr uint32_t REG_WINDSHEAR_INTENSITY = 0x20C;

    // Built-In Test Registers
    constexpr uint32_t REG_BIT_CONTROL       = 0x300;
    constexpr uint32_t REG_BIT_STATUS        = 0x304;
    constexpr uint32_t REG_BIT_ERROR_CODE    = 0x308;
    constexpr uint32_t REG_ANTENNA_BIT       = 0x30C;
    constexpr uint32_t REG_TRANSMITTER_BIT   = 0x310;
    constexpr uint32_t REG_RECEIVER_BIT      = 0x314;

    // ARINC 429 Output Registers
    constexpr uint32_t REG_ARINC_TX_CONTROL  = 0x400;
    constexpr uint32_t REG_ARINC_TX_DATA     = 0x404;
    constexpr uint32_t REG_ARINC_TX_STATUS   = 0x408;
    constexpr uint32_t REG_ARINC_TX_LABEL    = 0x40C;

    // Performance Monitoring Registers
    constexpr uint32_t REG_SCAN_TIME         = 0x500;
    constexpr uint32_t REG_DETECTION_RANGE   = 0x504;
    constexpr uint32_t REG_SIGNAL_QUALITY    = 0x508;
    constexpr uint32_t REG_TEMPERATURE       = 0x50C;
    constexpr uint32_t REG_POWER_STATUS      = 0x510;

    // Control Register Bit Definitions
    constexpr uint32_t CTRL_ENABLE           = (1 << 0);
    constexpr uint32_t CTRL_TRANSMIT_ON      = (1 << 1);
    constexpr uint32_t CTRL_SCAN_ENABLE      = (1 << 2);
    constexpr uint32_t CTRL_TURBULENCE_MODE  = (1 << 3);
    constexpr uint32_t CTRL_WINDSHEAR_ENABLE = (1 << 4);
    constexpr uint32_t CTRL_GAIN_AUTO        = (1 << 5);
    constexpr uint32_t CTRL_ANTENNA_STAB     = (1 << 6);
    constexpr uint32_t CTRL_MULTISCAN        = (1 << 7);
    constexpr uint32_t CTRL_RESET            = (1 << 15);

    // Status Register Bit Definitions
    constexpr uint32_t STATUS_READY          = (1 << 0);
    constexpr uint32_t STATUS_SCANNING       = (1 << 1);
    constexpr uint32_t STATUS_DATA_VALID     = (1 << 2);
    constexpr uint32_t STATUS_ANTENNA_FAULT  = (1 << 3);
    constexpr uint32_t STATUS_TX_FAULT       = (1 << 4);
    constexpr uint32_t STATUS_RX_FAULT       = (1 << 5);
    constexpr uint32_t STATUS_OVERTEMP       = (1 << 6);
    constexpr uint32_t STATUS_WINDSHEAR_DET  = (1 << 7);
    constexpr uint32_t STATUS_BIT_PASS       = (1 << 8);
    constexpr uint32_t STATUS_POWER_OK       = (1 << 9);

    // Mode Register Values
    constexpr uint32_t MODE_WEATHER          = 0x00;
    constexpr uint32_t MODE_TURBULENCE       = 0x01;
    constexpr uint32_t MODE_MAP              = 0x02;
    constexpr uint32_t MODE_WINDSHEAR        = 0x03;
    constexpr uint32_t MODE_STANDBY          = 0x04;
    constexpr uint32_t MODE_TEST             = 0x05;

    // BIT Control Register
    constexpr uint32_t BIT_START_IBIT        = (1 << 0);
    constexpr uint32_t BIT_START_PBIT        = (1 << 1);
    constexpr uint32_t BIT_START_CBIT        = (1 << 2);
    constexpr uint32_t BIT_LOOPBACK          = (1 << 3);

    // Timing Constants
    constexpr uint32_t SCAN_TIMEOUT_MS       = 2000;
    constexpr uint32_t INIT_TIMEOUT_MS       = 5000;
    constexpr uint32_t BIT_TIMEOUT_MS        = 10000;
    constexpr uint32_t MAX_CELLS_PER_SCAN    = 256;
}

// Honeywell RDR-4000 Register Definitions
// 3D volumetric weather radar
namespace rdr4000 {
    // Control Block
    constexpr uint32_t REG_SYSTEM_CONTROL    = 0x000;
    constexpr uint32_t REG_SYSTEM_STATUS     = 0x004;
    constexpr uint32_t REG_FIRMWARE_VERSION  = 0x008;
    constexpr uint32_t REG_HARDWARE_ID       = 0x00C;

    // Antenna Control Block
    constexpr uint32_t REG_ANTENNA_BASE      = 0x100;
    constexpr uint32_t REG_ANT_POSITION      = 0x000;
    constexpr uint32_t REG_ANT_TILT          = 0x004;
    constexpr uint32_t REG_ANT_BEARING       = 0x008;
    constexpr uint32_t REG_ANT_SCAN_PATTERN  = 0x00C;
    constexpr uint32_t REG_ANT_STABILIZATION = 0x010;

    // Transmitter Block
    constexpr uint32_t REG_TX_BASE           = 0x200;
    constexpr uint32_t REG_TX_POWER          = 0x000;
    constexpr uint32_t REG_TX_FREQUENCY      = 0x004;
    constexpr uint32_t REG_TX_PULSE_WIDTH    = 0x008;
    constexpr uint32_t REG_TX_PRF            = 0x00C;

    // Receiver Block
    constexpr uint32_t REG_RX_BASE           = 0x300;
    constexpr uint32_t REG_RX_GAIN           = 0x000;
    constexpr uint32_t REG_RX_STC            = 0x004;
    constexpr uint32_t REG_RX_CLUTTER        = 0x008;
    constexpr uint32_t REG_RX_NOISE_FLOOR    = 0x00C;

    // Weather Data Buffer
    constexpr uint32_t REG_DATA_BUFFER_BASE  = 0x1000;
    constexpr uint32_t DATA_BUFFER_SIZE      = 0x4000;

    // DMA Control
    constexpr uint32_t REG_DMA_CONTROL       = 0x800;
    constexpr uint32_t REG_DMA_SOURCE        = 0x804;
    constexpr uint32_t REG_DMA_DEST          = 0x808;
    constexpr uint32_t REG_DMA_COUNT         = 0x80C;
    constexpr uint32_t REG_DMA_STATUS        = 0x810;

    // Interrupt Control
    constexpr uint32_t REG_INT_ENABLE        = 0x900;
    constexpr uint32_t REG_INT_STATUS        = 0x904;
    constexpr uint32_t REG_INT_PENDING       = 0x908;

    // System Control Bits
    constexpr uint32_t SYSCTL_ENABLE         = (1 << 0);
    constexpr uint32_t SYSCTL_3D_MODE        = (1 << 1);
    constexpr uint32_t SYSCTL_PREDICTIVE     = (1 << 2);
    constexpr uint32_t SYSCTL_ALERT_MODE     = (1 << 3);
    constexpr uint32_t SYSCTL_RESET          = (1 << 15);

    // Volume Scan Parameters
    constexpr uint32_t VERTICAL_SLICES       = 8;
    constexpr uint32_t AZIMUTH_SECTORS       = 120;
    constexpr uint32_t MAX_RANGE_BINS        = 512;
}

// Collins WXR-840 Register Definitions
// Solid state weather radar for general aviation
namespace wxr840 {
    constexpr uint32_t REG_CONTROL           = 0x00;
    constexpr uint32_t REG_STATUS            = 0x04;
    constexpr uint32_t REG_CONFIG            = 0x08;
    constexpr uint32_t REG_ANTENNA           = 0x0C;
    constexpr uint32_t REG_RANGE             = 0x10;
    constexpr uint32_t REG_CELL_DATA         = 0x20;
    constexpr uint32_t REG_CELL_DATA_END     = 0x100;
    constexpr uint32_t REG_BIT               = 0x104;
    constexpr uint32_t REG_ARINC_OUT         = 0x108;

    constexpr uint32_t CTRL_ENABLE           = (1 << 0);
    constexpr uint32_t CTRL_TX               = (1 << 1);
    constexpr uint32_t CTRL_SCAN             = (1 << 2);
    constexpr uint32_t CTRL_STAB             = (1 << 3);
}

// Diagnostic data for DO-178C compliance reporting per CR-SW-03
struct WeatherRadarDiagnosticData {
    uint64_t total_scans_completed;
    uint64_t total_cells_detected;
    uint64_t turbulence_detections;
    uint64_t windshear_detections;
    uint64_t antenna_faults;
    uint64_t transmitter_faults;
    uint64_t receiver_faults;
    uint64_t timing_violations;
    uint64_t bit_failures;
    float signal_quality_percent;
    float antenna_temperature_c;
    float transmitter_temperature_c;
    double max_detection_range_nm;
    double min_detection_range_nm;
    std::chrono::steady_clock::time_point last_scan_time;
    std::chrono::steady_clock::time_point last_bit_time;
    bool power_on_bit_passed;
    bool continuous_bit_passed;

    void reset() {
        total_scans_completed = 0;
        total_cells_detected = 0;
        turbulence_detections = 0;
        windshear_detections = 0;
        antenna_faults = 0;
        transmitter_faults = 0;
        receiver_faults = 0;
        timing_violations = 0;
        bit_failures = 0;
        signal_quality_percent = 100.0f;
        antenna_temperature_c = 25.0f;
        transmitter_temperature_c = 25.0f;
        max_detection_range_nm = 0.0;
        min_detection_range_nm = 0.0;
        power_on_bit_passed = false;
        continuous_bit_passed = false;
    }
};

// Weather radar hardware configuration
struct WeatherRadarHardwareConfig {
    enum class RadarType {
        COLLINS_WXR_2100,
        HONEYWELL_RDR_4000,
        COLLINS_WXR_840,
        SIMULATION
    };

    RadarType radar_type = RadarType::SIMULATION;
    uintptr_t base_address = 0;
    uint32_t arinc_channel = 0;
    bool enable_windshear = true;
    bool enable_turbulence = true;
    bool enable_multiscan = false;
    bool enable_antenna_stabilization = true;
    double max_range_nm = 320.0;
    double default_range_nm = 160.0;
    double default_tilt_deg = 0.0;
    uint32_t scan_rate_hz = 1;
    uint32_t update_rate_hz = 10;
    InterruptPriority interrupt_priority = InterruptPriority::HIGH;
    DMAChannel dma_channel = DMAChannel::CHANNEL_2;
};

// Interrupt callback for asynchronous radar data
using WeatherRadarInterruptCallback = std::function<void(uint32_t status)>;

// Abstract base class for weather radar HAL
class WeatherRadarHAL {
public:
    virtual ~WeatherRadarHAL() = default;

    virtual HALResult initialize(const WeatherRadarHardwareConfig& config) = 0;
    virtual HALResult shutdown() = 0;
    virtual HALResult reset() = 0;

    virtual HALResult setMode(uint32_t mode) = 0;
    virtual uint32_t getMode() const = 0;

    virtual HALResult setRange(double range_nm) = 0;
    virtual double getRange() const = 0;

    virtual HALResult setTilt(double tilt_deg) = 0;
    virtual double getTilt() const = 0;

    virtual HALResult setGain(uint32_t gain) = 0;
    virtual uint32_t getGain() const = 0;

    virtual HALResult startScan() = 0;
    virtual HALResult stopScan() = 0;
    virtual bool isScanActive() const = 0;

    virtual HALResult readWeatherCells(std::vector<ap::WeatherCell>& cells) = 0;
    virtual HALResult getWindshearData(double& range, double& azimuth, double& intensity) = 0;

    virtual HALResult performPowerOnBIT() = 0;
    virtual HALResult performContinuousBIT() = 0;
    virtual HALResult performInitiatedBIT() = 0;
    virtual bool isBITPassed() const = 0;

    virtual HALResult configureARINCOutput(uint32_t channel, bool enable) = 0;
    virtual HALResult transmitARINCWord(uint32_t word) = 0;

    virtual HALResult registerInterruptCallback(WeatherRadarInterruptCallback callback) = 0;
    virtual HALResult enableInterrupts(uint32_t mask) = 0;
    virtual HALResult disableInterrupts(uint32_t mask) = 0;

    virtual HALState getState() const = 0;
    virtual uint32_t getStatusRegister() const = 0;
    virtual WeatherRadarDiagnosticData getDiagnostics() const = 0;
};

// Collins WXR-2100 Hardware Driver Implementation
// DO-178C DAL B compliant driver for multi-scan weather radar
// Per SR-SIF-01 and SR-SIF-02 requirements
class CollinsWXR2100Driver : public WeatherRadarHAL {
public:
    explicit CollinsWXR2100Driver(uintptr_t base_address);
    ~CollinsWXR2100Driver() override;

    HALResult initialize(const WeatherRadarHardwareConfig& config) override;
    HALResult shutdown() override;
    HALResult reset() override;

    HALResult setMode(uint32_t mode) override;
    uint32_t getMode() const override;

    HALResult setRange(double range_nm) override;
    double getRange() const override;

    HALResult setTilt(double tilt_deg) override;
    double getTilt() const override;

    HALResult setGain(uint32_t gain) override;
    uint32_t getGain() const override;

    HALResult startScan() override;
    HALResult stopScan() override;
    bool isScanActive() const override;

    HALResult readWeatherCells(std::vector<ap::WeatherCell>& cells) override;
    HALResult getWindshearData(double& range, double& azimuth, double& intensity) override;

    HALResult performPowerOnBIT() override;
    HALResult performContinuousBIT() override;
    HALResult performInitiatedBIT() override;
    bool isBITPassed() const override;

    HALResult configureARINCOutput(uint32_t channel, bool enable) override;
    HALResult transmitARINCWord(uint32_t word) override;

    HALResult registerInterruptCallback(WeatherRadarInterruptCallback callback) override;
    HALResult enableInterrupts(uint32_t mask) override;
    HALResult disableInterrupts(uint32_t mask) override;

    HALState getState() const override;
    uint32_t getStatusRegister() const override;
    WeatherRadarDiagnosticData getDiagnostics() const override;

    HALResult enableMultiScan(bool enable);
    HALResult enableAntennaStabilization(bool enable);
    HALResult setWindshearAlertThreshold(double threshold_knots);

private:
    uint32_t readRegister(uint32_t offset) const;
    void writeRegister(uint32_t offset, uint32_t value);
    void writeRegisterBits(uint32_t offset, uint32_t mask, uint32_t value);

    HALResult waitForStatus(uint32_t mask, uint32_t expected, uint32_t timeout_ms);
    HALResult performPowerOnBITUnlocked();
    void handleInterrupt();
    void processWeatherData();

    double convertRangeFromHardware(uint32_t hw_value) const;
    uint32_t convertRangeToHardware(double range_nm) const;
    double convertTiltFromHardware(uint32_t hw_value) const;
    uint32_t convertTiltToHardware(double tilt_deg) const;
    int convertIntensityFromHardware(uint32_t hw_value) const;
    double convertAltitudeFromHardware(uint32_t hw_value) const;

    uintptr_t base_address_;
    HALState state_;
    WeatherRadarHardwareConfig config_;
    WeatherRadarDiagnosticData diagnostics_;
    WeatherRadarInterruptCallback interrupt_callback_;

    std::atomic<bool> scan_active_;
    std::atomic<bool> bit_passed_;
    std::atomic<uint32_t> current_mode_;
    std::atomic<double> current_range_nm_;
    std::atomic<double> current_tilt_deg_;

    mutable std::mutex register_mutex_;
    mutable std::mutex data_mutex_;

    std::vector<ap::WeatherCell> cell_buffer_;
    std::chrono::steady_clock::time_point scan_start_time_;
};

// Honeywell RDR-4000 Hardware Driver Implementation
// DO-178C DAL B compliant driver for 3D volumetric weather radar
class HoneywellRDR4000Driver : public WeatherRadarHAL {
public:
    explicit HoneywellRDR4000Driver(uintptr_t base_address);
    ~HoneywellRDR4000Driver() override;

    HALResult initialize(const WeatherRadarHardwareConfig& config) override;
    HALResult shutdown() override;
    HALResult reset() override;

    HALResult setMode(uint32_t mode) override;
    uint32_t getMode() const override;

    HALResult setRange(double range_nm) override;
    double getRange() const override;

    HALResult setTilt(double tilt_deg) override;
    double getTilt() const override;

    HALResult setGain(uint32_t gain) override;
    uint32_t getGain() const override;

    HALResult startScan() override;
    HALResult stopScan() override;
    bool isScanActive() const override;

    HALResult readWeatherCells(std::vector<ap::WeatherCell>& cells) override;
    HALResult getWindshearData(double& range, double& azimuth, double& intensity) override;

    HALResult performPowerOnBIT() override;
    HALResult performContinuousBIT() override;
    HALResult performInitiatedBIT() override;
    bool isBITPassed() const override;

    HALResult configureARINCOutput(uint32_t channel, bool enable) override;
    HALResult transmitARINCWord(uint32_t word) override;

    HALResult registerInterruptCallback(WeatherRadarInterruptCallback callback) override;
    HALResult enableInterrupts(uint32_t mask) override;
    HALResult disableInterrupts(uint32_t mask) override;

    HALState getState() const override;
    uint32_t getStatusRegister() const override;
    WeatherRadarDiagnosticData getDiagnostics() const override;

    HALResult enable3DMode(bool enable);
    HALResult enablePredictiveMode(bool enable);
    HALResult configureDMA(uintptr_t buffer_address, size_t buffer_size);

private:
    uint32_t readRegister(uint32_t offset) const;
    void writeRegister(uint32_t offset, uint32_t value);

    HALResult initializeDMA();
    HALResult startDMATransfer();
    HALResult performPowerOnBITUnlocked();
    void processDMAComplete();
    void processVolumetricData();

    uintptr_t base_address_;
    HALState state_;
    WeatherRadarHardwareConfig config_;
    WeatherRadarDiagnosticData diagnostics_;
    WeatherRadarInterruptCallback interrupt_callback_;

    std::atomic<bool> scan_active_;
    std::atomic<bool> bit_passed_;
    std::atomic<bool> dma_active_;

    mutable std::mutex register_mutex_;
    mutable std::mutex data_mutex_;

    uintptr_t dma_buffer_address_;
    size_t dma_buffer_size_;
    std::vector<ap::WeatherCell> cell_buffer_;
};

// Weather Radar Production Hardware Driver
// This implements the WeatherRadarSensor interface from sensor_interface.h
// for actual hardware communication per SR-SIF-03 and SR-SIF-04
class WeatherRadarHardwareDriver : public ap::WeatherRadarSensor {
public:
    static constexpr double MIN_RANGE_NM = 5.0;
    static constexpr double MAX_RANGE_NM = 320.0;
    static constexpr double MIN_TILT_DEG = -15.0;
    static constexpr double MAX_TILT_DEG = 15.0;
    static constexpr uint32_t MAX_LATENCY_MS = 50;
    static constexpr uint32_t MIN_UPDATE_RATE_HZ = 10;
    static constexpr uint32_t BIT_INTERVAL_MS = 60000;

    explicit WeatherRadarHardwareDriver(
        std::unique_ptr<WeatherRadarHAL> hal,
        const std::string& name = "WeatherRadar-HW-1");

    ~WeatherRadarHardwareDriver() override;

    ap::StatusCode initialize() override;
    ap::StatusCode read() override;
    bool isValid() const override;
    std::string getName() const override;
    std::chrono::steady_clock::time_point getLastUpdateTime() const override;

    std::vector<ap::WeatherCell> getWeatherCells() const override;
    std::string getRadarMode() const override;
    double getRadarRange() const override;
    ap::Degrees getRadarTilt() const override;
    bool isWeatherHazardOnPath(double flight_path_azimuth, double lookahead_distance) const override;
    int getMaxIntensityInSector(double azimuth_center, double azimuth_width, double max_range) const override;

    ap::StatusCode setMode(const std::string& mode);
    ap::StatusCode setRange(double range_nm);
    ap::StatusCode setTilt(ap::Degrees tilt_deg);
    ap::StatusCode setGain(uint32_t gain);

    bool performPowerOnSelfTest();
    bool performContinuousSelfTest();
    bool isSelfTestPassed() const;

    bool isWindshearDetected() const;
    void getWindshearData(double& range, double& azimuth, double& intensity) const;

    ap::StatusCode configureARINCOutput(ARINC429HAL* arinc_interface);
    ap::StatusCode transmitWeatherData();

    WeatherRadarDiagnosticData getDiagnostics() const;
    void resetDiagnostics();

    static std::unique_ptr<WeatherRadarHardwareDriver> createCollinsWXR2100(
        uintptr_t base_address,
        const std::string& name = "WXR-2100");

    static std::unique_ptr<WeatherRadarHardwareDriver> createHoneywellRDR4000(
        uintptr_t base_address,
        const std::string& name = "RDR-4000");

private:
    void runPeriodicBIT();
    void updatePerformanceMetrics(float latency_ms);
    bool validateWeatherData(const std::vector<ap::WeatherCell>& cells) const;
    std::string modeToString(uint32_t mode) const;
    uint32_t stringToMode(const std::string& mode_str) const;

    void updateARINCLabels();
    uint32_t encodeARINC429Word(uint8_t label, uint32_t data, uint8_t ssm) const;

    std::unique_ptr<WeatherRadarHAL> hal_;
    ARINC429HAL* arinc_interface_;
    std::string name_;

    std::atomic<bool> initialized_;
    std::atomic<bool> valid_;
    std::atomic<bool> bit_passed_;

    std::vector<ap::WeatherCell> current_cells_;
    std::string current_mode_;
    double current_range_nm_;
    ap::Degrees current_tilt_deg_;

    bool windshear_detected_;
    double windshear_range_;
    double windshear_azimuth_;
    double windshear_intensity_;

    std::chrono::steady_clock::time_point last_update_time_;
    std::chrono::steady_clock::time_point last_bit_time_;

    struct PerformanceMetrics {
        float min_latency_ms = 9999.0f;
        float max_latency_ms = 0.0f;
        float avg_latency_ms = 0.0f;
        uint64_t total_reads = 0;
        uint64_t valid_reads = 0;
        uint64_t timing_violations = 0;
    } performance_;

    mutable std::mutex data_mutex_;
};

// Factory for creating weather radar HAL drivers
class WeatherRadarHALFactory {
public:
    static std::unique_ptr<WeatherRadarHAL> create(const WeatherRadarHardwareConfig& config);

    static std::unique_ptr<WeatherRadarHardwareDriver> createDriver(
        const WeatherRadarHardwareConfig& config,
        const std::string& name = "WeatherRadar-HW");

    static bool isRadarTypeSupported(WeatherRadarHardwareConfig::RadarType type);
    static std::vector<WeatherRadarHardwareConfig::RadarType> getSupportedTypes();
};

} // namespace hal
} // namespace autopilot
