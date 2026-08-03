// Weather Radar Production Hardware Driver Implementation
// DO-178C DAL B Compliant
//
// This driver provides production hardware interface for weather radar systems
// with multi-scan capability, windshear detection, ARINC 429 bus communication,
// antenna stabilization, and built-in test per SR-SIF-01 through SR-SIF-07.
//
// Supported Hardware:
//   Collins WXR-2100: Multi-scan weather radar with windshear detection
//   Honeywell RDR-4000: 3D volumetric weather radar
//   Collins WXR-840: Solid state general aviation radar
//
// Requirement References:
//   FR-SIF-01 through FR-SIF-08: Sensor functional requirements
//   SR-SIF-01 through SR-SIF-07: Sensor safety requirements
//   PR-SIF-01 through PR-SIF-07: Sensor performance requirements
//   IR-SIF-01 through IR-SIF-06: Sensor interface requirements
//   DR-SIF-01 through DR-SIF-04: Sensor design requirements

#include "../../include/hal/weather_radar_hal_driver.h"
#include <cmath>
#include <algorithm>
#include <numeric>
#include <thread>

namespace autopilot {
namespace hal {

// Collins WXR-2100 Driver Implementation

CollinsWXR2100Driver::CollinsWXR2100Driver(uintptr_t base_address)
    : base_address_(base_address)
    , state_(HALState::UNINITIALIZED)
    , scan_active_(false)
    , bit_passed_(false)
    , current_mode_(wxr2100::MODE_STANDBY)
    , current_range_nm_(160.0)
    , current_tilt_deg_(0.0) {
    diagnostics_.reset();
}

CollinsWXR2100Driver::~CollinsWXR2100Driver() {
    if (state_ != HALState::SHUTDOWN && state_ != HALState::UNINITIALIZED) {
        shutdown();
    }
}

HALResult CollinsWXR2100Driver::initialize(const WeatherRadarHardwareConfig& config) {
    std::lock_guard<std::mutex> lock(register_mutex_);

    if (state_ != HALState::UNINITIALIZED) {
        return HALResult::ERROR_ALREADY_INITIALIZED;
    }

    state_ = HALState::INITIALIZING;
    config_ = config;

    if (config.default_range_nm < 5.0 || config.default_range_nm > 320.0 ||
        config.default_tilt_deg < -15.0 || config.default_tilt_deg > 15.0) {
        state_ = HALState::ERROR;
        return HALResult::ERROR_INVALID_PARAMETER;
    }

    writeRegister(wxr2100::REG_CONTROL, wxr2100::CTRL_RESET);
    std::this_thread::sleep_for(std::chrono::milliseconds(100));

    uint32_t status = readRegister(wxr2100::REG_STATUS);
    if (!(status & wxr2100::STATUS_POWER_OK)) {
        state_ = HALState::ERROR;
        return HALResult::ERROR_POWER_FAULT;
    }

    uint32_t control = wxr2100::CTRL_ENABLE;
    if (config.enable_antenna_stabilization) {
        control |= wxr2100::CTRL_ANTENNA_STAB;
    }
    if (config.enable_windshear) {
        control |= wxr2100::CTRL_WINDSHEAR_ENABLE;
    }
    if (config.enable_turbulence) {
        control |= wxr2100::CTRL_TURBULENCE_MODE;
    }
    if (config.enable_multiscan) {
        control |= wxr2100::CTRL_MULTISCAN;
    }
    control |= wxr2100::CTRL_GAIN_AUTO;

    writeRegister(wxr2100::REG_CONTROL, control);

    writeRegister(wxr2100::REG_RANGE_SELECT, convertRangeToHardware(config.default_range_nm));
    current_range_nm_ = config.default_range_nm;
    writeRegister(wxr2100::REG_ANTENNA_TILT, convertTiltToHardware(config.default_tilt_deg));
    current_tilt_deg_ = config.default_tilt_deg;
    writeRegister(wxr2100::REG_MODE_SELECT, wxr2100::MODE_WEATHER);
    current_mode_ = wxr2100::MODE_WEATHER;

    auto bit_result = performPowerOnBITUnlocked();
    if (bit_result != HALResult::SUCCESS) {
        state_ = HALState::ERROR;
        return bit_result;
    }

    state_ = HALState::READY;
    diagnostics_.last_bit_time = std::chrono::steady_clock::now();
    diagnostics_.power_on_bit_passed = true;

    return HALResult::SUCCESS;
}

HALResult CollinsWXR2100Driver::shutdown() {
    std::lock_guard<std::mutex> lock(register_mutex_);

    if (scan_active_) {
        uint32_t control = readRegister(wxr2100::REG_CONTROL);
        control &= ~(wxr2100::CTRL_TRANSMIT_ON | wxr2100::CTRL_SCAN_ENABLE);
        writeRegister(wxr2100::REG_CONTROL, control);
        scan_active_ = false;
    }

    writeRegister(wxr2100::REG_MODE_SELECT, wxr2100::MODE_STANDBY);
    current_mode_ = wxr2100::MODE_STANDBY;

    writeRegister(wxr2100::REG_CONTROL, 0);

    state_ = HALState::SHUTDOWN;
    return HALResult::SUCCESS;
}

HALResult CollinsWXR2100Driver::reset() {
    std::lock_guard<std::mutex> lock(register_mutex_);

    writeRegister(wxr2100::REG_CONTROL, wxr2100::CTRL_RESET);
    std::this_thread::sleep_for(std::chrono::milliseconds(100));

    diagnostics_.reset();
    state_ = HALState::UNINITIALIZED;

    return HALResult::SUCCESS;
}

HALResult CollinsWXR2100Driver::setMode(uint32_t mode) {
    if (state_ != HALState::READY && state_ != HALState::ACTIVE) {
        return HALResult::ERROR_NOT_INITIALIZED;
    }

    if (mode > wxr2100::MODE_TEST) {
        return HALResult::ERROR_INVALID_PARAMETER;
    }

    std::lock_guard<std::mutex> lock(register_mutex_);
    writeRegister(wxr2100::REG_MODE_SELECT, mode);
    current_mode_ = mode;

    return HALResult::SUCCESS;
}

uint32_t CollinsWXR2100Driver::getMode() const {
    return current_mode_;
}

HALResult CollinsWXR2100Driver::setRange(double range_nm) {
    if (range_nm < 5.0 || range_nm > 320.0) {
        return HALResult::ERROR_INVALID_PARAMETER;
    }

    std::lock_guard<std::mutex> lock(register_mutex_);
    uint32_t hw_range = convertRangeToHardware(range_nm);
    writeRegister(wxr2100::REG_RANGE_SELECT, hw_range);
    current_range_nm_ = range_nm;

    return HALResult::SUCCESS;
}

double CollinsWXR2100Driver::getRange() const {
    return current_range_nm_;
}

HALResult CollinsWXR2100Driver::setTilt(double tilt_deg) {
    if (tilt_deg < -15.0 || tilt_deg > 15.0) {
        return HALResult::ERROR_INVALID_PARAMETER;
    }

    std::lock_guard<std::mutex> lock(register_mutex_);
    uint32_t hw_tilt = convertTiltToHardware(tilt_deg);
    writeRegister(wxr2100::REG_ANTENNA_TILT, hw_tilt);
    current_tilt_deg_ = tilt_deg;

    return HALResult::SUCCESS;
}

double CollinsWXR2100Driver::getTilt() const {
    return current_tilt_deg_;
}

HALResult CollinsWXR2100Driver::setGain(uint32_t gain) {
    if (gain > 100) {
        return HALResult::ERROR_INVALID_PARAMETER;
    }

    std::lock_guard<std::mutex> lock(register_mutex_);

    uint32_t control = readRegister(wxr2100::REG_CONTROL);
    control &= ~wxr2100::CTRL_GAIN_AUTO;
    writeRegister(wxr2100::REG_CONTROL, control);

    writeRegister(wxr2100::REG_GAIN_CONTROL, gain);

    return HALResult::SUCCESS;
}

uint32_t CollinsWXR2100Driver::getGain() const {
    std::lock_guard<std::mutex> lock(register_mutex_);
    return readRegister(wxr2100::REG_GAIN_CONTROL);
}

HALResult CollinsWXR2100Driver::startScan() {
    if (state_ != HALState::READY) {
        return HALResult::ERROR_NOT_INITIALIZED;
    }

    std::lock_guard<std::mutex> lock(register_mutex_);

    uint32_t control = readRegister(wxr2100::REG_CONTROL);
    control |= wxr2100::CTRL_TRANSMIT_ON | wxr2100::CTRL_SCAN_ENABLE;
    writeRegister(wxr2100::REG_CONTROL, control);

    scan_active_ = true;
    scan_start_time_ = std::chrono::steady_clock::now();
    state_ = HALState::ACTIVE;

    return HALResult::SUCCESS;
}

HALResult CollinsWXR2100Driver::stopScan() {
    std::lock_guard<std::mutex> lock(register_mutex_);

    uint32_t control = readRegister(wxr2100::REG_CONTROL);
    control &= ~(wxr2100::CTRL_TRANSMIT_ON | wxr2100::CTRL_SCAN_ENABLE);
    writeRegister(wxr2100::REG_CONTROL, control);

    scan_active_ = false;
    state_ = HALState::READY;

    return HALResult::SUCCESS;
}

bool CollinsWXR2100Driver::isScanActive() const {
    return scan_active_;
}

HALResult CollinsWXR2100Driver::readWeatherCells(std::vector<ap::WeatherCell>& cells) {
    if (state_ != HALState::ACTIVE) {
        return HALResult::ERROR_NOT_INITIALIZED;
    }

    std::lock_guard<std::mutex> lock(register_mutex_);

    uint32_t status = readRegister(wxr2100::REG_STATUS);
    if (!(status & wxr2100::STATUS_DATA_VALID)) {
        return HALResult::ERROR_NO_DATA;
    }

    uint32_t cell_count = readRegister(wxr2100::REG_CELL_COUNT);
    if (cell_count > wxr2100::MAX_CELLS_PER_SCAN) {
        cell_count = wxr2100::MAX_CELLS_PER_SCAN;
    }

    cells.clear();
    cells.reserve(cell_count);

    for (uint32_t i = 0; i < cell_count; i++) {
        uint32_t offset = wxr2100::REG_RETURN_DATA_BASE + (i * 0x20);

        ap::WeatherCell cell;
        cell.range_nm = convertRangeFromHardware(readRegister(offset + 0x00));
        cell.azimuth_deg = convertTiltFromHardware(readRegister(offset + 0x04));
        cell.elevation_deg = convertTiltFromHardware(readRegister(offset + 0x08));
        cell.intensity_level = convertIntensityFromHardware(readRegister(offset + 0x0C));
        cell.cell_top_altitude_ft = convertAltitudeFromHardware(readRegister(offset + 0x10));
        cell.cell_base_altitude_ft = convertAltitudeFromHardware(readRegister(offset + 0x14));
        cell.turbulence_detected = (readRegister(offset + 0x18) != 0);

        cells.push_back(cell);
    }

    diagnostics_.total_scans_completed++;
    diagnostics_.total_cells_detected += cell_count;
    diagnostics_.last_scan_time = std::chrono::steady_clock::now();

    for (const auto& c : cells) {
        if (c.turbulence_detected) {
            diagnostics_.turbulence_detections++;
        }
    }

    return HALResult::SUCCESS;
}

HALResult CollinsWXR2100Driver::getWindshearData(double& range, double& azimuth, double& intensity) {
    std::lock_guard<std::mutex> lock(register_mutex_);

    uint32_t status = readRegister(wxr2100::REG_STATUS);
    if (!(status & wxr2100::STATUS_WINDSHEAR_DET)) {
        range = 0.0;
        azimuth = 0.0;
        intensity = 0.0;
        return HALResult::SUCCESS;
    }

    range = convertRangeFromHardware(readRegister(wxr2100::REG_WINDSHEAR_RANGE));
    azimuth = convertTiltFromHardware(readRegister(wxr2100::REG_WINDSHEAR_AZIMUTH));
    intensity = static_cast<double>(readRegister(wxr2100::REG_WINDSHEAR_INTENSITY)) / 100.0;

    diagnostics_.windshear_detections++;

    return HALResult::SUCCESS;
}

HALResult CollinsWXR2100Driver::performPowerOnBIT() {
    std::lock_guard<std::mutex> lock(register_mutex_);
    return performPowerOnBITUnlocked();
}

HALResult CollinsWXR2100Driver::performPowerOnBITUnlocked() {
    writeRegister(wxr2100::REG_BIT_CONTROL, wxr2100::BIT_START_PBIT);

    auto start = std::chrono::steady_clock::now();
    while (true) {
        auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(
            std::chrono::steady_clock::now() - start).count();

        if (elapsed > wxr2100::BIT_TIMEOUT_MS) {
            bit_passed_ = false;
            diagnostics_.bit_failures++;
            return HALResult::ERROR_TIMEOUT;
        }

        uint32_t bit_status = readRegister(wxr2100::REG_BIT_STATUS);
        if (bit_status & 0x80) {
            if (bit_status & wxr2100::STATUS_BIT_PASS) {
                bit_passed_ = true;
                diagnostics_.power_on_bit_passed = true;
                return HALResult::SUCCESS;
            } else {
                bit_passed_ = false;
                diagnostics_.bit_failures++;

                uint32_t error_code = readRegister(wxr2100::REG_BIT_ERROR_CODE);
                if (error_code & 0x01) diagnostics_.antenna_faults++;
                if (error_code & 0x02) diagnostics_.transmitter_faults++;
                if (error_code & 0x04) diagnostics_.receiver_faults++;

                return HALResult::ERROR_SELF_TEST_FAILED;
            }
        }

        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
}

HALResult CollinsWXR2100Driver::performContinuousBIT() {
    std::lock_guard<std::mutex> lock(register_mutex_);

    writeRegister(wxr2100::REG_BIT_CONTROL, wxr2100::BIT_START_CBIT);

    std::this_thread::sleep_for(std::chrono::milliseconds(100));

    uint32_t bit_status = readRegister(wxr2100::REG_BIT_STATUS);

    if (bit_status & wxr2100::STATUS_BIT_PASS) {
        diagnostics_.continuous_bit_passed = true;
        diagnostics_.last_bit_time = std::chrono::steady_clock::now();
        return HALResult::SUCCESS;
    }

    diagnostics_.continuous_bit_passed = false;
    diagnostics_.bit_failures++;
    return HALResult::ERROR_SELF_TEST_FAILED;
}

HALResult CollinsWXR2100Driver::performInitiatedBIT() {
    bool was_scanning = scan_active_;
    if (was_scanning) {
        stopScan();
    }

    std::unique_lock<std::mutex> lock(register_mutex_);

    writeRegister(wxr2100::REG_BIT_CONTROL, wxr2100::BIT_START_IBIT | wxr2100::BIT_LOOPBACK);

    auto start = std::chrono::steady_clock::now();
    while (true) {
        auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(
            std::chrono::steady_clock::now() - start).count();

        if (elapsed > wxr2100::BIT_TIMEOUT_MS) {
            bit_passed_ = false;
            diagnostics_.bit_failures++;
            return HALResult::ERROR_TIMEOUT;
        }

        uint32_t bit_status = readRegister(wxr2100::REG_BIT_STATUS);
        if (bit_status & 0x80) {
            if (bit_status & wxr2100::STATUS_BIT_PASS) {
                bit_passed_ = true;
                diagnostics_.last_bit_time = std::chrono::steady_clock::now();

                if (was_scanning) {
                    lock.unlock();
                    startScan();
                }
                return HALResult::SUCCESS;
            } else {
                bit_passed_ = false;
                diagnostics_.bit_failures++;
                return HALResult::ERROR_SELF_TEST_FAILED;
            }
        }

        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
}

bool CollinsWXR2100Driver::isBITPassed() const {
    return bit_passed_;
}

HALResult CollinsWXR2100Driver::configureARINCOutput(uint32_t channel, bool enable) {
    std::lock_guard<std::mutex> lock(register_mutex_);

    uint32_t control = readRegister(wxr2100::REG_ARINC_TX_CONTROL);
    if (enable) {
        control |= (1 << channel);
    } else {
        control &= ~(1 << channel);
    }
    writeRegister(wxr2100::REG_ARINC_TX_CONTROL, control);

    return HALResult::SUCCESS;
}

HALResult CollinsWXR2100Driver::transmitARINCWord(uint32_t word) {
    std::lock_guard<std::mutex> lock(register_mutex_);

    uint32_t status = readRegister(wxr2100::REG_ARINC_TX_STATUS);
    if (status & 0x01) {
        return HALResult::ERROR_BUSY;
    }

    writeRegister(wxr2100::REG_ARINC_TX_DATA, word);

    return HALResult::SUCCESS;
}

HALResult CollinsWXR2100Driver::registerInterruptCallback(WeatherRadarInterruptCallback callback) {
    interrupt_callback_ = callback;
    return HALResult::SUCCESS;
}

HALResult CollinsWXR2100Driver::enableInterrupts(uint32_t mask) {
    std::lock_guard<std::mutex> lock(register_mutex_);
    uint32_t current = readRegister(wxr2100::REG_BIT_CONTROL + 0x100);
    writeRegister(wxr2100::REG_BIT_CONTROL + 0x100, current | mask);
    return HALResult::SUCCESS;
}

HALResult CollinsWXR2100Driver::disableInterrupts(uint32_t mask) {
    std::lock_guard<std::mutex> lock(register_mutex_);
    uint32_t current = readRegister(wxr2100::REG_BIT_CONTROL + 0x100);
    writeRegister(wxr2100::REG_BIT_CONTROL + 0x100, current & ~mask);
    return HALResult::SUCCESS;
}

HALState CollinsWXR2100Driver::getState() const {
    return state_;
}

uint32_t CollinsWXR2100Driver::getStatusRegister() const {
    std::lock_guard<std::mutex> lock(register_mutex_);
    return readRegister(wxr2100::REG_STATUS);
}

WeatherRadarDiagnosticData CollinsWXR2100Driver::getDiagnostics() const {
    std::lock_guard<std::mutex> lock(data_mutex_);
    return diagnostics_;
}

HALResult CollinsWXR2100Driver::enableMultiScan(bool enable) {
    std::lock_guard<std::mutex> lock(register_mutex_);

    uint32_t control = readRegister(wxr2100::REG_CONTROL);
    if (enable) {
        control |= wxr2100::CTRL_MULTISCAN;
    } else {
        control &= ~wxr2100::CTRL_MULTISCAN;
    }
    writeRegister(wxr2100::REG_CONTROL, control);

    return HALResult::SUCCESS;
}

HALResult CollinsWXR2100Driver::enableAntennaStabilization(bool enable) {
    std::lock_guard<std::mutex> lock(register_mutex_);

    uint32_t control = readRegister(wxr2100::REG_CONTROL);
    if (enable) {
        control |= wxr2100::CTRL_ANTENNA_STAB;
    } else {
        control &= ~wxr2100::CTRL_ANTENNA_STAB;
    }
    writeRegister(wxr2100::REG_CONTROL, control);

    return HALResult::SUCCESS;
}

HALResult CollinsWXR2100Driver::setWindshearAlertThreshold(double threshold_knots) {
    if (threshold_knots < 0.0 || threshold_knots > 100.0) {
        return HALResult::ERROR_INVALID_PARAMETER;
    }

    std::lock_guard<std::mutex> lock(register_mutex_);
    uint32_t hw_threshold = static_cast<uint32_t>(threshold_knots * 10.0);
    writeRegister(wxr2100::REG_WINDSHEAR_INTENSITY + 0x10, hw_threshold);

    return HALResult::SUCCESS;
}

uint32_t CollinsWXR2100Driver::readRegister(uint32_t offset) const {
    volatile uint32_t* reg = reinterpret_cast<volatile uint32_t*>(base_address_ + offset);
    return *reg;
}

void CollinsWXR2100Driver::writeRegister(uint32_t offset, uint32_t value) {
    volatile uint32_t* reg = reinterpret_cast<volatile uint32_t*>(base_address_ + offset);
    *reg = value;
}

void CollinsWXR2100Driver::writeRegisterBits(uint32_t offset, uint32_t mask, uint32_t value) {
    uint32_t current = readRegister(offset);
    current = (current & ~mask) | (value & mask);
    writeRegister(offset, current);
}

HALResult CollinsWXR2100Driver::waitForStatus(uint32_t mask, uint32_t expected, uint32_t timeout_ms) {
    auto start = std::chrono::steady_clock::now();
    while (true) {
        uint32_t status = readRegister(wxr2100::REG_STATUS);
        if ((status & mask) == expected) {
            return HALResult::SUCCESS;
        }

        auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(
            std::chrono::steady_clock::now() - start).count();
        if (elapsed > static_cast<long>(timeout_ms)) {
            return HALResult::ERROR_TIMEOUT;
        }

        std::this_thread::sleep_for(std::chrono::microseconds(100));
    }
}

double CollinsWXR2100Driver::convertRangeFromHardware(uint32_t hw_value) const {
    return static_cast<double>(hw_value) / 10.0;
}

uint32_t CollinsWXR2100Driver::convertRangeToHardware(double range_nm) const {
    return static_cast<uint32_t>(range_nm * 10.0);
}

double CollinsWXR2100Driver::convertTiltFromHardware(uint32_t hw_value) const {
    int32_t signed_value = static_cast<int32_t>(hw_value);
    return static_cast<double>(signed_value) / 100.0;
}

uint32_t CollinsWXR2100Driver::convertTiltToHardware(double tilt_deg) const {
    return static_cast<uint32_t>(static_cast<int32_t>(tilt_deg * 100.0));
}

int CollinsWXR2100Driver::convertIntensityFromHardware(uint32_t hw_value) const {
    if (hw_value >= 7) return 7;
    return static_cast<int>(hw_value);
}

double CollinsWXR2100Driver::convertAltitudeFromHardware(uint32_t hw_value) const {
    return static_cast<double>(hw_value);
}

// Honeywell RDR-4000 Driver Implementation

HoneywellRDR4000Driver::HoneywellRDR4000Driver(uintptr_t base_address)
    : base_address_(base_address)
    , state_(HALState::UNINITIALIZED)
    , scan_active_(false)
    , bit_passed_(false)
    , dma_active_(false)
    , dma_buffer_address_(0)
    , dma_buffer_size_(0) {
    diagnostics_.reset();
}

HoneywellRDR4000Driver::~HoneywellRDR4000Driver() {
    if (state_ != HALState::SHUTDOWN && state_ != HALState::UNINITIALIZED) {
        shutdown();
    }
}

HALResult HoneywellRDR4000Driver::initialize(const WeatherRadarHardwareConfig& config) {
    std::lock_guard<std::mutex> lock(register_mutex_);

    if (state_ != HALState::UNINITIALIZED) {
        return HALResult::ERROR_ALREADY_INITIALIZED;
    }

    state_ = HALState::INITIALIZING;
    config_ = config;

    writeRegister(rdr4000::REG_SYSTEM_CONTROL, rdr4000::SYSCTL_RESET);
    std::this_thread::sleep_for(std::chrono::milliseconds(200));

    uint32_t hw_id = readRegister(rdr4000::REG_HARDWARE_ID);
    if ((hw_id & 0xFFFF0000) != 0x48570000) {
        state_ = HALState::ERROR;
        return HALResult::ERROR_HARDWARE_FAULT;
    }

    uint32_t control = rdr4000::SYSCTL_ENABLE;
    if (config.enable_multiscan) {
        control |= rdr4000::SYSCTL_3D_MODE;
    }
    control |= rdr4000::SYSCTL_PREDICTIVE;
    writeRegister(rdr4000::REG_SYSTEM_CONTROL, control);

    if (dma_buffer_address_ != 0) {
        auto dma_result = initializeDMA();
        if (dma_result != HALResult::SUCCESS) {
            state_ = HALState::ERROR;
            return dma_result;
        }
    }

    auto bit_result = performPowerOnBITUnlocked();
    if (bit_result != HALResult::SUCCESS) {
        state_ = HALState::ERROR;
        return bit_result;
    }

    state_ = HALState::READY;
    diagnostics_.power_on_bit_passed = true;
    diagnostics_.last_bit_time = std::chrono::steady_clock::now();

    return HALResult::SUCCESS;
}

HALResult HoneywellRDR4000Driver::shutdown() {
    std::lock_guard<std::mutex> lock(register_mutex_);

    if (scan_active_) {
        uint32_t control = readRegister(rdr4000::REG_SYSTEM_CONTROL);
        control &= ~0x100;
        writeRegister(rdr4000::REG_SYSTEM_CONTROL, control);
        scan_active_ = false;
        dma_active_ = false;
    }

    writeRegister(rdr4000::REG_SYSTEM_CONTROL, 0);

    state_ = HALState::SHUTDOWN;
    return HALResult::SUCCESS;
}

HALResult HoneywellRDR4000Driver::reset() {
    std::lock_guard<std::mutex> lock(register_mutex_);

    writeRegister(rdr4000::REG_SYSTEM_CONTROL, rdr4000::SYSCTL_RESET);
    std::this_thread::sleep_for(std::chrono::milliseconds(200));

    diagnostics_.reset();
    state_ = HALState::UNINITIALIZED;

    return HALResult::SUCCESS;
}

HALResult HoneywellRDR4000Driver::setMode(uint32_t mode) {
    if (state_ != HALState::READY && state_ != HALState::ACTIVE) {
        return HALResult::ERROR_NOT_INITIALIZED;
    }

    std::lock_guard<std::mutex> lock(register_mutex_);

    uint32_t control = readRegister(rdr4000::REG_SYSTEM_CONTROL);
    control = (control & 0xFFF0) | (mode & 0x0F);
    writeRegister(rdr4000::REG_SYSTEM_CONTROL, control);

    return HALResult::SUCCESS;
}

uint32_t HoneywellRDR4000Driver::getMode() const {
    std::lock_guard<std::mutex> lock(register_mutex_);
    return readRegister(rdr4000::REG_SYSTEM_CONTROL) & 0x0F;
}

HALResult HoneywellRDR4000Driver::setRange(double range_nm) {
    if (range_nm < 5.0 || range_nm > 320.0) {
        return HALResult::ERROR_INVALID_PARAMETER;
    }

    std::lock_guard<std::mutex> lock(register_mutex_);
    uint32_t hw_range = static_cast<uint32_t>(range_nm * 10.0);
    writeRegister(rdr4000::REG_ANTENNA_BASE + 0x20, hw_range);

    return HALResult::SUCCESS;
}

double HoneywellRDR4000Driver::getRange() const {
    std::lock_guard<std::mutex> lock(register_mutex_);
    uint32_t hw_range = readRegister(rdr4000::REG_ANTENNA_BASE + 0x20);
    return static_cast<double>(hw_range) / 10.0;
}

HALResult HoneywellRDR4000Driver::setTilt(double tilt_deg) {
    if (tilt_deg < -15.0 || tilt_deg > 15.0) {
        return HALResult::ERROR_INVALID_PARAMETER;
    }

    std::lock_guard<std::mutex> lock(register_mutex_);
    uint32_t hw_tilt = static_cast<uint32_t>(static_cast<int32_t>(tilt_deg * 100.0));
    writeRegister(rdr4000::REG_ANTENNA_BASE + rdr4000::REG_ANT_TILT, hw_tilt);

    return HALResult::SUCCESS;
}

double HoneywellRDR4000Driver::getTilt() const {
    std::lock_guard<std::mutex> lock(register_mutex_);
    uint32_t hw_tilt = readRegister(rdr4000::REG_ANTENNA_BASE + rdr4000::REG_ANT_TILT);
    return static_cast<double>(static_cast<int32_t>(hw_tilt)) / 100.0;
}

HALResult HoneywellRDR4000Driver::setGain(uint32_t gain) {
    if (gain > 100) {
        return HALResult::ERROR_INVALID_PARAMETER;
    }

    std::lock_guard<std::mutex> lock(register_mutex_);
    writeRegister(rdr4000::REG_RX_BASE + rdr4000::REG_RX_GAIN, gain);

    return HALResult::SUCCESS;
}

uint32_t HoneywellRDR4000Driver::getGain() const {
    std::lock_guard<std::mutex> lock(register_mutex_);
    return readRegister(rdr4000::REG_RX_BASE + rdr4000::REG_RX_GAIN);
}

HALResult HoneywellRDR4000Driver::startScan() {
    if (state_ != HALState::READY) {
        return HALResult::ERROR_NOT_INITIALIZED;
    }

    std::lock_guard<std::mutex> lock(register_mutex_);

    uint32_t control = readRegister(rdr4000::REG_SYSTEM_CONTROL);
    control |= 0x100;
    writeRegister(rdr4000::REG_SYSTEM_CONTROL, control);

    scan_active_ = true;
    state_ = HALState::ACTIVE;

    if (dma_buffer_address_ != 0) {
        startDMATransfer();
    }

    return HALResult::SUCCESS;
}

HALResult HoneywellRDR4000Driver::stopScan() {
    std::lock_guard<std::mutex> lock(register_mutex_);

    uint32_t control = readRegister(rdr4000::REG_SYSTEM_CONTROL);
    control &= ~0x100;
    writeRegister(rdr4000::REG_SYSTEM_CONTROL, control);

    scan_active_ = false;
    dma_active_ = false;
    state_ = HALState::READY;

    return HALResult::SUCCESS;
}

bool HoneywellRDR4000Driver::isScanActive() const {
    return scan_active_;
}

HALResult HoneywellRDR4000Driver::readWeatherCells(std::vector<ap::WeatherCell>& cells) {
    if (state_ != HALState::ACTIVE) {
        return HALResult::ERROR_NOT_INITIALIZED;
    }

    std::lock_guard<std::mutex> lock(data_mutex_);

    if (dma_active_) {
        uint32_t dma_status = readRegister(rdr4000::REG_DMA_STATUS);
        if (!(dma_status & 0x01)) {
            return HALResult::ERROR_BUSY;
        }
        dma_active_ = false;
    }

    processVolumetricData();

    cells = cell_buffer_;
    diagnostics_.total_scans_completed++;
    diagnostics_.total_cells_detected += cells.size();
    diagnostics_.last_scan_time = std::chrono::steady_clock::now();

    return HALResult::SUCCESS;
}

HALResult HoneywellRDR4000Driver::getWindshearData(double& range, double& azimuth, double& intensity) {
    std::lock_guard<std::mutex> lock(register_mutex_);

    uint32_t status = readRegister(rdr4000::REG_SYSTEM_STATUS);
    if (!(status & 0x8000)) {
        range = 0.0;
        azimuth = 0.0;
        intensity = 0.0;
        return HALResult::SUCCESS;
    }

    range = static_cast<double>(readRegister(rdr4000::REG_DATA_BUFFER_BASE + 0x3F00)) / 10.0;
    azimuth = static_cast<double>(static_cast<int32_t>(readRegister(rdr4000::REG_DATA_BUFFER_BASE + 0x3F04))) / 100.0;
    intensity = static_cast<double>(readRegister(rdr4000::REG_DATA_BUFFER_BASE + 0x3F08)) / 100.0;

    diagnostics_.windshear_detections++;

    return HALResult::SUCCESS;
}

HALResult HoneywellRDR4000Driver::performPowerOnBIT() {
    std::lock_guard<std::mutex> lock(register_mutex_);
    return performPowerOnBITUnlocked();
}

HALResult HoneywellRDR4000Driver::performPowerOnBITUnlocked() {
    writeRegister(rdr4000::REG_SYSTEM_CONTROL + 0x80, 0x01);

    auto start = std::chrono::steady_clock::now();
    while (true) {
        auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(
            std::chrono::steady_clock::now() - start).count();

        if (elapsed > 15000) {
            bit_passed_ = false;
            diagnostics_.bit_failures++;
            return HALResult::ERROR_TIMEOUT;
        }

        uint32_t bit_status = readRegister(rdr4000::REG_SYSTEM_STATUS + 0x80);
        if (bit_status & 0x80) {
            if (bit_status & 0x01) {
                bit_passed_ = true;
                return HALResult::SUCCESS;
            } else {
                bit_passed_ = false;
                diagnostics_.bit_failures++;
                return HALResult::ERROR_SELF_TEST_FAILED;
            }
        }

        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
}

HALResult HoneywellRDR4000Driver::performContinuousBIT() {
    std::lock_guard<std::mutex> lock(register_mutex_);

    uint32_t status = readRegister(rdr4000::REG_SYSTEM_STATUS);

    bool antenna_ok = !(status & 0x100);
    bool tx_ok = !(status & 0x200);
    bool rx_ok = !(status & 0x400);
    bool temp_ok = !(status & 0x800);

    if (antenna_ok && tx_ok && rx_ok && temp_ok) {
        diagnostics_.continuous_bit_passed = true;
        diagnostics_.last_bit_time = std::chrono::steady_clock::now();
        return HALResult::SUCCESS;
    }

    diagnostics_.continuous_bit_passed = false;
    if (!antenna_ok) diagnostics_.antenna_faults++;
    if (!tx_ok) diagnostics_.transmitter_faults++;
    if (!rx_ok) diagnostics_.receiver_faults++;

    return HALResult::ERROR_SELF_TEST_FAILED;
}

HALResult HoneywellRDR4000Driver::performInitiatedBIT() {
    return performPowerOnBIT();
}

bool HoneywellRDR4000Driver::isBITPassed() const {
    return bit_passed_;
}

HALResult HoneywellRDR4000Driver::configureARINCOutput(uint32_t channel, bool enable) {
    std::lock_guard<std::mutex> lock(register_mutex_);

    uint32_t control = readRegister(rdr4000::REG_SYSTEM_CONTROL + 0x200);
    if (enable) {
        control |= (1 << channel);
    } else {
        control &= ~(1 << channel);
    }
    writeRegister(rdr4000::REG_SYSTEM_CONTROL + 0x200, control);

    return HALResult::SUCCESS;
}

HALResult HoneywellRDR4000Driver::transmitARINCWord(uint32_t word) {
    std::lock_guard<std::mutex> lock(register_mutex_);
    writeRegister(rdr4000::REG_SYSTEM_CONTROL + 0x204, word);
    return HALResult::SUCCESS;
}

HALResult HoneywellRDR4000Driver::registerInterruptCallback(WeatherRadarInterruptCallback callback) {
    interrupt_callback_ = callback;
    return HALResult::SUCCESS;
}

HALResult HoneywellRDR4000Driver::enableInterrupts(uint32_t mask) {
    std::lock_guard<std::mutex> lock(register_mutex_);
    uint32_t current = readRegister(rdr4000::REG_INT_ENABLE);
    writeRegister(rdr4000::REG_INT_ENABLE, current | mask);
    return HALResult::SUCCESS;
}

HALResult HoneywellRDR4000Driver::disableInterrupts(uint32_t mask) {
    std::lock_guard<std::mutex> lock(register_mutex_);
    uint32_t current = readRegister(rdr4000::REG_INT_ENABLE);
    writeRegister(rdr4000::REG_INT_ENABLE, current & ~mask);
    return HALResult::SUCCESS;
}

HALState HoneywellRDR4000Driver::getState() const {
    return state_;
}

uint32_t HoneywellRDR4000Driver::getStatusRegister() const {
    std::lock_guard<std::mutex> lock(register_mutex_);
    return readRegister(rdr4000::REG_SYSTEM_STATUS);
}

WeatherRadarDiagnosticData HoneywellRDR4000Driver::getDiagnostics() const {
    std::lock_guard<std::mutex> lock(data_mutex_);
    return diagnostics_;
}

HALResult HoneywellRDR4000Driver::enable3DMode(bool enable) {
    std::lock_guard<std::mutex> lock(register_mutex_);

    uint32_t control = readRegister(rdr4000::REG_SYSTEM_CONTROL);
    if (enable) {
        control |= rdr4000::SYSCTL_3D_MODE;
    } else {
        control &= ~rdr4000::SYSCTL_3D_MODE;
    }
    writeRegister(rdr4000::REG_SYSTEM_CONTROL, control);

    return HALResult::SUCCESS;
}

HALResult HoneywellRDR4000Driver::enablePredictiveMode(bool enable) {
    std::lock_guard<std::mutex> lock(register_mutex_);

    uint32_t control = readRegister(rdr4000::REG_SYSTEM_CONTROL);
    if (enable) {
        control |= rdr4000::SYSCTL_PREDICTIVE;
    } else {
        control &= ~rdr4000::SYSCTL_PREDICTIVE;
    }
    writeRegister(rdr4000::REG_SYSTEM_CONTROL, control);

    return HALResult::SUCCESS;
}

HALResult HoneywellRDR4000Driver::configureDMA(uintptr_t buffer_address, size_t buffer_size) {
    dma_buffer_address_ = buffer_address;
    dma_buffer_size_ = buffer_size;

    if (state_ == HALState::READY || state_ == HALState::ACTIVE) {
        return initializeDMA();
    }

    return HALResult::SUCCESS;
}

uint32_t HoneywellRDR4000Driver::readRegister(uint32_t offset) const {
    volatile uint32_t* reg = reinterpret_cast<volatile uint32_t*>(base_address_ + offset);
    return *reg;
}

void HoneywellRDR4000Driver::writeRegister(uint32_t offset, uint32_t value) {
    volatile uint32_t* reg = reinterpret_cast<volatile uint32_t*>(base_address_ + offset);
    *reg = value;
}

HALResult HoneywellRDR4000Driver::initializeDMA() {
    writeRegister(rdr4000::REG_DMA_SOURCE, rdr4000::REG_DATA_BUFFER_BASE);
    writeRegister(rdr4000::REG_DMA_DEST, static_cast<uint32_t>(dma_buffer_address_));
    writeRegister(rdr4000::REG_DMA_COUNT, static_cast<uint32_t>(dma_buffer_size_));
    writeRegister(rdr4000::REG_DMA_CONTROL, 0x01);

    return HALResult::SUCCESS;
}

HALResult HoneywellRDR4000Driver::startDMATransfer() {
    writeRegister(rdr4000::REG_DMA_CONTROL, 0x03);
    dma_active_ = true;
    return HALResult::SUCCESS;
}

void HoneywellRDR4000Driver::processVolumetricData() {
    cell_buffer_.clear();

    for (uint32_t slice = 0; slice < rdr4000::VERTICAL_SLICES; slice++) {
        double elevation = -7.5 + (slice * 2.0);

        for (uint32_t sector = 0; sector < rdr4000::AZIMUTH_SECTORS; sector++) {
            double azimuth = -60.0 + (sector * 1.0);

            uint32_t offset = rdr4000::REG_DATA_BUFFER_BASE +
                             (slice * rdr4000::AZIMUTH_SECTORS * rdr4000::MAX_RANGE_BINS * 4) +
                             (sector * rdr4000::MAX_RANGE_BINS * 4);

            for (uint32_t bin = 0; bin < rdr4000::MAX_RANGE_BINS; bin++) {
                uint32_t data = readRegister(offset + (bin * 4));

                int intensity = (data >> 24) & 0x07;
                if (intensity >= 2) {
                    ap::WeatherCell cell;
                    cell.range_nm = (bin + 1) * (getRange() / rdr4000::MAX_RANGE_BINS);
                    cell.azimuth_deg = azimuth;
                    cell.elevation_deg = elevation;
                    cell.intensity_level = intensity;
                    cell.turbulence_detected = ((data >> 27) & 0x01) != 0;
                    cell.cell_top_altitude_ft = static_cast<double>((data >> 12) & 0xFFF) * 100.0;
                    cell.cell_base_altitude_ft = static_cast<double>(data & 0xFFF) * 100.0;

                    cell_buffer_.push_back(cell);
                }
            }
        }
    }
}

// Weather Radar Hardware Driver Implementation (WeatherRadarSensor interface)

WeatherRadarHardwareDriver::WeatherRadarHardwareDriver(
    std::unique_ptr<WeatherRadarHAL> hal,
    const std::string& name)
    : hal_(std::move(hal))
    , arinc_interface_(nullptr)
    , name_(name)
    , initialized_(false)
    , valid_(false)
    , bit_passed_(false)
    , current_mode_("WEATHER")
    , current_range_nm_(160.0)
    , current_tilt_deg_(0.0)
    , windshear_detected_(false)
    , windshear_range_(0.0)
    , windshear_azimuth_(0.0)
    , windshear_intensity_(0.0) {
    last_update_time_ = std::chrono::steady_clock::now();
    last_bit_time_ = std::chrono::steady_clock::now();
}

WeatherRadarHardwareDriver::~WeatherRadarHardwareDriver() {
    if (hal_) {
        hal_->shutdown();
    }
}

ap::StatusCode WeatherRadarHardwareDriver::initialize() {
    if (!hal_) {
        return ap::StatusCode::ERROR_HARDWARE_FAILURE;
    }

    WeatherRadarHardwareConfig config;
    config.enable_windshear = true;
    config.enable_turbulence = true;
    config.enable_antenna_stabilization = true;
    config.default_range_nm = 160.0;
    config.default_tilt_deg = 0.0;

    auto result = hal_->initialize(config);
    if (result != HALResult::SUCCESS) {
        initialized_ = false;
        valid_ = false;
        return ap::StatusCode::ERROR_HARDWARE_FAILURE;
    }

    if (!performPowerOnSelfTest()) {
        initialized_ = false;
        valid_ = false;
        return ap::StatusCode::ERROR_SENSOR_FAILURE;
    }

    result = hal_->startScan();
    if (result != HALResult::SUCCESS) {
        initialized_ = false;
        valid_ = false;
        return ap::StatusCode::ERROR_HARDWARE_FAILURE;
    }

    initialized_ = true;
    valid_ = true;
    last_update_time_ = std::chrono::steady_clock::now();
    last_bit_time_ = std::chrono::steady_clock::now();

    return ap::StatusCode::OK;
}

ap::StatusCode WeatherRadarHardwareDriver::read() {
    auto start_time = std::chrono::steady_clock::now();

    if (!initialized_) {
        return ap::StatusCode::ERROR_NOT_INITIALIZED;
    }

    std::lock_guard<std::mutex> lock(data_mutex_);

    std::vector<ap::WeatherCell> cells;
    auto result = hal_->readWeatherCells(cells);

    if (result != HALResult::SUCCESS) {
        if (result == HALResult::ERROR_BUSY) {
            return ap::StatusCode::OK;
        }
        valid_ = false;
        return ap::StatusCode::ERROR_SENSOR_FAILURE;
    }

    if (!validateWeatherData(cells)) {
        valid_ = false;
        return ap::StatusCode::ERROR_DATA_INVALID;
    }

    current_cells_ = cells;

    double ws_range, ws_azimuth, ws_intensity;
    result = hal_->getWindshearData(ws_range, ws_azimuth, ws_intensity);
    if (result == HALResult::SUCCESS) {
        windshear_detected_ = (ws_intensity > 0.0);
        windshear_range_ = ws_range;
        windshear_azimuth_ = ws_azimuth;
        windshear_intensity_ = ws_intensity;
    }

    runPeriodicBIT();

    auto end_time = std::chrono::steady_clock::now();
    float latency_ms = std::chrono::duration<float, std::milli>(end_time - start_time).count();
    updatePerformanceMetrics(latency_ms);

    if (latency_ms > MAX_LATENCY_MS) {
        performance_.timing_violations++;
    }

    valid_ = true;
    last_update_time_ = end_time;
    performance_.total_reads++;
    performance_.valid_reads++;

    if (arinc_interface_) {
        transmitWeatherData();
    }

    return ap::StatusCode::OK;
}

bool WeatherRadarHardwareDriver::isValid() const {
    return valid_ && initialized_ && hal_ && hal_->isBITPassed();
}

std::string WeatherRadarHardwareDriver::getName() const {
    return name_;
}

std::chrono::steady_clock::time_point WeatherRadarHardwareDriver::getLastUpdateTime() const {
    return last_update_time_;
}

std::vector<ap::WeatherCell> WeatherRadarHardwareDriver::getWeatherCells() const {
    std::lock_guard<std::mutex> lock(data_mutex_);
    return current_cells_;
}

std::string WeatherRadarHardwareDriver::getRadarMode() const {
    return current_mode_;
}

double WeatherRadarHardwareDriver::getRadarRange() const {
    return current_range_nm_;
}

ap::Degrees WeatherRadarHardwareDriver::getRadarTilt() const {
    return current_tilt_deg_;
}

bool WeatherRadarHardwareDriver::isWeatherHazardOnPath(double flight_path_azimuth, double lookahead_distance) const {
    std::lock_guard<std::mutex> lock(data_mutex_);

    for (const auto& cell : current_cells_) {
        double azimuth_diff = std::abs(cell.azimuth_deg - flight_path_azimuth);
        if (azimuth_diff > 180.0) {
            azimuth_diff = 360.0 - azimuth_diff;
        }

        if (azimuth_diff <= 10.0 && cell.range_nm <= lookahead_distance && cell.intensity_level >= 4) {
            return true;
        }
    }

    if (windshear_detected_ && windshear_range_ <= lookahead_distance) {
        double ws_azimuth_diff = std::abs(windshear_azimuth_ - flight_path_azimuth);
        if (ws_azimuth_diff > 180.0) {
            ws_azimuth_diff = 360.0 - ws_azimuth_diff;
        }
        if (ws_azimuth_diff <= 15.0) {
            return true;
        }
    }

    return false;
}

int WeatherRadarHardwareDriver::getMaxIntensityInSector(double azimuth_center, double azimuth_width, double max_range) const {
    std::lock_guard<std::mutex> lock(data_mutex_);

    int max_intensity = 0;
    double half_width = azimuth_width / 2.0;
    double sector_min = azimuth_center - half_width;
    double sector_max = azimuth_center + half_width;

    for (const auto& cell : current_cells_) {
        if (cell.range_nm <= max_range) {
            double azimuth = cell.azimuth_deg;

            bool in_sector = false;
            if (sector_min < -180.0 || sector_max > 180.0) {
                if (azimuth >= sector_min || azimuth <= sector_max - 360.0) {
                    in_sector = true;
                }
                if (azimuth <= sector_max || azimuth >= sector_min + 360.0) {
                    in_sector = true;
                }
            } else if (azimuth >= sector_min && azimuth <= sector_max) {
                in_sector = true;
            }

            if (in_sector) {
                max_intensity = std::max(max_intensity, cell.intensity_level);
            }
        }
    }

    return max_intensity;
}

ap::StatusCode WeatherRadarHardwareDriver::setMode(const std::string& mode) {
    if (!hal_) {
        return ap::StatusCode::ERROR_HARDWARE_FAILURE;
    }

    uint32_t hw_mode = stringToMode(mode);
    auto result = hal_->setMode(hw_mode);

    if (result == HALResult::SUCCESS) {
        current_mode_ = mode;
        return ap::StatusCode::OK;
    }

    return ap::StatusCode::ERROR_HARDWARE_FAILURE;
}

ap::StatusCode WeatherRadarHardwareDriver::setRange(double range_nm) {
    if (!hal_) {
        return ap::StatusCode::ERROR_HARDWARE_FAILURE;
    }

    if (range_nm < MIN_RANGE_NM || range_nm > MAX_RANGE_NM) {
        return ap::StatusCode::ERROR_INVALID_PARAMETER;
    }

    auto result = hal_->setRange(range_nm);

    if (result == HALResult::SUCCESS) {
        current_range_nm_ = range_nm;
        return ap::StatusCode::OK;
    }

    return ap::StatusCode::ERROR_HARDWARE_FAILURE;
}

ap::StatusCode WeatherRadarHardwareDriver::setTilt(ap::Degrees tilt_deg) {
    if (!hal_) {
        return ap::StatusCode::ERROR_HARDWARE_FAILURE;
    }

    if (tilt_deg < MIN_TILT_DEG || tilt_deg > MAX_TILT_DEG) {
        return ap::StatusCode::ERROR_INVALID_PARAMETER;
    }

    auto result = hal_->setTilt(tilt_deg);

    if (result == HALResult::SUCCESS) {
        current_tilt_deg_ = tilt_deg;
        return ap::StatusCode::OK;
    }

    return ap::StatusCode::ERROR_HARDWARE_FAILURE;
}

ap::StatusCode WeatherRadarHardwareDriver::setGain(uint32_t gain) {
    if (!hal_) {
        return ap::StatusCode::ERROR_HARDWARE_FAILURE;
    }

    auto result = hal_->setGain(gain);
    return (result == HALResult::SUCCESS) ? ap::StatusCode::OK : ap::StatusCode::ERROR_HARDWARE_FAILURE;
}

bool WeatherRadarHardwareDriver::performPowerOnSelfTest() {
    if (!hal_) {
        return false;
    }

    auto result = hal_->performPowerOnBIT();
    bit_passed_ = (result == HALResult::SUCCESS);
    last_bit_time_ = std::chrono::steady_clock::now();

    return bit_passed_;
}

bool WeatherRadarHardwareDriver::performContinuousSelfTest() {
    if (!hal_) {
        return false;
    }

    auto result = hal_->performContinuousBIT();
    bool passed = (result == HALResult::SUCCESS);

    if (!passed) {
        bit_passed_ = false;
    }

    last_bit_time_ = std::chrono::steady_clock::now();
    return passed;
}

bool WeatherRadarHardwareDriver::isSelfTestPassed() const {
    return bit_passed_ && hal_ && hal_->isBITPassed();
}

bool WeatherRadarHardwareDriver::isWindshearDetected() const {
    return windshear_detected_;
}

void WeatherRadarHardwareDriver::getWindshearData(double& range, double& azimuth, double& intensity) const {
    std::lock_guard<std::mutex> lock(data_mutex_);
    range = windshear_range_;
    azimuth = windshear_azimuth_;
    intensity = windshear_intensity_;
}

ap::StatusCode WeatherRadarHardwareDriver::configureARINCOutput(ARINC429HAL* arinc_interface) {
    arinc_interface_ = arinc_interface;

    if (hal_ && arinc_interface_) {
        hal_->configureARINCOutput(0, true);
    }

    return ap::StatusCode::OK;
}

ap::StatusCode WeatherRadarHardwareDriver::transmitWeatherData() {
    if (!arinc_interface_ || !hal_) {
        return ap::StatusCode::ERROR_HARDWARE_FAILURE;
    }

    updateARINCLabels();
    return ap::StatusCode::OK;
}

WeatherRadarDiagnosticData WeatherRadarHardwareDriver::getDiagnostics() const {
    if (hal_) {
        return hal_->getDiagnostics();
    }

    WeatherRadarDiagnosticData empty;
    empty.reset();
    return empty;
}

void WeatherRadarHardwareDriver::resetDiagnostics() {
    performance_.min_latency_ms = 9999.0f;
    performance_.max_latency_ms = 0.0f;
    performance_.avg_latency_ms = 0.0f;
    performance_.total_reads = 0;
    performance_.valid_reads = 0;
    performance_.timing_violations = 0;
}

std::unique_ptr<WeatherRadarHardwareDriver> WeatherRadarHardwareDriver::createCollinsWXR2100(
    uintptr_t base_address,
    const std::string& name) {

    auto hal = std::make_unique<CollinsWXR2100Driver>(base_address);
    return std::make_unique<WeatherRadarHardwareDriver>(std::move(hal), name);
}

std::unique_ptr<WeatherRadarHardwareDriver> WeatherRadarHardwareDriver::createHoneywellRDR4000(
    uintptr_t base_address,
    const std::string& name) {

    auto hal = std::make_unique<HoneywellRDR4000Driver>(base_address);
    return std::make_unique<WeatherRadarHardwareDriver>(std::move(hal), name);
}

void WeatherRadarHardwareDriver::runPeriodicBIT() {
    auto now = std::chrono::steady_clock::now();
    auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(now - last_bit_time_).count();

    if (elapsed >= BIT_INTERVAL_MS) {
        performContinuousSelfTest();
    }
}

void WeatherRadarHardwareDriver::updatePerformanceMetrics(float latency_ms) {
    performance_.min_latency_ms = std::min(performance_.min_latency_ms, latency_ms);
    performance_.max_latency_ms = std::max(performance_.max_latency_ms, latency_ms);

    float n = static_cast<float>(performance_.total_reads + 1);
    performance_.avg_latency_ms = ((n - 1.0f) * performance_.avg_latency_ms + latency_ms) / n;
}

bool WeatherRadarHardwareDriver::validateWeatherData(const std::vector<ap::WeatherCell>& cells) const {
    for (const auto& cell : cells) {
        if (cell.range_nm < 0.0 || cell.range_nm > MAX_RANGE_NM) {
            return false;
        }

        if (cell.azimuth_deg < -180.0 || cell.azimuth_deg > 180.0) {
            return false;
        }

        if (cell.elevation_deg < -90.0 || cell.elevation_deg > 90.0) {
            return false;
        }

        if (cell.intensity_level < 0 || cell.intensity_level > 7) {
            return false;
        }

        if (cell.cell_base_altitude_ft > cell.cell_top_altitude_ft) {
            return false;
        }

        if (cell.cell_base_altitude_ft < 0.0 || cell.cell_top_altitude_ft > 100000.0) {
            return false;
        }
    }

    return true;
}

std::string WeatherRadarHardwareDriver::modeToString(uint32_t mode) const {
    switch (mode) {
        case wxr2100::MODE_WEATHER:    return "WEATHER";
        case wxr2100::MODE_TURBULENCE: return "TURBULENCE";
        case wxr2100::MODE_MAP:        return "MAP";
        case wxr2100::MODE_WINDSHEAR:  return "WINDSHEAR";
        case wxr2100::MODE_STANDBY:    return "STANDBY";
        case wxr2100::MODE_TEST:       return "TEST";
        default:                       return "UNKNOWN";
    }
}

uint32_t WeatherRadarHardwareDriver::stringToMode(const std::string& mode_str) const {
    if (mode_str == "WEATHER")    return wxr2100::MODE_WEATHER;
    if (mode_str == "TURBULENCE") return wxr2100::MODE_TURBULENCE;
    if (mode_str == "MAP")        return wxr2100::MODE_MAP;
    if (mode_str == "WINDSHEAR")  return wxr2100::MODE_WINDSHEAR;
    if (mode_str == "STANDBY")    return wxr2100::MODE_STANDBY;
    if (mode_str == "TEST")       return wxr2100::MODE_TEST;
    return wxr2100::MODE_WEATHER;
}

void WeatherRadarHardwareDriver::updateARINCLabels() {
    if (!arinc_interface_ || !hal_) {
        return;
    }

    int max_intensity = 0;
    {
        std::lock_guard<std::mutex> lock(data_mutex_);
        for (const auto& cell : current_cells_) {
            if (cell.range_nm <= 50.0 && std::abs(cell.azimuth_deg) <= 30.0) {
                max_intensity = std::max(max_intensity, cell.intensity_level);
            }
        }
    }

    uint32_t word_350 = encodeARINC429Word(0350, max_intensity << 11, 0x03);
    hal_->transmitARINCWord(word_350);

    uint32_t range_data = static_cast<uint32_t>(current_range_nm_ * 10.0);
    uint32_t word_351 = encodeARINC429Word(0351, range_data << 11, 0x03);
    hal_->transmitARINCWord(word_351);

    int32_t tilt_data = static_cast<int32_t>(current_tilt_deg_ * 100.0);
    uint32_t word_352 = encodeARINC429Word(0352, static_cast<uint32_t>(tilt_data) << 11, 0x03);
    hal_->transmitARINCWord(word_352);

    if (windshear_detected_) {
        uint32_t ws_range_data = static_cast<uint32_t>(windshear_range_ * 10.0);
        uint32_t word_353 = encodeARINC429Word(0353, ws_range_data << 11, 0x03);
        hal_->transmitARINCWord(word_353);
    }
}

uint32_t WeatherRadarHardwareDriver::encodeARINC429Word(uint8_t label, uint32_t data, uint8_t ssm) const {
    uint32_t word = 0;

    uint8_t reversed_label = 0;
    for (int i = 0; i < 8; i++) {
        if (label & (1 << i)) {
            reversed_label |= (1 << (7 - i));
        }
    }
    word |= reversed_label;

    word |= (data & 0x7FFFF) << 8;

    word |= (static_cast<uint32_t>(ssm) & 0x03) << 29;

    int ones = 0;
    for (int i = 0; i < 31; i++) {
        if (word & (1 << i)) ones++;
    }
    if (ones % 2 == 0) {
        word |= (1 << 31);
    }

    return word;
}

// Factory Implementation

std::unique_ptr<WeatherRadarHAL> WeatherRadarHALFactory::create(const WeatherRadarHardwareConfig& config) {
    switch (config.radar_type) {
        case WeatherRadarHardwareConfig::RadarType::COLLINS_WXR_2100:
            return std::make_unique<CollinsWXR2100Driver>(config.base_address);

        case WeatherRadarHardwareConfig::RadarType::HONEYWELL_RDR_4000:
            return std::make_unique<HoneywellRDR4000Driver>(config.base_address);

        case WeatherRadarHardwareConfig::RadarType::COLLINS_WXR_840:
        case WeatherRadarHardwareConfig::RadarType::SIMULATION:
        default:
            return nullptr;
    }
}

std::unique_ptr<WeatherRadarHardwareDriver> WeatherRadarHALFactory::createDriver(
    const WeatherRadarHardwareConfig& config,
    const std::string& name) {

    auto hal = create(config);
    if (!hal) {
        return nullptr;
    }

    return std::make_unique<WeatherRadarHardwareDriver>(std::move(hal), name);
}

bool WeatherRadarHALFactory::isRadarTypeSupported(WeatherRadarHardwareConfig::RadarType type) {
    switch (type) {
        case WeatherRadarHardwareConfig::RadarType::COLLINS_WXR_2100:
        case WeatherRadarHardwareConfig::RadarType::HONEYWELL_RDR_4000:
            return true;

        case WeatherRadarHardwareConfig::RadarType::COLLINS_WXR_840:
        case WeatherRadarHardwareConfig::RadarType::SIMULATION:
        default:
            return false;
    }
}

std::vector<WeatherRadarHardwareConfig::RadarType> WeatherRadarHALFactory::getSupportedTypes() {
    return {
        WeatherRadarHardwareConfig::RadarType::COLLINS_WXR_2100,
        WeatherRadarHardwareConfig::RadarType::HONEYWELL_RDR_4000
    };
}

} // namespace hal
} // namespace autopilot
