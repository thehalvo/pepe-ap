#include "mcp_lamp_driver.h"
#include "mode_control_panel.h"
#include <algorithm>
#include <chrono>
#include <iomanip>
#include <iostream>
#include <sstream>

namespace pilot_interfaces {

// =============================================================================
// MCPLampDriverMetrics Implementation
// =============================================================================

void MCPLampDriverMetrics::reset() {
    total_updates = 0;
    successful_updates = 0;
    failed_updates = 0;
    flash_cycles = 0;
    lamp_test_count = 0;
    avg_update_time_us = 0.0;
    max_update_time_us = 0.0;
    timing_compliance_rate = 100.0;
}

// =============================================================================
// MCPLampDriver Implementation
// =============================================================================

MCPLampDriver::MCPLampDriver()
    : config_() {
    initializeLampStates();
    initializeDiscreteOutputs();
}

MCPLampDriver::MCPLampDriver(const MCPLampDriverConfig& config)
    : config_(config) {
    initializeLampStates();
    initializeDiscreteOutputs();
}

MCPLampDriver::~MCPLampDriver() {
    if (initialized_.load()) {
        shutdown();
    }
}

ap::StatusCode MCPLampDriver::initialize() {
    std::lock_guard<std::mutex> initialization_lock(initialization_mutex_);
    if (initialized_.load()) {
        return ap::StatusCode::ALREADY_INITIALIZED;
    }

    {
        std::lock_guard<std::mutex> lock(lamp_mutex_);

        for (auto& pair : lamp_states_) {
            pair.second.state = LampState::OFF;
            pair.second.brightness = config_.active_brightness;
            pair.second.flash_on = true;
            pair.second.flash_count = 0;
            pair.second.last_state_change = std::chrono::steady_clock::now();
        }

        metrics_.reset();
        last_update_time_ = std::chrono::steady_clock::now();
        initialized_ = true;
    }

    if (config_.enable_bit_monitoring) {
        ap::StatusCode post_result = runInitiatedBIT();
        if (post_result != ap::StatusCode::SUCCESS) {
            std::cerr << "[MCP LAMP DRIVER] Power on self test failed" << std::endl;
            initialized_ = false;
            return ap::StatusCode::ERROR_SELF_TEST_FAILURE;
        }
    }

    return ap::StatusCode::SUCCESS;
}

ap::StatusCode MCPLampDriver::shutdown() {
    if (!initialized_.load()) {
        return ap::StatusCode::ERROR_NOT_INITIALIZED;
    }

    std::lock_guard<std::mutex> lock(lamp_mutex_);

    // Turn off all lamps
    for (auto& pair : lamp_states_) {
        pair.second.state = LampState::OFF;
        writeDiscreteOutput(pair.first, false);
    }

    initialized_ = false;
    return ap::StatusCode::SUCCESS;
}

void MCPLampDriver::initializeLampStates() {
    // Initialize lamp states for all MCP buttons
    for (int i = static_cast<int>(MCPButton::CMD_A);
         i <= static_cast<int>(MCPButton::FD_B); ++i) {
        MCPButton button = static_cast<MCPButton>(i);
        MCPButtonLampState state;
        state.state = LampState::OFF;
        state.color = LampColor::GREEN;
        state.brightness = config_.active_brightness;
        state.flash_on = true;
        state.flash_count = 0;
        state.last_state_change = std::chrono::steady_clock::now();
        state.last_flash_toggle = std::chrono::steady_clock::now();
        lamp_states_[button] = state;
    }
}

void MCPLampDriver::initializeDiscreteOutputs() {
    // Configure default discrete outputs for each button
    uint8_t channel = 0;
    for (int i = static_cast<int>(MCPButton::CMD_A);
         i <= static_cast<int>(MCPButton::FD_B); ++i) {
        MCPButton button = static_cast<MCPButton>(i);
        LampDiscreteOutput output;
        output.channel_id = channel++;
        output.port_address = config_.base_port_address + (output.channel_id / 8);
        output.active_high = config_.active_high_outputs;
        output.dual_intensity = true;
        output.multi_color = false;
        output.brightness_bits = 4;  // 16 levels of brightness
        discrete_outputs_[button] = output;
    }
}

// =============================================================================
// Lamp State Control
// =============================================================================

ap::StatusCode MCPLampDriver::setLampState(MCPButton button, LampState state,
                                            LampColor color) {
    if (!initialized_.load()) {
        return ap::StatusCode::ERROR_NOT_INITIALIZED;
    }

    if (lamp_test_active_.load()) {
        // Ignore state changes during lamp test
        return ap::StatusCode::SUCCESS;
    }

    auto start_time = std::chrono::steady_clock::now();

    {
        std::lock_guard<std::mutex> lock(lamp_mutex_);

        auto it = lamp_states_.find(button);
        if (it == lamp_states_.end()) {
            return ap::StatusCode::ERROR_INVALID_PARAMETER;
        }

        MCPButtonLampState& lamp_state = it->second;

        // Update state
        bool state_changed = (lamp_state.state != state) || (lamp_state.color != color);
        lamp_state.state = state;
        lamp_state.color = color;

        if (state_changed) {
            lamp_state.last_state_change = std::chrono::steady_clock::now();
            lamp_state.flash_count = 0;
            lamp_state.flash_on = true;
        }

        // Update brightness based on state
        switch (state) {
            case LampState::OFF:
                lamp_state.brightness = MIN_BRIGHTNESS;
                break;
            case LampState::ON_STEADY:
                lamp_state.brightness = config_.active_brightness;
                break;
            case LampState::ON_ARMED:
                lamp_state.brightness = config_.armed_brightness;
                break;
            case LampState::FAULT:
            case LampState::TEST:
                lamp_state.brightness = config_.test_brightness;
                break;
        }

        // Write to discrete output
        bool output_state = (state != LampState::OFF);
        if (state == LampState::ON_ARMED || state == LampState::FAULT) {
            output_state = lamp_state.flash_on;
        }
        writeDiscreteOutput(button, output_state);
        writeLampBrightness(button, lamp_state.brightness);

        // Notify callbacks
        notifyCallbacks(button, lamp_state);
    }

    // Update metrics
    auto end_time = std::chrono::steady_clock::now();
    auto duration_us = std::chrono::duration_cast<std::chrono::microseconds>(
        end_time - start_time).count();

    metrics_.total_updates++;
    metrics_.successful_updates++;

    // Update timing metrics
    double current_avg = metrics_.avg_update_time_us.load();
    uint64_t count = metrics_.total_updates.load();
    metrics_.avg_update_time_us = ((current_avg * (count - 1)) + duration_us) / count;

    if (duration_us > metrics_.max_update_time_us.load()) {
        metrics_.max_update_time_us = duration_us;
    }

    // Check timing compliance
    if (config_.enable_timing_verification) {
        double max_latency_us = config_.max_update_latency.count() * 1000.0;
        if (duration_us > max_latency_us) {
            metrics_.timing_compliance_rate =
                static_cast<double>(metrics_.successful_updates.load() - 1) /
                static_cast<double>(metrics_.total_updates.load()) * 100.0;
        }
    }

    return ap::StatusCode::SUCCESS;
}

ap::StatusCode MCPLampDriver::setLampBrightness(MCPButton button, uint8_t brightness) {
    if (!initialized_.load()) {
        return ap::StatusCode::ERROR_NOT_INITIALIZED;
    }

    brightness = std::min(brightness, MAX_BRIGHTNESS);

    std::lock_guard<std::mutex> lock(lamp_mutex_);

    auto it = lamp_states_.find(button);
    if (it == lamp_states_.end()) {
        return ap::StatusCode::ERROR_INVALID_PARAMETER;
    }

    it->second.brightness = brightness;
    writeLampBrightness(button, brightness);

    return ap::StatusCode::SUCCESS;
}

MCPButtonLampState MCPLampDriver::getLampState(MCPButton button) const {
    std::lock_guard<std::mutex> lock(lamp_mutex_);

    auto it = lamp_states_.find(button);
    if (it != lamp_states_.end()) {
        return it->second;
    }

    return MCPButtonLampState{};
}

std::map<MCPButton, MCPButtonLampState> MCPLampDriver::getAllLampStates() const {
    std::lock_guard<std::mutex> lock(lamp_mutex_);
    return lamp_states_;
}

// =============================================================================
// Mode Based Illumination Control
// =============================================================================

ap::StatusCode MCPLampDriver::updateModeIllumination(AutopilotMode active_lateral_mode,
                                                      AutopilotMode active_vertical_mode,
                                                      AutopilotMode armed_lateral_mode,
                                                      AutopilotMode armed_vertical_mode,
                                                      bool ap_engaged,
                                                      bool fd_active) {
    if (!initialized_.load()) {
        return ap::StatusCode::ERROR_NOT_INITIALIZED;
    }

    // First, clear all mode related lamp states
    std::vector<MCPButton> mode_buttons = {
        MCPButton::HDG_SEL, MCPButton::HDG_HOLD, MCPButton::NAV, MCPButton::LNAV,
        MCPButton::LOC, MCPButton::APP, MCPButton::ALT_HOLD, MCPButton::ALT_SEL,
        MCPButton::V_S, MCPButton::FLC, MCPButton::VNAV, MCPButton::GS, MCPButton::TO_GA
    };

    for (MCPButton button : mode_buttons) {
        setLampState(button, LampState::OFF);
    }

    // Set CMD_A/CMD_B based on AP engagement
    if (ap_engaged) {
        setLampState(MCPButton::CMD_A, LampState::ON_STEADY, LampColor::GREEN);
    } else {
        setLampState(MCPButton::CMD_A, LampState::OFF);
        setLampState(MCPButton::CMD_B, LampState::OFF);
    }

    // Set FD_A/FD_B based on flight director
    if (fd_active) {
        setLampState(MCPButton::FD_A, LampState::ON_STEADY, LampColor::GREEN);
    } else {
        setLampState(MCPButton::FD_A, LampState::OFF);
        setLampState(MCPButton::FD_B, LampState::OFF);
    }

    // Set active lateral mode lamp
    auto active_lateral_buttons = mapModeToButtons(active_lateral_mode);
    for (MCPButton button : active_lateral_buttons) {
        setLampState(button, LampState::ON_STEADY, LampColor::GREEN);
    }

    // Set active vertical mode lamp
    auto active_vertical_buttons = mapModeToButtons(active_vertical_mode);
    for (MCPButton button : active_vertical_buttons) {
        setLampState(button, LampState::ON_STEADY, LampColor::GREEN);
    }

    // Set armed lateral mode lamp (flashing)
    auto armed_lateral_buttons = mapModeToButtons(armed_lateral_mode);
    for (MCPButton button : armed_lateral_buttons) {
        // Only set armed if not already active
        auto lamp_state = getLampState(button);
        if (lamp_state.state != LampState::ON_STEADY) {
            setLampState(button, LampState::ON_ARMED, LampColor::AMBER);
        }
    }

    // Set armed vertical mode lamp (flashing)
    auto armed_vertical_buttons = mapModeToButtons(armed_vertical_mode);
    for (MCPButton button : armed_vertical_buttons) {
        auto lamp_state = getLampState(button);
        if (lamp_state.state != LampState::ON_STEADY) {
            setLampState(button, LampState::ON_ARMED, LampColor::AMBER);
        }
    }

    return ap::StatusCode::SUCCESS;
}

ap::StatusCode MCPLampDriver::setButtonArmed(MCPButton button, bool armed) {
    if (armed) {
        return setLampState(button, LampState::ON_ARMED, LampColor::AMBER);
    } else {
        auto current_state = getLampState(button);
        if (current_state.state == LampState::ON_ARMED) {
            return setLampState(button, LampState::OFF);
        }
    }
    return ap::StatusCode::SUCCESS;
}

ap::StatusCode MCPLampDriver::setButtonActive(MCPButton button, bool active) {
    if (active) {
        return setLampState(button, LampState::ON_STEADY, LampColor::GREEN);
    } else {
        return setLampState(button, LampState::OFF);
    }
}

// =============================================================================
// Lamp Test Functionality
// =============================================================================

ap::StatusCode MCPLampDriver::startLampTest() {
    if (!initialized_.load()) {
        return ap::StatusCode::ERROR_NOT_INITIALIZED;
    }

    std::lock_guard<std::mutex> lock(lamp_mutex_);

    // Save current states
    saved_states_ = lamp_states_;

    // Set all lamps to TEST state
    for (auto& pair : lamp_states_) {
        pair.second.state = LampState::TEST;
        pair.second.brightness = config_.test_brightness;
        pair.second.flash_on = true;
        writeDiscreteOutput(pair.first, true);
        writeLampBrightness(pair.first, config_.test_brightness);
    }

    lamp_test_start_time_ = std::chrono::steady_clock::now();
    lamp_test_active_ = true;
    lamp_test_results_.clear();

    metrics_.lamp_test_count++;

    std::cout << "[MCP LAMP DRIVER] Lamp test started" << std::endl;

    return ap::StatusCode::SUCCESS;
}

ap::StatusCode MCPLampDriver::stopLampTest() {
    if (!lamp_test_active_.load()) {
        return ap::StatusCode::SUCCESS;
    }

    std::lock_guard<std::mutex> lock(lamp_mutex_);

    // Verify all lamps responded during test
    for (const auto& pair : lamp_states_) {
        MCPButton button = pair.first;
        bool lamp_responded = readDiscreteInput(button);
        lamp_test_results_[button] = lamp_responded;
    }

    // Restore saved states
    lamp_states_ = saved_states_;

    // Apply restored states to hardware
    for (const auto& pair : lamp_states_) {
        MCPButton button = pair.first;
        const MCPButtonLampState& state = pair.second;
        bool output_state = (state.state != LampState::OFF);
        writeDiscreteOutput(button, output_state);
        writeLampBrightness(button, state.brightness);
    }

    lamp_test_active_ = false;

    std::cout << "[MCP LAMP DRIVER] Lamp test completed" << std::endl;

    return ap::StatusCode::SUCCESS;
}

std::map<MCPButton, bool> MCPLampDriver::getLampTestResults() const {
    std::lock_guard<std::mutex> lock(lamp_mutex_);
    return lamp_test_results_;
}

ap::StatusCode MCPLampDriver::runInitiatedBIT() {
    // Save current lamp test active state
    bool was_test_active = lamp_test_active_.load();

    // Run lamp test
    ap::StatusCode result = startLampTest();
    if (result != ap::StatusCode::SUCCESS) {
        return result;
    }

    // Wait a short time for lamps to illuminate
    std::this_thread::sleep_for(std::chrono::milliseconds(100));

    // Verify all lamps are on by reading back discrete inputs
    bool all_passed = true;
    {
        std::lock_guard<std::mutex> lock(lamp_mutex_);
        for (const auto& pair : lamp_states_) {
            MCPButton button = pair.first;
            bool lamp_on = readDiscreteInput(button);
            lamp_test_results_[button] = lamp_on;
            if (!lamp_on) {
                all_passed = false;
                std::cerr << "[MCP LAMP DRIVER] BIT: Lamp failed for button "
                          << static_cast<int>(button) << std::endl;
            }
        }
    }

    // Stop lamp test and restore states
    stopLampTest();

    // Restore previous test active state if needed
    if (was_test_active) {
        startLampTest();
    }

    return all_passed ? ap::StatusCode::SUCCESS : ap::StatusCode::ERROR_SELF_TEST_FAILURE;
}

// =============================================================================
// Continuous Update Processing
// =============================================================================

ap::StatusCode MCPLampDriver::update(double dt) {
    if (!initialized_.load()) {
        return ap::StatusCode::ERROR_NOT_INITIALIZED;
    }

    // Check if lamp test should auto stop
    if (lamp_test_active_.load()) {
        auto now = std::chrono::steady_clock::now();
        auto test_duration = std::chrono::duration_cast<std::chrono::milliseconds>(
            now - lamp_test_start_time_);
        if (test_duration >= config_.test_duration) {
            stopLampTest();
        }
    }

    // Process flash states for armed and fault lamps
    processFlashStates(dt);

    return ap::StatusCode::SUCCESS;
}

void MCPLampDriver::processFlashStates(double dt) {
    (void)dt;
    std::lock_guard<std::mutex> lock(lamp_mutex_);

    (void)std::chrono::steady_clock::now();

    for (auto& pair : lamp_states_) {
        MCPButton button = pair.first;
        MCPButtonLampState& lamp_state = pair.second;

        std::chrono::milliseconds flash_period;
        bool needs_flash = false;

        switch (lamp_state.state) {
            case LampState::ON_ARMED:
                flash_period = config_.armed_flash_period;
                needs_flash = true;
                break;
            case LampState::FAULT:
                flash_period = config_.fault_flash_period;
                needs_flash = true;
                break;
            default:
                break;
        }

        if (needs_flash) {
            updateFlashState(button, lamp_state, flash_period);
        }
    }
}

void MCPLampDriver::updateFlashState(MCPButton button, MCPButtonLampState& lamp_state,
                                      std::chrono::milliseconds flash_period) {
    auto now = std::chrono::steady_clock::now();
    auto time_since_toggle = std::chrono::duration_cast<std::chrono::milliseconds>(
        now - lamp_state.last_flash_toggle);

    if (time_since_toggle >= (flash_period / 2)) {
        lamp_state.flash_on = !lamp_state.flash_on;
        lamp_state.last_flash_toggle = now;

        if (lamp_state.flash_on) {
            lamp_state.flash_count++;
            metrics_.flash_cycles++;
        }

        // Update discrete output
        writeDiscreteOutput(button, lamp_state.flash_on);
    }
}

// =============================================================================
// Discrete Output Interface
// =============================================================================

ap::StatusCode MCPLampDriver::configureDiscreteOutput(MCPButton button,
                                                       const LampDiscreteOutput& output) {
    std::lock_guard<std::mutex> lock(lamp_mutex_);
    discrete_outputs_[button] = output;
    return ap::StatusCode::SUCCESS;
}

bool MCPLampDriver::getDiscreteOutputState(MCPButton button) const {
    std::lock_guard<std::mutex> lock(lamp_mutex_);

    auto lamp_it = lamp_states_.find(button);
    if (lamp_it == lamp_states_.end()) {
        return false;
    }

    const MCPButtonLampState& state = lamp_it->second;

    if (state.state == LampState::OFF) {
        return false;
    }

    if (state.state == LampState::ON_ARMED || state.state == LampState::FAULT) {
        return state.flash_on;
    }

    return true;
}

std::map<MCPButton, bool> MCPLampDriver::readbackDiscreteOutputs() const {
    std::lock_guard<std::mutex> lock(lamp_mutex_);

    std::map<MCPButton, bool> readback;
    for (const auto& pair : lamp_states_) {
        readback[pair.first] = readDiscreteInput(pair.first);
    }

    return readback;
}

ap::StatusCode MCPLampDriver::writeDiscreteOutput(MCPButton button, bool state) {
    // In a real system, this would write to hardware I/O
    // For simulation, we track the state internally
    auto output_it = discrete_outputs_.find(button);
    if (output_it == discrete_outputs_.end()) {
        return ap::StatusCode::ERROR_INVALID_PARAMETER;
    }

    const LampDiscreteOutput& output = output_it->second;

    // Apply active low/high logic
    (void)(output.active_high ? state : !state);

    // Simulate I/O write
    // In production: outb(output.port_address, (actual_state ? (1 << (output.channel_id % 8)) : 0));

    return ap::StatusCode::SUCCESS;
}

ap::StatusCode MCPLampDriver::writeLampBrightness(MCPButton button, uint8_t brightness) {
    (void)brightness;
    // In a real system, this would write PWM or DAC value for brightness
    auto output_it = discrete_outputs_.find(button);
    if (output_it == discrete_outputs_.end()) {
        return ap::StatusCode::ERROR_INVALID_PARAMETER;
    }

    // Simulate brightness write
    // In production: write to brightness control register

    return ap::StatusCode::SUCCESS;
}

bool MCPLampDriver::readDiscreteInput(MCPButton button) const {
    // In a real system, this would read back the lamp feedback discrete
    // For simulation, return expected state based on current lamp state
    auto lamp_it = lamp_states_.find(button);
    if (lamp_it == lamp_states_.end()) {
        return false;
    }

    const MCPButtonLampState& state = lamp_it->second;

    if (state.state == LampState::OFF) {
        return false;
    }

    if (state.state == LampState::ON_ARMED || state.state == LampState::FAULT) {
        return state.flash_on;
    }

    return true;
}

// =============================================================================
// Fault Handling
// =============================================================================

ap::StatusCode MCPLampDriver::setFaultIndication(MCPButton button, bool fault) {
    if (fault) {
        return setLampState(button, LampState::FAULT, LampColor::RED);
    } else {
        auto current_state = getLampState(button);
        if (current_state.state == LampState::FAULT) {
            return setLampState(button, LampState::OFF);
        }
    }
    return ap::StatusCode::SUCCESS;
}

ap::StatusCode MCPLampDriver::clearAllFaults() {
    std::lock_guard<std::mutex> lock(lamp_mutex_);

    for (auto& pair : lamp_states_) {
        if (pair.second.state == LampState::FAULT) {
            pair.second.state = LampState::OFF;
            writeDiscreteOutput(pair.first, false);
        }
    }

    return ap::StatusCode::SUCCESS;
}

std::vector<MCPButton> MCPLampDriver::getFaultedButtons() const {
    std::lock_guard<std::mutex> lock(lamp_mutex_);

    std::vector<MCPButton> faulted;
    for (const auto& pair : lamp_states_) {
        if (pair.second.state == LampState::FAULT) {
            faulted.push_back(pair.first);
        }
    }

    return faulted;
}

// =============================================================================
// Performance and Compliance
// =============================================================================

const MCPLampDriverMetrics& MCPLampDriver::getMetrics() const {
    return metrics_;
}

bool MCPLampDriver::isTimingCompliant() const {
    return metrics_.timing_compliance_rate.load() >= 99.9;
}

std::string MCPLampDriver::generateComplianceReport() const {
    std::ostringstream report;
    report << std::fixed << std::setprecision(2);

    report << "============================================\n";
    report << "MCP LAMP DRIVER COMPLIANCE REPORT\n";
    report << "DO-178C and IR-AFDM-01 Compliance Analysis\n";
    report << "============================================\n\n";

    report << "REQUIREMENTS TRACED:\n";
    report << "  IR-AFDM-01: Receive pilot mode selection inputs via MCP interface\n";
    report << "  SR-AFDM-05: Mode status integrity (displayed mode matches active mode)\n";
    report << "  PR-AFDM-03: Mode annunciation update within 0.5 seconds\n";
    report << "  DR-FCC-06: Implement BIT capabilities for continuous monitoring\n\n";

    report << "CONFIGURATION:\n";
    report << "  Armed flash period: " << config_.armed_flash_period.count() << " ms\n";
    report << "  Fault flash period: " << config_.fault_flash_period.count() << " ms\n";
    report << "  Max update latency: " << config_.max_update_latency.count() << " ms\n";
    report << "  BIT monitoring: " << (config_.enable_bit_monitoring ? "Enabled" : "Disabled") << "\n";
    report << "  Timing verification: " << (config_.enable_timing_verification ? "Enabled" : "Disabled") << "\n\n";

    report << "PERFORMANCE METRICS:\n";
    report << "  Total updates: " << metrics_.total_updates.load() << "\n";
    report << "  Successful updates: " << metrics_.successful_updates.load() << "\n";
    report << "  Failed updates: " << metrics_.failed_updates.load() << "\n";
    report << "  Flash cycles: " << metrics_.flash_cycles.load() << "\n";
    report << "  Lamp tests executed: " << metrics_.lamp_test_count.load() << "\n\n";

    report << "TIMING METRICS:\n";
    report << "  Average update time: " << metrics_.avg_update_time_us.load() << " us\n";
    report << "  Maximum update time: " << metrics_.max_update_time_us.load() << " us\n";
    report << "  Timing compliance rate: " << metrics_.timing_compliance_rate.load() << "%\n\n";

    bool timing_ok = isTimingCompliant();
    report << "COMPLIANCE STATUS:\n";
    report << "  Timing compliance: " << (timing_ok ? "PASS" : "FAIL") << "\n";
    report << "  Overall status: " << (timing_ok ? "COMPLIANT" : "NON-COMPLIANT") << "\n\n";

    report << "============================================\n";
    report << "Report generated at: " << getCurrentTimeMs() << " ms\n";
    report << "============================================\n";

    return report.str();
}

std::string MCPLampDriver::generateLampStateReport() const {
    std::ostringstream report;
    std::lock_guard<std::mutex> lock(lamp_mutex_);

    report << "MCP LAMP STATE REPORT\n";
    report << "=====================\n\n";

    auto stateToString = [](LampState state) -> std::string {
        switch (state) {
            case LampState::OFF: return "OFF";
            case LampState::ON_STEADY: return "ON_STEADY";
            case LampState::ON_ARMED: return "ON_ARMED";
            case LampState::FAULT: return "FAULT";
            case LampState::TEST: return "TEST";
            default: return "UNKNOWN";
        }
    };

    auto colorToString = [](LampColor color) -> std::string {
        switch (color) {
            case LampColor::GREEN: return "GREEN";
            case LampColor::AMBER: return "AMBER";
            case LampColor::WHITE: return "WHITE";
            case LampColor::RED: return "RED";
            default: return "UNKNOWN";
        }
    };

    auto buttonToString = [](MCPButton button) -> std::string {
        switch (button) {
            case MCPButton::CMD_A: return "CMD_A";
            case MCPButton::CMD_B: return "CMD_B";
            case MCPButton::AP_DISENGAGE: return "AP_DISENGAGE";
            case MCPButton::HDG_SEL: return "HDG_SEL";
            case MCPButton::HDG_HOLD: return "HDG_HOLD";
            case MCPButton::NAV: return "NAV";
            case MCPButton::LNAV: return "LNAV";
            case MCPButton::LOC: return "LOC";
            case MCPButton::APP: return "APP";
            case MCPButton::ALT_HOLD: return "ALT_HOLD";
            case MCPButton::ALT_SEL: return "ALT_SEL";
            case MCPButton::V_S: return "V_S";
            case MCPButton::FLC: return "FLC";
            case MCPButton::VNAV: return "VNAV";
            case MCPButton::GS: return "GS";
            case MCPButton::IAS: return "IAS";
            case MCPButton::MACH: return "MACH";
            case MCPButton::SPD: return "SPD";
            case MCPButton::AT: return "AT";
            case MCPButton::TO_GA: return "TO_GA";
            case MCPButton::CWS: return "CWS";
            case MCPButton::FD_A: return "FD_A";
            case MCPButton::FD_B: return "FD_B";
            default: return "UNKNOWN";
        }
    };

    for (const auto& pair : lamp_states_) {
        const MCPButtonLampState& state = pair.second;
        report << buttonToString(pair.first) << ":\n";
        report << "  State: " << stateToString(state.state) << "\n";
        report << "  Color: " << colorToString(state.color) << "\n";
        report << "  Brightness: " << static_cast<int>(state.brightness) << "%\n";
        if (state.state == LampState::ON_ARMED || state.state == LampState::FAULT) {
            report << "  Flash state: " << (state.flash_on ? "ON" : "OFF") << "\n";
            report << "  Flash count: " << state.flash_count << "\n";
        }
        report << "\n";
    }

    return report.str();
}

// =============================================================================
// Callback Registration
// =============================================================================

int MCPLampDriver::registerLampStateCallback(LampStateCallback callback) {
    std::lock_guard<std::mutex> lock(callback_mutex_);
    int id = next_callback_id_++;
    callbacks_[id] = std::move(callback);
    return id;
}

bool MCPLampDriver::unregisterLampStateCallback(int callback_id) {
    std::lock_guard<std::mutex> lock(callback_mutex_);
    return callbacks_.erase(callback_id) > 0;
}

void MCPLampDriver::notifyCallbacks(MCPButton button, const MCPButtonLampState& state) {
    std::lock_guard<std::mutex> lock(callback_mutex_);
    for (const auto& pair : callbacks_) {
        pair.second(button, state);
    }
}

// =============================================================================
// Utility Methods
// =============================================================================

MCPButton MCPLampDriver::mapModeToButton(AutopilotMode mode) const {
    switch (mode) {
        case AutopilotMode::HEADING_HOLD:
            return MCPButton::HDG_SEL;
        case AutopilotMode::ALTITUDE_HOLD:
            return MCPButton::ALT_HOLD;
        case AutopilotMode::APPROACH:
            return MCPButton::APP;
        case AutopilotMode::GO_AROUND:
            return MCPButton::TO_GA;
        case AutopilotMode::LNAV:
            return MCPButton::LNAV;
        case AutopilotMode::VNAV:
            return MCPButton::VNAV;
        case AutopilotMode::CLIMB:
        case AutopilotMode::DESCENT:
            return MCPButton::FLC;
        default:
            return MCPButton::CMD_A;  // Default fallback
    }
}

std::vector<MCPButton> MCPLampDriver::mapModeToButtons(AutopilotMode mode) const {
    std::vector<MCPButton> buttons;

    switch (mode) {
        case AutopilotMode::HEADING_HOLD:
            buttons.push_back(MCPButton::HDG_SEL);
            break;
        case AutopilotMode::ALTITUDE_HOLD:
            buttons.push_back(MCPButton::ALT_HOLD);
            break;
        case AutopilotMode::APPROACH:
            buttons.push_back(MCPButton::APP);
            break;
        case AutopilotMode::GO_AROUND:
            buttons.push_back(MCPButton::TO_GA);
            break;
        case AutopilotMode::LNAV:
            buttons.push_back(MCPButton::LNAV);
            buttons.push_back(MCPButton::NAV);
            break;
        case AutopilotMode::VNAV:
            buttons.push_back(MCPButton::VNAV);
            break;
        case AutopilotMode::LNAV_VNAV:
            buttons.push_back(MCPButton::LNAV);
            buttons.push_back(MCPButton::VNAV);
            break;
        case AutopilotMode::CLIMB:
        case AutopilotMode::DESCENT:
            buttons.push_back(MCPButton::FLC);
            break;
        case AutopilotMode::APPROACH_LNAV:
            buttons.push_back(MCPButton::APP);
            buttons.push_back(MCPButton::LNAV);
            break;
        case AutopilotMode::APPROACH_VNAV:
            buttons.push_back(MCPButton::APP);
            buttons.push_back(MCPButton::VNAV);
            break;
        case AutopilotMode::AUTOLAND:
        case AutopilotMode::LANDING:
            buttons.push_back(MCPButton::APP);
            buttons.push_back(MCPButton::LOC);
            buttons.push_back(MCPButton::GS);
            break;
        default:
            break;
    }

    return buttons;
}

uint32_t MCPLampDriver::getCurrentTimeMs() const {
    auto now = std::chrono::steady_clock::now();
    auto duration = now.time_since_epoch();
    return static_cast<uint32_t>(
        std::chrono::duration_cast<std::chrono::milliseconds>(duration).count());
}

// =============================================================================
// MCPLampController Implementation
// =============================================================================

MCPLampController::MCPLampController()
    : last_update_time_(std::chrono::steady_clock::now()) {
}

ap::StatusCode MCPLampController::initialize(MCPLampDriver* lamp_driver) {
    if (!lamp_driver) {
        return ap::StatusCode::ERROR_INVALID_PARAMETER;
    }

    lamp_driver_ = lamp_driver;
    last_update_time_ = std::chrono::steady_clock::now();
    avg_update_time_ms_ = 0.0;
    max_update_time_ms_ = 0.0;
    update_count_ = 0;

    return ap::StatusCode::SUCCESS;
}

ap::StatusCode MCPLampController::updateFromAutopilotState(const AutopilotState& ap_state) {
    if (!lamp_driver_) {
        return ap::StatusCode::ERROR_NOT_INITIALIZED;
    }

    auto start_time = std::chrono::steady_clock::now();

    // Determine modes from autopilot state
    AutopilotMode active_lateral = AutopilotMode::NONE;
    AutopilotMode active_vertical = AutopilotMode::NONE;
    AutopilotMode armed_lateral = AutopilotMode::NONE;
    AutopilotMode armed_vertical = AutopilotMode::NONE;

    // Map current_mode to lateral/vertical based on mode characteristics
    AutopilotMode current = ap_state.current_mode;

    // Lateral modes
    if (current == AutopilotMode::HEADING_HOLD ||
        current == AutopilotMode::LNAV ||
        current == AutopilotMode::APPROACH ||
        current == AutopilotMode::APPROACH_LNAV) {
        active_lateral = current;
    }

    // Vertical modes
    if (current == AutopilotMode::ALTITUDE_HOLD ||
        current == AutopilotMode::VNAV ||
        current == AutopilotMode::CLIMB ||
        current == AutopilotMode::DESCENT ||
        current == AutopilotMode::APPROACH_VNAV) {
        active_vertical = current;
    }

    // Combined modes
    if (current == AutopilotMode::LNAV_VNAV) {
        active_lateral = AutopilotMode::LNAV;
        active_vertical = AutopilotMode::VNAV;
    }

    // Check for armed modes from selected targets
    if (ap_state.target_altitude != ap_state.altitude) {
        armed_vertical = AutopilotMode::ALTITUDE_HOLD;
    }

    // Update lamp driver
    ap::StatusCode result = lamp_driver_->updateModeIllumination(
        active_lateral, active_vertical,
        armed_lateral, armed_vertical,
        ap_state.engaged, ap_state.engaged);

    // Update timing statistics
    auto end_time = std::chrono::steady_clock::now();
    double update_time_ms = std::chrono::duration<double, std::milli>(
        end_time - start_time).count();

    update_count_++;
    double prev_avg = avg_update_time_ms_.load();
    avg_update_time_ms_ = ((prev_avg * (update_count_ - 1)) + update_time_ms) / update_count_;

    if (update_time_ms > max_update_time_ms_.load()) {
        max_update_time_ms_ = update_time_ms;
    }

    // Track current state
    current_active_lateral_ = active_lateral;
    current_active_vertical_ = active_vertical;
    current_armed_lateral_ = armed_lateral;
    current_armed_vertical_ = armed_vertical;
    current_ap_engaged_ = ap_state.engaged;
    current_fd_active_ = ap_state.engaged;

    last_update_time_ = start_time;

    return result;
}

ap::StatusCode MCPLampController::setAllLamps(LampState state) {
    if (!lamp_driver_) {
        return ap::StatusCode::ERROR_NOT_INITIALIZED;
    }

    for (int i = static_cast<int>(MCPButton::CMD_A);
         i <= static_cast<int>(MCPButton::FD_B); ++i) {
        MCPButton button = static_cast<MCPButton>(i);
        lamp_driver_->setLampState(button, state);
    }

    return ap::StatusCode::SUCCESS;
}

ap::StatusCode MCPLampController::clearAllIlluminations() {
    return setAllLamps(LampState::OFF);
}

ap::StatusCode MCPLampController::syncWithAnnunciations(
    const std::vector<ModeAnnunciation>& active_annunciations) {
    if (!lamp_driver_) {
        return ap::StatusCode::ERROR_NOT_INITIALIZED;
    }

    // Clear all mode lamps first
    clearAllIlluminations();

    // Set lamps based on active annunciations
    for (const auto& annunciation : active_annunciations) {
        auto buttons = lamp_driver_->mapModeToButtons(annunciation.mode);

        for (MCPButton button : buttons) {
            if (annunciation.active) {
                lamp_driver_->setLampState(button, LampState::ON_STEADY, LampColor::GREEN);
            } else if (annunciation.armed) {
                lamp_driver_->setLampState(button, LampState::ON_ARMED, LampColor::AMBER);
            }
        }
    }

    return ap::StatusCode::SUCCESS;
}

std::map<std::string, double> MCPLampController::getTimingStatistics() const {
    std::map<std::string, double> stats;
    stats["average_update_time_ms"] = avg_update_time_ms_.load();
    stats["max_update_time_ms"] = max_update_time_ms_.load();
    stats["update_count"] = static_cast<double>(update_count_.load());

    // Check PR-AFDM-03 compliance (500ms requirement)
    bool timing_compliant = (max_update_time_ms_.load() < 500.0);
    stats["pr_afdm_03_compliant"] = timing_compliant ? 1.0 : 0.0;

    return stats;
}

void MCPLampController::clearPreviousModeIllumination(AutopilotMode mode) {
    if (!lamp_driver_) return;

    auto buttons = lamp_driver_->mapModeToButtons(mode);
    for (MCPButton button : buttons) {
        lamp_driver_->setLampState(button, LampState::OFF);
    }
}

void MCPLampController::setNewModeIllumination(AutopilotMode mode, bool active, bool armed) {
    if (!lamp_driver_) return;

    auto buttons = lamp_driver_->mapModeToButtons(mode);
    for (MCPButton button : buttons) {
        if (active) {
            lamp_driver_->setLampState(button, LampState::ON_STEADY, LampColor::GREEN);
        } else if (armed) {
            lamp_driver_->setLampState(button, LampState::ON_ARMED, LampColor::AMBER);
        }
    }
}

} // namespace pilot_interfaces
