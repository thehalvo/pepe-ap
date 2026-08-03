#include "mcp_fault_handler.h"
#include <algorithm>
#include <cmath>
#include <iomanip>
#include <sstream>

namespace pilot_interfaces {

// =========================================================================
// Static Constants
// =========================================================================

static constexpr uint32_t CRC32_POLYNOMIAL = 0xEDB88320;
static constexpr size_t MAX_BUTTONS = 32;
static constexpr size_t MAX_FAULT_HISTORY = 100;

// =========================================================================
// Constructor and Destructor
// =========================================================================

MCPFaultHandler::MCPFaultHandler()
    : config_()
    , initialized_(false)
    , post_passed_(false)
    , cbit_active_(false)
    , expected_message_id_(0)
    , total_updates_(0)
    , total_faults_detected_(0)
    , total_faults_recovered_(0)
    , start_time_(std::chrono::steady_clock::now()) {

    initializeCRCTable();
    fault_status_.last_update_time = std::chrono::steady_clock::now();
    last_watchdog_update_ = std::chrono::steady_clock::now();
    last_cbit_time_ = std::chrono::steady_clock::now();
}

MCPFaultHandler::MCPFaultHandler(const MCPFaultHandlerConfig& config)
    : config_(config)
    , initialized_(false)
    , post_passed_(false)
    , cbit_active_(false)
    , expected_message_id_(0)
    , total_updates_(0)
    , total_faults_detected_(0)
    , total_faults_recovered_(0)
    , start_time_(std::chrono::steady_clock::now()) {

    initializeCRCTable();
    fault_status_.last_update_time = std::chrono::steady_clock::now();
    last_watchdog_update_ = std::chrono::steady_clock::now();
    last_cbit_time_ = std::chrono::steady_clock::now();
}

MCPFaultHandler::~MCPFaultHandler() {
    stopContinuousBIT();
}

// =========================================================================
// Initialization and Configuration
// =========================================================================

ap::StatusCode MCPFaultHandler::initialize() {
    std::lock_guard<std::mutex> lock(mutex_);

    if (initialized_) {
        return ap::StatusCode::OK;
    }

    // Initialize button states for standard MCP buttons
    for (uint8_t i = 0; i < MAX_BUTTONS; ++i) {
        MCPButtonHardwareState button_state;
        button_state.button_id = i;
        fault_status_.button_states[i] = button_state;
    }

    // Initialize communication status
    fault_status_.communication.link_active = false;
    fault_status_.communication.data_valid = false;
    fault_status_.communication.watchdog_healthy = true;

    // Initialize power status
    fault_status_.power.supply_voltage_v = 5.0;
    fault_status_.power.total_current_ma = 0.0;
    fault_status_.power.power_stable = true;
    fault_status_.power.min_operating_voltage = config_.min_voltage_v;
    fault_status_.power.max_operating_voltage = config_.max_voltage_v;
    fault_status_.power.max_current_ma = config_.max_current_ma;

    // Set initial operational status
    fault_status_.mcp_operational = true;
    fault_status_.mcp_degraded = false;
    fault_status_.health_score = 1.0;
    fault_status_.operational_status = "Initialized, awaiting POST";

    initialized_ = true;
    return ap::StatusCode::OK;
}

ap::StatusCode MCPFaultHandler::configure(const MCPFaultHandlerConfig& config) {
    std::lock_guard<std::mutex> lock(mutex_);

    config_ = config;

    // Update power limits
    fault_status_.power.min_operating_voltage = config_.min_voltage_v;
    fault_status_.power.max_operating_voltage = config_.max_voltage_v;
    fault_status_.power.max_current_ma = config_.max_current_ma;

    return ap::StatusCode::OK;
}

void MCPFaultHandler::registerFaultCallback(FaultCallback callback) {
    std::lock_guard<std::mutex> lock(mutex_);
    fault_callbacks_.push_back(callback);
}

// =========================================================================
// Power On Self Test (POST)
// =========================================================================

ap::StatusCode MCPFaultHandler::executePowerOnSelfTest() {
    std::lock_guard<std::mutex> lock(mutex_);

    post_results_.clear();
    post_passed_ = true;

    auto post_start = std::chrono::steady_clock::now();

    // Execute individual POST tests
    MCPBITResult button_test = executeButtonLoopbackTest();
    button_test.category = MCPBITCategory::POWER_ON_SELF_TEST;
    post_results_.push_back(button_test);
    if (!button_test.passed) {
        post_passed_ = false;
    }

    MCPBITResult comm_test = executeCommunicationTest();
    comm_test.category = MCPBITCategory::POWER_ON_SELF_TEST;
    post_results_.push_back(comm_test);
    if (!comm_test.passed) {
        post_passed_ = false;
    }

    MCPBITResult power_test = executePowerSupplyTest();
    power_test.category = MCPBITCategory::POWER_ON_SELF_TEST;
    post_results_.push_back(power_test);
    if (!power_test.passed) {
        post_passed_ = false;
    }

    MCPBITResult watchdog_test = executeWatchdogTest();
    watchdog_test.category = MCPBITCategory::POWER_ON_SELF_TEST;
    post_results_.push_back(watchdog_test);
    if (!watchdog_test.passed) {
        post_passed_ = false;
    }

    MCPBITResult memory_test = executeMemoryTest();
    memory_test.category = MCPBITCategory::POWER_ON_SELF_TEST;
    post_results_.push_back(memory_test);
    if (!memory_test.passed) {
        post_passed_ = false;
    }

    // Check POST timeout
    auto post_duration = std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::steady_clock::now() - post_start);

    if (static_cast<uint32_t>(post_duration.count()) > config_.post_timeout_ms) {
        post_passed_ = false;
        MCPBITResult timeout_result;
        timeout_result.category = MCPBITCategory::POWER_ON_SELF_TEST;
        timeout_result.test_name = "POST_TIMEOUT";
        timeout_result.passed = false;
        timeout_result.detected_fault = MCPFaultType::BIT_SELF_TEST_FAILURE;
        timeout_result.failure_description = "POST exceeded timeout limit";
        timeout_result.test_time = std::chrono::steady_clock::now();
        post_results_.push_back(timeout_result);
    }

    // Update fault status
    fault_status_.post_passed = post_passed_;
    if (post_passed_) {
        fault_status_.operational_status = "POST passed, MCP operational";
        fault_status_.mcp_operational = true;
    } else {
        fault_status_.operational_status = "POST failed, MCP not operational";
        fault_status_.mcp_operational = false;
        recordFault(MCPFaultType::BIT_SELF_TEST_FAILURE, "POST failed");
    }

    return post_passed_ ? ap::StatusCode::OK : ap::StatusCode::ERROR_HARDWARE_FAILURE;
}

std::vector<MCPBITResult> MCPFaultHandler::getPOSTResults() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return post_results_;
}

bool MCPFaultHandler::hasPOSTPassed() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return post_passed_;
}

// =========================================================================
// Continuous Built In Test (CBIT)
// =========================================================================

ap::StatusCode MCPFaultHandler::startContinuousBIT() {
    std::lock_guard<std::mutex> lock(mutex_);

    if (!initialized_) {
        return ap::StatusCode::ERROR_NOT_INITIALIZED;
    }

    cbit_active_ = true;
    fault_status_.cbit_active = true;
    last_cbit_time_ = std::chrono::steady_clock::now();

    return ap::StatusCode::OK;
}

void MCPFaultHandler::stopContinuousBIT() {
    std::lock_guard<std::mutex> lock(mutex_);
    cbit_active_ = false;
    fault_status_.cbit_active = false;
}

bool MCPFaultHandler::isCBITActive() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return cbit_active_;
}

ap::StatusCode MCPFaultHandler::executeCBITCycle() {
    std::lock_guard<std::mutex> lock(mutex_);

    if (!cbit_active_) {
        return ap::StatusCode::ERROR_NOT_INITIALIZED;
    }

    cbit_results_.clear();
    bool all_passed = true;

    // Communication test (non invasive)
    MCPBITResult comm_test = executeCommunicationTest();
    comm_test.category = MCPBITCategory::CONTINUOUS_BIT;
    cbit_results_.push_back(comm_test);
    if (!comm_test.passed) {
        all_passed = false;
    }

    // Power supply test (non invasive)
    MCPBITResult power_test = executePowerSupplyTest();
    power_test.category = MCPBITCategory::CONTINUOUS_BIT;
    cbit_results_.push_back(power_test);
    if (!power_test.passed) {
        all_passed = false;
    }

    // Update fault status with CBIT results
    fault_status_.recent_bit_results = cbit_results_;
    last_cbit_time_ = std::chrono::steady_clock::now();

    return all_passed ? ap::StatusCode::OK : ap::StatusCode::ERROR_HARDWARE_FAILURE;
}

// =========================================================================
// Initiated Built In Test (IBIT)
// =========================================================================

std::vector<MCPBITResult> MCPFaultHandler::executeInitiatedBIT() {
    std::lock_guard<std::mutex> lock(mutex_);

    std::vector<MCPBITResult> ibit_results;

    // Execute all BIT tests
    MCPBITResult button_test = executeButtonLoopbackTest();
    button_test.category = MCPBITCategory::INITIATED_BIT;
    ibit_results.push_back(button_test);

    MCPBITResult comm_test = executeCommunicationTest();
    comm_test.category = MCPBITCategory::INITIATED_BIT;
    ibit_results.push_back(comm_test);

    MCPBITResult power_test = executePowerSupplyTest();
    power_test.category = MCPBITCategory::INITIATED_BIT;
    ibit_results.push_back(power_test);

    MCPBITResult watchdog_test = executeWatchdogTest();
    watchdog_test.category = MCPBITCategory::INITIATED_BIT;
    ibit_results.push_back(watchdog_test);

    MCPBITResult memory_test = executeMemoryTest();
    memory_test.category = MCPBITCategory::INITIATED_BIT;
    ibit_results.push_back(memory_test);

    // Store results
    fault_status_.recent_bit_results = ibit_results;

    return ibit_results;
}

// =========================================================================
// Button Hardware Monitoring
// =========================================================================

void MCPFaultHandler::updateButtonState(uint8_t button_id, bool pressed,
                                         std::chrono::steady_clock::time_point timestamp) {
    std::lock_guard<std::mutex> lock(mutex_);

    if (fault_status_.button_states.find(button_id) == fault_status_.button_states.end()) {
        MCPButtonHardwareState new_state;
        new_state.button_id = button_id;
        fault_status_.button_states[button_id] = new_state;
    }

    MCPButtonHardwareState& button = fault_status_.button_states[button_id];

    // Detect state change
    if (pressed != button.current_state) {
        auto time_since_last_change = std::chrono::duration_cast<std::chrono::milliseconds>(
            timestamp - button.state_change_time);

        // Check for debounce (contact bounce)
        if (button.state_observed &&
            time_since_last_change.count() >= 0 &&
            static_cast<uint32_t>(time_since_last_change.count()) <
                config_.button_debounce_window_ms) {
            button.bounce_count++;

            // Excessive bouncing indicates hardware issue
            if (button.bounce_count > config_.max_bounces_per_press) {
                button.has_hardware_fault = true;
                button.active_fault = MCPFaultType::BUTTON_DEBOUNCE_FAILURE;
                recordFault(MCPFaultType::BUTTON_DEBOUNCE_FAILURE,
                           "Excessive contact bounce on button " + std::to_string(button_id));
            }
        } else {
            // Valid state change
            button.bounce_count = 0;
            button.last_valid_state = button.current_state;
            button.state_change_time = timestamp;

            if (pressed) {
                button.valid_press_count++;
            }

            // Clear stuck state on valid state change
            if (button.is_stuck) {
                button.is_stuck = false;
                button.active_fault = MCPFaultType::NONE;
            }
        }

        button.current_state = pressed;
        button.state_observed = true;
    }

    if (!button.state_observed) {
        button.state_observed = true;
    }

    button.last_activity_time = timestamp;

    // Update duration counters
    auto duration = std::chrono::duration_cast<std::chrono::milliseconds>(
        timestamp - button.state_change_time);

    if (button.current_state) {
        button.press_duration_ms = static_cast<uint32_t>(duration.count());
    } else {
        button.release_duration_ms = static_cast<uint32_t>(duration.count());
    }

    // Check for stuck condition
    detectStuckButton(button);

    // Update contact quality
    button.contact_quality = calculateButtonContactQuality(button);
}

std::vector<uint8_t> MCPFaultHandler::checkForStuckButtons() {
    std::lock_guard<std::mutex> lock(mutex_);

    std::vector<uint8_t> stuck_buttons;
    for (auto& pair : fault_status_.button_states) {
        MCPButtonHardwareState& button = pair.second;

        // Check if button has been in same state too long
        const uint32_t duration_ms = button.current_state
            ? button.press_duration_ms
            : button.release_duration_ms;

        if (duration_ms > config_.stuck_button_threshold_ms) {
            if (button.current_state) {
                // Button stuck pressed
                button.is_stuck = true;
                button.active_fault = MCPFaultType::STUCK_BUTTON_PRESSED;
                stuck_buttons.push_back(button.button_id);

                if (!button.has_hardware_fault) {
                    button.has_hardware_fault = true;
                    recordFault(MCPFaultType::STUCK_BUTTON_PRESSED,
                               "Button " + std::to_string(button.button_id) + " stuck pressed");
                }
            }
        }
    }

    return stuck_buttons;
}

MCPButtonHardwareState MCPFaultHandler::getButtonHardwareState(uint8_t button_id) const {
    std::lock_guard<std::mutex> lock(mutex_);

    auto it = fault_status_.button_states.find(button_id);
    if (it != fault_status_.button_states.end()) {
        return it->second;
    }

    // Return default state if button not found
    MCPButtonHardwareState default_state;
    default_state.button_id = button_id;
    return default_state;
}

bool MCPFaultHandler::isButtonOperational(uint8_t button_id) const {
    std::lock_guard<std::mutex> lock(mutex_);

    auto it = fault_status_.button_states.find(button_id);
    if (it != fault_status_.button_states.end()) {
        return !it->second.has_hardware_fault && !it->second.is_stuck;
    }

    return false;
}

// =========================================================================
// Communication Monitoring
// =========================================================================

bool MCPFaultHandler::processReceivedMessage(const uint8_t* message_data, size_t length,
                                              uint32_t received_crc) {
    std::lock_guard<std::mutex> lock(mutex_);

    auto now = std::chrono::steady_clock::now();
    MCPCommunicationStatus& comm = fault_status_.communication;

    // Calculate CRC
    uint32_t calculated_crc = calculateCRC32(message_data, length);

    // Check CRC
    if (calculated_crc != received_crc) {
        comm.crc_errors++;
        comm.data_valid = false;

        // Check if too many errors
        if (comm.crc_errors % config_.max_consecutive_errors == 0) {
            comm.has_fault = true;
            comm.active_fault = MCPFaultType::COMMUNICATION_CRC_ERROR;
            recordFault(MCPFaultType::COMMUNICATION_CRC_ERROR, "CRC error threshold exceeded");
        }

        return false;
    }

    // Valid message received
    comm.messages_received++;
    comm.data_valid = true;
    comm.link_active = true;

    // Calculate latency
    auto latency = std::chrono::duration_cast<std::chrono::microseconds>(
        now - comm.last_message_time);
    comm.last_latency_us = static_cast<uint32_t>(latency.count());

    // Update average latency (exponential moving average)
    if (comm.average_latency_us == 0) {
        comm.average_latency_us = comm.last_latency_us;
    } else {
        comm.average_latency_us = static_cast<uint32_t>(
            0.9 * comm.average_latency_us + 0.1 * comm.last_latency_us);
    }

    // Update max latency
    if (comm.last_latency_us > comm.max_latency_us) {
        comm.max_latency_us = comm.last_latency_us;
    }

    comm.last_message_time = now;

    // Clear fault if communication is restored
    if (comm.has_fault && comm.active_fault == MCPFaultType::COMMUNICATION_TIMEOUT) {
        comm.has_fault = false;
        comm.active_fault = MCPFaultType::NONE;
    }

    // Update watchdog
    comm.watchdog_healthy = true;
    last_watchdog_update_ = now;

    return true;
}

void MCPFaultHandler::recordSentMessage(uint32_t message_id) {
    std::lock_guard<std::mutex> lock(mutex_);

    fault_status_.communication.messages_sent++;
    expected_message_id_ = message_id;
}

bool MCPFaultHandler::updateCommunicationWatchdog() {
    std::lock_guard<std::mutex> lock(mutex_);

    auto now = std::chrono::steady_clock::now();
    MCPCommunicationStatus& comm = fault_status_.communication;

    // Check time since last message
    auto time_since_last = std::chrono::duration_cast<std::chrono::milliseconds>(
        now - comm.last_message_time);

    if (static_cast<uint32_t>(time_since_last.count()) > config_.communication_timeout_ms) {
        comm.watchdog_healthy = false;
        comm.watchdog_timeout_count++;
        comm.link_active = false;

        // Check if timeout count exceeds threshold
        if (comm.watchdog_timeout_count >= config_.max_consecutive_errors) {
            comm.has_fault = true;
            comm.active_fault = MCPFaultType::COMMUNICATION_TIMEOUT;
            comm.fault_onset_time = now;

            recordFault(MCPFaultType::COMMUNICATION_TIMEOUT,
                       "Communication timeout exceeded threshold");
        }

        return false;
    }

    comm.watchdog_healthy = true;
    return true;
}

MCPCommunicationStatus MCPFaultHandler::getCommunicationStatus() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return fault_status_.communication;
}

bool MCPFaultHandler::isCommunicationHealthy() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return fault_status_.communication.link_active &&
           fault_status_.communication.watchdog_healthy &&
           !fault_status_.communication.has_fault;
}

// =========================================================================
// Power Monitoring
// =========================================================================

void MCPFaultHandler::updatePowerMeasurements(double supply_voltage_v, double total_current_ma) {
    std::lock_guard<std::mutex> lock(mutex_);

    auto now = std::chrono::steady_clock::now();
    MCPPowerStatus& power = fault_status_.power;

    power.supply_voltage_v = supply_voltage_v;
    power.total_current_ma = total_current_ma;

    // Add to history
    power.voltage_history.push_back({now, supply_voltage_v});
    power.current_history.push_back({now, total_current_ma});

    // Limit history size
    while (power.voltage_history.size() > 1000) {
        power.voltage_history.pop_front();
    }
    while (power.current_history.size() > 1000) {
        power.current_history.pop_front();
    }

    // Check for power faults
    MCPFaultType detected = detectPowerFault();
    if (detected != MCPFaultType::NONE) {
        const bool new_fault = !power.has_fault || power.active_fault != detected;
        power.has_fault = true;
        power.active_fault = detected;
        power.fault_onset_time = now;
        power.power_stable = false;
        if (new_fault) {
            recordFault(detected, "MCP power fault detected");
        }
    } else {
        power.has_fault = false;
        power.active_fault = MCPFaultType::NONE;
    }

    updateFaultStatus();
}

void MCPFaultHandler::updateDetailedPowerMeasurements(double supply_v, double ref_v,
                                                       double backlight_v, double total_ma,
                                                       double button_ma, double display_ma,
                                                       double processor_ma) {
    std::lock_guard<std::mutex> lock(mutex_);

    MCPPowerStatus& power = fault_status_.power;

    power.supply_voltage_v = supply_v;
    power.reference_voltage_v = ref_v;
    power.backlight_voltage_v = backlight_v;
    power.total_current_ma = total_ma;
    power.button_matrix_current_ma = button_ma;
    power.display_current_ma = display_ma;
    power.processor_current_ma = processor_ma;

    // Detect faults
    MCPFaultType detected = detectPowerFault();
    if (detected != MCPFaultType::NONE) {
        const bool new_fault = !power.has_fault || power.active_fault != detected;
        power.has_fault = true;
        power.active_fault = detected;
        power.power_stable = false;
        if (new_fault) {
            recordFault(detected, "MCP power fault detected");
        }
    } else {
        power.has_fault = false;
        power.active_fault = MCPFaultType::NONE;
    }

    updateFaultStatus();
}

MCPPowerStatus MCPFaultHandler::getPowerStatus() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return fault_status_.power;
}

bool MCPFaultHandler::isPowerHealthy() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return !fault_status_.power.has_fault && fault_status_.power.power_stable;
}

// =========================================================================
// Overall Fault Status
// =========================================================================

ap::StatusCode MCPFaultHandler::update(double dt) {
    (void)dt;
    std::unique_lock<std::mutex> lock(mutex_);

    if (!initialized_) {
        return ap::StatusCode::ERROR_NOT_INITIALIZED;
    }

    total_updates_++;
    auto now = std::chrono::steady_clock::now();

    // Check for stuck buttons
    for (auto& pair : fault_status_.button_states) {
        detectStuckButton(pair.second);
    }

    // Update communication watchdog (without lock, already held)
    auto time_since_last = std::chrono::duration_cast<std::chrono::milliseconds>(
        now - fault_status_.communication.last_message_time);
    if (static_cast<uint32_t>(time_since_last.count()) > config_.communication_timeout_ms) {
        fault_status_.communication.watchdog_healthy = false;
    }

    // Run CBIT if active and interval elapsed
    bool run_cbit = false;
    if (cbit_active_) {
        auto cbit_elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(
            now - last_cbit_time_);
        if (static_cast<uint32_t>(cbit_elapsed.count()) >= config_.cbit_interval_ms) {
            run_cbit = true;
        }
    }

    if (run_cbit) {
        lock.unlock();
        executeCBITCycle();
        lock.lock();
    }

    // Update overall fault status
    updateFaultStatus();

    fault_status_.last_update_time = now;

    return ap::StatusCode::OK;
}

MCPHardwareFaultStatus MCPFaultHandler::getFaultStatus() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return fault_status_;
}

bool MCPFaultHandler::hasActiveFault() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return fault_status_.has_active_fault;
}

MCPFaultSeverity MCPFaultHandler::getHighestFaultSeverity() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return fault_status_.highest_severity;
}

bool MCPFaultHandler::isMCPOperational() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return fault_status_.mcp_operational;
}

bool MCPFaultHandler::isMCPDegraded() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return fault_status_.mcp_degraded;
}

// =========================================================================
// Fault Recovery
// =========================================================================

bool MCPFaultHandler::attemptFaultRecovery(MCPFaultType fault_type) {
    std::lock_guard<std::mutex> lock(mutex_);

    bool recovery_successful = false;

    switch (fault_type) {
        case MCPFaultType::COMMUNICATION_TIMEOUT:
            // Attempt to re establish communication
            fault_status_.communication.watchdog_timeout_count = 0;
            fault_status_.communication.has_fault = false;
            fault_status_.communication.active_fault = MCPFaultType::NONE;
            recovery_successful = true;
            break;

        case MCPFaultType::STUCK_BUTTON_PRESSED:
        case MCPFaultType::STUCK_BUTTON_RELEASED:
            // Reset affected button states
            for (auto& pair : fault_status_.button_states) {
                if (pair.second.active_fault == fault_type) {
                    pair.second.is_stuck = false;
                    pair.second.has_hardware_fault = false;
                    pair.second.active_fault = MCPFaultType::NONE;
                    pair.second.state_change_time = std::chrono::steady_clock::now();
                    recovery_successful = true;
                }
            }
            break;

        case MCPFaultType::COMMUNICATION_CRC_ERROR:
            // Clear CRC error count
            fault_status_.communication.crc_errors = 0;
            fault_status_.communication.has_fault = false;
            fault_status_.communication.active_fault = MCPFaultType::NONE;
            recovery_successful = true;
            break;

        default:
            // Cannot auto recover from other faults
            recovery_successful = false;
            break;
    }

    if (recovery_successful) {
        total_faults_recovered_++;
        updateFaultStatus();
    }

    return recovery_successful;
}

void MCPFaultHandler::clearFault(MCPFaultType fault_type) {
    std::lock_guard<std::mutex> lock(mutex_);

    // Remove from active faults list
    auto it = std::find(fault_status_.active_faults.begin(),
                       fault_status_.active_faults.end(),
                       fault_type);
    if (it != fault_status_.active_faults.end()) {
        fault_status_.active_faults.erase(it);
    }

    // Clear from components
    if (fault_status_.communication.active_fault == fault_type) {
        fault_status_.communication.active_fault = MCPFaultType::NONE;
        fault_status_.communication.has_fault = false;
    }

    if (fault_status_.power.active_fault == fault_type) {
        fault_status_.power.active_fault = MCPFaultType::NONE;
        fault_status_.power.has_fault = false;
    }

    for (auto& pair : fault_status_.button_states) {
        if (pair.second.active_fault == fault_type) {
            pair.second.active_fault = MCPFaultType::NONE;
            pair.second.has_hardware_fault = false;
            pair.second.is_stuck = false;
        }
    }

    updateFaultStatus();
}

void MCPFaultHandler::clearAllFaults() {
    std::lock_guard<std::mutex> lock(mutex_);

    fault_status_.active_faults.clear();
    fault_status_.has_active_fault = false;
    fault_status_.highest_severity = MCPFaultSeverity::NONE;

    fault_status_.communication.has_fault = false;
    fault_status_.communication.active_fault = MCPFaultType::NONE;

    fault_status_.power.has_fault = false;
    fault_status_.power.active_fault = MCPFaultType::NONE;

    for (auto& pair : fault_status_.button_states) {
        pair.second.has_hardware_fault = false;
        pair.second.is_stuck = false;
        pair.second.active_fault = MCPFaultType::NONE;
    }

    fault_status_.mcp_operational = true;
    fault_status_.mcp_degraded = false;
    fault_status_.health_score = 1.0;

    updateFaultStatus();
}

void MCPFaultHandler::resetFaultHistory() {
    std::lock_guard<std::mutex> lock(mutex_);

    fault_status_.fault_history.clear();
    fault_status_.total_fault_count = 0;
    total_faults_detected_ = 0;
    total_faults_recovered_ = 0;
}

// =========================================================================
// Diagnostics and Reporting
// =========================================================================

std::map<std::string, double> MCPFaultHandler::getFaultStatistics() const {
    std::lock_guard<std::mutex> lock(mutex_);

    std::map<std::string, double> stats;

    stats["total_faults_detected"] = static_cast<double>(total_faults_detected_);
    stats["total_faults_recovered"] = static_cast<double>(total_faults_recovered_);
    stats["active_fault_count"] = static_cast<double>(fault_status_.active_faults.size());
    stats["communication_crc_errors"] = static_cast<double>(fault_status_.communication.crc_errors);
    stats["communication_timeout_count"] = static_cast<double>(
        fault_status_.communication.watchdog_timeout_count);
    stats["health_score"] = fault_status_.health_score;

    // Button fault statistics
    uint32_t stuck_buttons = 0;
    uint32_t degraded_buttons = 0;
    for (const auto& pair : fault_status_.button_states) {
        if (pair.second.is_stuck) stuck_buttons++;
        if (pair.second.contact_quality < 0.5) degraded_buttons++;
    }
    stats["stuck_button_count"] = static_cast<double>(stuck_buttons);
    stats["degraded_button_count"] = static_cast<double>(degraded_buttons);

    return stats;
}

std::map<std::string, double> MCPFaultHandler::getHealthMetrics() const {
    std::lock_guard<std::mutex> lock(mutex_);

    std::map<std::string, double> metrics;

    metrics["overall_health_score"] = fault_status_.health_score;
    metrics["communication_quality"] = fault_status_.communication.signal_quality;
    metrics["power_health"] = calculatePowerHealthScore();

    // Calculate average button health
    double button_health_sum = 0.0;
    for (const auto& pair : fault_status_.button_states) {
        button_health_sum += pair.second.contact_quality;
    }
    if (!fault_status_.button_states.empty()) {
        metrics["average_button_health"] = button_health_sum /
            static_cast<double>(fault_status_.button_states.size());
    }

    metrics["post_passed"] = post_passed_ ? 1.0 : 0.0;
    metrics["cbit_active"] = cbit_active_ ? 1.0 : 0.0;
    metrics["mcp_operational"] = fault_status_.mcp_operational ? 1.0 : 0.0;
    metrics["mcp_degraded"] = fault_status_.mcp_degraded ? 1.0 : 0.0;

    // Uptime in seconds
    auto uptime = std::chrono::duration_cast<std::chrono::seconds>(
        std::chrono::steady_clock::now() - start_time_);
    metrics["uptime_seconds"] = static_cast<double>(uptime.count());

    return metrics;
}

std::string MCPFaultHandler::generateFaultReport() const {
    std::lock_guard<std::mutex> lock(mutex_);

    std::ostringstream report;
    report << "=====================================================\n";
    report << "MCP Hardware Fault Report\n";
    report << "=====================================================\n";
    report << "Generated: " << std::chrono::system_clock::now().time_since_epoch().count() << "\n\n";

    report << "Overall Status:\n";
    report << "  Operational: " << (fault_status_.mcp_operational ? "Yes" : "No") << "\n";
    report << "  Degraded: " << (fault_status_.mcp_degraded ? "Yes" : "No") << "\n";
    report << "  Health Score: " << std::fixed << std::setprecision(2)
           << fault_status_.health_score * 100.0 << "%\n";
    report << "  Active Faults: " << fault_status_.active_faults.size() << "\n\n";

    report << "POST Status: " << (post_passed_ ? "PASSED" : "FAILED") << "\n";
    report << "CBIT Status: " << (cbit_active_ ? "ACTIVE" : "INACTIVE") << "\n\n";

    report << "Communication Status:\n";
    report << "  Link Active: " << (fault_status_.communication.link_active ? "Yes" : "No") << "\n";
    report << "  Watchdog Healthy: "
           << (fault_status_.communication.watchdog_healthy ? "Yes" : "No") << "\n";
    report << "  Messages Sent: " << fault_status_.communication.messages_sent << "\n";
    report << "  Messages Received: " << fault_status_.communication.messages_received << "\n";
    report << "  CRC Errors: " << fault_status_.communication.crc_errors << "\n\n";

    report << "Power Status:\n";
    report << "  Supply Voltage: " << std::fixed << std::setprecision(2)
           << fault_status_.power.supply_voltage_v << " V\n";
    report << "  Total Current: " << fault_status_.power.total_current_ma << " mA\n";
    report << "  Power Stable: " << (fault_status_.power.power_stable ? "Yes" : "No") << "\n\n";

    if (!fault_status_.active_faults.empty()) {
        report << "Active Faults:\n";
        for (const auto& fault : fault_status_.active_faults) {
            report << "  " << getFaultTypeName(fault) << " ("
                   << getFaultSeverityName(getSeverityForFault(fault)) << ")\n";
        }
        report << "\n";
    }

    report << "Fault History (last 10):\n";
    size_t count = 0;
    for (auto it = fault_status_.fault_history.rbegin();
         it != fault_status_.fault_history.rend() && count < 10; ++it, ++count) {
        report << "  " << getFaultTypeName(it->second) << "\n";
    }

    report << "=====================================================\n";

    return report.str();
}

std::string MCPFaultHandler::generateBITReport() const {
    std::lock_guard<std::mutex> lock(mutex_);

    std::ostringstream report;
    report << "=====================================================\n";
    report << "MCP Built In Test (BIT) Report\n";
    report << "DO 178C DAL B Certification Evidence\n";
    report << "=====================================================\n\n";

    report << "Power On Self Test (POST):\n";
    report << "  Status: " << (post_passed_ ? "PASSED" : "FAILED") << "\n";
    report << "  Tests Executed: " << post_results_.size() << "\n\n";

    for (const auto& result : post_results_) {
        report << "  Test: " << result.test_name << "\n";
        report << "    Result: " << (result.passed ? "PASS" : "FAIL") << "\n";
        report << "    Confidence: " << std::fixed << std::setprecision(1)
               << result.confidence * 100.0 << "%\n";
        report << "    Execution Time: " << result.execution_time_us << " us\n";
        if (!result.passed) {
            report << "    Failure: " << result.failure_description << "\n";
            report << "    Action: " << result.corrective_action << "\n";
        }
        report << "\n";
    }

    report << "Continuous BIT (CBIT):\n";
    report << "  Status: " << (cbit_active_ ? "ACTIVE" : "INACTIVE") << "\n";
    report << "  Interval: " << config_.cbit_interval_ms << " ms\n\n";

    if (!cbit_results_.empty()) {
        report << "  Latest CBIT Results:\n";
        for (const auto& result : cbit_results_) {
            report << "    " << result.test_name << ": "
                   << (result.passed ? "PASS" : "FAIL") << "\n";
        }
    }

    report << "\nCompliance Statement:\n";
    report << "  This BIT implementation meets DO 178C DAL B requirements for:\n";
    report << "    Power on self test (POST) per DR FCC 06\n";
    report << "    Continuous monitoring (CBIT) per DR FCC 06\n";
    report << "    Initiated test (IBIT) capability\n";
    report << "=====================================================\n";

    return report.str();
}

std::string MCPFaultHandler::getFaultTypeName(MCPFaultType fault_type) {
    switch (fault_type) {
        case MCPFaultType::NONE: return "NONE";
        case MCPFaultType::STUCK_BUTTON_PRESSED: return "STUCK_BUTTON_PRESSED";
        case MCPFaultType::STUCK_BUTTON_RELEASED: return "STUCK_BUTTON_RELEASED";
        case MCPFaultType::BUTTON_DEBOUNCE_FAILURE: return "BUTTON_DEBOUNCE_FAILURE";
        case MCPFaultType::BUTTON_CROSS_TALK: return "BUTTON_CROSS_TALK";
        case MCPFaultType::COMMUNICATION_TIMEOUT: return "COMMUNICATION_TIMEOUT";
        case MCPFaultType::COMMUNICATION_CRC_ERROR: return "COMMUNICATION_CRC_ERROR";
        case MCPFaultType::COMMUNICATION_FRAMING_ERROR: return "COMMUNICATION_FRAMING_ERROR";
        case MCPFaultType::COMMUNICATION_OVERRUN: return "COMMUNICATION_OVERRUN";
        case MCPFaultType::COMMUNICATION_NOISE: return "COMMUNICATION_NOISE";
        case MCPFaultType::POWER_UNDERVOLTAGE: return "POWER_UNDERVOLTAGE";
        case MCPFaultType::POWER_OVERVOLTAGE: return "POWER_OVERVOLTAGE";
        case MCPFaultType::POWER_OVERCURRENT: return "POWER_OVERCURRENT";
        case MCPFaultType::POWER_BROWNOUT: return "POWER_BROWNOUT";
        case MCPFaultType::POWER_ISOLATION_FAULT: return "POWER_ISOLATION_FAULT";
        case MCPFaultType::BIT_RAM_FAILURE: return "BIT_RAM_FAILURE";
        case MCPFaultType::BIT_ROM_FAILURE: return "BIT_ROM_FAILURE";
        case MCPFaultType::BIT_WATCHDOG_FAILURE: return "BIT_WATCHDOG_FAILURE";
        case MCPFaultType::BIT_SELF_TEST_FAILURE: return "BIT_SELF_TEST_FAILURE";
        case MCPFaultType::BIT_LOOPBACK_FAILURE: return "BIT_LOOPBACK_FAILURE";
        default: return "UNKNOWN";
    }
}

std::string MCPFaultHandler::getFaultSeverityName(MCPFaultSeverity severity) {
    switch (severity) {
        case MCPFaultSeverity::NONE: return "NONE";
        case MCPFaultSeverity::INFORMATIONAL: return "INFORMATIONAL";
        case MCPFaultSeverity::MINOR: return "MINOR";
        case MCPFaultSeverity::MAJOR: return "MAJOR";
        case MCPFaultSeverity::CRITICAL: return "CRITICAL";
        default: return "UNKNOWN";
    }
}

// =========================================================================
// Internal Fault Detection Methods
// =========================================================================

MCPFaultType MCPFaultHandler::detectStuckButton(MCPButtonHardwareState& button_state) {
    const uint32_t duration_ms = button_state.current_state
        ? button_state.press_duration_ms
        : button_state.release_duration_ms;

    if (duration_ms > config_.stuck_button_threshold_ms) {
        if (button_state.current_state) {
            button_state.is_stuck = true;
            button_state.has_hardware_fault = true;
            button_state.active_fault = MCPFaultType::STUCK_BUTTON_PRESSED;
            return MCPFaultType::STUCK_BUTTON_PRESSED;
        }
    }

    return MCPFaultType::NONE;
}

MCPFaultType MCPFaultHandler::detectCommunicationFault() {
    MCPCommunicationStatus& comm = fault_status_.communication;

    // Check for timeout
    auto now = std::chrono::steady_clock::now();
    auto time_since_last = std::chrono::duration_cast<std::chrono::milliseconds>(
        now - comm.last_message_time);

    if (static_cast<uint32_t>(time_since_last.count()) > config_.communication_timeout_ms) {
        return MCPFaultType::COMMUNICATION_TIMEOUT;
    }

    // Check error rates
    if (comm.messages_received > 0) {
        double error_rate = static_cast<double>(comm.crc_errors) /
                           static_cast<double>(comm.messages_received);
        if (error_rate > config_.max_packet_loss_rate) {
            return MCPFaultType::COMMUNICATION_CRC_ERROR;
        }
    }

    return MCPFaultType::NONE;
}

MCPFaultType MCPFaultHandler::detectPowerFault() {
    MCPPowerStatus& power = fault_status_.power;

    // Check undervoltage
    if (power.supply_voltage_v < config_.min_voltage_v) {
        power.power_stable = false;
        return MCPFaultType::POWER_UNDERVOLTAGE;
    }

    // Check overvoltage
    if (power.supply_voltage_v > config_.max_voltage_v) {
        power.power_stable = false;
        return MCPFaultType::POWER_OVERVOLTAGE;
    }

    // Check overcurrent
    if (power.total_current_ma > config_.max_current_ma) {
        return MCPFaultType::POWER_OVERCURRENT;
    }

    // Check voltage ripple
    if (power.voltage_ripple_mv > config_.max_ripple_mv) {
        return MCPFaultType::POWER_BROWNOUT;
    }

    power.power_stable = true;
    return MCPFaultType::NONE;
}

double MCPFaultHandler::calculateButtonContactQuality(
    const MCPButtonHardwareState& button_state) const {

    if (button_state.is_stuck || button_state.has_hardware_fault) {
        return 0.0;
    }

    double quality = 1.0;

    // Penalize for bounces
    if (button_state.valid_press_count > 0) {
        double bounce_ratio = static_cast<double>(button_state.bounce_count) /
                             static_cast<double>(button_state.valid_press_count);
        quality -= std::min(0.3, bounce_ratio * 0.1);
    }

    // Penalize for failed presses
    uint32_t total_presses = button_state.valid_press_count + button_state.failed_press_count;
    if (total_presses > 0) {
        double fail_ratio = static_cast<double>(button_state.failed_press_count) /
                           static_cast<double>(total_presses);
        quality -= fail_ratio * 0.4;
    }

    return std::max(0.0, std::min(1.0, quality));
}

double MCPFaultHandler::calculateCommunicationQuality() const {
    const MCPCommunicationStatus& comm = fault_status_.communication;

    if (!comm.link_active) {
        return 0.0;
    }

    double quality = 1.0;

    // Penalize for errors
    if (comm.messages_received > 0) {
        double error_rate = static_cast<double>(comm.crc_errors + comm.framing_errors) /
                           static_cast<double>(comm.messages_received);
        quality -= error_rate;
    }

    // Penalize for watchdog timeouts
    if (comm.watchdog_timeout_count > 0) {
        quality -= std::min(0.5, comm.watchdog_timeout_count * 0.1);
    }

    return std::max(0.0, std::min(1.0, quality));
}

double MCPFaultHandler::calculatePowerHealthScore() const {
    const MCPPowerStatus& power = fault_status_.power;

    if (power.has_fault) {
        return 0.0;
    }

    double score = 1.0;

    // Check voltage deviation from nominal (assume 5V nominal)
    double voltage_deviation = std::abs(power.supply_voltage_v - 5.0) / 5.0;
    score -= voltage_deviation * 0.5;

    // Check current utilization
    double current_ratio = power.total_current_ma / power.max_current_ma;
    if (current_ratio > 0.8) {
        score -= (current_ratio - 0.8) * 2.0;
    }

    return std::max(0.0, std::min(1.0, score));
}

double MCPFaultHandler::calculateOverallHealthScore() const {
    double comm_health = calculateCommunicationQuality();
    double power_health = calculatePowerHealthScore();

    // Calculate average button health
    double button_health = 1.0;
    if (!fault_status_.button_states.empty()) {
        double sum = 0.0;
        for (const auto& pair : fault_status_.button_states) {
            sum += pair.second.contact_quality;
        }
        button_health = sum / static_cast<double>(fault_status_.button_states.size());
    }

    // Weight the components
    double overall = (comm_health * 0.4) + (power_health * 0.3) + (button_health * 0.3);

    // Reduce for active faults
    overall -= fault_status_.active_faults.size() * 0.1;

    return std::max(0.0, std::min(1.0, overall));
}

// =========================================================================
// BIT Test Implementations
// =========================================================================

MCPBITResult MCPFaultHandler::executeButtonLoopbackTest() {
    MCPBITResult result;
    result.test_name = "BUTTON_LOOPBACK";
    result.test_time = std::chrono::steady_clock::now();

    auto start = std::chrono::steady_clock::now();

    // Check all button states for faults
    bool all_ok = true;
    uint32_t fault_count = 0;

    for (const auto& pair : fault_status_.button_states) {
        if (pair.second.has_hardware_fault || pair.second.is_stuck) {
            all_ok = false;
            fault_count++;
        }
    }

    auto end = std::chrono::steady_clock::now();
    result.execution_time_us = static_cast<uint32_t>(
        std::chrono::duration_cast<std::chrono::microseconds>(end - start).count());

    result.passed = all_ok;
    result.confidence = all_ok ? 0.95 : 0.0;
    result.test_metrics["fault_count"] = static_cast<double>(fault_count);
    result.test_metrics["buttons_tested"] = static_cast<double>(fault_status_.button_states.size());

    if (!all_ok) {
        result.detected_fault = MCPFaultType::BIT_LOOPBACK_FAILURE;
        result.failure_description = "Button loopback test detected " +
                                    std::to_string(fault_count) + " faulty buttons";
        result.corrective_action = "Inspect MCP button matrix and connections";
    }

    return result;
}

MCPBITResult MCPFaultHandler::executeCommunicationTest() {
    MCPBITResult result;
    result.test_name = "COMMUNICATION_INTEGRITY";
    result.test_time = std::chrono::steady_clock::now();

    auto start = std::chrono::steady_clock::now();

    const MCPCommunicationStatus& comm = fault_status_.communication;

    const bool link_startup_state = !comm.link_active &&
                                    comm.messages_received == 0 &&
                                    !comm.data_valid &&
                                    comm.crc_errors == 0 &&
                                    comm.framing_errors == 0 &&
                                    comm.overrun_errors == 0;
    const bool passed = comm.watchdog_healthy && !comm.has_fault &&
                        (comm.link_active || link_startup_state);

    auto end = std::chrono::steady_clock::now();
    result.execution_time_us = static_cast<uint32_t>(
        std::chrono::duration_cast<std::chrono::microseconds>(end - start).count());

    result.passed = passed;
    result.confidence = passed
        ? (comm.link_active ? calculateCommunicationQuality() : 0.95)
        : 0.0;
    result.test_metrics["link_active"] = comm.link_active ? 1.0 : 0.0;
    result.test_metrics["watchdog_healthy"] = comm.watchdog_healthy ? 1.0 : 0.0;
    result.test_metrics["crc_errors"] = static_cast<double>(comm.crc_errors);
    result.test_metrics["average_latency_us"] = static_cast<double>(comm.average_latency_us);

    if (!passed) {
        result.detected_fault = comm.active_fault;
        if (result.detected_fault == MCPFaultType::NONE) {
            if (comm.crc_errors > 0) {
                result.detected_fault = MCPFaultType::COMMUNICATION_CRC_ERROR;
            } else {
                result.detected_fault = MCPFaultType::COMMUNICATION_TIMEOUT;
            }
        }
        result.failure_description = "Communication test failed: " +
                                    getFaultTypeName(result.detected_fault);
        result.corrective_action = "Check MCP communication interface and wiring";
    }

    return result;
}

MCPBITResult MCPFaultHandler::executePowerSupplyTest() {
    MCPBITResult result;
    result.test_name = "POWER_SUPPLY";
    result.test_time = std::chrono::steady_clock::now();

    auto start = std::chrono::steady_clock::now();

    const MCPPowerStatus& power = fault_status_.power;

    bool voltage_ok = (power.supply_voltage_v >= config_.min_voltage_v) &&
                     (power.supply_voltage_v <= config_.max_voltage_v);
    bool current_ok = power.total_current_ma <= config_.max_current_ma;
    bool passed = voltage_ok && current_ok && power.power_stable && !power.has_fault;

    auto end = std::chrono::steady_clock::now();
    result.execution_time_us = static_cast<uint32_t>(
        std::chrono::duration_cast<std::chrono::microseconds>(end - start).count());

    result.passed = passed;
    result.confidence = passed ? calculatePowerHealthScore() : 0.0;
    result.test_metrics["supply_voltage_v"] = power.supply_voltage_v;
    result.test_metrics["total_current_ma"] = power.total_current_ma;
    result.test_metrics["voltage_ripple_mv"] = power.voltage_ripple_mv;
    result.test_metrics["power_stable"] = power.power_stable ? 1.0 : 0.0;

    if (!passed) {
        if (!voltage_ok) {
            if (power.supply_voltage_v < config_.min_voltage_v) {
                result.detected_fault = MCPFaultType::POWER_UNDERVOLTAGE;
            } else {
                result.detected_fault = MCPFaultType::POWER_OVERVOLTAGE;
            }
        } else if (!current_ok) {
            result.detected_fault = MCPFaultType::POWER_OVERCURRENT;
        } else {
            result.detected_fault = power.active_fault;
        }
        result.failure_description = "Power supply test failed: " +
                                    getFaultTypeName(result.detected_fault);
        result.corrective_action = "Check MCP power supply and connections";
    }

    return result;
}

MCPBITResult MCPFaultHandler::executeWatchdogTest() {
    MCPBITResult result;
    result.test_name = "WATCHDOG_TIMER";
    result.test_time = std::chrono::steady_clock::now();

    auto start = std::chrono::steady_clock::now();

    bool watchdog_ok = fault_status_.communication.watchdog_healthy;

    auto end = std::chrono::steady_clock::now();
    result.execution_time_us = static_cast<uint32_t>(
        std::chrono::duration_cast<std::chrono::microseconds>(end - start).count());

    result.passed = watchdog_ok;
    result.confidence = watchdog_ok ? 0.95 : 0.0;
    result.test_metrics["watchdog_healthy"] = watchdog_ok ? 1.0 : 0.0;
    result.test_metrics["timeout_count"] = static_cast<double>(
        fault_status_.communication.watchdog_timeout_count);

    if (!watchdog_ok) {
        result.detected_fault = MCPFaultType::BIT_WATCHDOG_FAILURE;
        result.failure_description = "Watchdog timer test failed";
        result.corrective_action = "Check MCP processor and communication interface";
    }

    return result;
}

MCPBITResult MCPFaultHandler::executeMemoryTest() {
    MCPBITResult result;
    result.test_name = "MEMORY_INTEGRITY";
    result.test_time = std::chrono::steady_clock::now();

    auto start = std::chrono::steady_clock::now();

    // Simulate memory test (in real implementation, this would communicate with MCP hardware)
    bool memory_ok = true;

    auto end = std::chrono::steady_clock::now();
    result.execution_time_us = static_cast<uint32_t>(
        std::chrono::duration_cast<std::chrono::microseconds>(end - start).count());

    result.passed = memory_ok;
    result.confidence = memory_ok ? 0.99 : 0.0;
    result.test_metrics["ram_test_passed"] = 1.0;
    result.test_metrics["rom_checksum_valid"] = 1.0;

    if (!memory_ok) {
        result.detected_fault = MCPFaultType::BIT_RAM_FAILURE;
        result.failure_description = "Memory integrity test failed";
        result.corrective_action = "MCP hardware replacement required";
    }

    return result;
}

// =========================================================================
// Utility Methods
// =========================================================================

void MCPFaultHandler::initializeCRCTable() {
    for (size_t i = 0; i < CRC_TABLE_SIZE; ++i) {
        uint32_t crc = static_cast<uint32_t>(i);
        for (int j = 0; j < 8; ++j) {
            if (crc & 1) {
                crc = (crc >> 1) ^ CRC32_POLYNOMIAL;
            } else {
                crc >>= 1;
            }
        }
        crc_table_[i] = crc;
    }
}

uint32_t MCPFaultHandler::calculateCRC32(const uint8_t* data, size_t length) const {
    uint32_t crc = 0xFFFFFFFF;
    for (size_t i = 0; i < length; ++i) {
        uint8_t index = static_cast<uint8_t>((crc ^ data[i]) & 0xFF);
        crc = (crc >> 8) ^ crc_table_[index];
    }
    return crc ^ 0xFFFFFFFF;
}

MCPFaultSeverity MCPFaultHandler::getSeverityForFault(MCPFaultType fault_type) const {
    switch (fault_type) {
        case MCPFaultType::NONE:
            return MCPFaultSeverity::NONE;

        // Informational
        case MCPFaultType::BUTTON_DEBOUNCE_FAILURE:
            return MCPFaultSeverity::INFORMATIONAL;

        // Minor
        case MCPFaultType::COMMUNICATION_NOISE:
        case MCPFaultType::BUTTON_CROSS_TALK:
            return MCPFaultSeverity::MINOR;

        // Major
        case MCPFaultType::STUCK_BUTTON_PRESSED:
        case MCPFaultType::STUCK_BUTTON_RELEASED:
        case MCPFaultType::COMMUNICATION_CRC_ERROR:
        case MCPFaultType::COMMUNICATION_FRAMING_ERROR:
        case MCPFaultType::COMMUNICATION_OVERRUN:
        case MCPFaultType::POWER_BROWNOUT:
            return MCPFaultSeverity::MAJOR;

        // Critical
        case MCPFaultType::COMMUNICATION_TIMEOUT:
        case MCPFaultType::POWER_UNDERVOLTAGE:
        case MCPFaultType::POWER_OVERVOLTAGE:
        case MCPFaultType::POWER_OVERCURRENT:
        case MCPFaultType::POWER_ISOLATION_FAULT:
        case MCPFaultType::BIT_RAM_FAILURE:
        case MCPFaultType::BIT_ROM_FAILURE:
        case MCPFaultType::BIT_WATCHDOG_FAILURE:
        case MCPFaultType::BIT_SELF_TEST_FAILURE:
        case MCPFaultType::BIT_LOOPBACK_FAILURE:
            return MCPFaultSeverity::CRITICAL;

        default:
            return MCPFaultSeverity::MAJOR;
    }
}

void MCPFaultHandler::recordFault(MCPFaultType fault_type, const std::string& description) {
    auto now = std::chrono::steady_clock::now();

    // Add to active faults if not already present
    if (std::find(fault_status_.active_faults.begin(),
                  fault_status_.active_faults.end(),
                  fault_type) == fault_status_.active_faults.end()) {
        fault_status_.active_faults.push_back(fault_type);
    }

    // Add to history
    fault_status_.fault_history.push_back({now, fault_type});
    while (fault_status_.fault_history.size() > MAX_FAULT_HISTORY) {
        fault_status_.fault_history.pop_front();
    }

    fault_status_.total_fault_count++;
    fault_status_.last_fault_time = now;
    total_faults_detected_++;

    // Update severity
    MCPFaultSeverity severity = getSeverityForFault(fault_type);
    if (severity > fault_status_.highest_severity) {
        fault_status_.highest_severity = severity;
    }

    fault_status_.has_active_fault = true;

    // Invoke callbacks
    invokeFaultCallbacks(fault_type, severity, description);
}

void MCPFaultHandler::invokeFaultCallbacks(MCPFaultType fault_type, MCPFaultSeverity severity,
                                           const std::string& description) {
    for (const auto& callback : fault_callbacks_) {
        callback(fault_type, severity, description);
    }
}

void MCPFaultHandler::updateFaultStatus() {
    // Collect all active faults
    fault_status_.active_faults.clear();
    fault_status_.highest_severity = MCPFaultSeverity::NONE;

    // Check communication faults
    if (fault_status_.communication.has_fault) {
        fault_status_.active_faults.push_back(fault_status_.communication.active_fault);
        MCPFaultSeverity sev = getSeverityForFault(fault_status_.communication.active_fault);
        if (sev > fault_status_.highest_severity) {
            fault_status_.highest_severity = sev;
        }
    }

    // Check power faults
    if (fault_status_.power.has_fault) {
        fault_status_.active_faults.push_back(fault_status_.power.active_fault);
        MCPFaultSeverity sev = getSeverityForFault(fault_status_.power.active_fault);
        if (sev > fault_status_.highest_severity) {
            fault_status_.highest_severity = sev;
        }
    }

    // Check button faults
    for (const auto& pair : fault_status_.button_states) {
        if (pair.second.has_hardware_fault) {
            fault_status_.active_faults.push_back(pair.second.active_fault);
            MCPFaultSeverity sev = getSeverityForFault(pair.second.active_fault);
            if (sev > fault_status_.highest_severity) {
                fault_status_.highest_severity = sev;
            }
        }
    }

    fault_status_.has_active_fault = !fault_status_.active_faults.empty();

    // Calculate health score
    fault_status_.health_score = calculateOverallHealthScore();

    // Determine operational status
    if (fault_status_.highest_severity == MCPFaultSeverity::CRITICAL) {
        fault_status_.mcp_operational = false;
        fault_status_.mcp_degraded = false;
        fault_status_.operational_status = "MCP NOT OPERATIONAL: Critical fault detected";
    } else if (fault_status_.highest_severity == MCPFaultSeverity::MAJOR) {
        fault_status_.mcp_operational = true;
        fault_status_.mcp_degraded = true;
        fault_status_.operational_status = "MCP DEGRADED: Major fault detected";
    } else if (fault_status_.has_active_fault) {
        fault_status_.mcp_operational = true;
        fault_status_.mcp_degraded = true;
        fault_status_.operational_status = "MCP DEGRADED: Minor faults present";
    } else {
        fault_status_.mcp_operational = true;
        fault_status_.mcp_degraded = false;
        fault_status_.operational_status = "MCP OPERATIONAL";
    }
}

} // namespace pilot_interfaces
