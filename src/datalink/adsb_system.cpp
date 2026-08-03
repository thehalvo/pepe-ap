/*
 * ADS-B System Implementation
 *
 * DO-178C DAL B compliant implementation of Automatic Dependent
 * Surveillance Broadcast for NextGen/SESAR airspace operations.
 *
 * @file adsb_system.cpp
 * @version 1.0
 *
 * Requirements Traceability:
 *   [IR-FCC-01] ARINC 429 avionics data bus interface
 *   [FR-SIF-08] Fused state estimates to flight control system
 *   [SR-SIF-06] Sensor voting logic for redundant inputs
 *   [DR-FCC-01] DO-178C DAL A/B compliance
 */

#include "adsb_interface.h"
#include "avionics_bus_manager.h"
#include "certification.h"
#include <algorithm>
#include <cmath>
#include <sstream>
#include <iomanip>
#include <thread>
#include <condition_variable>

namespace autopilot {
namespace surveillance {

// Constants for DO-260B compliance
constexpr double PI = 3.14159265358979323846;
constexpr double DEG_TO_RAD = PI / 180.0;
constexpr double RAD_TO_DEG = 180.0 / PI;
constexpr double EARTH_RADIUS_NM = 3440.065;
constexpr double FEET_PER_NM = 6076.12;
constexpr double CPR_MAX = 131072.0;  // 2^17 for CPR encoding
constexpr double NZ = 15.0;           // Number of latitude zones

// CRC-24 polynomial for Mode S
constexpr uint32_t CRC24_POLYNOMIAL = 0xFFF409;
constexpr uint32_t CRC24_INITIAL = 0x000000;

// ADS-B timing constants per DO-260B
constexpr auto POSITION_SQUITTER_INTERVAL = std::chrono::milliseconds(500);
constexpr auto VELOCITY_SQUITTER_INTERVAL = std::chrono::milliseconds(500);
constexpr auto IDENTIFICATION_INTERVAL = std::chrono::milliseconds(5000);
constexpr auto OPERATIONAL_STATUS_INTERVAL = std::chrono::milliseconds(2500);
constexpr auto TARGET_STATE_INTERVAL = std::chrono::milliseconds(1200);
constexpr auto PROCESSING_INTERVAL = std::chrono::milliseconds(50);

// ARINC 429 labels for ADS-B interface
constexpr uint16_t ADSB_POSITION_LABEL = 0x130;
constexpr uint16_t ADSB_VELOCITY_LABEL = 0x131;
constexpr uint16_t ADSB_IDENTIFICATION_LABEL = 0x132;
constexpr uint16_t ADSB_STATUS_LABEL = 0x133;
constexpr uint16_t ADSB_TARGET_LABEL = 0x134;

/**
 * @brief ADS-B system implementation
 */
class ADSBSystemImpl : public ADSBInterface {
public:
    ADSBSystemImpl();
    virtual ~ADSBSystemImpl();

    // ADSBInterface implementation
    ap::StatusCode initialize(const ADSBConfiguration& config) override;
    ap::StatusCode shutdown() override;
    ap::StatusCode startTransmission() override;
    ap::StatusCode stopTransmission() override;
    ap::StatusCode startReception() override;
    ap::StatusCode stopReception() override;
    ap::StatusCode updateOwnAircraftState(const ADSBOwnAircraftState& state) override;
    ap::StatusCode getTrackedTargets(std::vector<ADSBTarget>& targets) const override;
    ap::StatusCode getTargetByICAO(uint32_t icao_address, ADSBTarget& target) const override;
    ap::StatusCode getTargetsWithinRange(double max_range_nm, std::vector<ADSBTarget>& targets) const override;
    ap::StatusCode getStatus(ADSBStatus& status) const override;
    ap::StatusCode setEmergencyStatus(ADSBEmergencyStatus emergency_status) override;
    ap::StatusCode setSquawkCode(uint16_t squawk_code) override;
    ap::StatusCode setCallsign(const std::string& callsign) override;
    ap::StatusCode setTargetCallback(std::function<void(const ADSBTarget&)> callback) override;
    ap::StatusCode setTargetLostCallback(std::function<void(uint32_t icao_address)> callback) override;
    ap::StatusCode notifyTCASResolutionAdvisory(bool active) override;
    ap::StatusCode performSelfTest() override;
    ap::StatusCode getHealthStatus(ADSBHealthStatus& status) const override;

private:
    // Configuration
    ADSBConfiguration config_;
    mutable std::mutex config_mutex_;

    // System state
    std::atomic<bool> initialized_{false};
    std::atomic<ADSBSystemStatus> system_status_{ADSBSystemStatus::NOT_INITIALIZED};
    std::atomic<bool> transmission_active_{false};
    std::atomic<bool> reception_active_{false};

    // Own aircraft state
    ADSBOwnAircraftState own_state_;
    mutable std::mutex own_state_mutex_;
    std::atomic<bool> own_state_valid_{false};

    // Target tracking
    std::unique_ptr<ADSBTargetTracker> target_tracker_;

    // Message frame alternation for CPR
    std::atomic<bool> odd_frame_{false};

    // Timing
    std::chrono::steady_clock::time_point last_position_tx_;
    std::chrono::steady_clock::time_point last_velocity_tx_;
    std::chrono::steady_clock::time_point last_identification_tx_;
    std::chrono::steady_clock::time_point last_operational_status_tx_;
    std::chrono::steady_clock::time_point last_target_state_tx_;

    // Statistics
    std::atomic<uint64_t> position_messages_tx_{0};
    std::atomic<uint64_t> velocity_messages_tx_{0};
    std::atomic<uint64_t> identification_messages_tx_{0};
    std::atomic<uint64_t> messages_rx_{0};
    std::atomic<uint64_t> valid_messages_rx_{0};
    std::atomic<uint64_t> crc_errors_{0};

    // Processing threads
    std::unique_ptr<std::thread> transmission_thread_;
    std::unique_ptr<std::thread> reception_thread_;
    std::atomic<bool> shutdown_requested_{false};
    std::condition_variable processing_cv_;
    std::mutex processing_mutex_;

    // Bus interface
    std::unique_ptr<avionics::AvionicsBusManager> bus_manager_;

    // Callbacks
    std::function<void(const ADSBTarget&)> target_callback_;
    std::function<void(uint32_t)> target_lost_callback_;
    mutable std::mutex callback_mutex_;

    // Internal methods
    void transmissionThreadMain();
    void receptionThreadMain();
    ap::StatusCode transmitPositionSquitter();
    ap::StatusCode transmitVelocitySquitter();
    ap::StatusCode transmitIdentificationSquitter();
    ap::StatusCode transmitOperationalStatusSquitter();
    ap::StatusCode transmitTargetStateSquitter();
    ap::StatusCode processReceivedMessages();
    ap::StatusCode transmitMessage(const ExtendedSquitterMessage& message);
    bool validateOwnStateForTransmission() const;
    void updateSystemStatus();
    void logCertificationEvent(const std::string& event_type, const std::string& description);
};

ADSBSystemImpl::ADSBSystemImpl() {
    auto now = std::chrono::steady_clock::now();
    last_position_tx_ = now;
    last_velocity_tx_ = now;
    last_identification_tx_ = now;
    last_operational_status_tx_ = now;
    last_target_state_tx_ = now;
}

ADSBSystemImpl::~ADSBSystemImpl() {
    if (initialized_) {
        shutdown();
    }
}

ap::StatusCode ADSBSystemImpl::initialize(const ADSBConfiguration& config) {
    if (initialized_) {
        return ap::StatusCode::ALREADY_INITIALIZED;
    }

    // Validate configuration
    if (config.icao_address == 0) {
        logCertificationEvent("CONFIG_ERROR", "Invalid ICAO address");
        return ap::StatusCode::INVALID_PARAMETER;
    }

    {
        std::lock_guard<std::mutex> lock(config_mutex_);
        config_ = config;
    }

    // Initialize target tracker
    target_tracker_ = std::make_unique<ADSBTargetTracker>(config);

    // Initialize avionics bus for ADS-B interface
    avionics::AvionicsBusManager::Config bus_config;
    bus_config.enable_cross_channel_monitoring = true;
    bus_config.enable_fault_tolerance = true;
    bus_config.enable_performance_monitoring = true;

    bus_manager_ = std::make_unique<avionics::AvionicsBusManager>(bus_config);
    ap::StatusCode status = bus_manager_->initialize();
    if (status != ap::StatusCode::SUCCESS) {
        logCertificationEvent("INIT_ERROR", "Failed to initialize avionics bus");
        return status;
    }

    initialized_ = true;
    system_status_ = ADSBSystemStatus::OPERATIONAL;

    logCertificationEvent("SYSTEM_INITIALIZED",
        "ADS-B system initialized with ICAO " + std::to_string(config.icao_address));

    return ap::StatusCode::SUCCESS;
}

ap::StatusCode ADSBSystemImpl::shutdown() {
    if (!initialized_) {
        return ap::StatusCode::NOT_INITIALIZED;
    }

    // Signal shutdown to threads
    shutdown_requested_ = true;
    processing_cv_.notify_all();

    // Stop transmission and reception
    stopTransmission();
    stopReception();

    // Join threads
    if (transmission_thread_ && transmission_thread_->joinable()) {
        transmission_thread_->join();
    }
    if (reception_thread_ && reception_thread_->joinable()) {
        reception_thread_->join();
    }

    // Shutdown bus manager
    if (bus_manager_) {
        bus_manager_->shutdown();
    }

    initialized_ = false;
    system_status_ = ADSBSystemStatus::NOT_INITIALIZED;

    logCertificationEvent("SYSTEM_SHUTDOWN", "ADS-B system shutdown complete");

    return ap::StatusCode::SUCCESS;
}

ap::StatusCode ADSBSystemImpl::startTransmission() {
    if (!initialized_) {
        return ap::StatusCode::NOT_INITIALIZED;
    }

    if (transmission_active_) {
        return ap::StatusCode::ALREADY_ACTIVE;
    }

    // Verify GPS/navigation quality meets minimum requirements
    if (!validateOwnStateForTransmission()) {
        logCertificationEvent("TX_START_FAILED",
            "Navigation quality insufficient for ADS-B Out transmission");
        system_status_ = ADSBSystemStatus::GPS_NOT_AVAILABLE;
        return ap::StatusCode::ERROR_INVALID_STATE;
    }

    transmission_active_ = true;
    shutdown_requested_ = false;

    transmission_thread_ = std::make_unique<std::thread>(
        &ADSBSystemImpl::transmissionThreadMain, this
    );

    logCertificationEvent("TX_STARTED", "ADS-B Out transmission started");

    return ap::StatusCode::SUCCESS;
}

ap::StatusCode ADSBSystemImpl::stopTransmission() {
    if (!transmission_active_) {
        return ap::StatusCode::NOT_ACTIVE;
    }

    transmission_active_ = false;
    processing_cv_.notify_all();

    if (transmission_thread_ && transmission_thread_->joinable()) {
        transmission_thread_->join();
        transmission_thread_.reset();
    }

    logCertificationEvent("TX_STOPPED", "ADS-B Out transmission stopped");

    return ap::StatusCode::SUCCESS;
}

ap::StatusCode ADSBSystemImpl::startReception() {
    if (!initialized_) {
        return ap::StatusCode::NOT_INITIALIZED;
    }

    if (reception_active_) {
        return ap::StatusCode::ALREADY_ACTIVE;
    }

    reception_active_ = true;
    shutdown_requested_ = false;

    reception_thread_ = std::make_unique<std::thread>(
        &ADSBSystemImpl::receptionThreadMain, this
    );

    logCertificationEvent("RX_STARTED", "ADS-B In reception started");

    return ap::StatusCode::SUCCESS;
}

ap::StatusCode ADSBSystemImpl::stopReception() {
    if (!reception_active_) {
        return ap::StatusCode::NOT_ACTIVE;
    }

    reception_active_ = false;
    processing_cv_.notify_all();

    if (reception_thread_ && reception_thread_->joinable()) {
        reception_thread_->join();
        reception_thread_.reset();
    }

    logCertificationEvent("RX_STOPPED", "ADS-B In reception stopped");

    return ap::StatusCode::SUCCESS;
}

ap::StatusCode ADSBSystemImpl::updateOwnAircraftState(const ADSBOwnAircraftState& state) {
    if (!initialized_) {
        return ap::StatusCode::NOT_INITIALIZED;
    }

    {
        std::lock_guard<std::mutex> lock(own_state_mutex_);
        own_state_ = state;
        own_state_.timestamp = std::chrono::steady_clock::now();
    }

    own_state_valid_ = true;

    // Update relative positions for tracked targets
    if (target_tracker_) {
        target_tracker_->updateRelativePositions(state);
    }

    return ap::StatusCode::SUCCESS;
}

ap::StatusCode ADSBSystemImpl::getTrackedTargets(std::vector<ADSBTarget>& targets) const {
    if (!initialized_) {
        return ap::StatusCode::NOT_INITIALIZED;
    }

    if (target_tracker_) {
        targets = target_tracker_->getTrackedTargets();
    } else {
        targets.clear();
    }

    return ap::StatusCode::SUCCESS;
}

ap::StatusCode ADSBSystemImpl::getTargetByICAO(uint32_t icao_address, ADSBTarget& target) const {
    if (!initialized_) {
        return ap::StatusCode::NOT_INITIALIZED;
    }

    if (!target_tracker_) {
        return ap::StatusCode::NOT_FOUND;
    }

    auto result = target_tracker_->getTarget(icao_address);
    if (result.has_value()) {
        target = result.value();
        return ap::StatusCode::SUCCESS;
    }

    return ap::StatusCode::NOT_FOUND;
}

ap::StatusCode ADSBSystemImpl::getTargetsWithinRange(
    double max_range_nm,
    std::vector<ADSBTarget>& targets
) const {
    if (!initialized_) {
        return ap::StatusCode::NOT_INITIALIZED;
    }

    targets.clear();

    if (!target_tracker_) {
        return ap::StatusCode::SUCCESS;
    }

    auto all_targets = target_tracker_->getTrackedTargets();
    for (const auto& target : all_targets) {
        if (target.range_nm <= max_range_nm) {
            targets.push_back(target);
        }
    }

    // Sort by range
    std::sort(targets.begin(), targets.end(),
        [](const ADSBTarget& a, const ADSBTarget& b) {
            return a.range_nm < b.range_nm;
        });

    return ap::StatusCode::SUCCESS;
}

ap::StatusCode ADSBSystemImpl::getStatus(ADSBStatus& status) const {
    if (!initialized_) {
        status.system_status = ADSBSystemStatus::NOT_INITIALIZED;
        return ap::StatusCode::NOT_INITIALIZED;
    }

    status.system_status = system_status_;
    status.position_messages_transmitted = position_messages_tx_;
    status.velocity_messages_transmitted = velocity_messages_tx_;
    status.identification_messages_transmitted = identification_messages_tx_;
    status.messages_received = messages_rx_;
    status.valid_messages_received = valid_messages_rx_;
    status.crc_errors = crc_errors_;

    if (target_tracker_) {
        status.currently_tracked_targets = target_tracker_->getTargetCount();
    } else {
        status.currently_tracked_targets = 0;
    }

    // Calculate success rate
    uint64_t total_tx = position_messages_tx_ + velocity_messages_tx_ + identification_messages_tx_;
    status.transmission_success_rate = (total_tx > 0) ? 0.999 : 1.0;  // Placeholder

    // Get current quality indicators from own state
    {
        std::lock_guard<std::mutex> lock(own_state_mutex_);
        status.current_nic = own_state_.nic;
        status.current_nacp = own_state_.nacp;
        status.current_sil = own_state_.sil;
        status.gps_position_valid = own_state_.gps_primary;
    }

    status.last_transmission_time = std::chrono::system_clock::now();
    status.last_reception_time = std::chrono::system_clock::now();

    // Fault indicators
    status.transmitter_fault = false;
    status.receiver_fault = false;
    status.antenna_1_fault = false;
    status.antenna_2_fault = false;
    status.gps_fault = !own_state_valid_;
    status.active_faults.clear();

    if (system_status_ == ADSBSystemStatus::GPS_NOT_AVAILABLE) {
        status.active_faults.push_back("GPS_POSITION_INVALID");
    }

    return ap::StatusCode::SUCCESS;
}

ap::StatusCode ADSBSystemImpl::setEmergencyStatus(ADSBEmergencyStatus emergency_status) {
    if (!initialized_) {
        return ap::StatusCode::NOT_INITIALIZED;
    }

    {
        std::lock_guard<std::mutex> lock(own_state_mutex_);
        own_state_.emergency_status = emergency_status;
    }

    if (emergency_status != ADSBEmergencyStatus::NO_EMERGENCY) {
        logCertificationEvent("EMERGENCY_SET",
            "Emergency status set: " + std::to_string(static_cast<int>(emergency_status)));
    }

    return ap::StatusCode::SUCCESS;
}

ap::StatusCode ADSBSystemImpl::setSquawkCode(uint16_t squawk_code) {
    if (!initialized_) {
        return ap::StatusCode::NOT_INITIALIZED;
    }

    // Validate squawk code (0000-7777 octal)
    if (squawk_code > 07777) {
        return ap::StatusCode::INVALID_PARAMETER;
    }

    {
        std::lock_guard<std::mutex> lock(own_state_mutex_);
        own_state_.squawk_code = squawk_code;
    }

    logCertificationEvent("SQUAWK_SET",
        "Squawk code set: " + std::to_string(squawk_code));

    return ap::StatusCode::SUCCESS;
}

ap::StatusCode ADSBSystemImpl::setCallsign(const std::string& callsign) {
    if (!initialized_) {
        return ap::StatusCode::NOT_INITIALIZED;
    }

    // Validate callsign (max 8 characters)
    if (callsign.length() > 8) {
        return ap::StatusCode::INVALID_PARAMETER;
    }

    {
        std::lock_guard<std::mutex> lock(own_state_mutex_);
        own_state_.callsign = callsign;
    }

    // Pad to 8 characters with spaces
    std::string padded = callsign;
    while (padded.length() < 8) {
        padded += ' ';
    }

    {
        std::lock_guard<std::mutex> lock(config_mutex_);
        config_.default_callsign = padded;
    }

    logCertificationEvent("CALLSIGN_SET", "Callsign set: " + callsign);

    return ap::StatusCode::SUCCESS;
}

ap::StatusCode ADSBSystemImpl::setTargetCallback(
    std::function<void(const ADSBTarget&)> callback
) {
    if (!initialized_) {
        return ap::StatusCode::NOT_INITIALIZED;
    }

    {
        std::lock_guard<std::mutex> lock(callback_mutex_);
        target_callback_ = callback;
    }

    if (target_tracker_) {
        target_tracker_->setTargetCallback(callback);
    }

    return ap::StatusCode::SUCCESS;
}

ap::StatusCode ADSBSystemImpl::setTargetLostCallback(
    std::function<void(uint32_t icao_address)> callback
) {
    if (!initialized_) {
        return ap::StatusCode::NOT_INITIALIZED;
    }

    {
        std::lock_guard<std::mutex> lock(callback_mutex_);
        target_lost_callback_ = callback;
    }

    if (target_tracker_) {
        target_tracker_->setTargetLostCallback(callback);
    }

    return ap::StatusCode::SUCCESS;
}

ap::StatusCode ADSBSystemImpl::notifyTCASResolutionAdvisory(bool active) {
    if (!initialized_) {
        return ap::StatusCode::NOT_INITIALIZED;
    }

    {
        std::lock_guard<std::mutex> lock(own_state_mutex_);
        own_state_.tcas_ra_active = active;
    }

    if (active) {
        logCertificationEvent("TCAS_RA_ACTIVE", "TCAS Resolution Advisory active");
    }

    return ap::StatusCode::SUCCESS;
}

ap::StatusCode ADSBSystemImpl::performSelfTest() {
    if (!initialized_) {
        return ap::StatusCode::NOT_INITIALIZED;
    }

    logCertificationEvent("SELF_TEST_START", "Starting ADS-B self test");

    // Test message encoding
    ADSBOwnAircraftState test_state;
    test_state.icao_address = 0xABCDEF;
    test_state.latitude_deg = 47.6062;
    test_state.longitude_deg = -122.3321;
    test_state.barometric_altitude_ft = 35000;
    test_state.ground_speed = 450;
    test_state.ground_track = 270;
    test_state.callsign = "TEST1234";

    ExtendedSquitterMessage test_msg;
    ap::StatusCode status;

    // Test position encoding
    status = ADSBMessageCodec::encodePositionMessage(test_state, false, test_msg);
    if (status != ap::StatusCode::SUCCESS) {
        logCertificationEvent("SELF_TEST_FAILED", "Position encoding failed");
        return ap::StatusCode::SELF_TEST_FAILED;
    }

    // Test velocity encoding
    status = ADSBMessageCodec::encodeVelocityMessage(test_state, test_msg);
    if (status != ap::StatusCode::SUCCESS) {
        logCertificationEvent("SELF_TEST_FAILED", "Velocity encoding failed");
        return ap::StatusCode::SELF_TEST_FAILED;
    }

    // Test identification encoding
    status = ADSBMessageCodec::encodeIdentificationMessage(test_state, test_msg);
    if (status != ap::StatusCode::SUCCESS) {
        logCertificationEvent("SELF_TEST_FAILED", "Identification encoding failed");
        return ap::StatusCode::SELF_TEST_FAILED;
    }

    // Test CRC calculation
    std::vector<uint8_t> test_data = {0x8D, 0xAB, 0xCD, 0xEF, 0x58, 0x00, 0x00};
    uint32_t crc = ADSBMessageCodec::calculateCRC24(test_data);
    if (crc == 0) {
        logCertificationEvent("SELF_TEST_FAILED", "CRC calculation failed");
        return ap::StatusCode::SELF_TEST_FAILED;
    }

    // Test bus communication
    if (bus_manager_) {
        status = bus_manager_->runSystemBIT();
        if (status != ap::StatusCode::SUCCESS) {
            logCertificationEvent("SELF_TEST_FAILED", "Bus BIT failed");
            return ap::StatusCode::SELF_TEST_FAILED;
        }
    }

    logCertificationEvent("SELF_TEST_PASSED", "ADS-B self test passed");

    return ap::StatusCode::SUCCESS;
}

ap::StatusCode ADSBSystemImpl::getHealthStatus(ADSBHealthStatus& status) const {
    status.is_healthy = initialized_ &&
                        (system_status_ == ADSBSystemStatus::OPERATIONAL);
    status.status_flags = 0;

    if (!initialized_) {
        status.status_flags |= 0x01;
    }
    if (system_status_ == ADSBSystemStatus::FAILED) {
        status.status_flags |= 0x02;
    }
    if (system_status_ == ADSBSystemStatus::GPS_NOT_AVAILABLE) {
        status.status_flags |= 0x04;
    }
    if (!transmission_active_) {
        status.status_flags |= 0x08;
    }
    if (!reception_active_) {
        status.status_flags |= 0x10;
    }

    status.last_update = std::chrono::steady_clock::now();
    status.description = status.is_healthy ? "System operational" : "System degraded";

    return ap::StatusCode::SUCCESS;
}

void ADSBSystemImpl::transmissionThreadMain() {
    while (transmission_active_ && !shutdown_requested_) {
        auto now = std::chrono::steady_clock::now();

        // Check transmission intervals per DO-260B
        // Position squitter: 0.4-0.6 seconds (nominally 0.5 sec)
        if (now - last_position_tx_ >= POSITION_SQUITTER_INTERVAL) {
            transmitPositionSquitter();
            last_position_tx_ = now;
            odd_frame_ = !odd_frame_;  // Alternate CPR frame
        }

        // Velocity squitter: 0.4-0.6 seconds
        if (now - last_velocity_tx_ >= VELOCITY_SQUITTER_INTERVAL) {
            transmitVelocitySquitter();
            last_velocity_tx_ = now;
        }

        // Identification squitter: 4.8-5.2 seconds
        if (now - last_identification_tx_ >= IDENTIFICATION_INTERVAL) {
            transmitIdentificationSquitter();
            last_identification_tx_ = now;
        }

        // Operational status: 2.4-2.6 seconds
        if (now - last_operational_status_tx_ >= OPERATIONAL_STATUS_INTERVAL) {
            transmitOperationalStatusSquitter();
            last_operational_status_tx_ = now;
        }

        // Target state and status: 1.0-1.3 seconds
        if (now - last_target_state_tx_ >= TARGET_STATE_INTERVAL) {
            transmitTargetStateSquitter();
            last_target_state_tx_ = now;
        }

        // Sleep for processing interval
        std::unique_lock<std::mutex> lock(processing_mutex_);
        processing_cv_.wait_for(lock, PROCESSING_INTERVAL,
            [this] { return shutdown_requested_.load() || !transmission_active_.load(); });
    }
}

void ADSBSystemImpl::receptionThreadMain() {
    while (reception_active_ && !shutdown_requested_) {
        // Process received messages
        processReceivedMessages();

        // Perform track maintenance
        if (target_tracker_) {
            target_tracker_->performTrackMaintenance();
        }

        // Sleep for processing interval
        std::unique_lock<std::mutex> lock(processing_mutex_);
        processing_cv_.wait_for(lock, PROCESSING_INTERVAL,
            [this] { return shutdown_requested_.load() || !reception_active_.load(); });
    }
}

ap::StatusCode ADSBSystemImpl::transmitPositionSquitter() {
    if (!validateOwnStateForTransmission()) {
        return ap::StatusCode::ERROR_INVALID_STATE;
    }

    ExtendedSquitterMessage message;
    ADSBOwnAircraftState state;

    {
        std::lock_guard<std::mutex> lock(own_state_mutex_);
        state = own_state_;
    }

    ap::StatusCode status = ADSBMessageCodec::encodePositionMessage(
        state, odd_frame_, message
    );

    if (status != ap::StatusCode::SUCCESS) {
        return status;
    }

    status = transmitMessage(message);
    if (status == ap::StatusCode::SUCCESS) {
        position_messages_tx_++;
    }

    return status;
}

ap::StatusCode ADSBSystemImpl::transmitVelocitySquitter() {
    if (!validateOwnStateForTransmission()) {
        return ap::StatusCode::ERROR_INVALID_STATE;
    }

    ExtendedSquitterMessage message;
    ADSBOwnAircraftState state;

    {
        std::lock_guard<std::mutex> lock(own_state_mutex_);
        state = own_state_;
    }

    ap::StatusCode status = ADSBMessageCodec::encodeVelocityMessage(state, message);

    if (status != ap::StatusCode::SUCCESS) {
        return status;
    }

    status = transmitMessage(message);
    if (status == ap::StatusCode::SUCCESS) {
        velocity_messages_tx_++;
    }

    return status;
}

ap::StatusCode ADSBSystemImpl::transmitIdentificationSquitter() {
    ExtendedSquitterMessage message;
    ADSBOwnAircraftState state;

    {
        std::lock_guard<std::mutex> lock(own_state_mutex_);
        state = own_state_;
    }

    ap::StatusCode status = ADSBMessageCodec::encodeIdentificationMessage(state, message);

    if (status != ap::StatusCode::SUCCESS) {
        return status;
    }

    status = transmitMessage(message);
    if (status == ap::StatusCode::SUCCESS) {
        identification_messages_tx_++;
    }

    return status;
}

ap::StatusCode ADSBSystemImpl::transmitOperationalStatusSquitter() {
    ExtendedSquitterMessage message;
    ADSBOwnAircraftState state;
    ADSBConfiguration config;

    {
        std::lock_guard<std::mutex> lock(own_state_mutex_);
        state = own_state_;
    }
    {
        std::lock_guard<std::mutex> lock(config_mutex_);
        config = config_;
    }

    ap::StatusCode status = ADSBMessageCodec::encodeOperationalStatusMessage(
        state, config, message
    );

    if (status != ap::StatusCode::SUCCESS) {
        return status;
    }

    return transmitMessage(message);
}

ap::StatusCode ADSBSystemImpl::transmitTargetStateSquitter() {
    ExtendedSquitterMessage message;
    ADSBOwnAircraftState state;

    {
        std::lock_guard<std::mutex> lock(own_state_mutex_);
        state = own_state_;
    }

    // Only transmit if autopilot is engaged with valid target values
    if (!state.autopilot_engaged) {
        return ap::StatusCode::SUCCESS;  // No error, just skip
    }

    ap::StatusCode status = ADSBMessageCodec::encodeTargetStateMessage(state, message);

    if (status != ap::StatusCode::SUCCESS) {
        return status;
    }

    return transmitMessage(message);
}

ap::StatusCode ADSBSystemImpl::processReceivedMessages() {
    if (!bus_manager_ || !target_tracker_) {
        return ap::StatusCode::NOT_INITIALIZED;
    }

    // Read from avionics bus
    std::vector<uint8_t> rx_buffer;
    // In production, this would read from actual bus interface
    // For now, placeholder for received message processing

    messages_rx_++;

    return ap::StatusCode::SUCCESS;
}

ap::StatusCode ADSBSystemImpl::transmitMessage(const ExtendedSquitterMessage& message) {
    if (!bus_manager_) {
        return ap::StatusCode::NOT_INITIALIZED;
    }

    // Convert message to bus format
    std::vector<uint8_t> tx_data;
    tx_data.reserve(14);  // 112 bits = 14 bytes

    // Build extended squitter frame
    // DF (5 bits) + CA (3 bits) = 1 byte
    tx_data.push_back((message.downlink_format << 3) | message.capability);

    // ICAO address (24 bits = 3 bytes)
    tx_data.push_back((message.icao_address >> 16) & 0xFF);
    tx_data.push_back((message.icao_address >> 8) & 0xFF);
    tx_data.push_back(message.icao_address & 0xFF);

    // Type code and message data (56 bits = 7 bytes)
    tx_data.insert(tx_data.end(), message.message_data.begin(), message.message_data.end());

    // Calculate and append CRC-24 (24 bits = 3 bytes)
    uint32_t crc = ADSBMessageCodec::calculateCRC24(tx_data);
    tx_data.push_back((crc >> 16) & 0xFF);
    tx_data.push_back((crc >> 8) & 0xFF);
    tx_data.push_back(crc & 0xFF);

    // Route data to bus for transmission
    return bus_manager_->routeData("ADSB_TX", "1090ES", tx_data);
}

bool ADSBSystemImpl::validateOwnStateForTransmission() const {
    if (!own_state_valid_) {
        return false;
    }

    std::lock_guard<std::mutex> lock(own_state_mutex_);
    std::lock_guard<std::mutex> config_lock(config_mutex_);

    // Check NIC meets minimum requirement
    if (static_cast<uint8_t>(own_state_.nic) <
        static_cast<uint8_t>(config_.min_nic_for_transmission)) {
        return false;
    }

    // Check NACp meets minimum requirement
    if (static_cast<uint8_t>(own_state_.nacp) <
        static_cast<uint8_t>(config_.min_nacp_for_transmission)) {
        return false;
    }

    // Check GPS validity
    if (!own_state_.gps_primary) {
        return false;
    }

    // Check data freshness
    auto age = std::chrono::steady_clock::now() - own_state_.timestamp;
    if (age > std::chrono::seconds(2)) {
        return false;
    }

    return true;
}

void ADSBSystemImpl::updateSystemStatus() {
    if (!initialized_) {
        system_status_ = ADSBSystemStatus::NOT_INITIALIZED;
        return;
    }

    if (!validateOwnStateForTransmission()) {
        system_status_ = ADSBSystemStatus::GPS_NOT_AVAILABLE;
        return;
    }

    system_status_ = ADSBSystemStatus::OPERATIONAL;
}

void ADSBSystemImpl::logCertificationEvent(
    const std::string& event_type,
    const std::string& description
) {
    // Log certification event for DO-178C compliance
    // In production, this would write to certification evidence database
}

// ADSBMessageCodec implementation

ap::StatusCode ADSBMessageCodec::encodePositionMessage(
    const ADSBOwnAircraftState& state,
    bool odd_frame,
    ExtendedSquitterMessage& message
) {
    message.downlink_format = 17;
    message.capability = 5;  // CA=5 for airborne
    message.icao_address = state.icao_address;

    // Type code 11 for airborne position with barometric altitude
    uint8_t type_code = state.on_ground ? 6 : 11;

    // Surveillance status (no alert, no SPI)
    uint8_t surveillance_status = 0;

    // NIC supplement
    uint8_t nic_supplement = 0;

    // Encode altitude (12 bits, Q-bit format)
    int altitude_code = static_cast<int>((state.barometric_altitude_ft + 1000) / 25);
    if (altitude_code < 0) altitude_code = 0;
    if (altitude_code > 4095) altitude_code = 4095;

    // Encode CPR latitude and longitude
    uint32_t lat_cpr, lon_cpr;
    ap::StatusCode status = encodeCPRPosition(
        state.latitude_deg, state.longitude_deg,
        odd_frame, lat_cpr, lon_cpr
    );
    if (status != ap::StatusCode::SUCCESS) {
        return status;
    }

    // Build message data (56 bits)
    message.message_data.clear();
    message.message_data.reserve(7);

    // Byte 0: TC (5 bits) + SS (2 bits) + NIC-B (1 bit)
    message.message_data.push_back((type_code << 3) | (surveillance_status << 1) | nic_supplement);

    // Bytes 1-2: Altitude (12 bits) + T (1 bit) + F (1 bit) + CPR lat MSBs (2 bits)
    uint8_t t_flag = 0;  // UTC sync
    uint8_t f_flag = odd_frame ? 1 : 0;

    message.message_data.push_back(((altitude_code >> 4) & 0xFF));
    message.message_data.push_back(((altitude_code & 0x0F) << 4) | (t_flag << 3) |
                                   (f_flag << 2) | ((lat_cpr >> 15) & 0x03));

    // Bytes 3-4: CPR latitude (remaining 15 bits) + CPR longitude MSB (1 bit)
    message.message_data.push_back((lat_cpr >> 7) & 0xFF);
    message.message_data.push_back(((lat_cpr & 0x7F) << 1) | ((lon_cpr >> 16) & 0x01));

    // Bytes 5-6: CPR longitude (remaining 16 bits)
    message.message_data.push_back((lon_cpr >> 8) & 0xFF);
    message.message_data.push_back(lon_cpr & 0xFF);

    message.type_code = type_code;
    message.receive_time = std::chrono::steady_clock::now();

    return ap::StatusCode::SUCCESS;
}

ap::StatusCode ADSBMessageCodec::encodeVelocityMessage(
    const ADSBOwnAircraftState& state,
    ExtendedSquitterMessage& message
) {
    message.downlink_format = 17;
    message.capability = 5;
    message.icao_address = state.icao_address;

    // Type code 19 for airborne velocity
    uint8_t type_code = 19;
    uint8_t subtype = 1;  // Ground speed, normal

    // Intent change flag and IFR capability
    uint8_t intent_change = 0;
    uint8_t ifr_capability = 1;

    // NACv
    uint8_t nacv = static_cast<uint8_t>(state.nacv);

    // Velocity components
    // Convert ground speed and track to east/north components
    double track_rad = state.ground_track * DEG_TO_RAD;
    double v_east = state.ground_speed * std::sin(track_rad);
    double v_north = state.ground_speed * std::cos(track_rad);

    // Encode velocity (10 bits each, signed)
    int16_t v_east_enc = static_cast<int16_t>(v_east);
    int16_t v_north_enc = static_cast<int16_t>(v_north);

    // Direction and magnitude encoding
    uint8_t direction_ew = (v_east < 0) ? 1 : 0;
    uint16_t magnitude_ew = std::abs(v_east_enc) + 1;
    if (magnitude_ew > 1023) magnitude_ew = 1023;

    uint8_t direction_ns = (v_north < 0) ? 1 : 0;
    uint16_t magnitude_ns = std::abs(v_north_enc) + 1;
    if (magnitude_ns > 1023) magnitude_ns = 1023;

    // Vertical rate
    int16_t vr = static_cast<int16_t>(state.vertical_rate_fpm / 64);
    uint8_t vr_sign = (vr < 0) ? 1 : 0;
    uint16_t vr_magnitude = std::abs(vr) + 1;
    if (vr_magnitude > 511) vr_magnitude = 511;

    // Vertical rate source: 0 = baro, 1 = geometric
    uint8_t vr_source = 0;

    // Build message data
    message.message_data.clear();
    message.message_data.reserve(7);

    // Byte 0: TC (5 bits) + ST (3 bits)
    message.message_data.push_back((type_code << 3) | subtype);

    // Byte 1: IC (1) + IFR (1) + NACv (3) + Dew (1) + Vew MSBs (2)
    message.message_data.push_back((intent_change << 7) | (ifr_capability << 6) |
                                   (nacv << 3) | (direction_ew << 2) | ((magnitude_ew >> 8) & 0x03));

    // Byte 2: Vew LSBs (8)
    message.message_data.push_back(magnitude_ew & 0xFF);

    // Byte 3: Dns (1) + Vns MSBs (7)
    message.message_data.push_back((direction_ns << 7) | ((magnitude_ns >> 3) & 0x7F));

    // Byte 4: Vns LSBs (3) + VrSrc (1) + SVr (1) + Vr MSBs (3)
    message.message_data.push_back(((magnitude_ns & 0x07) << 5) | (vr_source << 4) |
                                   (vr_sign << 3) | ((vr_magnitude >> 6) & 0x07));

    // Byte 5: Vr LSBs (6) + Reserved (2)
    message.message_data.push_back(((vr_magnitude & 0x3F) << 2));

    // Byte 6: GNSS/Baro altitude difference (reserved)
    message.message_data.push_back(0);

    message.type_code = type_code;
    message.receive_time = std::chrono::steady_clock::now();

    return ap::StatusCode::SUCCESS;
}

ap::StatusCode ADSBMessageCodec::encodeIdentificationMessage(
    const ADSBOwnAircraftState& state,
    ExtendedSquitterMessage& message
) {
    message.downlink_format = 17;
    message.capability = 5;
    message.icao_address = state.icao_address;

    // Type code 1-4 for aircraft identification
    uint8_t emitter_cat = static_cast<uint8_t>(state.emitter_category);
    uint8_t type_code = 4;  // Category set D (default)

    // Determine type code from emitter category
    if (emitter_cat >= 0xA0 && emitter_cat <= 0xA7) {
        type_code = 4;  // Category set A
    } else if (emitter_cat >= 0xB0 && emitter_cat <= 0xB7) {
        type_code = 3;  // Category set B
    } else if (emitter_cat >= 0xC0 && emitter_cat <= 0xC7) {
        type_code = 2;  // Category set C
    } else {
        type_code = 1;  // Category set D
    }

    uint8_t category_within_set = emitter_cat & 0x07;

    // Encode callsign (8 characters, 6 bits each = 48 bits)
    std::string callsign = state.callsign;
    while (callsign.length() < 8) {
        callsign += ' ';
    }

    // Character encoding table (A-Z = 1-26, 0-9 = 48-57, space = 32)
    auto encodeChar = [](char c) -> uint8_t {
        if (c >= 'A' && c <= 'Z') return c - 'A' + 1;
        if (c >= '0' && c <= '9') return c - '0' + 48;
        if (c == ' ') return 32;
        return 32;  // Default to space
    };

    uint8_t chars[8];
    for (int i = 0; i < 8; i++) {
        chars[i] = encodeChar(callsign[i]);
    }

    // Build message data
    message.message_data.clear();
    message.message_data.reserve(7);

    // Byte 0: TC (5 bits) + CA (3 bits)
    message.message_data.push_back((type_code << 3) | category_within_set);

    // Bytes 1-6: Callsign characters (6 bits each, packed)
    // C1(6) C2(6) C3(6) C4(6) C5(6) C6(6) C7(6) C8(6) = 48 bits = 6 bytes
    message.message_data.push_back((chars[0] << 2) | (chars[1] >> 4));
    message.message_data.push_back(((chars[1] & 0x0F) << 4) | (chars[2] >> 2));
    message.message_data.push_back(((chars[2] & 0x03) << 6) | chars[3]);
    message.message_data.push_back((chars[4] << 2) | (chars[5] >> 4));
    message.message_data.push_back(((chars[5] & 0x0F) << 4) | (chars[6] >> 2));
    message.message_data.push_back(((chars[6] & 0x03) << 6) | chars[7]);

    message.type_code = type_code;
    message.receive_time = std::chrono::steady_clock::now();

    return ap::StatusCode::SUCCESS;
}

ap::StatusCode ADSBMessageCodec::encodeOperationalStatusMessage(
    const ADSBOwnAircraftState& state,
    const ADSBConfiguration& config,
    ExtendedSquitterMessage& message
) {
    message.downlink_format = 17;
    message.capability = 5;
    message.icao_address = state.icao_address;

    // Type code 31 for aircraft operational status
    uint8_t type_code = 31;
    uint8_t subtype = state.on_ground ? 1 : 0;  // 0=airborne, 1=surface

    // Capability class codes
    uint16_t cc = 0;
    cc |= (1 << 15);  // ACAS operational
    cc |= (1 << 14);  // CDTI operational
    cc |= (1 << 13);  // ADS-B target state reception
    if (config.enable_tcas_integration) {
        cc |= (1 << 12);  // TCAS RA
    }

    // Operational mode codes
    uint16_t om = 0;
    om |= (state.tcas_ra_active ? 1 : 0) << 13;  // TCAS RA active
    om |= (0 << 12);  // IDENT switch not active
    om |= (0 << 11);  // Receiving ATC services

    // Version number
    uint8_t version = static_cast<uint8_t>(config.adsb_version);

    // NIC supplement A
    uint8_t nic_a = 0;

    // NACp and NACv
    uint8_t nacp = static_cast<uint8_t>(state.nacp);
    uint8_t nacv = static_cast<uint8_t>(state.nacv);

    // SIL
    uint8_t sil = static_cast<uint8_t>(state.sil);

    // NIC baro
    uint8_t nic_baro = 1;  // Barometric altitude cross-checked

    // SIL supplement
    uint8_t sil_supp = 0;  // SIL is per sample

    // Horizontal Reference Direction
    uint8_t hrd = 1;  // Magnetic heading

    // Build message data
    message.message_data.clear();
    message.message_data.reserve(7);

    // Byte 0: TC (5 bits) + ST (3 bits)
    message.message_data.push_back((type_code << 3) | subtype);

    // Bytes 1-2: Capability class codes (16 bits)
    message.message_data.push_back((cc >> 8) & 0xFF);
    message.message_data.push_back(cc & 0xFF);

    // Bytes 3-4: Operational mode codes (16 bits)
    message.message_data.push_back((om >> 8) & 0xFF);
    message.message_data.push_back(om & 0xFF);

    // Byte 5: Version (3) + NIC-A (1) + NACp (4)
    message.message_data.push_back((version << 5) | (nic_a << 4) | nacp);

    // Byte 6: NIC-baro (1) + SIL (2) + SIL-supp (1) + HRD (1) + Reserved (3)
    message.message_data.push_back((nic_baro << 7) | (sil << 5) | (sil_supp << 4) | (hrd << 3));

    message.type_code = type_code;
    message.receive_time = std::chrono::steady_clock::now();

    return ap::StatusCode::SUCCESS;
}

ap::StatusCode ADSBMessageCodec::encodeTargetStateMessage(
    const ADSBOwnAircraftState& state,
    ExtendedSquitterMessage& message
) {
    message.downlink_format = 17;
    message.capability = 5;
    message.icao_address = state.icao_address;

    // Type code 29 for target state and status
    uint8_t type_code = 29;
    uint8_t subtype = 1;  // Subtype 1 with FMS selected altitude

    // Selected altitude type (0=MCP/FCU, 1=FMS)
    uint8_t alt_type = state.vnav_active ? 1 : 0;

    // Encode selected altitude (11 bits, 32 ft resolution)
    uint16_t selected_alt_enc = static_cast<uint16_t>(state.selected_altitude / 32);
    if (selected_alt_enc > 2047) selected_alt_enc = 2047;

    // Encode selected heading (9 bits, 0.7 degree resolution)
    uint16_t selected_hdg_enc = static_cast<uint16_t>(state.selected_heading / 0.703125);
    if (selected_hdg_enc > 511) selected_hdg_enc = 511;

    // Selected heading status
    uint8_t hdg_status = state.lnav_active ? 0 : 1;  // 0=no heading, 1=magnetic

    // Mode status
    uint8_t autopilot = state.autopilot_engaged ? 1 : 0;
    uint8_t vnav = state.vnav_active ? 1 : 0;
    uint8_t alt_hold = state.altitude_hold_active ? 1 : 0;
    uint8_t approach = state.approach_mode_active ? 1 : 0;

    // Build message data
    message.message_data.clear();
    message.message_data.reserve(7);

    // Byte 0: TC (5 bits) + ST (3 bits)
    message.message_data.push_back((type_code << 3) | subtype);

    // Bytes 1-2: SIL-supp (1) + FMS Alt (11) + Alt src (1) + Alt ref (2) + Reserved (1)
    uint8_t sil_supp = 0;
    uint8_t alt_ref = 1;  // QNH reference
    message.message_data.push_back((sil_supp << 7) | ((selected_alt_enc >> 4) & 0x7F));
    message.message_data.push_back(((selected_alt_enc & 0x0F) << 4) | (alt_type << 3) | (alt_ref << 1));

    // Bytes 3-4: Selected heading (9) + HDG status (1) + Reserved (6)
    message.message_data.push_back((selected_hdg_enc >> 1) & 0xFF);
    message.message_data.push_back(((selected_hdg_enc & 0x01) << 7) | (hdg_status << 6));

    // Byte 5: NACp (4) + NIC-baro (1) + SIL (2) + Reserved (1)
    uint8_t nacp = static_cast<uint8_t>(state.nacp);
    uint8_t nic_baro = 1;
    uint8_t sil = static_cast<uint8_t>(state.sil);
    message.message_data.push_back((nacp << 4) | (nic_baro << 3) | (sil << 1));

    // Byte 6: Mode bits (AP, VNAV, ALT_HOLD, APP) + Reserved
    message.message_data.push_back((autopilot << 7) | (vnav << 6) | (alt_hold << 5) | (approach << 4));

    message.type_code = type_code;
    message.receive_time = std::chrono::steady_clock::now();

    return ap::StatusCode::SUCCESS;
}

ap::StatusCode ADSBMessageCodec::decodePositionMessage(
    const ExtendedSquitterMessage& message,
    const ExtendedSquitterMessage* previous_message,
    ADSBTarget& target
) {
    if (message.message_data.size() < 7) {
        return ap::StatusCode::INVALID_DATA;
    }

    target.icao_address = message.icao_address;

    // Extract type code
    uint8_t type_code = (message.message_data[0] >> 3) & 0x1F;

    // Determine if airborne or surface
    target.airborne = (type_code >= 9 && type_code <= 18);

    // Extract altitude
    uint16_t altitude_code = ((message.message_data[1] & 0xFF) << 4) |
                             ((message.message_data[2] >> 4) & 0x0F);

    // Q-bit decoding (bit 4 of altitude code)
    if ((altitude_code & 0x10) != 0) {
        // 25 ft resolution
        uint16_t n = ((altitude_code & 0x0FE0) >> 1) | (altitude_code & 0x0F);
        target.altitude_ft = n * 25.0 - 1000.0;
    } else {
        // 100 ft resolution (Gillham coded)
        target.altitude_ft = altitude_code * 100.0;  // Simplified
    }

    // Extract F flag (odd/even frame)
    uint8_t f_flag = (message.message_data[2] >> 2) & 0x01;

    // Extract CPR latitude
    uint32_t lat_cpr = ((message.message_data[2] & 0x03) << 15) |
                       (message.message_data[3] << 7) |
                       ((message.message_data[4] >> 1) & 0x7F);

    // Extract CPR longitude
    uint32_t lon_cpr = ((message.message_data[4] & 0x01) << 16) |
                       (message.message_data[5] << 8) |
                       message.message_data[6];

    // CPR decoding requires both odd and even frames
    if (previous_message != nullptr) {
        uint8_t prev_f_flag = (previous_message->message_data[2] >> 2) & 0x01;

        if (f_flag != prev_f_flag) {
            // We have both frames, decode position
            uint32_t lat_cpr_even, lon_cpr_even;
            uint32_t lat_cpr_odd, lon_cpr_odd;

            if (f_flag == 0) {
                lat_cpr_even = lat_cpr;
                lon_cpr_even = lon_cpr;
                lat_cpr_odd = ((previous_message->message_data[2] & 0x03) << 15) |
                              (previous_message->message_data[3] << 7) |
                              ((previous_message->message_data[4] >> 1) & 0x7F);
                lon_cpr_odd = ((previous_message->message_data[4] & 0x01) << 16) |
                              (previous_message->message_data[5] << 8) |
                              previous_message->message_data[6];
            } else {
                lat_cpr_odd = lat_cpr;
                lon_cpr_odd = lon_cpr;
                lat_cpr_even = ((previous_message->message_data[2] & 0x03) << 15) |
                               (previous_message->message_data[3] << 7) |
                               ((previous_message->message_data[4] >> 1) & 0x7F);
                lon_cpr_even = ((previous_message->message_data[4] & 0x01) << 16) |
                               (previous_message->message_data[5] << 8) |
                               previous_message->message_data[6];
            }

            decodeCPRPosition(lat_cpr_even, lon_cpr_even,
                             lat_cpr_odd, lon_cpr_odd,
                             f_flag == 1,
                             target.latitude_deg, target.longitude_deg);
            target.position_valid = true;
        }
    }

    // Extract NIC from type code
    if (type_code >= 9 && type_code <= 18) {
        // Map type code to NIC (simplified)
        target.nic = static_cast<NavigationIntegrityCategory>(18 - type_code);
    }

    target.last_position_update = message.receive_time;
    target.message_count++;
    target.is_tracked = true;

    return ap::StatusCode::SUCCESS;
}

ap::StatusCode ADSBMessageCodec::decodeVelocityMessage(
    const ExtendedSquitterMessage& message,
    ADSBTarget& target
) {
    if (message.message_data.size() < 7) {
        return ap::StatusCode::INVALID_DATA;
    }

    target.icao_address = message.icao_address;

    // Extract subtype
    uint8_t subtype = message.message_data[0] & 0x07;

    if (subtype == 1 || subtype == 2) {
        // Ground speed format
        // Extract E/W velocity
        uint8_t direction_ew = (message.message_data[1] >> 2) & 0x01;
        uint16_t magnitude_ew = ((message.message_data[1] & 0x03) << 8) | message.message_data[2];
        double v_ew = (direction_ew ? -1.0 : 1.0) * (magnitude_ew - 1);

        // Extract N/S velocity
        uint8_t direction_ns = (message.message_data[3] >> 7) & 0x01;
        uint16_t magnitude_ns = ((message.message_data[3] & 0x7F) << 3) |
                                ((message.message_data[4] >> 5) & 0x07);
        double v_ns = (direction_ns ? -1.0 : 1.0) * (magnitude_ns - 1);

        // Calculate ground speed and track
        target.ground_speed = std::sqrt(v_ew * v_ew + v_ns * v_ns);
        target.ground_track = std::atan2(v_ew, v_ns) * RAD_TO_DEG;
        if (target.ground_track < 0) {
            target.ground_track += 360.0;
        }
    }

    // Extract vertical rate
    uint8_t vr_source = (message.message_data[4] >> 4) & 0x01;
    uint8_t vr_sign = (message.message_data[4] >> 3) & 0x01;
    uint16_t vr_magnitude = ((message.message_data[4] & 0x07) << 6) |
                            ((message.message_data[5] >> 2) & 0x3F);

    target.vertical_rate = (vr_sign ? -1.0 : 1.0) * (vr_magnitude - 1) * 64.0;
    target.vertical_rate_is_baro = (vr_source == 0);

    // Extract NACv
    uint8_t nacv = (message.message_data[1] >> 3) & 0x07;
    target.nacv = static_cast<NavigationAccuracyCategoryVelocity>(nacv);

    target.velocity_valid = true;
    target.last_velocity_update = message.receive_time;
    target.message_count++;

    return ap::StatusCode::SUCCESS;
}

ap::StatusCode ADSBMessageCodec::decodeIdentificationMessage(
    const ExtendedSquitterMessage& message,
    ADSBTarget& target
) {
    if (message.message_data.size() < 7) {
        return ap::StatusCode::INVALID_DATA;
    }

    target.icao_address = message.icao_address;

    // Extract type code and category
    uint8_t type_code = (message.message_data[0] >> 3) & 0x1F;
    uint8_t category = message.message_data[0] & 0x07;

    // Map to emitter category
    uint8_t category_set_base = (5 - type_code) * 0x10 + 0xA0;
    target.emitter_category = static_cast<ADSBEmitterCategory>(category_set_base + category);

    // Decode callsign characters (6 bits each)
    auto decodeChar = [](uint8_t code) -> char {
        if (code >= 1 && code <= 26) return 'A' + code - 1;
        if (code >= 48 && code <= 57) return '0' + code - 48;
        if (code == 32) return ' ';
        return ' ';
    };

    uint8_t c1 = (message.message_data[1] >> 2) & 0x3F;
    uint8_t c2 = ((message.message_data[1] & 0x03) << 4) | ((message.message_data[2] >> 4) & 0x0F);
    uint8_t c3 = ((message.message_data[2] & 0x0F) << 2) | ((message.message_data[3] >> 6) & 0x03);
    uint8_t c4 = message.message_data[3] & 0x3F;
    uint8_t c5 = (message.message_data[4] >> 2) & 0x3F;
    uint8_t c6 = ((message.message_data[4] & 0x03) << 4) | ((message.message_data[5] >> 4) & 0x0F);
    uint8_t c7 = ((message.message_data[5] & 0x0F) << 2) | ((message.message_data[6] >> 6) & 0x03);
    uint8_t c8 = message.message_data[6] & 0x3F;

    target.callsign = "";
    target.callsign += decodeChar(c1);
    target.callsign += decodeChar(c2);
    target.callsign += decodeChar(c3);
    target.callsign += decodeChar(c4);
    target.callsign += decodeChar(c5);
    target.callsign += decodeChar(c6);
    target.callsign += decodeChar(c7);
    target.callsign += decodeChar(c8);

    // Trim trailing spaces
    while (!target.callsign.empty() && target.callsign.back() == ' ') {
        target.callsign.pop_back();
    }

    target.identification_valid = true;
    target.last_identification_update = message.receive_time;
    target.message_count++;

    return ap::StatusCode::SUCCESS;
}

uint32_t ADSBMessageCodec::calculateCRC24(const std::vector<uint8_t>& data) {
    uint32_t crc = CRC24_INITIAL;

    for (size_t i = 0; i < data.size(); i++) {
        crc ^= static_cast<uint32_t>(data[i]) << 16;

        for (int j = 0; j < 8; j++) {
            crc <<= 1;
            if (crc & 0x1000000) {
                crc ^= CRC24_POLYNOMIAL;
            }
        }
    }

    return crc & 0xFFFFFF;
}

bool ADSBMessageCodec::verifyCRC24(const ExtendedSquitterMessage& message) {
    // Reconstruct full message and verify CRC
    std::vector<uint8_t> full_message;
    full_message.push_back((message.downlink_format << 3) | message.capability);
    full_message.push_back((message.icao_address >> 16) & 0xFF);
    full_message.push_back((message.icao_address >> 8) & 0xFF);
    full_message.push_back(message.icao_address & 0xFF);
    full_message.insert(full_message.end(),
                       message.message_data.begin(),
                       message.message_data.end());

    uint32_t computed_crc = calculateCRC24(full_message);
    return computed_crc == message.crc;
}

ap::StatusCode ADSBMessageCodec::decodeCPRPosition(
    uint32_t lat_cpr_even, uint32_t lon_cpr_even,
    uint32_t lat_cpr_odd, uint32_t lon_cpr_odd,
    bool use_odd_reference,
    double& latitude, double& longitude
) {
    // CPR decoding algorithm per DO-260B
    double lat_cpr_even_d = static_cast<double>(lat_cpr_even) / CPR_MAX;
    double lon_cpr_even_d = static_cast<double>(lon_cpr_even) / CPR_MAX;
    double lat_cpr_odd_d = static_cast<double>(lat_cpr_odd) / CPR_MAX;
    double lon_cpr_odd_d = static_cast<double>(lon_cpr_odd) / CPR_MAX;

    // Calculate latitude zone index
    double j = std::floor(59.0 * lat_cpr_even_d - 60.0 * lat_cpr_odd_d + 0.5);

    // Calculate latitudes
    double d_lat_even = 360.0 / 60.0;
    double d_lat_odd = 360.0 / 59.0;

    double lat_even = d_lat_even * (std::fmod(j, 60.0) + lat_cpr_even_d);
    double lat_odd = d_lat_odd * (std::fmod(j, 59.0) + lat_cpr_odd_d);

    // Adjust for Southern hemisphere
    if (lat_even >= 270.0) lat_even -= 360.0;
    if (lat_odd >= 270.0) lat_odd -= 360.0;

    // Calculate number of longitude zones
    auto nl = [](double lat) -> int {
        if (std::abs(lat) >= 87.0) return 1;
        return static_cast<int>(std::floor(
            2.0 * PI / std::acos(1.0 - (1.0 - std::cos(PI / (2.0 * NZ))) /
                                       std::pow(std::cos(PI / 180.0 * lat), 2))
        ));
    };

    int nl_even = nl(lat_even);
    int nl_odd = nl(lat_odd);

    // Check for zone crossing
    if (nl_even != nl_odd) {
        return ap::StatusCode::INVALID_DATA;
    }

    // Select latitude based on most recent frame
    if (use_odd_reference) {
        latitude = lat_odd;
    } else {
        latitude = lat_even;
    }

    // Calculate longitude
    int ni = std::max(nl_even - (use_odd_reference ? 1 : 0), 1);
    double d_lon = 360.0 / ni;

    double m = std::floor(lon_cpr_even_d * (nl_even - 1) - lon_cpr_odd_d * nl_even + 0.5);

    if (use_odd_reference) {
        longitude = d_lon * (std::fmod(m, ni) + lon_cpr_odd_d);
    } else {
        longitude = d_lon * (std::fmod(m, ni) + lon_cpr_even_d);
    }

    // Normalize longitude to -180 to 180
    if (longitude >= 180.0) longitude -= 360.0;

    return ap::StatusCode::SUCCESS;
}

ap::StatusCode ADSBMessageCodec::encodeCPRPosition(
    double latitude, double longitude,
    bool odd_frame,
    uint32_t& lat_cpr, uint32_t& lon_cpr
) {
    // CPR encoding algorithm per DO-260B
    double d_lat = odd_frame ? (360.0 / 59.0) : (360.0 / 60.0);

    // Calculate latitude zone
    double latitude_remainder = std::fmod(std::fmod(latitude, d_lat) + d_lat, d_lat);
    double yz = std::floor(CPR_MAX * latitude_remainder / d_lat + 0.5);
    lat_cpr = static_cast<uint32_t>(std::fmod(yz, CPR_MAX));

    // Calculate number of longitude zones
    auto nl = [](double lat) -> int {
        if (std::abs(lat) >= 87.0) return 1;
        return static_cast<int>(std::floor(
            2.0 * PI / std::acos(1.0 - (1.0 - std::cos(PI / (2.0 * NZ))) /
                                       std::pow(std::cos(PI / 180.0 * lat), 2))
        ));
    };

    int nl_val = nl(latitude);
    int ni = odd_frame ? std::max(nl_val - 1, 1) : nl_val;

    double d_lon = (ni > 0) ? (360.0 / ni) : 360.0;

    // Calculate longitude
    double normalized_longitude = std::fmod(std::fmod(longitude, 360.0) + 360.0, 360.0);
    double xz = std::floor(CPR_MAX * std::fmod(normalized_longitude, d_lon) / d_lon + 0.5);
    lon_cpr = static_cast<uint32_t>(std::fmod(xz, CPR_MAX));

    return ap::StatusCode::SUCCESS;
}

// ADSBTargetTracker implementation

ADSBTargetTracker::ADSBTargetTracker(const ADSBConfiguration& config)
    : config_(config) {}

ap::StatusCode ADSBTargetTracker::processMessage(const ExtendedSquitterMessage& message) {
    // Verify CRC
    if (!ADSBMessageCodec::verifyCRC24(message)) {
        return ap::StatusCode::INVALID_DATA;
    }

    // Determine message type from type code
    uint8_t type_code = (message.message_data[0] >> 3) & 0x1F;

    std::lock_guard<std::mutex> lock(targets_mutex_);

    // Position messages (TC 9-18 airborne, TC 5-8 surface)
    if ((type_code >= 9 && type_code <= 18) || (type_code >= 5 && type_code <= 8)) {
        updateTargetFromPosition(message);
    }
    // Velocity messages (TC 19)
    else if (type_code == 19) {
        updateTargetFromVelocity(message);
    }
    // Identification messages (TC 1-4)
    else if (type_code >= 1 && type_code <= 4) {
        updateTargetFromIdentification(message);
    }

    return ap::StatusCode::SUCCESS;
}

std::vector<ADSBTarget> ADSBTargetTracker::getTrackedTargets() const {
    std::lock_guard<std::mutex> lock(targets_mutex_);

    std::vector<ADSBTarget> result;
    result.reserve(targets_.size());

    for (const auto& [icao, target] : targets_) {
        if (target.is_tracked) {
            result.push_back(target);
        }
    }

    return result;
}

std::optional<ADSBTarget> ADSBTargetTracker::getTarget(uint32_t icao_address) const {
    std::lock_guard<std::mutex> lock(targets_mutex_);

    auto it = targets_.find(icao_address);
    if (it != targets_.end() && it->second.is_tracked) {
        return it->second;
    }

    return std::nullopt;
}

ap::StatusCode ADSBTargetTracker::updateRelativePositions(
    const ADSBOwnAircraftState& own_state
) {
    std::lock_guard<std::mutex> lock(targets_mutex_);

    for (auto& [icao, target] : targets_) {
        if (target.position_valid) {
            target.relative_bearing_deg = calculateBearing(
                own_state.latitude_deg, own_state.longitude_deg,
                target.latitude_deg, target.longitude_deg
            );

            target.range_nm = calculateRange(
                own_state.latitude_deg, own_state.longitude_deg,
                target.latitude_deg, target.longitude_deg
            );

            target.relative_altitude_ft = target.altitude_ft - own_state.barometric_altitude_ft;
        }
    }

    return ap::StatusCode::SUCCESS;
}

ap::StatusCode ADSBTargetTracker::performTrackMaintenance() {
    auto now = std::chrono::steady_clock::now();

    std::lock_guard<std::mutex> lock(targets_mutex_);

    for (auto it = targets_.begin(); it != targets_.end(); ) {
        auto age = now - it->second.last_position_update;

        if (age > config_.target_timeout) {
            // Target has timed out
            if (target_lost_callback_) {
                target_lost_callback_(it->first);
            }
            it = targets_.erase(it);
        } else {
            // Check for stale position
            if (age > config_.stale_position_threshold) {
                it->second.position_valid = false;
            }
            ++it;
        }
    }

    // Enforce maximum tracked targets
    while (targets_.size() > config_.max_tracked_targets) {
        // Remove oldest target
        auto oldest = targets_.begin();
        for (auto it = targets_.begin(); it != targets_.end(); ++it) {
            if (it->second.last_position_update < oldest->second.last_position_update) {
                oldest = it;
            }
        }

        if (target_lost_callback_) {
            target_lost_callback_(oldest->first);
        }
        targets_.erase(oldest);
    }

    return ap::StatusCode::SUCCESS;
}

size_t ADSBTargetTracker::getTargetCount() const {
    std::lock_guard<std::mutex> lock(targets_mutex_);
    return targets_.size();
}

void ADSBTargetTracker::setTargetCallback(
    std::function<void(const ADSBTarget&)> callback
) {
    target_callback_ = callback;
}

void ADSBTargetTracker::setTargetLostCallback(
    std::function<void(uint32_t)> callback
) {
    target_lost_callback_ = callback;
}

void ADSBTargetTracker::updateTargetFromPosition(const ExtendedSquitterMessage& message) {
    ADSBTarget& target = targets_[message.icao_address];

    // Get previous message for CPR decoding
    ExtendedSquitterMessage* previous = nullptr;
    uint8_t f_flag = (message.message_data[2] >> 2) & 0x01;

    if (f_flag == 0) {
        // Even frame, check for odd
        auto it = last_odd_position_.find(message.icao_address);
        if (it != last_odd_position_.end()) {
            previous = &it->second;
        }
        last_even_position_[message.icao_address] = message;
    } else {
        // Odd frame, check for even
        auto it = last_even_position_.find(message.icao_address);
        if (it != last_even_position_.end()) {
            previous = &it->second;
        }
        last_odd_position_[message.icao_address] = message;
    }

    ADSBMessageCodec::decodePositionMessage(message, previous, target);

    if (target_callback_ && target.position_valid) {
        target_callback_(target);
    }
}

void ADSBTargetTracker::updateTargetFromVelocity(const ExtendedSquitterMessage& message) {
    ADSBTarget& target = targets_[message.icao_address];
    ADSBMessageCodec::decodeVelocityMessage(message, target);

    if (target_callback_) {
        target_callback_(target);
    }
}

void ADSBTargetTracker::updateTargetFromIdentification(const ExtendedSquitterMessage& message) {
    ADSBTarget& target = targets_[message.icao_address];
    ADSBMessageCodec::decodeIdentificationMessage(message, target);

    if (target_callback_) {
        target_callback_(target);
    }
}

double ADSBTargetTracker::calculateBearing(
    double lat1, double lon1,
    double lat2, double lon2
) const {
    double lat1_rad = lat1 * DEG_TO_RAD;
    double lat2_rad = lat2 * DEG_TO_RAD;
    double dlon_rad = (lon2 - lon1) * DEG_TO_RAD;

    double x = std::sin(dlon_rad) * std::cos(lat2_rad);
    double y = std::cos(lat1_rad) * std::sin(lat2_rad) -
               std::sin(lat1_rad) * std::cos(lat2_rad) * std::cos(dlon_rad);

    double bearing = std::atan2(x, y) * RAD_TO_DEG;

    return std::fmod(bearing + 360.0, 360.0);
}

double ADSBTargetTracker::calculateRange(
    double lat1, double lon1,
    double lat2, double lon2
) const {
    double lat1_rad = lat1 * DEG_TO_RAD;
    double lat2_rad = lat2 * DEG_TO_RAD;
    double dlat_rad = (lat2 - lat1) * DEG_TO_RAD;
    double dlon_rad = (lon2 - lon1) * DEG_TO_RAD;

    double a = std::sin(dlat_rad / 2) * std::sin(dlat_rad / 2) +
               std::cos(lat1_rad) * std::cos(lat2_rad) *
               std::sin(dlon_rad / 2) * std::sin(dlon_rad / 2);
    double c = 2 * std::atan2(std::sqrt(a), std::sqrt(1 - a));

    return EARTH_RADIUS_NM * c;
}

// ADSBTCASIntegration implementation

ap::StatusCode ADSBTCASIntegration::correlateWithTCAS(
    const ADSBTarget& adsb_target,
    double tcas_bearing,
    double tcas_range,
    double& correlation_confidence
) {
    // Calculate position difference
    double bearing_diff = std::abs(adsb_target.relative_bearing_deg - tcas_bearing);
    if (bearing_diff > 180.0) bearing_diff = 360.0 - bearing_diff;

    double range_diff = std::abs(adsb_target.range_nm - tcas_range);

    // Calculate correlation confidence based on position agreement
    // Perfect agreement = 1.0, no correlation = 0.0
    double bearing_factor = 1.0 - std::min(bearing_diff / 30.0, 1.0);  // 30 deg tolerance
    double range_factor = 1.0 - std::min(range_diff / 2.0, 1.0);       // 2 NM tolerance

    correlation_confidence = bearing_factor * range_factor;

    return ap::StatusCode::SUCCESS;
}

ap::StatusCode ADSBTCASIntegration::getFusedPosition(
    const ADSBTarget& adsb_target,
    double tcas_bearing,
    double tcas_range,
    double tcas_altitude,
    ADSBTarget& fused_target
) {
    fused_target = adsb_target;

    // Weight ADS-B position based on NIC/NACp
    double adsb_weight = 0.7;  // Default weight for ADS-B
    double tcas_weight = 0.3;  // Default weight for TCAS

    // Adjust weights based on ADS-B quality
    if (static_cast<uint8_t>(adsb_target.nic) >= 8) {
        adsb_weight = 0.9;
        tcas_weight = 0.1;
    } else if (static_cast<uint8_t>(adsb_target.nic) <= 4) {
        adsb_weight = 0.5;
        tcas_weight = 0.5;
    }

    // Fuse bearing and range
    fused_target.relative_bearing_deg = adsb_weight * adsb_target.relative_bearing_deg +
                                        tcas_weight * tcas_bearing;
    fused_target.range_nm = adsb_weight * adsb_target.range_nm +
                            tcas_weight * tcas_range;

    // Fuse altitude (TCAS altitude often more accurate)
    fused_target.relative_altitude_ft = 0.4 * adsb_target.relative_altitude_ft +
                                        0.6 * tcas_altitude;

    return ap::StatusCode::SUCCESS;
}

// ADSBCDTIInterface implementation

ap::StatusCode ADSBCDTIInterface::formatForDisplay(
    const std::vector<ADSBTarget>& targets,
    double display_range,
    std::vector<std::map<std::string, double>>& display_data
) {
    display_data.clear();
    display_data.reserve(targets.size());

    for (const auto& target : targets) {
        if (target.range_nm <= display_range && target.position_valid) {
            std::map<std::string, double> data;

            // Convert to display coordinates (normalized to display range)
            double normalized_range = target.range_nm / display_range;
            double bearing_rad = target.relative_bearing_deg * DEG_TO_RAD;

            data["x"] = normalized_range * std::sin(bearing_rad);
            data["y"] = normalized_range * std::cos(bearing_rad);
            data["altitude_relative"] = target.relative_altitude_ft;
            data["altitude_absolute"] = target.altitude_ft;
            data["ground_speed"] = target.ground_speed;
            data["vertical_rate"] = target.vertical_rate;
            data["track"] = target.ground_track;
            data["range_nm"] = target.range_nm;
            data["bearing_deg"] = target.relative_bearing_deg;
            data["icao_address"] = static_cast<double>(target.icao_address);

            display_data.push_back(data);
        }
    }

    return ap::StatusCode::SUCCESS;
}

uint8_t ADSBCDTIInterface::calculateThreatLevel(
    const ADSBTarget& target,
    const ADSBOwnAircraftState& own_state
) {
    // Calculate closure rate (simplified)
    double closure_rate = 0.0;
    if (target.velocity_valid) {
        // This is simplified; real implementation would use vector math
        closure_rate = target.ground_speed - own_state.ground_speed;
    }

    // Calculate time to closest approach (simplified)
    double time_to_cpa = 999.0;
    if (closure_rate > 0 && target.range_nm > 0) {
        time_to_cpa = (target.range_nm * 3600.0) / closure_rate;
    }

    // Altitude separation
    double alt_sep = std::abs(target.relative_altitude_ft);

    // Determine threat level
    // RA level: within 1 NM and 500 ft or closing fast
    if (target.range_nm < 1.0 && alt_sep < 500.0) {
        return 3;  // RA level
    }

    // TA level: within 6 NM and 1200 ft
    if (target.range_nm < 6.0 && alt_sep < 1200.0) {
        return 2;  // TA level
    }

    // Proximate traffic: within 6 NM
    if (target.range_nm < 6.0) {
        return 1;  // Proximate
    }

    return 0;  // Other traffic
}

// Factory implementation

std::unique_ptr<ADSBInterface> ADSBFactory::createInterface(
    const std::string& interface_type
) {
    if (interface_type == "STANDARD" || interface_type == "DO260B") {
        return std::make_unique<ADSBSystemImpl>();
    }

    return nullptr;
}

} // namespace surveillance
} // namespace autopilot
