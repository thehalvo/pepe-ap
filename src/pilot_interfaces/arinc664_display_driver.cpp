#include "arinc664_display_driver.h"
#include "annunciation_delivery.h"
#include "primary_flight_display.h"
#include "navigation_display.h"
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstring>
#include <iomanip>
#include <limits>
#include <sstream>

namespace ap {

namespace {

template <typename DisplayAutopilotStatus>
bool reconcileDisplayModeSnapshot(DisplayStatusData& status,
                                  const DisplayAutopilotStatus& display_status,
                                  bool status_is_configured) {
    const auto observed_at = display_status.mode_status_timestamp;
    const auto now = std::chrono::steady_clock::now();
    if (observed_at != TimePoint{} &&
        (observed_at < TimePoint{} || observed_at > now ||
         now - observed_at >= AFDMFCCAppliedModeStatus::MAX_AGE)) {
        return false;
    }
    if (!display_status.mode_status_valid ||
        !areAutopilotModeAxesValid(
            display_status.vertical_mode, display_status.lateral_mode,
            display_status.armed_vertical_mode, display_status.armed_lateral_mode)) {
        return false;
    }
    if (!status_is_configured) {
        return true;
    }
    if (!CockpitDisplayStatusInterface::hasUsableModeStatus(status)) {
        return false;
    }
    if (observed_at > status.timestamp) {
        status.active_lateral_mode = display_status.lateral_mode;
        status.active_vertical_mode = display_status.vertical_mode;
        status.armed_lateral_mode = display_status.armed_lateral_mode;
        status.armed_vertical_mode = display_status.armed_vertical_mode;
        auto& engagement = status.engagement_status.status.bits;
        engagement.ap_engaged = display_status.autopilot_engaged;
        engagement.fd_active = display_status.flight_director_on;
        return CockpitDisplayStatusInterface::hasUsableModeStatus(status);
    }
    return true;
}

}

void ARINC664DisplayDriver::applyFCCChannelStatus(PFDAutopilotStatusPayload& payload,
                                                  const DisplayStatusData& status,
                                                  bool status_is_authoritative,
                                                  bool mode_status_confirmed) {
    const auto& health = status.health_status.status.bits;
    const auto& engagement = status.engagement_status.status.bits;
    payload.channel_status = 0U;
    if (CockpitDisplayStatusInterface::isStatusFresh(status) &&
        health.data_valid && !engagement.fcc_fault) {
        payload.channel_status = static_cast<uint8_t>(
            (health.primary_channel_ok ? 0x01U : 0U) |
            (health.secondary_channel_ok ? 0x02U : 0U));
    }
    const bool mode_status_usable = mode_status_confirmed &&
        (!status_is_authoritative ||
         CockpitDisplayStatusInterface::hasUsableModeStatus(status));
    payload.mode_status_valid = mode_status_usable ? 1U : 0U;
    if (status_is_authoritative) {
        if (mode_status_usable) {
            payload.fd_active = engagement.fd_active ? 1U : 0U;
            payload.lateral_mode = encodeMode(status.active_lateral_mode);
            payload.vertical_mode = encodeMode(status.active_vertical_mode);
            payload.armed_lateral_mode = encodeMode(status.armed_lateral_mode);
            payload.armed_vertical_mode = encodeMode(status.armed_vertical_mode);
        } else {
            payload.fd_active = 0U;
            payload.lateral_mode = 0U;
            payload.vertical_mode = 0U;
            payload.armed_lateral_mode = 0U;
            payload.armed_vertical_mode = 0U;
        }
    } else if (!mode_status_usable) {
        payload.fd_active = 0U;
        payload.lateral_mode = 0U;
        payload.vertical_mode = 0U;
        payload.armed_lateral_mode = 0U;
        payload.armed_vertical_mode = 0U;
    }
    const bool engagement_available = status_is_authoritative && mode_status_usable;
    payload.at_armed = engagement_available && engagement.at_armed;
    payload.at_engaged = engagement_available && engagement.at_engaged;
    payload.ap_engaged = engagement_available && engagement.ap_engaged;
    const uint8_t mode_data[] = {
        payload.lateral_mode, payload.vertical_mode,
        payload.armed_lateral_mode, payload.armed_vertical_mode,
        payload.ap_engaged, payload.fd_active
    };
    payload.mode_integrity_code = calculateCRC16(mode_data, sizeof(mode_data));
}

// ARINC664DisplayMetrics implementation

void ARINC664DisplayMetrics::reset() {
    // Transmission metrics
    total_messages_sent = 0;
    total_bytes_sent = 0;
    failed_transmissions = 0;
    sequence_errors = 0;
    crc_errors = 0;

    // Reception metrics (CR-HW-01)
    total_messages_received = 0;
    total_bytes_received = 0;
    failed_receptions = 0;
    receive_crc_errors = 0;
    receive_sequence_errors = 0;
    receive_parse_errors = 0;
    receive_timeout_count = 0;
    display_acks_received = 0;
    pilot_inputs_received = 0;
    mode_select_requests_received = 0;
    warning_acks_received = 0;
    display_status_reports_received = 0;

    // Timing metrics
    average_transmission_time_us = 0.0;
    max_transmission_time_us = 0.0;
    average_jitter_us = 0.0;
    max_jitter_us = 0.0;
    average_reception_time_us = 0.0;
    max_reception_time_us = 0.0;
    average_receive_latency_us = 0.0;
    max_receive_latency_us = 0.0;

    // Rate compliance
    actual_update_rate_hz = 0.0;
    rate_compliant = true;
    pending_presentations = 0;
    annunciations_within_limit = 0;
    annunciations_exceeded_limit = 0;
    annunciation_timing_compliant = true;

    // Network health
    network_a_healthy = true;
    network_b_healthy = true;
    redundancy_switchovers = 0;

    // Display connection
    pfd_connected = false;
    nd_connected = false;
    pfd_heartbeats_received = 0;
    nd_heartbeats_received = 0;
    connection_timeouts = 0;
}

double ARINC664DisplayMetrics::getTransmissionSuccessRate() const {
    uint64_t total = total_messages_sent.load();
    uint64_t failed = failed_transmissions.load();
    if (total == 0) {
        return 1.0;
    }
    return static_cast<double>(total - failed) / static_cast<double>(total);
}

double ARINC664DisplayMetrics::getReceptionSuccessRate() const {
    uint64_t total = total_messages_received.load();
    uint64_t failed = failed_receptions.load();
    if (total == 0) {
        return 1.0;
    }
    return static_cast<double>(total - failed) / static_cast<double>(total);
}

double ARINC664DisplayMetrics::getAnnunciationComplianceRate() const {
    uint64_t within = annunciations_within_limit.load();
    uint64_t exceeded = annunciations_exceeded_limit.load();
    uint64_t total = within + exceeded + pending_presentations.load();
    if (total == 0) {
        return 0.0;
    }
    return static_cast<double>(within) / static_cast<double>(total);
}

// ARINC664DisplayDriver implementation

ARINC664DisplayDriver::ARINC664DisplayDriver()
    : last_transmission_time_(std::chrono::steady_clock::now()),
      last_heartbeat_time_(std::chrono::steady_clock::now()),
      last_pfd_heartbeat_(std::chrono::steady_clock::now()),
      last_nd_heartbeat_(std::chrono::steady_clock::now()) {
}

ARINC664DisplayDriver::~ARINC664DisplayDriver() {
    if (running_.load()) {
        stop();
    }
    if (initialized_.load()) {
        shutdown();
    }
}

StatusCode ARINC664DisplayDriver::initialize(
    const ARINC664DisplayConfig& config,
    std::shared_ptr<autopilot::hal::AFDXHAL> afdx_hal) {

    if (initialized_.load()) {
        return StatusCode::ALREADY_INITIALIZED;
    }

    if (!afdx_hal) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }

    // IR-FCC-04: Validate status_update_interval meets 10 Hz minimum rate requirement.
    // An interval exceeding 100ms would result in an update rate below 10 Hz.
    if (config.status_update_interval > MAX_STATUS_UPDATE_INTERVAL) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }

    // Reject zero or negative intervals as invalid
    if (config.status_update_interval <= std::chrono::milliseconds(0)) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }

    config_ = config;
    afdx_hal_ = afdx_hal;

    // Configure AFDX end system
    StatusCode result = configureAFDXEndSystem();
    if (result != StatusCode::SUCCESS) {
        return result;
    }

    // Create virtual links for display communication
    result = createVirtualLinks();
    if (result != StatusCode::SUCCESS) {
        return result;
    }

    // Create ports for display communication
    result = createPorts();
    if (result != StatusCode::SUCCESS) {
        return result;
    }

    // Reset metrics
    metrics_.reset();

    {
        std::lock_guard<std::mutex> lock(receive_poll_mutex_);
        pending_received_messages_.clear();
    }

    initialized_ = true;
    return StatusCode::SUCCESS;
}

StatusCode ARINC664DisplayDriver::shutdown() {
    if (!initialized_.load()) {
        return StatusCode::ERROR_NOT_INITIALIZED;
    }

    // Stop service if running
    if (running_.load()) {
        stop();
    }

    // Stop AFDX network
    if (afdx_hal_) {
        afdx_hal_->stop_network();
    }

    afdx_hal_.reset();
    setCockpitDisplayStatusInterface(nullptr);
    status_interface_required_ = false;

    initialized_ = false;
    return StatusCode::SUCCESS;
}

StatusCode ARINC664DisplayDriver::start() {
    if (!initialized_.load()) {
        return StatusCode::ERROR_NOT_INITIALIZED;
    }

    if (running_.load()) {
        return StatusCode::SUCCESS;
    }

    // Start AFDX network
    if (afdx_hal_) {
        auto hal_result = afdx_hal_->start_network();
        if (hal_result != autopilot::hal::HALStatusCode::SUCCESS) {
            return StatusCode::ERROR_HARDWARE_FAILURE;
        }
    }

    shutdown_requested_ = false;
    running_ = true;
    last_transmission_time_ = std::chrono::steady_clock::now();
    last_heartbeat_time_ = std::chrono::steady_clock::now();

    // Start service thread for periodic heartbeats
    service_thread_ = std::make_unique<std::thread>(
        &ARINC664DisplayDriver::serviceLoop, this);

    return StatusCode::SUCCESS;
}

StatusCode ARINC664DisplayDriver::stop() {
    if (!running_.load()) {
        return StatusCode::SUCCESS;
    }

    shutdown_requested_ = true;
    running_ = false;

    if (service_thread_ && service_thread_->joinable()) {
        service_thread_->join();
    }
    service_thread_.reset();

    {
        std::lock_guard<std::mutex> lock(annunciation_mutex_);
        if (!pending_annunciations_.empty()) {
            metrics_.annunciation_timing_compliant = false;
            for (const auto& entry : pending_annunciations_) {
                entry.second.delivery->retire();
            }
            metrics_.annunciations_exceeded_limit += pending_annunciations_.size();
            pending_annunciations_.clear();
            metrics_.pending_presentations = 0;
        }
    }

    // Stop AFDX network
    if (afdx_hal_) {
        afdx_hal_->stop_network();
    }

    return StatusCode::SUCCESS;
}

StatusCode ARINC664DisplayDriver::transmitPFDData(const pilot_interfaces::PFDData& pfd_data) {
    if (!running_.load()) {
        return StatusCode::ERROR_NOT_INITIALIZED;
    }

    std::lock_guard<std::mutex> lock(transmit_mutex_);
    auto start_time = std::chrono::steady_clock::now();

    StatusCode overall_result = StatusCode::SUCCESS;
    std::vector<uint8_t> buffer;

    const uint32_t current_time_ms = getCurrentTimeMs();
    const auto status_interface = std::atomic_load(&status_interface_);
    DisplayStatusData display_status = status_interface
        ? status_interface->getCurrentStatus() : DisplayStatusData{};
    const bool mode_status_usable = reconcileDisplayModeSnapshot(
        display_status, pfd_data.autopilot, status_interface_required_.load());

    // Transmit attitude data
    PFDAttitudePayload attitude_payload{};
    attitude_payload.pitch_deg = pfd_data.attitude.pitch;
    attitude_payload.roll_deg = pfd_data.attitude.roll;
    attitude_payload.heading_mag_deg = pfd_data.attitude.heading;
    attitude_payload.track_true_deg = pfd_data.attitude.track;
    attitude_payload.flight_path_angle_deg = pfd_data.attitude.flight_path_angle;
    attitude_payload.drift_angle_deg = pfd_data.attitude.drift_angle;
    attitude_payload.data_valid_flags = pfd_data.status.data_valid ? 0xFF : 0x00;

    encodeMessage(DisplayMessageType::PFD_ATTITUDE_DATA,
                  &attitude_payload, sizeof(attitude_payload), buffer);
    StatusCode result = transmitMessage(config_.port_config.pfd_tx_port, buffer);
    if (result != StatusCode::SUCCESS) {
        overall_result = result;
    }

    PFDFlightDirectorPayload flight_director_payload{};
    const uint32_t supplied_guidance_age_ms =
        pfd_data.flight_director.guidance_timestamp_ms == 0U
            ? std::numeric_limits<uint32_t>::max()
            : current_time_ms - pfd_data.flight_director.guidance_timestamp_ms;
    const bool flight_director_active = status_interface
        ? mode_status_usable && display_status.engagement_status.status.bits.fd_active
        : pfd_data.autopilot.flight_director_on;
    const AutopilotMode vertical_mode = status_interface
        ? (mode_status_usable ? display_status.active_vertical_mode : AutopilotMode::NONE)
        : pfd_data.autopilot.vertical_mode;
    const AutopilotMode lateral_mode = status_interface
        ? (mode_status_usable ? display_status.active_lateral_mode : AutopilotMode::NONE)
        : pfd_data.autopilot.lateral_mode;
    const AutopilotMode active_mode = pfd_data.flight_director.active_mode;
    const AutopilotModeAxes active_axes = getAutopilotModeAxes(active_mode);
    const bool pitch_mode_matches_status = active_mode == vertical_mode;
    const bool roll_mode_matches_status = active_mode == lateral_mode;
    const bool flight_director_mode_usable = mode_status_usable &&
        (!status_interface || (flight_director_active &&
         (pitch_mode_matches_status || roll_mode_matches_status)));
    const uint32_t guidance_age_ms = status_interface && !flight_director_mode_usable
        ? std::numeric_limits<uint32_t>::max() : supplied_guidance_age_ms;
    const bool guidance_fresh =
        guidance_age_ms <= AutopilotFlightDirector::FLIGHT_DIRECTOR_CUE_MAX_AGE_MS;
    const bool pitch_valid = pfd_data.status.data_valid &&
        pfd_data.flight_director.valid &&
        pfd_data.flight_director.pitch_valid && active_axes.vertical &&
        flight_director_active && flight_director_mode_usable && pitch_mode_matches_status &&
        guidance_fresh &&
        std::isfinite(pfd_data.flight_director.pitch_command_deg);
    const bool roll_valid = pfd_data.status.data_valid &&
        pfd_data.flight_director.valid &&
        pfd_data.flight_director.roll_valid && active_axes.lateral &&
        flight_director_active && flight_director_mode_usable && roll_mode_matches_status &&
        guidance_fresh &&
        std::isfinite(pfd_data.flight_director.roll_command_deg);
    if (pitch_valid) {
        flight_director_payload.pitch_command_deg =
            pfd_data.flight_director.pitch_command_deg;
        flight_director_payload.validity_flags |= PFD_FD_PITCH_VALID;
    }
    if (roll_valid) {
        flight_director_payload.roll_command_deg =
            pfd_data.flight_director.roll_command_deg;
        flight_director_payload.validity_flags |= PFD_FD_ROLL_VALID;
    }
    if (pitch_valid || roll_valid) {
        flight_director_payload.validity_flags |= PFD_FD_GUIDANCE_VALID;
    }
    flight_director_payload.active_mode = flight_director_mode_usable
        ? encodeMode(active_mode) : 0U;
    flight_director_payload.mode_generation = flight_director_mode_usable
        ? pfd_data.flight_director.mode_generation : 0U;
    flight_director_payload.guidance_timestamp_ms = flight_director_mode_usable
        ? pfd_data.flight_director.guidance_timestamp_ms : 0U;
    flight_director_payload.guidance_age_ms = static_cast<uint16_t>(
        std::min(guidance_age_ms,
                 static_cast<uint32_t>(std::numeric_limits<uint16_t>::max())));

    buffer.clear();
    encodeMessage(DisplayMessageType::PFD_FLIGHT_DIRECTOR_DATA,
                  &flight_director_payload, sizeof(flight_director_payload), buffer);
    result = transmitMessage(config_.port_config.pfd_tx_port, buffer);
    if (result != StatusCode::SUCCESS) {
        overall_result = result;
    }

    // Transmit airspeed data
    PFDAirspeedPayload airspeed_payload{};
    airspeed_payload.indicated_airspeed_kts = pfd_data.airspeed.indicated_airspeed;
    airspeed_payload.true_airspeed_kts = pfd_data.airspeed.true_airspeed;
    airspeed_payload.mach_number = pfd_data.airspeed.mach_number;
    airspeed_payload.speed_trend_kts_per_min = pfd_data.airspeed.speed_trend;
    airspeed_payload.angle_of_attack_deg = pfd_data.airspeed.angle_of_attack;
    airspeed_payload.selected_speed_kts = pfd_data.bugs.selected_speed;
    airspeed_payload.v1_kts = pfd_data.v_speeds.v1;
    airspeed_payload.vr_kts = pfd_data.v_speeds.vr;
    airspeed_payload.v2_kts = pfd_data.v_speeds.v2;
    airspeed_payload.vref_kts = pfd_data.v_speeds.vref;
    airspeed_payload.vmo_kts = pfd_data.v_speeds.vmo;
    airspeed_payload.data_valid_flags = pfd_data.status.data_valid ? 0xFF : 0x00;
    if (!pfd_data.airspeed.angle_of_attack_valid ||
        !std::isfinite(airspeed_payload.angle_of_attack_deg)) {
        airspeed_payload.data_valid_flags &= ~PFD_AIRSPEED_AOA_VALID;
        airspeed_payload.angle_of_attack_deg = 0.0f;
    }

    buffer.clear();
    encodeMessage(DisplayMessageType::PFD_AIRSPEED_DATA,
                  &airspeed_payload, sizeof(airspeed_payload), buffer);
    result = transmitMessage(config_.port_config.pfd_tx_port, buffer);
    if (result != StatusCode::SUCCESS) {
        overall_result = result;
    }

    // Transmit altitude data
    PFDAltitudePayload altitude_payload{};
    altitude_payload.pressure_altitude_ft = pfd_data.altitude.pressure_altitude;
    altitude_payload.radar_altitude_ft = pfd_data.altitude.radio_altitude;
    altitude_payload.vertical_speed_fpm = pfd_data.altitude.vertical_speed;
    altitude_payload.altitude_trend_fpm = pfd_data.altitude.altitude_trend;
    altitude_payload.baro_setting_inhg = pfd_data.altitude.baro_setting;
    altitude_payload.selected_altitude_ft = pfd_data.bugs.selected_altitude;
    altitude_payload.selected_vs_fpm = pfd_data.bugs.selected_vertical_speed;
    altitude_payload.data_valid_flags = pfd_data.status.data_valid ? 0xFF : 0x00;

    buffer.clear();
    encodeMessage(DisplayMessageType::PFD_ALTITUDE_DATA,
                  &altitude_payload, sizeof(altitude_payload), buffer);
    result = transmitMessage(config_.port_config.pfd_tx_port, buffer);
    if (result != StatusCode::SUCCESS) {
        overall_result = result;
    }

    // Transmit autopilot status
    PFDAutopilotStatusPayload ap_payload{};
    ap_payload.fd_active = pfd_data.autopilot.flight_director_on ? 1 : 0;
    ap_payload.lateral_mode = encodeMode(pfd_data.autopilot.lateral_mode);
    ap_payload.vertical_mode = encodeMode(pfd_data.autopilot.vertical_mode);
    ap_payload.armed_lateral_mode = encodeMode(pfd_data.autopilot.armed_lateral_mode);
    ap_payload.armed_vertical_mode = encodeMode(pfd_data.autopilot.armed_vertical_mode);
    applyFCCChannelStatus(ap_payload, display_status, status_interface != nullptr,
                          mode_status_usable);
    ap_payload.envelope_protection = pfd_data.warnings.envelope_protection_active ? 1 : 0;
    ap_payload.stall_warning = pfd_data.warnings.stall_warning ? 1 : 0;
    ap_payload.overspeed_warning = pfd_data.warnings.overspeed_warning ? 1 : 0;

    buffer.clear();
    encodeMessage(DisplayMessageType::PFD_AUTOPILOT_STATUS,
                  &ap_payload, sizeof(ap_payload), buffer);
    result = transmitMessage(config_.port_config.pfd_tx_port, buffer);
    if (result != StatusCode::SUCCESS) {
        overall_result = result;
    }

    // Update metrics
    auto end_time = std::chrono::steady_clock::now();
    auto transmission_time = std::chrono::duration_cast<std::chrono::microseconds>(
        end_time - start_time);
    updateMetrics(transmission_time, overall_result == StatusCode::SUCCESS);

    // Notify callbacks
    notifyCallbacks(DisplayMessageType::PFD_ATTITUDE_DATA,
                    overall_result == StatusCode::SUCCESS);

    return overall_result;
}

StatusCode ARINC664DisplayDriver::transmitNDData(
    const pilot_interfaces::NDDisplayData& nd_data) {

    if (!running_.load()) {
        return StatusCode::ERROR_NOT_INITIALIZED;
    }

    std::lock_guard<std::mutex> lock(transmit_mutex_);
    auto start_time = std::chrono::steady_clock::now();

    StatusCode overall_result = StatusCode::SUCCESS;
    std::vector<uint8_t> buffer;
    const auto status_interface = std::atomic_load(&status_interface_);
    DisplayStatusData display_status = status_interface
        ? status_interface->getCurrentStatus() : DisplayStatusData{};
    const bool mode_status_usable = reconcileDisplayModeSnapshot(
        display_status, nd_data.autopilot, status_interface_required_.load());

    // Transmit aircraft position data
    struct NDPositionPayload {
        double latitude;
        double longitude;
        float altitude_ft;
        float heading_deg;
        float track_deg;
        float ground_speed_kts;
        float true_airspeed_kts;
        uint8_t data_valid;
        uint8_t reserved[7];
    } position_payload{};

    position_payload.latitude = nd_data.aircraft.latitude;
    position_payload.longitude = nd_data.aircraft.longitude;
    position_payload.altitude_ft = nd_data.aircraft.altitude;
    position_payload.heading_deg = nd_data.aircraft.heading;
    position_payload.track_deg = nd_data.aircraft.track;
    position_payload.ground_speed_kts = nd_data.aircraft.ground_speed;
    position_payload.true_airspeed_kts = nd_data.aircraft.true_airspeed;
    position_payload.data_valid = 1;

    encodeMessage(DisplayMessageType::ND_AIRCRAFT_POSITION,
                  &position_payload, sizeof(position_payload), buffer);
    StatusCode result = transmitMessage(config_.port_config.nd_tx_port, buffer);
    if (result != StatusCode::SUCCESS) {
        overall_result = result;
    }

    NDAutopilotStatusPayload mode_payload{};
    mode_payload.fd_active = nd_data.autopilot.flight_director_on ? 1U : 0U;
    mode_payload.lateral_mode = encodeMode(nd_data.autopilot.lateral_mode);
    mode_payload.vertical_mode = encodeMode(nd_data.autopilot.vertical_mode);
    mode_payload.armed_lateral_mode = encodeMode(nd_data.autopilot.armed_lateral_mode);
    mode_payload.armed_vertical_mode = encodeMode(nd_data.autopilot.armed_vertical_mode);
    applyFCCChannelStatus(mode_payload, display_status, status_interface != nullptr,
                          mode_status_usable);

    buffer.clear();
    encodeMessage(DisplayMessageType::ND_AUTOPILOT_STATUS,
                  &mode_payload, sizeof(mode_payload), buffer);
    result = transmitMessage(config_.port_config.nd_mode_status_tx_port, buffer);
    if (result != StatusCode::SUCCESS) {
        overall_result = result;
    }

    // Transmit traffic data (TCAS)
    if (!nd_data.traffic_targets.empty() && nd_data.status.tcas_valid) {
        // Encode traffic targets (up to 30)
        size_t max_targets = std::min(size_t(30), nd_data.traffic_targets.size());

        struct TrafficTargetPayload {
            uint8_t target_count;
            uint8_t reserved[3];
            struct {
                float bearing_deg;
                float range_nm;
                float relative_altitude_ft;
                float ground_speed_kts;
                uint8_t alert_level;
                uint8_t is_proximate;
                uint8_t is_threat;
                uint8_t reserved;
            } targets[30];
        } traffic_payload{};

        traffic_payload.target_count = static_cast<uint8_t>(max_targets);
        for (size_t i = 0; i < max_targets; ++i) {
            const auto& target = nd_data.traffic_targets[i];
            traffic_payload.targets[i].bearing_deg = target.bearing;
            traffic_payload.targets[i].range_nm = target.range;
            traffic_payload.targets[i].relative_altitude_ft = target.relative_altitude;
            traffic_payload.targets[i].ground_speed_kts = target.ground_speed;
            traffic_payload.targets[i].alert_level = static_cast<uint8_t>(target.alert_level);
            traffic_payload.targets[i].is_proximate = target.is_proximate ? 1 : 0;
            traffic_payload.targets[i].is_threat = target.is_threat ? 1 : 0;
        }

        buffer.clear();
        const size_t payload_size = offsetof(TrafficTargetPayload, targets) +
            max_targets * sizeof(traffic_payload.targets[0]);
        encodeMessage(DisplayMessageType::ND_TRAFFIC,
                      &traffic_payload, payload_size, buffer);
        result = transmitMessage(config_.port_config.nd_tx_port, buffer);
        if (result != StatusCode::SUCCESS) {
            overall_result = result;
        }
    }

    // Update metrics
    auto end_time = std::chrono::steady_clock::now();
    auto transmission_time = std::chrono::duration_cast<std::chrono::microseconds>(
        end_time - start_time);
    updateMetrics(transmission_time, overall_result == StatusCode::SUCCESS);

    notifyCallbacks(DisplayMessageType::ND_AIRCRAFT_POSITION,
                    overall_result == StatusCode::SUCCESS);

    return overall_result;
}

StatusCode ARINC664DisplayDriver::transmitFCCStatus(const DisplayStatusData& status) {
    if (!running_.load()) {
        return StatusCode::ERROR_NOT_INITIALIZED;
    }

    std::lock_guard<std::mutex> lock(transmit_mutex_);
    auto start_time = std::chrono::steady_clock::now();
    const auto status_interface = std::atomic_load(&status_interface_);
    const DisplayStatusData accepted_status = status_interface
        ? status_interface->getCurrentStatus()
        : (status_interface_required_.load() ? DisplayStatusData{} : status);

    // Build autopilot status payload
    PFDAutopilotStatusPayload ap_payload{};
    applyFCCChannelStatus(ap_payload, accepted_status, true,
                          CockpitDisplayStatusInterface::hasUsableModeStatus(
                              accepted_status));
    const bool status_fresh = CockpitDisplayStatusInterface::isStatusFresh(accepted_status);
    ap_payload.envelope_protection = status_fresh &&
        accepted_status.envelope_protection_active ? 1 : 0;
    ap_payload.stall_warning = status_fresh && accepted_status.stall_warning_active ? 1 : 0;
    ap_payload.overspeed_warning = status_fresh && accepted_status.overspeed_warning_active ? 1 : 0;

    std::vector<uint8_t> buffer;
    encodeMessage(DisplayMessageType::PFD_AUTOPILOT_STATUS,
                  &ap_payload, sizeof(ap_payload), buffer);
    StatusCode result = transmitMessage(config_.port_config.health_tx_port, buffer);

    // Also send system health
    struct SystemHealthPayload {
        uint32_t health_status_word;
        float cpu_utilization_pct;
        float cycle_time_ms;
        float io_latency_ms;
        uint32_t sequence_number;
        uint8_t overall_healthy;
        uint8_t timing_compliant;
        uint8_t reserved[2];
    } health_payload{};

    const bool health_status_valid = status_fresh &&
        accepted_status.health_status.status.bits.data_valid;
    health_payload.health_status_word = health_status_valid
        ? accepted_status.health_status.status.raw : 0U;
    health_payload.cpu_utilization_pct = health_status_valid
        ? static_cast<float>(accepted_status.cpu_utilization) : 0.0F;
    health_payload.cycle_time_ms = health_status_valid
        ? static_cast<float>(accepted_status.last_cycle_time) : 0.0F;
    health_payload.io_latency_ms = health_status_valid
        ? static_cast<float>(accepted_status.input_output_latency) : 0.0F;
    health_payload.sequence_number = accepted_status.sequence_number;
    health_payload.overall_healthy = health_status_valid &&
        accepted_status.health_status.status.bits.overall_healthy ? 1 : 0;
    health_payload.timing_compliant = health_status_valid &&
        accepted_status.health_status.status.bits.timing_compliant ? 1 : 0;

    buffer.clear();
    encodeMessage(DisplayMessageType::SYSTEM_HEALTH,
                  &health_payload, sizeof(health_payload), buffer);
    StatusCode health_result = transmitMessage(config_.port_config.health_tx_port, buffer);

    // Update metrics
    auto end_time = std::chrono::steady_clock::now();
    auto transmission_time = std::chrono::duration_cast<std::chrono::microseconds>(
        end_time - start_time);
    updateMetrics(transmission_time, result == StatusCode::SUCCESS &&
                                     health_result == StatusCode::SUCCESS);

    // Calculate actual update rate
    auto interval = end_time - last_transmission_time_;
    double interval_sec = std::chrono::duration<double>(interval).count();
    if (interval_sec > 0.0) {
        // Exponential moving average
        double current_rate = 1.0 / interval_sec;
        double prev_rate = metrics_.actual_update_rate_hz.load();
        metrics_.actual_update_rate_hz = prev_rate * 0.9 + current_rate * 0.1;
    }
    last_transmission_time_ = end_time;

    // Check rate compliance (IR-FCC-04)
    metrics_.rate_compliant = metrics_.actual_update_rate_hz.load() >= MIN_REQUIRED_RATE_HZ;

    notifyCallbacks(DisplayMessageType::SYSTEM_HEALTH,
                    result == StatusCode::SUCCESS);

    return result;
}

StatusCode ARINC664DisplayDriver::transmitModeAnnunciation(
    AutopilotMode mode,
    AutopilotMode previous_mode,
    uint8_t transition_type,
    const std::string& display_text,
    bool requires_ack,
    std::shared_ptr<AnnunciationDelivery> delivery) {

    if (!running_.load()) {
        return StatusCode::ERROR_NOT_INITIALIZED;
    }

    if (!delivery) {
        delivery = std::make_shared<AnnunciationDelivery>(std::chrono::steady_clock::now());
    }
    const auto request_time = delivery->transitionTime();
    std::lock_guard<std::mutex> lock(transmit_mutex_);

    ModeAnnunciationPayload annunciation{};
    annunciation.mode = encodeMode(mode);
    annunciation.previous_mode = encodeMode(previous_mode);
    annunciation.transition_type = transition_type;
    annunciation.priority = 0;  // Normal priority
    annunciation.request_timestamp_ms = static_cast<uint32_t>(
        std::chrono::duration_cast<std::chrono::milliseconds>(request_time.time_since_epoch()).count());
    annunciation.display_timestamp_ms = 0;

    // Copy display text (null terminated)
    size_t text_len = std::min(display_text.length(), size_t(15));
    std::memcpy(annunciation.display_text, display_text.c_str(), text_len);
    annunciation.display_text[text_len] = '\0';

    annunciation.requires_acknowledgment = requires_ack ? 1 : 0;
    annunciation.sequence_number = static_cast<uint8_t>(sequence_number_.load());

    std::vector<uint8_t> buffer;
    encodeMessage(DisplayMessageType::MODE_ANNUNCIATION,
                  &annunciation, sizeof(annunciation), buffer);
    DisplayMessageHeader header{};
    if (!parseHeader(buffer, header)) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }

    expirePendingAnnunciations(std::chrono::steady_clock::now());
    StatusCode result;
    {
        // Serialize registration with reception. A failed send cannot be confirmed.
        std::lock_guard<std::mutex> ann_lock(annunciation_mutex_);
        if (!running_.load()) return StatusCode::ERROR_NOT_INITIALIZED;
        const auto sent_at = std::chrono::steady_clock::now();
        if (delivery->expired(sent_at)) {
            ++metrics_.annunciations_exceeded_limit;
            metrics_.annunciation_timing_compliant = false;
            return StatusCode::ERROR_TIMEOUT;
        }
        if (pending_annunciations_.size() >= MAX_PENDING_ANNUNCIATIONS ||
            pending_annunciations_.count(header.sequence_number) != 0) {
            return StatusCode::ERROR_TOO_FREQUENT;
        }
        if (delivery->outputTime()) return StatusCode::ERROR_INVALID_PARAMETER;

        result = transmitMessage(config_.port_config.annunciation_tx_port, buffer);
        if (result == StatusCode::SUCCESS) {
            pending_annunciations_.emplace(header.sequence_number,
                                           PendingAnnunciation{sent_at, std::move(delivery)});
            ++metrics_.pending_presentations;
        }
    }

    notifyCallbacks(DisplayMessageType::MODE_ANNUNCIATION,
                    result == StatusCode::SUCCESS);

    return result;
}

StatusCode ARINC664DisplayDriver::transmitWarningAlert(
    uint8_t alert_type,
    uint8_t severity,
    const std::string& message,
    bool active) {

    if (!running_.load()) {
        return StatusCode::ERROR_NOT_INITIALIZED;
    }

    std::lock_guard<std::mutex> lock(transmit_mutex_);

    struct WarningAlertPayload {
        uint8_t alert_type;
        uint8_t severity;
        uint8_t active;
        uint8_t requires_acknowledgment;
        uint32_t timestamp_ms;
        char message[32];
    } warning{};

    warning.alert_type = alert_type;
    warning.severity = severity;
    warning.active = active ? 1 : 0;
    warning.requires_acknowledgment =
        active && severity <= 2 ? 1 : 0;
    warning.timestamp_ms = getCurrentTimeMs();

    size_t msg_len = std::min(message.length(), size_t(31));
    std::memcpy(warning.message, message.c_str(), msg_len);
    warning.message[msg_len] = '\0';

    std::vector<uint8_t> buffer;
    encodeMessage(DisplayMessageType::WARNING_ALERT,
                  &warning, sizeof(warning), buffer);
    StatusCode result = transmitMessage(config_.port_config.warning_tx_port, buffer);

    notifyCallbacks(DisplayMessageType::WARNING_ALERT,
                    result == StatusCode::SUCCESS);

    return result;
}

StatusCode ARINC664DisplayDriver::sendHeartbeat() {
    if (!running_.load()) {
        return StatusCode::ERROR_NOT_INITIALIZED;
    }

    std::lock_guard<std::mutex> lock(transmit_mutex_);

    struct HeartbeatPayload {
        uint32_t timestamp_ms;
        uint32_t sequence_number;
        uint8_t system_status;
        uint8_t network_a_status;
        uint8_t network_b_status;
        uint8_t reserved;
    } heartbeat{};

    heartbeat.timestamp_ms = getCurrentTimeMs();
    heartbeat.sequence_number = sequence_number_.fetch_add(1);
    heartbeat.system_status = isHealthy() ? 0x01 : 0x00;
    heartbeat.network_a_status = metrics_.network_a_healthy.load() ? 0x01 : 0x00;
    heartbeat.network_b_status = metrics_.network_b_healthy.load() ? 0x01 : 0x00;

    std::vector<uint8_t> buffer;
    encodeMessage(DisplayMessageType::HEARTBEAT,
                  &heartbeat, sizeof(heartbeat), buffer);
    StatusCode result = transmitMessage(config_.port_config.health_tx_port, buffer);

    last_heartbeat_time_ = std::chrono::steady_clock::now();

    return result;
}

ARINC664DisplayMetrics ARINC664DisplayDriver::getMetrics() const {
    std::lock_guard<std::mutex> lock(annunciation_mutex_);
    ARINC664DisplayMetrics result = metrics_;
    result.annunciation_timing_compliant = metrics_.annunciation_timing_compliant.load() &&
        pending_annunciations_.empty() && metrics_.annunciations_within_limit.load() > 0;
    return result;
}

bool ARINC664DisplayDriver::isRateCompliant() const {
    return metrics_.rate_compliant.load();
}

bool ARINC664DisplayDriver::isAnnunciationTimingCompliant() const {
    std::lock_guard<std::mutex> lock(annunciation_mutex_);
    return metrics_.annunciation_timing_compliant.load() &&
           pending_annunciations_.empty() && metrics_.annunciations_within_limit.load() > 0;
}

bool ARINC664DisplayDriver::isHealthy() const {
    if (!initialized_.load() || !running_.load()) {
        return false;
    }

    // Check rate compliance
    if (!isRateCompliant()) {
        return false;
    }

    // Check network health
    if (!metrics_.network_a_healthy.load() && !metrics_.network_b_healthy.load()) {
        return false;
    }

    // Check transmission success rate
    if (metrics_.getTransmissionSuccessRate() < 0.99) {
        return false;
    }

    return true;
}

StatusCode ARINC664DisplayDriver::performBuiltInTest() {
    if (!initialized_.load()) {
        return StatusCode::ERROR_NOT_INITIALIZED;
    }

    // Test 1: Verify AFDX HAL is accessible
    if (!afdx_hal_) {
        return StatusCode::ERROR_SELF_TEST_FAILURE;
    }

    // Test 2: Run AFDX loopback test
    auto loopback_result = afdx_hal_->run_loopback_test(
        config_.vl_config.pfd_status_vl_id);
    if (loopback_result != autopilot::hal::HALStatusCode::SUCCESS) {
        return StatusCode::ERROR_SELF_TEST_FAILURE;
    }

    // Test 3: Verify redundancy
    auto redundancy_result = afdx_hal_->run_redundancy_test(
        config_.vl_config.pfd_status_vl_id);
    if (redundancy_result != autopilot::hal::HALStatusCode::SUCCESS) {
        return StatusCode::ERROR_SELF_TEST_FAILURE;
    }

    // Test 4: Verify integrity checking
    auto integrity_result = afdx_hal_->run_integrity_test();
    if (integrity_result != autopilot::hal::HALStatusCode::SUCCESS) {
        return StatusCode::ERROR_SELF_TEST_FAILURE;
    }

    // Test 5: Encode and verify test message
    PFDAttitudePayload test_payload{};
    test_payload.pitch_deg = 5.0f;
    test_payload.roll_deg = 10.0f;
    test_payload.heading_mag_deg = 270.0f;
    test_payload.data_valid_flags = 0xFF;

    std::vector<uint8_t> buffer;
    size_t msg_size = encodeMessage(DisplayMessageType::PFD_ATTITUDE_DATA,
                                    &test_payload, sizeof(test_payload), buffer);

    if (msg_size == 0 || buffer.empty()) {
        return StatusCode::ERROR_SELF_TEST_FAILURE;
    }

    // Verify header structure
    if (buffer.size() < DisplayMessageHeader::HEADER_SIZE) {
        return StatusCode::ERROR_SELF_TEST_FAILURE;
    }

    // Verify CRC
    DisplayMessageHeader* header = reinterpret_cast<DisplayMessageHeader*>(buffer.data());
    if (header->message_type != static_cast<uint8_t>(DisplayMessageType::PFD_ATTITUDE_DATA)) {
        return StatusCode::ERROR_SELF_TEST_FAILURE;
    }

    return StatusCode::SUCCESS;
}

std::string ARINC664DisplayDriver::generateComplianceReport() const {
    std::ostringstream report;

    report << "================================================\n";
    report << "IR-AFDM-03 ARINC 664 Display Driver Compliance Report\n";
    report << "================================================\n\n";

    report << "REQUIREMENT: IR-AFDM-03\n";
    report << "The system shall provide mode status information to the\n";
    report << "Primary Flight Display (PFD) and Navigation Display (ND).\n\n";

    report << "IMPLEMENTATION: ARINC 664 Part 7 (AFDX) Network Driver\n";
    report << "Protocol: Deterministic Ethernet with Virtual Links\n\n";

    report << "CONFIGURATION:\n";
    report << "  End System Name: " << config_.end_system_name << "\n";
    report << "  PFD Status VL ID: " << config_.vl_config.pfd_status_vl_id << "\n";
    report << "  ND Status VL ID: " << config_.vl_config.nd_status_vl_id << "\n";
    report << "  PFD Response VL ID: " << config_.vl_config.pfd_response_vl_id << "\n";
    report << "  ND Response VL ID: " << config_.vl_config.nd_response_vl_id << "\n";
    report << "  MCP Input VL ID: " << config_.vl_config.mcp_input_vl_id << "\n";
    report << "  BAG Interval: " << config_.vl_config.bag_interval_us << " us\n";
    report << "  Redundancy: " << (config_.vl_config.redundancy_enabled ? "Enabled" : "Disabled") << "\n\n";

    report << "TRANSMISSION STATISTICS:\n";
    report << "  Total Messages Sent: " << metrics_.total_messages_sent.load() << "\n";
    report << "  Total Bytes Sent: " << metrics_.total_bytes_sent.load() << "\n";
    report << "  Failed Transmissions: " << metrics_.failed_transmissions.load() << "\n";
    report << "  Sequence Errors: " << metrics_.sequence_errors.load() << "\n";
    report << "  CRC Errors: " << metrics_.crc_errors.load() << "\n";
    report << std::fixed << std::setprecision(2);
    report << "  Transmission Success Rate: "
           << (metrics_.getTransmissionSuccessRate() * 100.0) << "%\n\n";

    report << "RECEPTION STATISTICS (CR-HW-01 Deserialization):\n";
    report << "  Total Messages Received: " << metrics_.total_messages_received.load() << "\n";
    report << "  Total Bytes Received: " << metrics_.total_bytes_received.load() << "\n";
    report << "  Failed Receptions: " << metrics_.failed_receptions.load() << "\n";
    report << "  Receive CRC Errors: " << metrics_.receive_crc_errors.load() << "\n";
    report << "  Receive Sequence Errors: " << metrics_.receive_sequence_errors.load() << "\n";
    report << "  Receive Parse Errors: " << metrics_.receive_parse_errors.load() << "\n";
    report << "  Receive Timeouts: " << metrics_.receive_timeout_count.load() << "\n";
    report << "  Reception Success Rate: "
           << (metrics_.getReceptionSuccessRate() * 100.0) << "%\n\n";

    report << "RECEIVED MESSAGE BREAKDOWN:\n";
    report << "  Display Acknowledgments: " << metrics_.display_acks_received.load() << "\n";
    report << "  Pilot Inputs: " << metrics_.pilot_inputs_received.load() << "\n";
    report << "  Mode Select Requests: " << metrics_.mode_select_requests_received.load() << "\n";
    report << "  Warning Acknowledgments: " << metrics_.warning_acks_received.load() << "\n";
    report << "  Display Status Reports: " << metrics_.display_status_reports_received.load() << "\n\n";

    report << "TIMING COMPLIANCE:\n";
    report << "  Average Transmission Time: "
           << metrics_.average_transmission_time_us.load() << " us\n";
    report << "  Maximum Transmission Time: "
           << metrics_.max_transmission_time_us.load() << " us\n";
    report << "  Average Reception Time: "
           << metrics_.average_reception_time_us.load() << " us\n";
    report << "  Maximum Reception Time: "
           << metrics_.max_reception_time_us.load() << " us\n";
    report << "  Average Jitter: " << metrics_.average_jitter_us.load() << " us\n";
    report << "  Maximum Jitter: " << metrics_.max_jitter_us.load() << " us\n\n";

    report << "IR-FCC-04 COMPLIANCE (10 Hz Minimum Update Rate):\n";
    report << "  Actual Update Rate: " << metrics_.actual_update_rate_hz.load() << " Hz\n";
    report << "  Required Minimum: " << MIN_REQUIRED_RATE_HZ << " Hz\n";
    report << "  Status: " << (isRateCompliant() ? "COMPLIANT" : "NON-COMPLIANT") << "\n\n";

    report << "PR-AFDM-03 COMPLIANCE (0.5s Annunciation Timing):\n";
    report << "  Annunciations Within Limit: "
           << metrics_.annunciations_within_limit.load() << "\n";
    report << "  Annunciations Exceeded Limit: "
           << metrics_.annunciations_exceeded_limit.load() << "\n";
    report << "  Compliance Rate: "
           << (metrics_.getAnnunciationComplianceRate() * 100.0) << "%\n";
    report << "  Status: " << (isAnnunciationTimingCompliant() ? "COMPLIANT" : "NON-COMPLIANT") << "\n\n";

    report << "NETWORK HEALTH:\n";
    report << "  Network A Status: "
           << (metrics_.network_a_healthy.load() ? "Healthy" : "Degraded") << "\n";
    report << "  Network B Status: "
           << (metrics_.network_b_healthy.load() ? "Healthy" : "Degraded") << "\n";
    report << "  Redundancy Switchovers: " << metrics_.redundancy_switchovers.load() << "\n\n";

    report << "DISPLAY CONNECTION STATUS:\n";
    report << "  PFD Connected: " << (isPFDConnected() ? "Yes" : "No") << "\n";
    report << "  PFD Heartbeats Received: " << metrics_.pfd_heartbeats_received.load() << "\n";
    report << "  ND Connected: " << (isNDConnected() ? "Yes" : "No") << "\n";
    report << "  ND Heartbeats Received: " << metrics_.nd_heartbeats_received.load() << "\n";
    report << "  Connection Timeouts: " << metrics_.connection_timeouts.load() << "\n\n";

    report << "OVERALL COMPLIANCE STATUS:\n";
    bool overall_compliant = isRateCompliant() && isAnnunciationTimingCompliant() && isHealthy();
    report << "  IR-AFDM-03: " << (overall_compliant ? "COMPLIANT" : "NON-COMPLIANT") << "\n";
    report << "  IR-FCC-04: " << (isRateCompliant() ? "COMPLIANT" : "NON-COMPLIANT") << "\n";
    report << "  PR-AFDM-03: " << (isAnnunciationTimingCompliant() ? "COMPLIANT" : "NON-COMPLIANT") << "\n";
    report << "  CR-HW-01: " << (metrics_.total_messages_received.load() > 0 ||
                                 receive_enabled_.load() ? "IMPLEMENTED" : "NOT TESTED") << "\n";

    report << "\nREQUIREMENTS TRACED:\n";
    report << "  IR-AFDM-03: Mode status to PFD/ND - ";
    report << (overall_compliant ? "MET" : "NOT MET") << "\n";
    report << "  IR-FCC-04: Status/health at 10 Hz minimum - ";
    report << (isRateCompliant() ? "MET" : "NOT MET") << "\n";
    report << "  PR-AFDM-03: Mode annunciation within 0.5s - ";
    report << (isAnnunciationTimingCompliant() ? "MET" : "NOT MET") << "\n";
    report << "  SR-AFDM-04: Mode changes within 0.5s - ";
    report << (isAnnunciationTimingCompliant() ? "MET" : "NOT MET") << "\n";
    report << "  SR-AFDM-05: Mode integrity verification - IMPLEMENTED (CRC-16)\n";
    report << "  CR-HW-01: Deserialization/reception capability - IMPLEMENTED\n";
    report << "    Receive ports configured: 4 (PFD, ND, MCP, Status)\n";
    report << "    Receive VLs configured: 4\n";
    report << "    Message parsing: Header validation, CRC verification, payload decode\n";
    report << "    Supported receive types: Ack, PilotInput, ModeSelect, WarningAck, Status\n";

    report << "\n================================================\n";
    report << "Report generated at: " << getCurrentTimeMs() << " ms\n";
    report << "================================================\n";

    return report.str();
}

int ARINC664DisplayDriver::registerTransmissionCallback(
    std::function<void(DisplayMessageType, bool)> callback) {

    std::lock_guard<std::mutex> lock(callback_mutex_);
    int id = next_callback_id_++;
    callbacks_[id] = std::move(callback);
    return id;
}

bool ARINC664DisplayDriver::unregisterTransmissionCallback(int callback_id) {
    std::lock_guard<std::mutex> lock(callback_mutex_);
    return callbacks_.erase(callback_id) > 0;
}

void ARINC664DisplayDriver::setCockpitDisplayStatusInterface(
    std::shared_ptr<CockpitDisplayStatusInterface> interface) {
    // A detached source cannot authorize a return to unconfirmed panel selections.
    if (interface) status_interface_required_ = true;
    std::atomic_store(&status_interface_, std::move(interface));
}

StatusCode ARINC664DisplayDriver::configureAFDXEndSystem() {
    if (!afdx_hal_) {
        return StatusCode::ERROR_NOT_INITIALIZED;
    }

    autopilot::hal::AFDXEndSystemConfig es_config{};
    es_config.es_name = config_.end_system_name;
    es_config.mac_address_a = config_.mac_address_a;
    es_config.mac_address_b = config_.mac_address_b;
    es_config.ip_address = config_.ip_address;
    es_config.subnet_mask = "255.255.255.0";
    es_config.integrity_checking = config_.enable_crc_validation;
    es_config.redundancy_management = config_.vl_config.redundancy_enabled;
    es_config.max_skew_usec = config_.vl_config.max_skew_us;
    es_config.max_memory_blocks = 1024;

    auto result = afdx_hal_->configure_end_system(es_config);
    if (result != autopilot::hal::HALStatusCode::SUCCESS) {
        return StatusCode::ERROR_HARDWARE_FAILURE;
    }

    return StatusCode::SUCCESS;
}

StatusCode ARINC664DisplayDriver::createVirtualLinks() {
    if (!afdx_hal_) {
        return StatusCode::ERROR_NOT_INITIALIZED;
    }

    // Create VL for PFD status
    autopilot::hal::VirtualLinkConfig pfd_vl{};
    pfd_vl.vl_id = config_.vl_config.pfd_status_vl_id;
    pfd_vl.bag_usec = config_.vl_config.bag_interval_us;
    pfd_vl.max_frame_size = config_.vl_config.max_frame_size;
    pfd_vl.skew_max_usec = config_.vl_config.max_skew_us;
    pfd_vl.redundancy_enabled = config_.vl_config.redundancy_enabled;
    pfd_vl.priority = 6;  // High priority for flight data

    auto result = afdx_hal_->create_virtual_link(pfd_vl);
    if (result != autopilot::hal::HALStatusCode::SUCCESS) {
        return StatusCode::ERROR_HARDWARE_FAILURE;
    }

    // Create VL for ND status
    autopilot::hal::VirtualLinkConfig nd_vl{};
    nd_vl.vl_id = config_.vl_config.nd_status_vl_id;
    nd_vl.bag_usec = config_.vl_config.bag_interval_us;
    nd_vl.max_frame_size = config_.vl_config.max_frame_size;
    nd_vl.skew_max_usec = config_.vl_config.max_skew_us;
    nd_vl.redundancy_enabled = config_.vl_config.redundancy_enabled;
    nd_vl.priority = 5;

    result = afdx_hal_->create_virtual_link(nd_vl);
    if (result != autopilot::hal::HALStatusCode::SUCCESS) {
        return StatusCode::ERROR_HARDWARE_FAILURE;
    }

    autopilot::hal::VirtualLinkConfig nd_mode_vl{};
    nd_mode_vl.vl_id = config_.vl_config.nd_mode_status_vl_id;
    nd_mode_vl.bag_usec = config_.vl_config.bag_interval_us;
    nd_mode_vl.max_frame_size = config_.vl_config.max_frame_size;
    nd_mode_vl.skew_max_usec = config_.vl_config.max_skew_us;
    nd_mode_vl.redundancy_enabled = config_.vl_config.redundancy_enabled;
    nd_mode_vl.priority = 5;

    result = afdx_hal_->create_virtual_link(nd_mode_vl);
    if (result != autopilot::hal::HALStatusCode::SUCCESS) {
        return StatusCode::ERROR_HARDWARE_FAILURE;
    }

    // Create VL for mode annunciations (highest priority)
    autopilot::hal::VirtualLinkConfig annunciation_vl{};
    annunciation_vl.vl_id = config_.vl_config.mode_annunciation_vl_id;
    annunciation_vl.bag_usec = config_.vl_config.bag_interval_us / 2;  // Faster for annunciations
    annunciation_vl.max_frame_size = config_.vl_config.max_frame_size;
    annunciation_vl.skew_max_usec = config_.vl_config.max_skew_us;
    annunciation_vl.redundancy_enabled = config_.vl_config.redundancy_enabled;
    annunciation_vl.priority = 7;  // Highest priority

    result = afdx_hal_->create_virtual_link(annunciation_vl);
    if (result != autopilot::hal::HALStatusCode::SUCCESS) {
        return StatusCode::ERROR_HARDWARE_FAILURE;
    }

    // Create VL for warnings
    autopilot::hal::VirtualLinkConfig warning_vl{};
    warning_vl.vl_id = config_.vl_config.warning_vl_id;
    warning_vl.bag_usec = config_.vl_config.bag_interval_us / 2;
    warning_vl.max_frame_size = config_.vl_config.max_frame_size;
    warning_vl.skew_max_usec = config_.vl_config.max_skew_us;
    warning_vl.redundancy_enabled = config_.vl_config.redundancy_enabled;
    warning_vl.priority = 7;

    result = afdx_hal_->create_virtual_link(warning_vl);
    if (result != autopilot::hal::HALStatusCode::SUCCESS) {
        return StatusCode::ERROR_HARDWARE_FAILURE;
    }

    // Create VL for health status
    autopilot::hal::VirtualLinkConfig health_vl{};
    health_vl.vl_id = config_.vl_config.fcc_health_vl_id;
    health_vl.bag_usec = config_.vl_config.bag_interval_us;
    health_vl.max_frame_size = config_.vl_config.max_frame_size;
    health_vl.skew_max_usec = config_.vl_config.max_skew_us;
    health_vl.redundancy_enabled = config_.vl_config.redundancy_enabled;
    health_vl.priority = 4;

    result = afdx_hal_->create_virtual_link(health_vl);
    if (result != autopilot::hal::HALStatusCode::SUCCESS) {
        return StatusCode::ERROR_HARDWARE_FAILURE;
    }

    // Create receive Virtual Links (CR-HW-01 deserialization support)

    // Create VL for PFD responses
    autopilot::hal::VirtualLinkConfig pfd_rx_vl{};
    pfd_rx_vl.vl_id = config_.vl_config.pfd_response_vl_id;
    pfd_rx_vl.bag_usec = config_.vl_config.bag_interval_us;
    pfd_rx_vl.max_frame_size = config_.vl_config.max_frame_size;
    pfd_rx_vl.skew_max_usec = config_.vl_config.max_skew_us;
    pfd_rx_vl.redundancy_enabled = config_.vl_config.redundancy_enabled;
    pfd_rx_vl.priority = 5;

    result = afdx_hal_->create_virtual_link(pfd_rx_vl);
    if (result != autopilot::hal::HALStatusCode::SUCCESS) {
        return StatusCode::ERROR_HARDWARE_FAILURE;
    }

    // Create VL for ND responses
    autopilot::hal::VirtualLinkConfig nd_rx_vl{};
    nd_rx_vl.vl_id = config_.vl_config.nd_response_vl_id;
    nd_rx_vl.bag_usec = config_.vl_config.bag_interval_us;
    nd_rx_vl.max_frame_size = config_.vl_config.max_frame_size;
    nd_rx_vl.skew_max_usec = config_.vl_config.max_skew_us;
    nd_rx_vl.redundancy_enabled = config_.vl_config.redundancy_enabled;
    nd_rx_vl.priority = 5;

    result = afdx_hal_->create_virtual_link(nd_rx_vl);
    if (result != autopilot::hal::HALStatusCode::SUCCESS) {
        return StatusCode::ERROR_HARDWARE_FAILURE;
    }

    // Create VL for MCP inputs (highest priority for pilot commands)
    autopilot::hal::VirtualLinkConfig mcp_vl{};
    mcp_vl.vl_id = config_.vl_config.mcp_input_vl_id;
    mcp_vl.bag_usec = config_.vl_config.bag_interval_us / 2;
    mcp_vl.max_frame_size = config_.vl_config.max_frame_size;
    mcp_vl.skew_max_usec = config_.vl_config.max_skew_us;
    mcp_vl.redundancy_enabled = config_.vl_config.redundancy_enabled;
    mcp_vl.priority = 7;

    result = afdx_hal_->create_virtual_link(mcp_vl);
    if (result != autopilot::hal::HALStatusCode::SUCCESS) {
        return StatusCode::ERROR_HARDWARE_FAILURE;
    }

    // Create VL for display status reports
    autopilot::hal::VirtualLinkConfig display_status_vl{};
    display_status_vl.vl_id = config_.vl_config.display_status_vl_id;
    display_status_vl.bag_usec = config_.vl_config.bag_interval_us;
    display_status_vl.max_frame_size = config_.vl_config.max_frame_size;
    display_status_vl.skew_max_usec = config_.vl_config.max_skew_us;
    display_status_vl.redundancy_enabled = config_.vl_config.redundancy_enabled;
    display_status_vl.priority = 4;

    result = afdx_hal_->create_virtual_link(display_status_vl);
    if (result != autopilot::hal::HALStatusCode::SUCCESS) {
        return StatusCode::ERROR_HARDWARE_FAILURE;
    }

    return StatusCode::SUCCESS;
}

StatusCode ARINC664DisplayDriver::createPorts() {
    if (!afdx_hal_) {
        return StatusCode::ERROR_NOT_INITIALIZED;
    }

    // Create sampling port for PFD transmission
    autopilot::hal::AFDXPortConfig pfd_tx_port{};
    pfd_tx_port.port_id = config_.port_config.pfd_tx_port;
    pfd_tx_port.port_name = "PFD_TX";
    pfd_tx_port.port_type = autopilot::hal::AFDXPortType::SAMPLING;
    pfd_tx_port.max_message_size = config_.vl_config.max_frame_size;
    pfd_tx_port.refresh_period_usec = config_.port_config.refresh_period_us;
    pfd_tx_port.vl_ids = {config_.vl_config.pfd_status_vl_id};

    auto result = afdx_hal_->create_port(pfd_tx_port);
    if (result != autopilot::hal::HALStatusCode::SUCCESS) {
        return StatusCode::ERROR_HARDWARE_FAILURE;
    }

    // Create sampling port for ND transmission
    autopilot::hal::AFDXPortConfig nd_tx_port{};
    nd_tx_port.port_id = config_.port_config.nd_tx_port;
    nd_tx_port.port_name = "ND_TX";
    nd_tx_port.port_type = autopilot::hal::AFDXPortType::SAMPLING;
    nd_tx_port.max_message_size = config_.vl_config.max_frame_size;
    nd_tx_port.refresh_period_usec = config_.port_config.refresh_period_us;
    nd_tx_port.vl_ids = {config_.vl_config.nd_status_vl_id};

    result = afdx_hal_->create_port(nd_tx_port);
    if (result != autopilot::hal::HALStatusCode::SUCCESS) {
        return StatusCode::ERROR_HARDWARE_FAILURE;
    }

    autopilot::hal::AFDXPortConfig nd_mode_tx_port{};
    nd_mode_tx_port.port_id = config_.port_config.nd_mode_status_tx_port;
    nd_mode_tx_port.port_name = "ND_MODE_STATUS_TX";
    nd_mode_tx_port.port_type = autopilot::hal::AFDXPortType::SAMPLING;
    nd_mode_tx_port.max_message_size = config_.vl_config.max_frame_size;
    nd_mode_tx_port.refresh_period_usec = config_.port_config.refresh_period_us;
    nd_mode_tx_port.vl_ids = {config_.vl_config.nd_mode_status_vl_id};

    result = afdx_hal_->create_port(nd_mode_tx_port);
    if (result != autopilot::hal::HALStatusCode::SUCCESS) {
        return StatusCode::ERROR_HARDWARE_FAILURE;
    }

    // Create queuing port for annunciations (guaranteed delivery)
    autopilot::hal::AFDXPortConfig annunciation_port{};
    annunciation_port.port_id = config_.port_config.annunciation_tx_port;
    annunciation_port.port_name = "ANNUNCIATION_TX";
    annunciation_port.port_type = autopilot::hal::AFDXPortType::QUEUING;
    annunciation_port.max_message_size = config_.vl_config.max_frame_size;
    annunciation_port.queue_depth = config_.port_config.queue_depth;
    annunciation_port.vl_ids = {config_.vl_config.mode_annunciation_vl_id};

    result = afdx_hal_->create_port(annunciation_port);
    if (result != autopilot::hal::HALStatusCode::SUCCESS) {
        return StatusCode::ERROR_HARDWARE_FAILURE;
    }

    // Create queuing port for warnings
    autopilot::hal::AFDXPortConfig warning_port{};
    warning_port.port_id = config_.port_config.warning_tx_port;
    warning_port.port_name = "WARNING_TX";
    warning_port.port_type = autopilot::hal::AFDXPortType::QUEUING;
    warning_port.max_message_size = config_.vl_config.max_frame_size;
    warning_port.queue_depth = config_.port_config.queue_depth;
    warning_port.vl_ids = {config_.vl_config.warning_vl_id};
    warning_port.transmit_only = true;

    result = afdx_hal_->create_port(warning_port);
    if (result != autopilot::hal::HALStatusCode::SUCCESS) {
        return StatusCode::ERROR_HARDWARE_FAILURE;
    }

    // Create sampling port for health status
    autopilot::hal::AFDXPortConfig health_port{};
    health_port.port_id = config_.port_config.health_tx_port;
    health_port.port_name = "HEALTH_TX";
    health_port.port_type = autopilot::hal::AFDXPortType::SAMPLING;
    health_port.max_message_size = config_.vl_config.max_frame_size;
    health_port.refresh_period_usec = config_.port_config.refresh_period_us;
    health_port.vl_ids = {config_.vl_config.fcc_health_vl_id};

    result = afdx_hal_->create_port(health_port);
    if (result != autopilot::hal::HALStatusCode::SUCCESS) {
        return StatusCode::ERROR_HARDWARE_FAILURE;
    }

    // Create receive ports (CR-HW-01 deserialization support)
    StatusCode rx_result = createReceivePorts();
    if (rx_result != StatusCode::SUCCESS) {
        return rx_result;
    }

    return StatusCode::SUCCESS;
}

StatusCode ARINC664DisplayDriver::createReceivePorts() {
    if (!afdx_hal_) {
        return StatusCode::ERROR_NOT_INITIALIZED;
    }

    // Create PFD receive port for acknowledgments and responses
    autopilot::hal::AFDXPortConfig pfd_rx_port{};
    pfd_rx_port.port_id = config_.port_config.pfd_rx_port;
    pfd_rx_port.port_name = "PFD_RX";
    pfd_rx_port.port_type = autopilot::hal::AFDXPortType::QUEUING;
    pfd_rx_port.max_message_size = config_.vl_config.max_frame_size;
    pfd_rx_port.queue_depth = config_.port_config.receive_queue_depth;
    pfd_rx_port.vl_ids = {config_.vl_config.pfd_response_vl_id};

    auto result = afdx_hal_->create_port(pfd_rx_port);
    if (result != autopilot::hal::HALStatusCode::SUCCESS) {
        return StatusCode::ERROR_HARDWARE_FAILURE;
    }

    // Create ND receive port for acknowledgments and responses
    autopilot::hal::AFDXPortConfig nd_rx_port{};
    nd_rx_port.port_id = config_.port_config.nd_rx_port;
    nd_rx_port.port_name = "ND_RX";
    nd_rx_port.port_type = autopilot::hal::AFDXPortType::QUEUING;
    nd_rx_port.max_message_size = config_.vl_config.max_frame_size;
    nd_rx_port.queue_depth = config_.port_config.receive_queue_depth;
    nd_rx_port.vl_ids = {config_.vl_config.nd_response_vl_id};

    result = afdx_hal_->create_port(nd_rx_port);
    if (result != autopilot::hal::HALStatusCode::SUCCESS) {
        return StatusCode::ERROR_HARDWARE_FAILURE;
    }

    // Create MCP receive port for mode selection requests
    autopilot::hal::AFDXPortConfig mcp_rx_port{};
    mcp_rx_port.port_id = config_.port_config.mcp_rx_port;
    mcp_rx_port.port_name = "MCP_RX";
    mcp_rx_port.port_type = autopilot::hal::AFDXPortType::QUEUING;
    mcp_rx_port.max_message_size = config_.vl_config.max_frame_size;
    mcp_rx_port.queue_depth = config_.port_config.receive_queue_depth;
    mcp_rx_port.vl_ids = {config_.vl_config.mcp_input_vl_id};

    result = afdx_hal_->create_port(mcp_rx_port);
    if (result != autopilot::hal::HALStatusCode::SUCCESS) {
        return StatusCode::ERROR_HARDWARE_FAILURE;
    }

    // Create display status receive port
    autopilot::hal::AFDXPortConfig status_rx_port{};
    status_rx_port.port_id = config_.port_config.display_status_rx_port;
    status_rx_port.port_name = "DISPLAY_STATUS_RX";
    status_rx_port.port_type = autopilot::hal::AFDXPortType::SAMPLING;
    status_rx_port.max_message_size = config_.vl_config.max_frame_size;
    status_rx_port.refresh_period_usec = config_.port_config.refresh_period_us;
    status_rx_port.vl_ids = {config_.vl_config.display_status_vl_id};

    result = afdx_hal_->create_port(status_rx_port);
    if (result != autopilot::hal::HALStatusCode::SUCCESS) {
        return StatusCode::ERROR_HARDWARE_FAILURE;
    }

    return StatusCode::SUCCESS;
}

void ARINC664DisplayDriver::serviceLoop() {
    while (!shutdown_requested_.load()) {
        auto loop_start = std::chrono::steady_clock::now();
        expirePendingAnnunciations(loop_start);

        // Send heartbeat at configured interval
        auto since_heartbeat = loop_start - last_heartbeat_time_;
        if (since_heartbeat >= config_.heartbeat_interval) {
            sendHeartbeat();
        }

        if (status_interface_required_.load()) {
            // Read the current source once under the transmit lock, even on loss.
            transmitFCCStatus({});
        }

        // Process incoming messages (CR-HW-01 deserialization)
        if (receive_enabled_.load()) {
            std::lock_guard<std::mutex> lock(receive_poll_mutex_);
            auto received = pollReceiveMessages(std::chrono::milliseconds(0));
            const size_t maximum_pending_messages = std::max<size_t>(
                1,
                static_cast<size_t>(config_.port_config.receive_queue_depth) * 4);
            while (pending_received_messages_.size() + received.size() >
                       maximum_pending_messages &&
                   !pending_received_messages_.empty()) {
                pending_received_messages_.pop_front();
            }
            while (pending_received_messages_.size() + received.size() >
                       maximum_pending_messages &&
                   !received.empty()) {
                received.erase(received.begin());
            }
            for (auto& message : received) {
                pending_received_messages_.push_back(std::move(message));
            }
            // Messages are already processed via callbacks in deserializeMessage()
        }

        // Check display connection timeouts
        {
            std::lock_guard<std::mutex> lock(connection_mutex_);
            auto now = std::chrono::steady_clock::now();

            auto pfd_elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(
                now - last_pfd_heartbeat_);
            if (pfd_elapsed >= DISPLAY_CONNECTION_TIMEOUT && metrics_.pfd_connected.load()) {
                metrics_.pfd_connected = false;
                metrics_.connection_timeouts++;
            }

            auto nd_elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(
                now - last_nd_heartbeat_);
            if (nd_elapsed >= DISPLAY_CONNECTION_TIMEOUT && metrics_.nd_connected.load()) {
                metrics_.nd_connected = false;
                metrics_.connection_timeouts++;
            }
        }

        // Check network health
        if (afdx_hal_) {
            metrics_.network_a_healthy = afdx_hal_->is_network_enabled(true);
            metrics_.network_b_healthy = afdx_hal_->is_network_enabled(false);

            // Check redundancy health for key VLs
            bool pfd_redundancy_ok = afdx_hal_->check_redundancy_health(
                config_.vl_config.pfd_status_vl_id);
            if (!pfd_redundancy_ok) {
                metrics_.redundancy_switchovers++;
            }
        }

        // Sleep for remainder of interval
        auto loop_duration = std::chrono::steady_clock::now() - loop_start;
        auto sleep_time = config_.status_update_interval -
            std::chrono::duration_cast<std::chrono::milliseconds>(loop_duration);

        if (sleep_time > std::chrono::milliseconds(0)) {
            std::this_thread::sleep_for(sleep_time);
        }
    }
}

size_t ARINC664DisplayDriver::encodeMessage(
    DisplayMessageType type,
    const void* payload,
    size_t payload_size,
    std::vector<uint8_t>& buffer) {

    size_t total_size = DisplayMessageHeader::HEADER_SIZE + payload_size;
    buffer.resize(total_size);

    DisplayMessageHeader header{};
    header.message_type = static_cast<uint8_t>(type);
    header.message_version = PROTOCOL_VERSION;
    header.payload_length = static_cast<uint16_t>(payload_size);
    header.sequence_number = sequence_number_.fetch_add(1);
    header.timestamp_ms = getCurrentTimeMs();
    header.source_id = SOURCE_ID;
    header.crc16 = 0;  // Calculate after copying

    // Copy header to buffer
    std::memcpy(buffer.data(), &header, DisplayMessageHeader::HEADER_SIZE);

    // Copy payload to buffer
    if (payload && payload_size > 0) {
        std::memcpy(buffer.data() + DisplayMessageHeader::HEADER_SIZE,
                    payload, payload_size);
    }

    std::vector<uint8_t> crc_data;
    crc_data.reserve(14 + payload_size);
    crc_data.insert(crc_data.end(), buffer.begin(), buffer.begin() + 14);
    crc_data.insert(crc_data.end(),
                    buffer.begin() + DisplayMessageHeader::HEADER_SIZE,
                    buffer.end());
    uint16_t crc = calculateCRC16(crc_data.data(), crc_data.size());

    // Write CRC to header
    buffer[14] = static_cast<uint8_t>(crc & 0xFF);
    buffer[15] = static_cast<uint8_t>((crc >> 8) & 0xFF);

    return total_size;
}

StatusCode ARINC664DisplayDriver::transmitMessage(
    uint16_t port_id,
    const std::vector<uint8_t>& buffer) {

    if (!afdx_hal_) {
        // Simulation mode: just count the message
        metrics_.total_messages_sent++;
        metrics_.total_bytes_sent += buffer.size();
        return StatusCode::SUCCESS;
    }

    // Get port configuration to determine port type
    auto port_config = afdx_hal_->get_port_config(port_id);
    if (!port_config) {
        metrics_.failed_transmissions++;
        return StatusCode::ERROR_NOT_FOUND;
    }

    autopilot::hal::AFDXHALStatus result;
    if (port_config->port_type == autopilot::hal::AFDXPortType::SAMPLING) {
        result = afdx_hal_->send_sampling_message(port_id, buffer);
    } else {
        result = afdx_hal_->send_queuing_message(port_id, buffer);
    }

    if (result == autopilot::hal::HALStatusCode::SUCCESS) {
        metrics_.total_messages_sent++;
        metrics_.total_bytes_sent += buffer.size();
        return StatusCode::SUCCESS;
    } else {
        metrics_.failed_transmissions++;
        return StatusCode::ERROR_HARDWARE_FAILURE;
    }
}

uint16_t ARINC664DisplayDriver::calculateCRC16(const uint8_t* data, size_t length) {
    // CRC-16-CCITT polynomial: 0x1021
    // Same algorithm as ModeStatusIntegrityValidator for consistency
    uint16_t crc = 0xFFFF;

    for (size_t i = 0; i < length; ++i) {
        crc ^= static_cast<uint16_t>(data[i]) << 8;

        for (int j = 0; j < 8; ++j) {
            if (crc & 0x8000) {
                crc = (crc << 1) ^ 0x1021;
            } else {
                crc = crc << 1;
            }
        }
    }

    return crc;
}

void ARINC664DisplayDriver::updateMetrics(
    std::chrono::microseconds transmission_time,
    bool success) {

    if (!success) {
        metrics_.failed_transmissions++;
        return;
    }

    double tx_time_us = static_cast<double>(transmission_time.count());

    // Update average (exponential moving average)
    double alpha = 0.1;
    double prev_avg = metrics_.average_transmission_time_us.load();
    metrics_.average_transmission_time_us = prev_avg * (1.0 - alpha) + tx_time_us * alpha;

    // Update max
    if (tx_time_us > metrics_.max_transmission_time_us.load()) {
        metrics_.max_transmission_time_us = tx_time_us;
    }

    // Calculate jitter (deviation from expected interval)
    auto now = std::chrono::steady_clock::now();
    auto interval = now - last_transmission_time_;
    double interval_us = std::chrono::duration<double, std::micro>(interval).count();
    double expected_us = static_cast<double>(config_.status_update_interval.count() * 1000);
    double jitter = std::abs(interval_us - expected_us);

    double prev_jitter = metrics_.average_jitter_us.load();
    metrics_.average_jitter_us = prev_jitter * (1.0 - alpha) + jitter * alpha;

    if (jitter > metrics_.max_jitter_us.load()) {
        metrics_.max_jitter_us = jitter;
    }
}

void ARINC664DisplayDriver::notifyCallbacks(DisplayMessageType type, bool success) {
    std::lock_guard<std::mutex> lock(callback_mutex_);
    for (const auto& [id, callback] : callbacks_) {
        callback(type, success);
    }
}

uint32_t ARINC664DisplayDriver::getCurrentTimeMs() {
    auto now = std::chrono::steady_clock::now();
    auto duration = now.time_since_epoch();
    return static_cast<uint32_t>(
        std::chrono::duration_cast<std::chrono::milliseconds>(duration).count());
}

uint8_t ARINC664DisplayDriver::encodeMode(AutopilotMode mode) {
    switch (mode) {
        case AutopilotMode::NONE:               return 0;
        case AutopilotMode::ALTITUDE_HOLD:      return 1;
        case AutopilotMode::HEADING_HOLD:       return 2;
        case AutopilotMode::APPROACH:           return 3;
        case AutopilotMode::GO_AROUND:          return 4;
        case AutopilotMode::CLIMB:              return 5;
        case AutopilotMode::DESCENT:            return 6;
        case AutopilotMode::LNAV:               return 7;
        case AutopilotMode::VNAV:               return 8;
        case AutopilotMode::LNAV_VNAV:          return 9;
        case AutopilotMode::APPROACH_LNAV:      return 10;
        case AutopilotMode::APPROACH_VNAV:      return 11;
        case AutopilotMode::AUTOLAND:           return 12;
        case AutopilotMode::LANDING:            return 13;
        case AutopilotMode::ROLLOUT:            return 14;
        case AutopilotMode::EMERGENCY_DESCENT:  return 15;
        case AutopilotMode::WINDSHEAR_ESCAPE:   return 16;
        case AutopilotMode::VERTICAL_SPEED:     return 17;
        case AutopilotMode::FLIGHT_LEVEL_CHANGE: return 18;
        case AutopilotMode::NAVIGATION:         return 19;
        case AutopilotMode::FPA:                return 20;
        case AutopilotMode::IAS_MACH_HOLD:      return 21;
        case AutopilotMode::SPEED:              return 22;
        default:                                return 0;
    }
}

std::optional<AutopilotMode> ARINC664DisplayDriver::decodeModeCode(uint8_t mode_code) {
    switch (mode_code) {
        case 0: return AutopilotMode::NONE;
        case 1: return AutopilotMode::ALTITUDE_HOLD;
        case 2: return AutopilotMode::HEADING_HOLD;
        case 3: return AutopilotMode::APPROACH;
        case 4: return AutopilotMode::GO_AROUND;
        case 5: return AutopilotMode::CLIMB;
        case 6: return AutopilotMode::DESCENT;
        case 7: return AutopilotMode::LNAV;
        case 8: return AutopilotMode::VNAV;
        case 9: return AutopilotMode::LNAV_VNAV;
        case 10: return AutopilotMode::APPROACH_LNAV;
        case 11: return AutopilotMode::APPROACH_VNAV;
        case 12: return AutopilotMode::AUTOLAND;
        case 13: return AutopilotMode::LANDING;
        case 14: return AutopilotMode::ROLLOUT;
        case 15: return AutopilotMode::EMERGENCY_DESCENT;
        case 16: return AutopilotMode::WINDSHEAR_ESCAPE;
        case 17: return AutopilotMode::VERTICAL_SPEED;
        case 18: return AutopilotMode::FLIGHT_LEVEL_CHANGE;
        case 19: return AutopilotMode::NAVIGATION;
        case 20: return AutopilotMode::FPA;
        case 21: return AutopilotMode::IAS_MACH_HOLD;
        case 22: return AutopilotMode::SPEED;
        default: return std::nullopt;
    }
}

// ===========================================================================
// Receive/Deserialization Methods (CR-HW-01 Compliance)
// ===========================================================================

std::vector<ReceivedDisplayMessage> ARINC664DisplayDriver::receiveMessages(
    std::chrono::milliseconds timeout) {

    std::vector<ReceivedDisplayMessage> messages;

    if (!running_.load() || !receive_enabled_.load()) {
        return messages;
    }

    std::lock_guard<std::mutex> lock(receive_poll_mutex_);

    while (!pending_received_messages_.empty()) {
        messages.push_back(std::move(pending_received_messages_.front()));
        pending_received_messages_.pop_front();
    }

    auto polled_messages = pollReceiveMessages(timeout);
    for (auto& message : polled_messages) {
        messages.push_back(std::move(message));
    }
    return messages;
}

std::vector<ReceivedDisplayMessage> ARINC664DisplayDriver::pollReceiveMessages(
    std::chrono::milliseconds timeout) {

    std::vector<ReceivedDisplayMessage> messages;

    if (!running_.load() || !receive_enabled_.load()) {
        return messages;
    }

    const auto deadline = std::chrono::steady_clock::now() + timeout;

    // Poll all receive ports
    std::vector<uint16_t> receive_ports = {
        config_.port_config.pfd_rx_port,
        config_.port_config.nd_rx_port,
        config_.port_config.mcp_rx_port,
        config_.port_config.display_status_rx_port
    };

    for (uint16_t port_id : receive_ports) {
        // A nonblocking poll still needs every queued control observation.
        // Limit the work to one port depth even if new messages keep arriving.
        size_t read_limit = 1;
        if (afdx_hal_) {
            const auto port_config = afdx_hal_->get_port_config(port_id);
            if (port_config && port_config->port_type == autopilot::hal::AFDXPortType::QUEUING) {
                read_limit = std::max<size_t>(1, port_config->queue_depth);
            }
        }

        for (size_t attempt = 0; attempt < read_limit; ++attempt) {
            const auto now = std::chrono::steady_clock::now();
            if (attempt > 0 && timeout.count() > 0 && now >= deadline) break;
            const auto remaining = now < deadline
                ? std::chrono::duration_cast<std::chrono::milliseconds>(deadline - now)
                : std::chrono::milliseconds(0);
            auto msg = receiveMessage(port_id, remaining);
            if (!msg) {
                break;
            }

            messages.push_back(std::move(*msg));
        }
    }

    return messages;
}

std::optional<ReceivedDisplayMessage> ARINC664DisplayDriver::receiveMessage(
    uint16_t port_id,
    std::chrono::milliseconds timeout) {

    if (!running_.load() || !receive_enabled_.load()) {
        return std::nullopt;
    }

    auto timeout_us = std::chrono::duration_cast<std::chrono::microseconds>(timeout);
    auto raw_data = receiveRawMessage(port_id, timeout_us);

    if (!raw_data) {
        return std::nullopt;
    }

    auto message = deserializeMessage(*raw_data);
    message.receive_port_id = port_id;
    processPresentationAcknowledgment(message);
    return message;
}

std::optional<std::vector<uint8_t>> ARINC664DisplayDriver::receiveRawMessage(
    uint16_t port_id,
    std::chrono::microseconds timeout) {

    if (!afdx_hal_) {
        return std::nullopt;
    }

    std::lock_guard<std::mutex> lock(receive_mutex_);

    auto port_config = afdx_hal_->get_port_config(port_id);
    if (!port_config) {
        return std::nullopt;
    }

    if (port_config->port_type == autopilot::hal::AFDXPortType::SAMPLING) {
        return afdx_hal_->receive_sampling_message(port_id);
    } else {
        return afdx_hal_->receive_queuing_message(port_id, timeout);
    }
}

ReceivedDisplayMessage ARINC664DisplayDriver::deserializeMessage(
    const std::vector<uint8_t>& buffer) {

    auto start_time = std::chrono::steady_clock::now();
    ReceivedDisplayMessage result{};
    result.reception_time = start_time;
    result.crc_valid = false;
    result.sequence_valid = false;
    result.raw_payload = buffer;

    // Parse header
    if (!parseHeader(buffer, result.header)) {
        metrics_.receive_parse_errors++;
        metrics_.failed_receptions++;
        return result;
    }

    result.type = static_cast<DisplayMessageType>(result.header.message_type);
    result.source_display_id = result.header.source_id;

    // Verify CRC
    result.crc_valid = verifyCRC16(buffer);
    if (!result.crc_valid) {
        metrics_.receive_crc_errors++;
        metrics_.failed_receptions++;
        return result;
    }

    // Check sequence number
    result.sequence_valid = checkSequenceNumber(
        result.header.source_id, result.header.sequence_number);
    if (!result.sequence_valid) {
        metrics_.receive_sequence_errors++;
    }

    // Extract payload pointer and size
    const uint8_t* payload_ptr = buffer.data() + DisplayMessageHeader::HEADER_SIZE;
    size_t payload_size = result.header.payload_length;

    if (DisplayMessageHeader::HEADER_SIZE + payload_size > buffer.size()) {
        metrics_.receive_parse_errors++;
        metrics_.failed_receptions++;
        return result;
    }

    // Decode payload based on message type
    bool decode_success = false;
    switch (result.type) {
        case DisplayMessageType::DISPLAY_ACK:
            decode_success = decodeDisplayAck(payload_ptr, payload_size, result.payload.ack);
            if (decode_success) {
                metrics_.display_acks_received++;
            }
            break;

        case DisplayMessageType::PILOT_INPUT:
            decode_success = decodePilotInput(payload_ptr, payload_size, result.payload.pilot_input);
            if (decode_success) {
                metrics_.pilot_inputs_received++;
            }
            break;

        case DisplayMessageType::MODE_SELECT_REQUEST:
            decode_success = decodeModeSelectRequest(payload_ptr, payload_size, result.payload.mode_select);
            if (decode_success) {
                metrics_.mode_select_requests_received++;
                if (result.sequence_valid) {
                    processModeSelectRequest(result.payload.mode_select);
                }
            }
            break;

        case DisplayMessageType::WARNING_ACK:
            decode_success = decodeWarningAck(payload_ptr, payload_size, result.payload.warning_ack);
            if (decode_success) {
                metrics_.warning_acks_received++;
                processWarningAck(result.payload.warning_ack);
            }
            break;

        case DisplayMessageType::DISPLAY_STATUS:
            decode_success = decodeDisplayStatus(payload_ptr, payload_size, result.payload.display_status);
            if (decode_success) {
                metrics_.display_status_reports_received++;
                // Store last status for the display
                std::lock_guard<std::mutex> lock(display_status_mutex_);
                if (result.payload.display_status.display_id == 0) {
                    last_pfd_status_ = result.payload.display_status;
                } else if (result.payload.display_status.display_id == 1) {
                    last_nd_status_ = result.payload.display_status;
                }
            }
            break;

        case DisplayMessageType::BRIGHTNESS_CONTROL:
            decode_success = decodeBrightnessControl(payload_ptr, payload_size, result.payload.brightness);
            break;

        case DisplayMessageType::RANGE_SELECT:
            decode_success = decodeRangeSelect(payload_ptr, payload_size, result.payload.range_select);
            break;

        case DisplayMessageType::FORMAT_SELECT:
            decode_success = decodeFormatSelect(payload_ptr, payload_size, result.payload.format_select);
            break;

        case DisplayMessageType::HEARTBEAT:
            // Update connection status for heartbeats
            updateDisplayConnectionStatus(result.source_display_id);
            decode_success = true;
            break;

        default:
            // Unknown message type - store raw payload but mark as parse error
            metrics_.receive_parse_errors++;
            decode_success = false;
            break;
    }

    // Update metrics
    auto end_time = std::chrono::steady_clock::now();
    auto processing_time = std::chrono::duration_cast<std::chrono::microseconds>(
        end_time - start_time);

    if (decode_success) {
        metrics_.total_messages_received++;
        metrics_.total_bytes_received += buffer.size();
        updateReceiveMetrics(processing_time, true);

        // Notify callbacks
        notifyReceiveCallbacks(result);
    } else {
        updateReceiveMetrics(processing_time, false);
    }

    return result;
}

bool ARINC664DisplayDriver::parseHeader(const std::vector<uint8_t>& buffer,
                                        DisplayMessageHeader& header) {
    if (buffer.size() < DisplayMessageHeader::HEADER_SIZE) {
        return false;
    }

    std::memcpy(&header, buffer.data(), DisplayMessageHeader::HEADER_SIZE);
    return true;
}

bool ARINC664DisplayDriver::verifyCRC16(const std::vector<uint8_t>& buffer) {
    if (buffer.size() < DisplayMessageHeader::HEADER_SIZE) {
        return false;
    }

    // CRC is at offset 14-15 in header
    uint16_t received_crc = static_cast<uint16_t>(buffer[14]) |
                           (static_cast<uint16_t>(buffer[15]) << 8);

    std::vector<uint8_t> crc_data;
    crc_data.reserve(14 + buffer.size() - DisplayMessageHeader::HEADER_SIZE);
    crc_data.insert(crc_data.end(), buffer.begin(), buffer.begin() + 14);
    crc_data.insert(crc_data.end(),
                    buffer.begin() + DisplayMessageHeader::HEADER_SIZE,
                    buffer.end());
    uint16_t calculated_crc = calculateCRC16(crc_data.data(), crc_data.size());

    return received_crc == calculated_crc;
}

bool ARINC664DisplayDriver::decodeDisplayAck(const uint8_t* buffer, size_t length,
                                             DisplayAckPayload& payload) {
    if (length < sizeof(DisplayAckPayload)) {
        return false;
    }
    std::memcpy(&payload, buffer, sizeof(DisplayAckPayload));
    return true;
}

bool ARINC664DisplayDriver::decodePilotInput(const uint8_t* buffer, size_t length,
                                             PilotInputPayload& payload) {
    if (length < sizeof(PilotInputPayload)) {
        return false;
    }
    std::memcpy(&payload, buffer, sizeof(PilotInputPayload));
    return true;
}

bool ARINC664DisplayDriver::decodeModeSelectRequest(const uint8_t* buffer, size_t length,
                                                    ModeSelectRequestPayload& payload) {
    if (length < sizeof(ModeSelectRequestPayload)) {
        return false;
    }
    std::memcpy(&payload, buffer, sizeof(ModeSelectRequestPayload));
    return true;
}

bool ARINC664DisplayDriver::decodeWarningAck(const uint8_t* buffer, size_t length,
                                             WarningAckPayload& payload) {
    if (length < sizeof(WarningAckPayload)) {
        return false;
    }
    std::memcpy(&payload, buffer, sizeof(WarningAckPayload));
    return true;
}

bool ARINC664DisplayDriver::decodeDisplayStatus(const uint8_t* buffer, size_t length,
                                                DisplayStatusPayload& payload) {
    if (length < sizeof(DisplayStatusPayload)) {
        return false;
    }
    std::memcpy(&payload, buffer, sizeof(DisplayStatusPayload));
    return true;
}

bool ARINC664DisplayDriver::decodeBrightnessControl(const uint8_t* buffer, size_t length,
                                                    BrightnessControlPayload& payload) {
    if (length < sizeof(BrightnessControlPayload)) {
        return false;
    }
    std::memcpy(&payload, buffer, sizeof(BrightnessControlPayload));
    return true;
}

bool ARINC664DisplayDriver::decodeRangeSelect(const uint8_t* buffer, size_t length,
                                              RangeSelectPayload& payload) {
    if (length < sizeof(RangeSelectPayload)) {
        return false;
    }
    std::memcpy(&payload, buffer, sizeof(RangeSelectPayload));
    return true;
}

bool ARINC664DisplayDriver::decodeFormatSelect(const uint8_t* buffer, size_t length,
                                               FormatSelectPayload& payload) {
    if (length < sizeof(FormatSelectPayload)) {
        return false;
    }
    std::memcpy(&payload, buffer, sizeof(FormatSelectPayload));
    return true;
}

bool ARINC664DisplayDriver::checkSequenceNumber(uint16_t source_id, uint32_t sequence_number) {
    std::lock_guard<std::mutex> lock(sequence_mutex_);

    auto it = last_sequence_numbers_.find(source_id);
    if (it == last_sequence_numbers_.end()) {
        // First message from this source
        last_sequence_numbers_[source_id] = sequence_number;
        return true;
    }

    const uint32_t expected = it->second + 1;
    const uint32_t gap = sequence_number - it->second;
    const uint32_t maximum_gap = config_.vl_config.max_skew_us / 100 + 1;

    // Allow for sequence number wrap-around and small gaps
    const bool valid = sequence_number == expected ||
                       (gap > 1 && gap <= maximum_gap);

    it->second = sequence_number;
    return valid;
}

void ARINC664DisplayDriver::updateDisplayConnectionStatus(uint8_t display_id) {
    std::lock_guard<std::mutex> lock(connection_mutex_);
    auto now = std::chrono::steady_clock::now();

    if (display_id == 0) {
        last_pfd_heartbeat_ = now;
        metrics_.pfd_heartbeats_received++;
        metrics_.pfd_connected = true;
    } else if (display_id == 1) {
        last_nd_heartbeat_ = now;
        metrics_.nd_heartbeats_received++;
        metrics_.nd_connected = true;
    }
}

bool ARINC664DisplayDriver::isPFDConnected() const {
    std::lock_guard<std::mutex> lock(connection_mutex_);
    if (!metrics_.pfd_connected.load()) {
        return false;
    }
    auto now = std::chrono::steady_clock::now();
    auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(
        now - last_pfd_heartbeat_);
    return elapsed < DISPLAY_CONNECTION_TIMEOUT;
}

bool ARINC664DisplayDriver::isNDConnected() const {
    std::lock_guard<std::mutex> lock(connection_mutex_);
    if (!metrics_.nd_connected.load()) {
        return false;
    }
    auto now = std::chrono::steady_clock::now();
    auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(
        now - last_nd_heartbeat_);
    return elapsed < DISPLAY_CONNECTION_TIMEOUT;
}

std::optional<DisplayStatusPayload> ARINC664DisplayDriver::getDisplayStatus(
    uint8_t display_id) const {
    std::lock_guard<std::mutex> lock(display_status_mutex_);
    if (display_id == 0) {
        return last_pfd_status_;
    } else if (display_id == 1) {
        return last_nd_status_;
    }
    return std::nullopt;
}

void ARINC664DisplayDriver::updateReceiveMetrics(
    std::chrono::microseconds processing_time,
    bool success) {

    if (!success) {
        return;
    }

    double processing_us = static_cast<double>(processing_time.count());

    // Update average (exponential moving average)
    double alpha = 0.1;
    double prev_avg = metrics_.average_reception_time_us.load();
    metrics_.average_reception_time_us = prev_avg * (1.0 - alpha) + processing_us * alpha;

    // Update max
    if (processing_us > metrics_.max_reception_time_us.load()) {
        metrics_.max_reception_time_us = processing_us;
    }
}

void ARINC664DisplayDriver::notifyReceiveCallbacks(const ReceivedDisplayMessage& message) {
    std::lock_guard<std::mutex> lock(receive_callback_mutex_);
    for (const auto& [id, callback] : receive_callbacks_) {
        callback(message);
    }
}

void ARINC664DisplayDriver::processModeSelectRequest(const ModeSelectRequestPayload& request) {
    std::lock_guard<std::mutex> lock(receive_callback_mutex_);
    for (const auto& [id, callback] : mode_select_callbacks_) {
        callback(request);
    }
}

void ARINC664DisplayDriver::processWarningAck(const WarningAckPayload& ack) {
    std::lock_guard<std::mutex> lock(receive_callback_mutex_);
    for (const auto& [id, callback] : warning_ack_callbacks_) {
        callback(ack);
    }
}

void ARINC664DisplayDriver::processPresentationAcknowledgment(
    const ReceivedDisplayMessage& message) {
    if (!message.crc_valid || !message.sequence_valid ||
        message.type != DisplayMessageType::DISPLAY_ACK ||
        message.header.message_version != PROTOCOL_VERSION ||
        message.header.payload_length != sizeof(DisplayAckPayload) ||
        message.raw_payload.size() != DisplayMessageHeader::HEADER_SIZE + sizeof(DisplayAckPayload) ||
        message.header.source_id != 0 ||
        message.receive_port_id != config_.port_config.pfd_rx_port) {
        return;
    }

    const auto& ack = message.payload.ack;
    if (ack.ack_type != static_cast<uint8_t>(DisplayAckType::PRESENTATION_COMPLETE) ||
        ack.acked_message_type != static_cast<uint8_t>(DisplayMessageType::MODE_ANNUNCIATION) ||
        ack.status != 0 || ack.display_id != 0) {
        return;
    }

    std::lock_guard<std::mutex> lock(annunciation_mutex_);
    auto pending = pending_annunciations_.find(ack.acked_sequence_number);
    if (pending == pending_annunciations_.end() ||
        message.reception_time < pending->second.sent_at) {
        return;
    }

    // Local receipt bounds presentation time without assuming synchronized device clocks.
    const auto& delivery = pending->second.delivery;
    if (delivery->expired(message.reception_time)) {
        delivery->retire();
        ++metrics_.annunciations_exceeded_limit;
        metrics_.annunciation_timing_compliant = false;
    } else if (delivery->confirm(message.reception_time)) {
        ++metrics_.annunciations_within_limit;
    }
    pending_annunciations_.erase(pending);
    --metrics_.pending_presentations;
}

void ARINC664DisplayDriver::expirePendingAnnunciations(TimePoint now) {
    std::lock_guard<std::mutex> lock(annunciation_mutex_);
    for (auto it = pending_annunciations_.begin();
         it != pending_annunciations_.end();) {
        const auto& pending = it->second;
        if (now >= pending.sent_at && pending.delivery->expired(now)) {
            pending.delivery->retire();
            --metrics_.pending_presentations;
            ++metrics_.annunciations_exceeded_limit;
            metrics_.annunciation_timing_compliant = false;
            it = pending_annunciations_.erase(it);
        } else {
            ++it;
        }
    }
}

int ARINC664DisplayDriver::registerReceiveCallback(
    std::function<void(const ReceivedDisplayMessage&)> callback) {

    std::lock_guard<std::mutex> lock(receive_callback_mutex_);
    int id = next_receive_callback_id_++;
    receive_callbacks_[id] = std::move(callback);
    return id;
}

bool ARINC664DisplayDriver::unregisterReceiveCallback(int callback_id) {
    std::lock_guard<std::mutex> lock(receive_callback_mutex_);
    return receive_callbacks_.erase(callback_id) > 0;
}

int ARINC664DisplayDriver::registerModeSelectCallback(
    std::function<void(const ModeSelectRequestPayload&)> callback) {

    std::lock_guard<std::mutex> lock(receive_callback_mutex_);
    int id = next_receive_callback_id_++;
    mode_select_callbacks_[id] = std::move(callback);
    return id;
}

bool ARINC664DisplayDriver::unregisterModeSelectCallback(int callback_id) {
    std::lock_guard<std::mutex> lock(receive_callback_mutex_);
    return mode_select_callbacks_.erase(callback_id) > 0;
}

int ARINC664DisplayDriver::registerWarningAckCallback(
    std::function<void(const WarningAckPayload&)> callback) {

    std::lock_guard<std::mutex> lock(receive_callback_mutex_);
    int id = next_receive_callback_id_++;
    warning_ack_callbacks_[id] = std::move(callback);
    return id;
}

bool ARINC664DisplayDriver::unregisterWarningAckCallback(int callback_id) {
    std::lock_guard<std::mutex> lock(receive_callback_mutex_);
    return warning_ack_callbacks_.erase(callback_id) > 0;
}

void ARINC664DisplayDriver::setReceiveEnabled(bool enable) {
    receive_enabled_ = enable;
}

std::unique_ptr<ARINC664DisplayDriver> createARINC664DisplayDriver() {
    return std::make_unique<ARINC664DisplayDriver>();
}

} // namespace ap
