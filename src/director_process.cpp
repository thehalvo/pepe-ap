#include "director_process.h"

#include "afdm_wire.h"
#include "aircraft_state_publisher.h"
#include "fcc_fms_arinc429_protocol.h"
#include "fcc_fms_navigation_interface.h"
#include "flight_data_recorder_interface.h"
#include "fms_interface.h"
#include "navigation_database.h"
#include "rtos_integration.h"

#include <algorithm>
#include <array>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <iostream>
#include <poll.h>
#include <sys/socket.h>
#include <sys/uio.h>
#include <tuple>
#include <utility>

namespace ap {
namespace {

using namespace std::chrono_literals;
using pilot_interfaces::MCPModeRequest;
constexpr uint32_t input_magic = 0x49444641U;
constexpr uint32_t input_version = 1U;
constexpr uint32_t fms_input_magic = 0x494D5346U;
constexpr uint32_t fms_input_version = 1U;

// Both codecs use this field order. Never copy AircraftState or its strings
// into a datagram. Only the measurements used by the director cross this link.
template <typename State>
auto measurements(State& s) {
    return std::array{
        &s.attitude.pitch, &s.attitude.roll, &s.attitude.yaw,
        &s.pitch_rate, &s.roll_rate, &s.yaw_rate, &s.nx, &s.ny, &s.nz,
        &s.airspeed, &s.altitude, &s.angle_of_attack, &s.aoa_rate_deg_per_sec,
        &s.sideslip_angle, &s.radar_altitude, &s.radio_altitude, &s.vertical_speed,
        &s.ground_speed, &s.track, &s.heading, &s.airspeed_reference,
        &s.position.latitude, &s.position.longitude, &s.position.altitude,
        &s.flap_position_deg, &s.slat_position_deg, &s.weight_kg,
        &s.center_of_gravity_pct, &s.mach_number, &s.thrust_setting_pct,
        &s.temperature_c, &s.load_factor_g, &s.vertical_acceleration,
        &s.control_column_position, &s.control_wheel_position};
}

template <typename State>
auto discreteInputs(State& s) {
    auto& sensors = s.sensor_status;
    return std::array{
        &s.track_valid, &s.on_ground, &s.gear_down, &s.gear_extended,
        &s.gear_in_transit, &s.flaps_configured, &s.flaps_extended,
        &s.nav_valid, &s.localizer_captured, &s.glideslope_captured,
        &s.approach_captured, &s.engine_operating, &s.envelope_protection_active,
        &s.icing_detected, &s.windshear_detected, &s.heavy_rain,
        &sensors.aoa_primary_valid, &sensors.aoa_secondary_valid,
        &sensors.aoa_tertiary_valid, &sensors.aoa_computed_valid,
        &sensors.airspeed_primary_valid, &sensors.airspeed_secondary_valid,
        &sensors.airspeed_standby_valid, &sensors.airspeed_standby_installed,
        &sensors.any_aoa_valid, &sensors.all_aoa_invalid, &sensors.any_airspeed_valid,
        &sensors.aoa_degraded, &sensors.airspeed_degraded};
}

constexpr auto measurement_count =
    std::tuple_size_v<decltype(measurements(std::declval<AircraftState&>()))>;
constexpr auto discrete_count =
    std::tuple_size_v<decltype(discreteInputs(std::declval<AircraftState&>()))>;
constexpr std::size_t header_bytes = 40;
constexpr std::size_t selection_bytes = 26;
constexpr std::size_t pilot_bytes = PilotInputSample::axes.size() * 16;
using InputFrame = std::array<uint8_t, header_bytes + 8 * measurement_count +
    discrete_count + selection_bytes + pilot_bytes + sizeof(uint32_t)>;
constexpr std::size_t fms_word_header_bytes = 20;
constexpr std::size_t fms_word_bytes = 12;
constexpr std::size_t fms_word_trailer_bytes = sizeof(uint32_t);
constexpr std::size_t fms_word_frame_bytes = fms_word_header_bytes +
    FCCFMSNavigationInterface::MAX_EXTERNAL_WORD_BATCH * fms_word_bytes +
    fms_word_trailer_bytes;
using InputDatagram = std::array<uint8_t, std::max(InputFrame{}.size(), fms_word_frame_bytes)>;

struct DirectorFMSWordBatch {
    uint64_t sequence = 0;
    std::vector<avionics::ARINC429Word> words;
};

bool decodeFMSWords(
    const InputDatagram& payload,
    std::size_t length,
    DirectorFMSWordBatch& batch,
    TimePoint now) {
    if (length < fms_word_header_bytes + fms_word_trailer_bytes ||
        length > fms_word_frame_bytes) {
        return false;
    }

    afdm_wire::WireReader reader(payload);
    if (reader.uint32() != fms_input_magic ||
        reader.uint32() != fms_input_version) return false;
    const uint64_t sequence = reader.uint64();
    const uint32_t count = reader.uint32();
    const std::size_t expected_length = fms_word_header_bytes +
        static_cast<std::size_t>(count) * fms_word_bytes + fms_word_trailer_bytes;
    if (sequence == 0 || count == 0 ||
        count > FCCFMSNavigationInterface::MAX_EXTERNAL_WORD_BATCH ||
        length != expected_length) {
        return false;
    }

    const uint64_t now_us = AFDMFCCCommandInterface::timePointToMicroseconds(now);
    batch.words.clear();
    for (uint32_t index = 0; index < count; ++index) {
        avionics::ARINC429Word word;
        word.raw_word = reader.uint32();
        const uint64_t timestamp_us = reader.uint64();
        if (timestamp_us == 0 || timestamp_us > now_us) return false;
        word.timestamp = TimePoint(std::chrono::microseconds(timestamp_us));
        batch.words.push_back(word);
    }
    const uint32_t checksum = reader.uint32();
    if (reader.offset() != length ||
        checksum != afdm_wire::calculateWireCrc(
            payload.data(), length - fms_word_trailer_bytes)) {
        batch.words.clear();
        return false;
    }
    batch.sequence = sequence;
    return true;
}

void writeSelection(afdm_wire::WireWriter& writer,
                    const std::optional<MCPModeRequest>& selection) {
    const auto request = selection.value_or(MCPModeRequest{});
    writer.byte(selection ? 1U : 0U);
    writer.byte(static_cast<uint8_t>(request.requested_mode));
    writer.byte(static_cast<uint8_t>(request.target_type));
    writer.byte(static_cast<uint8_t>(request.action));
    writer.byte(request.priority);
    writer.uint32(request.timestamp_ms);
    writer.byte((request.target_altitude_ft ? 1U : 0U) |
                (request.target_heading_deg ? 2U : 0U) |
                (request.target_vertical_speed_fpm ? 4U : 0U) |
                (request.target_speed_kts ? 8U : 0U));
    writer.uint32(request.target_altitude_ft.value_or(0));
    writer.uint32(request.target_heading_deg.value_or(0));
    writer.uint32(static_cast<uint16_t>(request.target_vertical_speed_fpm.value_or(0)));
    writer.uint32(request.target_speed_kts.value_or(0));
}

bool readSelection(afdm_wire::WireReader& reader, std::optional<MCPModeRequest>& selection) {
    const auto present = reader.byte();
    MCPModeRequest request;
    request.requested_mode = static_cast<AutopilotMode>(reader.byte());
    request.target_type = static_cast<pilot_interfaces::MCPModeTargetType>(reader.byte());
    request.action = static_cast<pilot_interfaces::MCPModeAction>(reader.byte());
    request.priority = reader.byte();
    request.timestamp_ms = reader.uint32();
    const auto targets = reader.byte();
    const auto altitude = reader.uint32();
    const auto heading = reader.uint32();
    const auto vertical_speed = reader.uint32();
    const auto speed = reader.uint32();
    if (present > 1 || targets > 15 || heading > UINT16_MAX ||
        vertical_speed > UINT16_MAX || speed > UINT16_MAX) return false;
    if (targets & 1U) request.target_altitude_ft = altitude;
    if (targets & 2U) request.target_heading_deg = static_cast<uint16_t>(heading);
    if (targets & 4U) {
        const int32_t value = static_cast<int32_t>(vertical_speed);
        request.target_vertical_speed_fpm = static_cast<int16_t>(
            value > INT16_MAX ? value - 65536 : value);
    }
    if (targets & 8U) request.target_speed_kts = static_cast<uint16_t>(speed);
    if (present) selection = request;
    return true;
}

bool decodeInput(const InputDatagram& bytes, DirectorProcessInput& input, TimePoint now) {
    afdm_wire::WireReader reader(bytes);
    if (reader.uint32() != input_magic || reader.uint32() != input_version) return false;
    input.sequence = reader.uint64();
    auto& state = input.state;
    const auto now_us = AFDMFCCCommandInterface::timePointToMicroseconds(now);
    const auto newest = reader.uint64();
    const auto oldest = reader.uint64();
    const auto phase = reader.uint32();
    if (!input.sequence || !oldest || oldest > newest || newest > now_us ||
        phase > static_cast<uint32_t>(FlightPhase::MANUAL)) return false;
    state.origin = SensorDataOrigin::FUSED_STATE_ESTIMATE;
    state.timestamp = TimePoint(std::chrono::microseconds(newest));
    state.oldest_contributing_sample = TimePoint(std::chrono::microseconds(oldest));
    state.flight_phase = static_cast<FlightPhase>(phase);
    state.sensor_validity_flags = reader.uint32();
    for (auto* field : measurements(state)) {
        *field = reader.real();
        if (!std::isfinite(*field)) return false;
    }
    state.bank_angle = state.attitude.roll;
    for (auto* field : discreteInputs(state)) {
        const auto value = reader.byte();
        if (value > 1) return false;
        *field = value != 0;
    }
    state.sensor_status.last_update = state.timestamp;
    if (!readSelection(reader, input.selection)) return false;
    PilotInputSample sample;
    for (std::size_t i = 0; i < sample.axes.size(); ++i) {
        const auto time = reader.uint64();
        const auto value = reader.real();
        if (time > now_us || !std::isfinite(value) || value > 1.0 ||
            value < (i == PilotInputSample::THROTTLE ? 0.0 : -1.0)) return false;
        if (time != 0) {
            sample.received_at[i] = TimePoint(std::chrono::microseconds(time));
            sample.commands.*sample.axes[i] = value;
            sample.commands.valid = true;
        }
    }
    if (sample.commands.valid) input.pilot = sample;
    const auto crc = reader.uint32();
    return reader.offset() == InputFrame{}.size() &&
           crc == afdm_wire::calculateWireCrc(bytes.data(), InputFrame{}.size() - sizeof(crc));
}

StatusCode sendInputDatagram(int descriptor, const uint8_t* bytes, size_t length) {
    int flags = MSG_DONTWAIT;
#ifdef MSG_NOSIGNAL
    flags |= MSG_NOSIGNAL;
#endif
    const auto count = send(descriptor, bytes, length, flags);
    if (count < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) return StatusCode::ERROR_QUEUE_FULL;
    return count == static_cast<ssize_t>(length) ? StatusCode::OK : StatusCode::ERROR_GENERAL;
}

} // namespace

StatusCode sendDirectorInput(int descriptor, const DirectorProcessInput& input) {
    const auto& state = input.state;
    if (descriptor < 0 || !input.sequence || !isValidFlightPhase(state.flight_phase) ||
        (input.selection && !AFDMFCCCommandInterface::isModeValid(
            static_cast<uint32_t>(input.selection->requested_mode))) ||
        state.origin != SensorDataOrigin::FUSED_STATE_ESTIMATE ||
        state.oldest_contributing_sample <= TimePoint{} ||
        state.oldest_contributing_sample > state.timestamp ||
        (input.pilot && (!input.pilot->commands.valid || input.pilot->latest() <= TimePoint{}))) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }

    InputFrame bytes{};
    afdm_wire::WireWriter writer(bytes);
    writer.uint32(input_magic);
    writer.uint32(input_version);
    writer.uint64(input.sequence);
    writer.uint64(AFDMFCCCommandInterface::timePointToMicroseconds(state.timestamp));
    writer.uint64(AFDMFCCCommandInterface::timePointToMicroseconds(state.oldest_contributing_sample));
    writer.uint32(static_cast<uint32_t>(state.flight_phase));
    writer.uint32(state.sensor_validity_flags);
    for (const auto* field : measurements(state)) writer.real(*field);
    for (const auto* field : discreteInputs(state)) writer.byte(*field ? 1U : 0U);
    writeSelection(writer, input.selection);
    const auto sample = input.pilot.value_or(PilotInputSample{});
    for (std::size_t i = 0; i < sample.axes.size(); ++i) {
        writer.uint64(AFDMFCCCommandInterface::timePointToMicroseconds(sample.received_at[i]));
        writer.real(sample.commands.*sample.axes[i]);
    }
    if (writer.offset() != bytes.size() - sizeof(uint32_t)) return StatusCode::ERROR_DATA_INVALID;
    writer.uint32(afdm_wire::calculateWireCrc(bytes.data(), writer.offset()));
    return sendInputDatagram(descriptor, bytes.data(), bytes.size());
}

StatusCode sendDirectorFMSWords(
    int descriptor,
    uint64_t sequence,
    const std::vector<avionics::ARINC429Word>& words) {
    if (descriptor < 0 || sequence == 0 ||
        fcc_fms_arinc429::validateWordBatch(words) != StatusCode::OK) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }

    std::array<uint8_t, fms_word_frame_bytes> bytes{};
    afdm_wire::WireWriter writer(bytes);
    writer.uint32(fms_input_magic);
    writer.uint32(fms_input_version);
    writer.uint64(sequence);
    writer.uint32(static_cast<uint32_t>(words.size()));
    for (const auto& word : words) {
        writer.uint32(word.raw_word);
        writer.uint64(AFDMFCCCommandInterface::timePointToMicroseconds(word.timestamp));
    }
    if (writer.offset() > bytes.size() - fms_word_trailer_bytes) return StatusCode::ERROR_DATA_INVALID;
    writer.uint32(afdm_wire::calculateWireCrc(bytes.data(), writer.offset()));
    return sendInputDatagram(descriptor, bytes.data(), writer.offset());
}

int runDirectorProcess(const AircraftConfiguration& config,
                       bool enable_arinc653_partitioning,
                       std::shared_ptr<AFDMFCCCommandInterface> publisher,
                       std::shared_ptr<FlightDataRecorderInterface> fdr_interface,
                       int input_descriptor,
                       const volatile std::sig_atomic_t& shutdown_requested) {
    if (!publisher || !publisher->isActive() ||
        publisher->getEndpointRole() != AFDMFCCCommandInterface::EndpointRole::DIRECTOR_PUBLISHER ||
        !afdm_wire::isPrivateUnixDatagramEndpoint(input_descriptor) ||
        !afdm_wire::configureDescriptor(input_descriptor)) {
        std::cerr << "Invalid director process endpoints" << std::endl;
        return 1;
    }
    AutopilotFlightDirector director(config);
    if (!fdr_interface ||
        director.setFlightDataRecorder(std::move(fdr_interface)) != StatusCode::OK) {
        std::cerr << "Unable to initialize director mode transition recording" << std::endl;
        return 1;
    }
    auto fms = std::make_shared<FMSInterface>(config);
    auto navigation_database = std::make_shared<NavigationDatabaseManager>(config);
    FCCFMSNavigationInterface::Config fms_navigation_config;
    fms_navigation_config.external_guidance_required = true;
    fms_navigation_config.enable_process_word_transport = true;
    auto fms_navigation = std::make_unique<FCCFMSNavigationInterface>(fms_navigation_config);
    if (fms->configureExternalNavigationGuidance(
            true, fms_navigation_config.max_data_age) != StatusCode::OK ||
        director.initialize() != StatusCode::OK ||
        director.initializeFMSIntegration(fms, navigation_database) != StatusCode::OK ||
        fms_navigation->initialize() != StatusCode::OK ||
        fms_navigation->connectFMSInterface(fms) != StatusCode::OK) {
        fms_navigation->shutdown();
        std::cerr << "Unable to initialize director FMS reception" << std::endl;
        return 1;
    }
    if (director.initializeARINC653Partitioning(enable_arinc653_partitioning) !=
        StatusCode::OK) {
        fms_navigation->shutdown();
        std::cerr << "Unable to initialize director ARINC 653 partitioning" << std::endl;
        return 1;
    }
    pilot_interfaces::ModeControlPanel panel;
    if (!initializeRTOS() || director.registerWithScheduler() != StatusCode::OK ||
        !startRTOS() || !director.areSchedulerTasksRunning()) {
        fms_navigation->shutdown();
        std::cerr << "Unable to start director processing" << std::endl;
        if (getRTOSIntegrationManager().isInitialized()) stopRTOS();
        return 1;
    }
    panel.initialize(&director, &director.getAnnunciationManager());
    std::cout << "Flight director process ready" << std::endl;
    int result = 0;
    uint64_t last_sequence = 0;
    uint64_t last_fms_sequence = 0;
    TimePoint last_measurement{};
    TimePoint last_fms_word_timestamp{};
    TimePoint expires{};
    DirectorFMSWordBatch fms_batch;
    fms_batch.words.reserve(FCCFMSNavigationInterface::MAX_EXTERNAL_WORD_BATCH);
    StatusCode last_fms_status = StatusCode::OK;
    auto last_update = std::chrono::steady_clock::now();
    const auto revoke = [&]() {
        if (expires == TimePoint{}) return true;
        expires = {};
        const auto release = director.setFCCCommandInterface(nullptr);
        const auto disengage = director.disengageAll();
        return release == StatusCode::OK && disengage == StatusCode::OK;
    };
    while (!shutdown_requested) {
        pollfd input_poll{input_descriptor, POLLIN, 0};
        const int ready = poll(&input_poll, 1, 5);
        if (ready < 0 && errno == EINTR) continue;
        if (ready < 0 || (input_poll.revents & (POLLERR | POLLHUP | POLLNVAL)) != 0 ||
            !publisher->isActive()) {
            std::cerr << "Director process lost its communication link" << std::endl;
            result = 1;
            break;
        }

        const auto now = std::chrono::steady_clock::now();
        // Check for a gap before a new message can renew authority.
        if (expires != TimePoint{} && now >= expires && !revoke()) {
            std::cerr << "Unable to revoke stale director authority" << std::endl;
            result = 1;
            break;
        }
        if (ready == 0) continue;

        InputDatagram bytes{};
        iovec payload{bytes.data(), bytes.size()};
        msghdr header{};
        header.msg_iov = &payload;
        header.msg_iovlen = 1;
        const auto length = recvmsg(input_descriptor, &header, MSG_DONTWAIT);
        if (length < 0) {
            if (errno == EINTR || errno == EAGAIN || errno == EWOULDBLOCK) continue;
            std::cerr << "Unable to receive director input" << std::endl;
            result = 1;
            break;
        }
        if (length < static_cast<ssize_t>(sizeof(uint32_t))) continue;
        if (afdm_wire::WireReader(bytes).uint32() == fms_input_magic) {
            if ((header.msg_flags & MSG_TRUNC) ||
                !decodeFMSWords(bytes, static_cast<size_t>(length), fms_batch,
                                std::chrono::steady_clock::now())) {
                fms_navigation->notifyExternalReceptionGap();
                continue;
            }
            if (fms_batch.sequence <= last_fms_sequence) continue;
            const bool stream_gap = last_fms_sequence != 0 &&
                fms_batch.sequence != last_fms_sequence + 1U;
            last_fms_sequence = fms_batch.sequence;
            if (fms_batch.words.front().timestamp < last_fms_word_timestamp ||
                fms_navigation->receiveExternalARINC429Words(
                    fms_batch.words, stream_gap) != StatusCode::OK) {
                fms_navigation->notifyExternalReceptionGap();
                continue;
            }
            last_fms_word_timestamp = fms_batch.words.back().timestamp;
            continue;
        }
        DirectorProcessInput input;
        if ((header.msg_flags & MSG_TRUNC) ||
            length != static_cast<ssize_t>(InputFrame{}.size()) ||
            !decodeInput(bytes, input, std::chrono::steady_clock::now()) ||
            input.sequence <= last_sequence || input.state.timestamp <= last_measurement) {
            continue;
        }
        last_sequence = input.sequence;
        last_measurement = input.state.timestamp;
        if (input.pilot) {
            const auto status = director.updateScheduledPilotInputSample(*input.pilot);
            if (status != StatusCode::OK && status != StatusCode::ERROR_TIMING_VIOLATION) {
                std::cerr << "Unable to process pilot observation" << std::endl;
                result = 1;
                break;
            }
        }
        if (director.updateScheduledAircraftState(input.state) != StatusCode::OK) {
            if (!revoke()) {
                std::cerr << "Unable to release invalid director guidance" << std::endl;
                result = 1;
                break;
            }
            continue;
        }
        if (fms->getFMSStatus().flight_plan_active) {
            const auto status = director.updateFMSGuidance(input.state);
            if (status != StatusCode::OK && status != last_fms_status) {
                std::cerr << "Director FMS guidance unavailable with status "
                          << static_cast<int>(status) << std::endl;
            }
            last_fms_status = status;
        }
        if (expires == TimePoint{} && director.setFCCCommandInterface(publisher) != StatusCode::OK) {
            std::cerr << "Unable to claim director authority" << std::endl;
            result = 1;
            break;
        }
        expires = input.state.oldest_contributing_sample + AircraftStatePublisher::maximum_control_state_age;
        if (input.selection && panel.enqueueModeRequest(*input.selection)) {
            panel.update(std::chrono::duration<double>(now - last_update).count());
            last_update = now;
        }
    }

    // Release authority while the socket is open, before waiting for tasks to stop.
    if (!revoke()) result = 1;
    if (!stopRTOS()) result = 1;
    if (fms_navigation->shutdown() != StatusCode::OK) result = 1;
    return result;
}

} // namespace ap
