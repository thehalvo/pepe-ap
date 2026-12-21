#include "fcc_command_process.h"

#include "afdm_fcc_command_interface.h"
#include "afdm_wire.h"
#include "application_fcc.h"
#include "flight_control_computer.h"
#include "periodic_release.h"

#include <array>
#include <chrono>
#include <iostream>
#include <memory>
#include <sys/socket.h>

namespace ap {
namespace {

bool isValidEvent(uint32_t event) {
    return event >= static_cast<uint32_t>(FCCCommandProcessEvent::READY) &&
           event <= static_cast<uint32_t>(FCCCommandProcessEvent::STOPPED);
}

bool sendStatus(int descriptor, const FCCCommandProcessStatus& status) {
    std::array<uint8_t, FCCCommandProcessStatusProtocol::FRAME_SIZE> frame{};
    if (!FCCCommandProcessStatusProtocol::encode(status, frame)) return false;
    int flags = MSG_DONTWAIT;
#ifdef MSG_NOSIGNAL
    flags |= MSG_NOSIGNAL;
#endif
    const ssize_t sent = send(descriptor, frame.data(), frame.size(), flags);
    return sent == static_cast<ssize_t>(frame.size());
}

FCCCommandProcessStatus makeStatus(FCCCommandProcessEvent event,
                                   StatusCode status,
                                   const FlightControlComputer& fcc,
                                   const AFDMFCCCommandInterface::Statistics& stats,
                                   uint64_t authority_generation = 0U) {
    FCCCommandProcessStatus result;
    result.event = event;
    result.status = status;
    result.active_mode = fcc.getMode();
    result.command_sequence = stats.last_received_sequence;
    result.authority_generation = authority_generation != 0U
        ? authority_generation : stats.authority_generation;
    result.receive_silence_duration_ms = stats.receive_silence_duration_ms;
    return result;
}

int reportStartupFailure(const char* message, StatusCode status) {
    std::cerr << message << ": " << static_cast<int>(status) << std::endl;
    return 1;
}

}

bool FCCCommandProcessStatusProtocol::encode(
    const FCCCommandProcessStatus& status,
    std::array<uint8_t, FRAME_SIZE>& frame) {
    const uint32_t event = static_cast<uint32_t>(status.event);
    const uint32_t mode = static_cast<uint32_t>(status.active_mode);
    if (!isValidEvent(event) || !AFDMFCCCommandInterface::isModeValid(mode) ||
        static_cast<uint32_t>(status.status) > static_cast<uint32_t>(StatusCode::RESOURCE_LIMIT_EXCEEDED)) {
        return false;
    }

    afdm_wire::WireWriter writer(frame);
    writer.uint32(MAGIC);
    writer.uint32(VERSION);
    writer.uint32(event);
    writer.uint32(static_cast<uint32_t>(status.status));
    writer.uint32(mode);
    writer.uint64(status.command_sequence);
    writer.uint64(status.authority_generation);
    writer.uint64(status.receive_silence_duration_ms);
    if (writer.offset() != FRAME_SIZE - sizeof(uint32_t)) return false;
    writer.uint32(afdm_wire::calculateWireCrc(frame.data(), writer.offset()));
    return writer.offset() == FRAME_SIZE;
}

bool FCCCommandProcessStatusProtocol::decode(
    const std::array<uint8_t, FRAME_SIZE>& frame,
    FCCCommandProcessStatus& status) {
    afdm_wire::WireReader reader(frame);
    if (reader.uint32() != MAGIC || reader.uint32() != VERSION) return false;
    const uint32_t event = reader.uint32();
    const uint32_t status_code = reader.uint32();
    const uint32_t mode = reader.uint32();
    const uint64_t sequence = reader.uint64();
    const uint64_t authority = reader.uint64();
    const uint64_t silence_duration = reader.uint64();
    const uint32_t received_crc = reader.uint32();
    if (!isValidEvent(event) || !AFDMFCCCommandInterface::isModeValid(mode) ||
        status_code > static_cast<uint32_t>(StatusCode::RESOURCE_LIMIT_EXCEEDED) ||
        received_crc != afdm_wire::calculateWireCrc(frame.data(), FRAME_SIZE - sizeof(uint32_t)) ||
        reader.offset() != FRAME_SIZE) {
        return false;
    }
    status.event = static_cast<FCCCommandProcessEvent>(event);
    status.status = static_cast<StatusCode>(status_code);
    status.active_mode = static_cast<AutopilotMode>(mode);
    status.command_sequence = sequence;
    status.authority_generation = authority;
    status.receive_silence_duration_ms = silence_duration;
    return true;
}

int runFCCCommandProcess(
    const ApplicationRuntimeConfiguration& runtime_config,
    const std::shared_ptr<AFDMFCCCommandInterface>& receiver,
    int status_descriptor,
    const volatile std::sig_atomic_t& shutdown_requested) {
    if (!receiver || !receiver->isActive() ||
        receiver->getEndpointRole() != AFDMFCCCommandInterface::EndpointRole::FCC_RECEIVER ||
        !afdm_wire::isPrivateUnixDatagramEndpoint(status_descriptor) ||
        !afdm_wire::configureDescriptor(status_descriptor)) {
        std::cerr << "Invalid FCC command process endpoints" << std::endl;
        return 1;
    }

    const auto application_fcc = createApplicationFCC(runtime_config);
    if (!application_fcc) return 1;
    const auto& fcc = application_fcc->computer;
    fcc->setAFDMCommandInterface(receiver);
    const StatusCode fcc_status = fcc->initialize();
    if (fcc_status != StatusCode::OK) {
        return reportStartupFailure("FCC command process initialization failed", fcc_status);
    }

    using Event = FCCCommandProcessEvent;
    if (!sendStatus(status_descriptor, makeStatus(
            Event::READY, StatusCode::OK, *fcc, receiver->getStatistics()))) {
        std::cerr << "FCC command process could not publish startup status" << std::endl;
        return 1;
    }

    using Clock = std::chrono::steady_clock;
    const auto period = std::chrono::duration_cast<Clock::duration>(
        std::chrono::duration<double>(1.0 / runtime_config.fcc_update_rate_hz));
    auto next_release = Clock::now();
    uint64_t last_authority = 0U;
    uint64_t reported_sequence = 0U;
    StatusCode last_error = StatusCode::OK;
    int exit_status = 0;
    while (!shutdown_requested) {
        const StatusCode result = fcc->processAFDMCommandInterface();
        const auto stats = receiver->getStatistics();
        const auto authority = stats.receive_stream_silent ? 0U : stats.authority_generation;
        const bool released = stats.revoked_authority_generation != 0U;
        const auto report = [&](Event event, StatusCode status, uint64_t generation) {
            return sendStatus(status_descriptor, makeStatus(event, status, *fcc, stats, generation));
        };

        // An empty receive between two releases is normal. Report a loss only
        // once the receiver has expired or released the previous authority.
        bool delivered = true;
        if (authority != last_authority) {
            if (authority != 0U) {
                delivered = report(Event::AUTHORITY_CLAIMED, StatusCode::OK, authority);
            } else if (stats.revoked_authority_generation == last_authority) {
                delivered = report(Event::AUTHORITY_REVOKED, StatusCode::OK, last_authority);
            } else {
                delivered = report(Event::RECEIVE_TIMEOUT, StatusCode::ERROR_TIMEOUT, last_authority);
            }
            last_authority = authority;
        }
        if (delivered && !stats.active && released) break;
        if (result == StatusCode::OK && stats.last_received_sequence > reported_sequence) {
            reported_sequence = stats.last_received_sequence;
            last_error = StatusCode::OK;
            delivered = delivered && report(Event::COMMAND_ACCEPTED, result, authority);
        } else if (result != StatusCode::OK && result != StatusCode::ERROR_TIMEOUT &&
                   result != StatusCode::ERROR_ACCESS_DENIED && result != last_error) {
            last_error = result;
            delivered = delivered && report(Event::PROCESS_ERROR, result, authority);
        }
        if (!delivered || !stats.active) {
            std::cerr << "FCC command link failure, status delivered " << delivered
                      << ", receiver active " << stats.active << ", authority " << authority
                      << ", command sequence " << stats.last_received_sequence
                      << ", receive status " << static_cast<int>(result) << std::endl;
            exit_status = 1;
            break;
        }
        next_release += period;
        const auto now = Clock::now();
        if (next_release < now) next_release += period * ((now - next_release) / period + 1);
        waitForPeriodicRelease(next_release);
    }

    fcc->setAFDMCommandInterface(nullptr);
    if (!sendStatus(status_descriptor, makeStatus(
            Event::STOPPED, exit_status == 0 ? StatusCode::OK : StatusCode::ERROR_GENERAL,
            *fcc, receiver->getStatistics(), last_authority))) {
        exit_status = 1;
    }
    return exit_status;
}

} // namespace ap
