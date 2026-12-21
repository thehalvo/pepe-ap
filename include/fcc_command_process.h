#ifndef AP_FCC_COMMAND_PROCESS_H
#define AP_FCC_COMMAND_PROCESS_H

#include "application_runtime_configuration.h"
#include "ap_types.h"

#include <array>
#include <cstddef>
#include <csignal>
#include <cstdint>
#include <memory>

namespace ap {

class AFDMFCCCommandInterface;

enum class FCCCommandProcessEvent : uint32_t {
    READY = 1U,
    AUTHORITY_CLAIMED = 2U,
    COMMAND_ACCEPTED = 3U,
    RECEIVE_TIMEOUT = 4U,
    AUTHORITY_REVOKED = 5U,
    PROCESS_ERROR = 6U,
    STOPPED = 7U
};

struct FCCCommandProcessStatus {
    FCCCommandProcessEvent event = FCCCommandProcessEvent::PROCESS_ERROR;
    StatusCode status = StatusCode::ERROR_GENERAL;
    AutopilotMode active_mode = AutopilotMode::NONE;
    uint64_t command_sequence = 0U;
    uint64_t authority_generation = 0U;
    uint64_t receive_silence_duration_ms = 0U;
};

class FCCCommandProcessStatusProtocol final {
public:
    static constexpr uint32_t MAGIC = 0x53504346U;
    static constexpr uint32_t VERSION = 1U;
    static constexpr std::size_t FRAME_SIZE = 48U;

    static bool encode(const FCCCommandProcessStatus& status,
                       std::array<uint8_t, FRAME_SIZE>& frame);
    static bool decode(const std::array<uint8_t, FRAME_SIZE>& frame,
                       FCCCommandProcessStatus& status);
};

int runFCCCommandProcess(const ApplicationRuntimeConfiguration& runtime_config,
                         const std::shared_ptr<AFDMFCCCommandInterface>& receiver,
                         int status_descriptor,
                         const volatile std::sig_atomic_t& shutdown_requested);

}

#endif
