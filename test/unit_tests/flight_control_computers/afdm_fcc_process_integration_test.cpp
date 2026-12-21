#include "afdm_fcc_command_interface.h"
#include "director_process.h"
#include "fcc_command_process.h"

#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cerrno>
#include <chrono>
#include <csignal>
#include <fcntl.h>
#include <functional>
#include <optional>
#include <poll.h>
#include <spawn.h>
#include <iostream>
#include <string>
#include <sys/socket.h>
#include <sys/wait.h>
#include <thread>
#include <unistd.h>
#include <vector>

extern char** environ;

namespace ap {
namespace test {
namespace {

using namespace std::chrono_literals;
constexpr int child_command_descriptor = 200;
constexpr int child_auxiliary_descriptor = 201;

bool setCloseOnExec(int descriptor) {
    const int flags = fcntl(descriptor, F_GETFD, 0);
    return flags >= 0 && fcntl(descriptor, F_SETFD, flags | FD_CLOEXEC) == 0;
}

bool makeDatagramPair(int descriptors[2]) {
    if (socketpair(AF_UNIX, SOCK_DGRAM, 0, descriptors) != 0) return false;
    if (!setCloseOnExec(descriptors[0]) || !setCloseOnExec(descriptors[1])) {
        close(descriptors[0]);
        close(descriptors[1]);
        descriptors[0] = -1;
        descriptors[1] = -1;
        return false;
    }
    return true;
}

int spawnApplicationRole(const char* role,
                         int command_descriptor,
                         int auxiliary_descriptor,
                         int stdout_descriptor,
                         pid_t& child) {
    posix_spawn_file_actions_t actions;
    if (posix_spawn_file_actions_init(&actions) != 0) return EINVAL;
    int result = posix_spawn_file_actions_adddup2(
        &actions, command_descriptor, child_command_descriptor);
    if (result == 0) {
        result = posix_spawn_file_actions_adddup2(
            &actions, auxiliary_descriptor, child_auxiliary_descriptor);
    }
    if (result == 0 && stdout_descriptor >= 0) {
        result = posix_spawn_file_actions_adddup2(&actions, stdout_descriptor, STDOUT_FILENO);
    }
    if (result == 0 && command_descriptor != child_command_descriptor) {
        result = posix_spawn_file_actions_addclose(&actions, command_descriptor);
    }
    if (result == 0 && auxiliary_descriptor != child_auxiliary_descriptor) {
        result = posix_spawn_file_actions_addclose(&actions, auxiliary_descriptor);
    }
    if (result == 0 && stdout_descriptor >= 0 && stdout_descriptor != STDOUT_FILENO) {
        result = posix_spawn_file_actions_addclose(&actions, stdout_descriptor);
    }

    const std::string command_text = std::to_string(child_command_descriptor);
    const std::string auxiliary_text = std::to_string(child_auxiliary_descriptor);
    std::vector<std::string> argument_storage{
        AUTOPILOT_APP_PATH, role, command_text, auxiliary_text};
    std::vector<char*> arguments;
    arguments.reserve(argument_storage.size() + 1U);
    for (auto& argument : argument_storage) arguments.push_back(argument.data());
    arguments.push_back(nullptr);
    if (result == 0) {
        result = posix_spawn(&child, AUTOPILOT_APP_PATH, &actions, nullptr,
                             arguments.data(), environ);
    }
    posix_spawn_file_actions_destroy(&actions);
    return result;
}

class ChildProcessGuard {
public:
    ~ChildProcessGuard() {
        stopAndReap(director);
        stopAndReap(fcc);
        closeIfOpen(input_descriptor);
        closeIfOpen(status_descriptor);
        closeIfOpen(director_output_descriptor);
    }

    static void closeIfOpen(int& descriptor) {
        if (descriptor >= 0) {
            close(descriptor);
            descriptor = -1;
        }
    }

    static bool stopAndReap(pid_t& child) {
        if (child <= 0) return true;
        kill(child, SIGTERM);
        const auto deadline = std::chrono::steady_clock::now() + 2s;
        int status = 0;
        while (std::chrono::steady_clock::now() < deadline) {
            const pid_t result = waitpid(child, &status, WNOHANG);
            if (result == child) {
                child = -1;
                return WIFEXITED(status) && WEXITSTATUS(status) == 0;
            }
            if (result < 0 && errno != EINTR) break;
            std::this_thread::sleep_for(10ms);
        }
        kill(child, SIGKILL);
        while (waitpid(child, &status, 0) < 0 && errno == EINTR) {}
        child = -1;
        return false;
    }

    pid_t director = -1;
    pid_t fcc = -1;
    int input_descriptor = -1;
    int status_descriptor = -1;
    int director_output_descriptor = -1;
};

bool waitForDirectorReady(int descriptor, std::chrono::milliseconds timeout) {
    std::string output;
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    while (std::chrono::steady_clock::now() < deadline) {
        pollfd event{descriptor, POLLIN, 0};
        const int wait_ms = 50;
        const int result = poll(&event, 1U, wait_ms);
        if (result < 0 && errno == EINTR) continue;
        if (result <= 0) continue;
        if ((event.revents & (POLLERR | POLLHUP | POLLNVAL)) != 0) return false;
        if ((event.revents & POLLIN) == 0) continue;
        std::array<char, 1024> bytes{};
        const ssize_t count = read(descriptor, bytes.data(), bytes.size());
        if (count > 0) {
            output.append(bytes.data(), static_cast<std::size_t>(count));
            if (output.find("Flight director process ready") != std::string::npos) return true;
        } else if (count == 0) {
            return false;
        } else if (errno != EAGAIN && errno != EINTR) {
            return false;
        }
    }
    return false;
}

std::optional<FCCCommandProcessStatus> receiveFCCStatus(
    int descriptor, std::chrono::milliseconds timeout) {
    pollfd event{descriptor, POLLIN, 0};
    const auto count = poll(&event, 1U, static_cast<int>(timeout.count()));
    if (count <= 0 || (event.revents & POLLIN) == 0) return std::nullopt;
    std::array<uint8_t, FCCCommandProcessStatusProtocol::FRAME_SIZE> frame{};
    const ssize_t received = recv(descriptor, frame.data(), frame.size(), MSG_DONTWAIT);
    if (received != static_cast<ssize_t>(frame.size())) return std::nullopt;
    FCCCommandProcessStatus status;
    if (!FCCCommandProcessStatusProtocol::decode(frame, status)) return std::nullopt;
    std::cerr << "FCC status event " << static_cast<uint32_t>(status.event)
              << " status " << static_cast<int>(status.status)
              << " authority " << status.authority_generation
              << " sequence " << status.command_sequence
              << " mode " << static_cast<uint32_t>(status.active_mode)
              << " silence " << status.receive_silence_duration_ms << " ms" << std::endl;
    return status;
}

std::optional<FCCCommandProcessStatus> waitForFCCStatus(
    int descriptor,
    std::chrono::milliseconds timeout,
    const std::function<bool(const FCCCommandProcessStatus&)>& matches) {
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    while (std::chrono::steady_clock::now() < deadline) {
        const auto remaining = std::chrono::duration_cast<std::chrono::milliseconds>(
            deadline - std::chrono::steady_clock::now());
        auto status = receiveFCCStatus(descriptor,
            std::max(1ms, std::min(remaining, 50ms)));
        if (status && matches(*status)) return status;
    }
    return std::nullopt;
}

StatusCode sendFreshInput(int descriptor, uint64_t& sequence, bool request_altitude_hold);

std::optional<FCCCommandProcessStatus> driveDirectorUntil(
    int input_descriptor,
    int status_descriptor,
    uint64_t& sequence,
    std::chrono::milliseconds timeout,
    bool request_altitude_hold,
    const std::function<bool(const FCCCommandProcessStatus&)>& matches) {
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    auto next_input = std::chrono::steady_clock::now();
    bool send_selection = request_altitude_hold;
    while (std::chrono::steady_clock::now() < deadline) {
        const auto now = std::chrono::steady_clock::now();
        if (now >= next_input) {
            const StatusCode send_status =
                sendFreshInput(input_descriptor, sequence, send_selection);
            if (send_status != StatusCode::OK && send_status != StatusCode::ERROR_QUEUE_FULL) {
                return std::nullopt;
            }
            send_selection = false;
            next_input = now + 10ms;
        }
        const auto until_input = std::chrono::duration_cast<std::chrono::milliseconds>(
            next_input - std::chrono::steady_clock::now());
        auto status = receiveFCCStatus(status_descriptor,
            std::max(1ms, std::min(until_input, 10ms)));
        if (status && matches(*status)) return status;
    }
    return std::nullopt;
}

DirectorProcessInput freshInput(uint64_t sequence, bool request_altitude_hold) {
    DirectorProcessInput input;
    input.sequence = sequence;
    auto& state = input.state;
    state.origin = SensorDataOrigin::FUSED_STATE_ESTIMATE;
    state.timestamp = std::chrono::steady_clock::now();
    state.oldest_contributing_sample = state.timestamp;
    state.flight_phase = FlightPhase::CRUISE;
    state.sensor_validity_flags = 0x3FU;
    state.attitude.pitch = 1.0;
    state.attitude.roll = 0.0;
    state.attitude.yaw = 90.0;
    state.airspeed = 250.0;
    state.altitude = 10000.0;
    state.angle_of_attack = 3.0;
    state.vertical_speed = 0.0;
    state.ground_speed = 250.0;
    state.heading = 90.0;
    state.track = 90.0;
    state.track_valid = true;
    state.engine_operating = true;
    state.sensor_status.aoa_primary_valid = true;
    state.sensor_status.aoa_secondary_valid = true;
    state.sensor_status.any_aoa_valid = true;
    state.sensor_status.airspeed_primary_valid = true;
    state.sensor_status.airspeed_secondary_valid = true;
    state.sensor_status.airspeed_standby_valid = true;
    state.sensor_status.any_airspeed_valid = true;
    if (request_altitude_hold) {
        pilot_interfaces::MCPModeRequest selection;
        selection.requested_mode = AutopilotMode::ALTITUDE_HOLD;
        selection.target_type = pilot_interfaces::MCPModeTargetType::VERTICAL;
        selection.action = pilot_interfaces::MCPModeAction::ENGAGE;
        selection.target_altitude_ft = 12000U;
        selection.timestamp_ms = 0U;
        input.selection = selection;
    }
    return input;
}

StatusCode sendFreshInput(int descriptor, uint64_t& sequence, bool request_altitude_hold) {
    ++sequence;
    return sendDirectorInput(descriptor, freshInput(sequence, request_altitude_hold));
}

}

TEST(AFDMFCCProcessIntegrationTest, ExecRolesExchangeCommandsAndReportTimeoutAndRevoke) {
    RecordProperty("requirements", "IR-AFDM-02 IR-FCC-03");
    ASSERT_EQ(setenv("AP_HARDWARE_MODE", "simulation", 1), 0);
    ASSERT_EQ(setenv("AP_AUDIO_BACKEND", "simulator", 1), 0);
    ASSERT_EQ(setenv("SDL_AUDIODRIVER", "dummy", 1), 0);
    ASSERT_EQ(setenv("SDL_VIDEODRIVER", "dummy", 1), 0);

    ChildProcessGuard children;
    int input_pair[2] = {-1, -1};
    int status_pair[2] = {-1, -1};
    int director_output[2] = {-1, -1};
    ASSERT_TRUE(makeDatagramPair(input_pair));
    ASSERT_TRUE(makeDatagramPair(status_pair));
    ASSERT_EQ(pipe(director_output), 0);
    ASSERT_TRUE(setCloseOnExec(director_output[0]));
    ASSERT_TRUE(setCloseOnExec(director_output[1]));
    const int output_flags = fcntl(director_output[0], F_GETFL, 0);
    ASSERT_GE(output_flags, 0);
    ASSERT_EQ(fcntl(director_output[0], F_SETFL, output_flags | O_NONBLOCK), 0);

    std::shared_ptr<AFDMFCCCommandInterface> publisher;
    std::shared_ptr<AFDMFCCCommandInterface> receiver;
    ASSERT_EQ(AFDMFCCCommandInterface::createConnectedEndpoints(publisher, receiver),
              StatusCode::OK);
    int publisher_descriptor = -1;
    int receiver_descriptor = -1;
    ASSERT_EQ(publisher->duplicateTransportDescriptor(false, publisher_descriptor),
              StatusCode::OK);
    ASSERT_EQ(receiver->duplicateTransportDescriptor(false, receiver_descriptor),
              StatusCode::OK);

    ASSERT_EQ(spawnApplicationRole("fcc_command_process", receiver_descriptor,
                                   status_pair[1], -1, children.fcc), 0);
    close(receiver_descriptor);
    receiver_descriptor = -1;
    close(status_pair[1]);
    status_pair[1] = -1;
    children.status_descriptor = status_pair[0];
    status_pair[0] = -1;

    ASSERT_EQ(spawnApplicationRole("director_process", publisher_descriptor,
                                   input_pair[1], director_output[1], children.director), 0);
    close(publisher_descriptor);
    publisher_descriptor = -1;
    close(input_pair[1]);
    input_pair[1] = -1;
    close(director_output[1]);
    director_output[1] = -1;
    children.input_descriptor = input_pair[0];
    input_pair[0] = -1;
    children.director_output_descriptor = director_output[0];
    director_output[0] = -1;
    ASSERT_EQ(publisher->closeTransportDescriptor(), StatusCode::OK);
    ASSERT_EQ(receiver->closeTransportDescriptor(), StatusCode::OK);

    const auto ready = waitForFCCStatus(
        children.status_descriptor, 5s,
        [](const FCCCommandProcessStatus& status) {
            return status.event == FCCCommandProcessEvent::READY;
        });
    ASSERT_TRUE(ready);
    EXPECT_EQ(ready->status, StatusCode::OK);
    ASSERT_TRUE(waitForDirectorReady(children.director_output_descriptor, 5s));

    uint64_t input_sequence = 0U;
    auto accepted = driveDirectorUntil(
        children.input_descriptor, children.status_descriptor, input_sequence, 3s, true,
        [](const FCCCommandProcessStatus& status) {
            return status.event == FCCCommandProcessEvent::COMMAND_ACCEPTED &&
                   status.active_mode == AutopilotMode::ALTITUDE_HOLD;
        });
    ASSERT_TRUE(accepted);
    EXPECT_GT(accepted->command_sequence, 0U);
    ASSERT_GT(accepted->authority_generation, 0U);

    ASSERT_EQ(kill(children.director, SIGSTOP), 0);
    const auto silent = waitForFCCStatus(
        children.status_descriptor, 2s,
        [](const FCCCommandProcessStatus& status) {
            return status.event == FCCCommandProcessEvent::RECEIVE_TIMEOUT &&
                   status.status == StatusCode::ERROR_TIMEOUT;
        });
    ASSERT_TRUE(silent);
    EXPECT_GE(silent->receive_silence_duration_ms, 500U);
    EXPECT_EQ(silent->active_mode, AutopilotMode::NONE);
    ASSERT_EQ(kill(children.director, SIGCONT), 0);

    auto disarmed = driveDirectorUntil(
        children.input_descriptor, children.status_descriptor, input_sequence, 3s, false,
        [&](const FCCCommandProcessStatus& status) {
            return status.event == FCCCommandProcessEvent::COMMAND_ACCEPTED &&
                   status.active_mode == AutopilotMode::NONE &&
                   status.authority_generation > accepted->authority_generation;
        });
    ASSERT_TRUE(disarmed);

    auto recovered = driveDirectorUntil(
        children.input_descriptor, children.status_descriptor, input_sequence, 3s, true,
        [](const FCCCommandProcessStatus& status) {
            return status.event == FCCCommandProcessEvent::COMMAND_ACCEPTED &&
                   status.active_mode == AutopilotMode::ALTITUDE_HOLD;
        });
    ASSERT_TRUE(recovered);
    EXPECT_GT(recovered->command_sequence, accepted->command_sequence);
    EXPECT_GT(recovered->authority_generation, accepted->authority_generation);

    ASSERT_EQ(kill(children.director, SIGTERM), 0);
    const auto revoked = waitForFCCStatus(
        children.status_descriptor, 2s,
        [](const FCCCommandProcessStatus& status) {
            return status.event == FCCCommandProcessEvent::AUTHORITY_REVOKED;
        });
    ASSERT_TRUE(revoked);
    EXPECT_EQ(revoked->active_mode, AutopilotMode::NONE);
    EXPECT_EQ(revoked->authority_generation, recovered->authority_generation);
    int director_wait_status = 0;
    ASSERT_EQ(waitpid(children.director, &director_wait_status, 0), children.director);
    children.director = -1;
    ASSERT_TRUE(WIFEXITED(director_wait_status));
    EXPECT_EQ(WEXITSTATUS(director_wait_status), 0);

    const int fcc_signal_result = kill(children.fcc, SIGTERM);
    ASSERT_TRUE(fcc_signal_result == 0 ||
                (fcc_signal_result < 0 && errno == ESRCH));
    const auto stopped = waitForFCCStatus(
        children.status_descriptor, 2s,
        [](const FCCCommandProcessStatus& status) {
            return status.event == FCCCommandProcessEvent::STOPPED;
        });
    ASSERT_TRUE(stopped);
    int fcc_wait_status = 0;
    ASSERT_EQ(waitpid(children.fcc, &fcc_wait_status, 0), children.fcc);
    children.fcc = -1;
    ASSERT_TRUE(WIFEXITED(fcc_wait_status));
    EXPECT_EQ(WEXITSTATUS(fcc_wait_status), 0);
}

}
}
