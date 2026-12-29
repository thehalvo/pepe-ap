#include "afdm_fcc_command_interface.h"
#include "director_process.h"
#include "fcc_command_process.h"
#include "fcc_fms_arinc429_protocol.h"
#include "fms_interface.h"

#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cerrno>
#include <chrono>
#include <cmath>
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

enum class DirectorInputRequest {
    NONE,
    ENGAGE_ALTITUDE,
    DISENGAGE
};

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

StatusCode sendFreshInput(int descriptor, uint64_t& sequence,
                          DirectorInputRequest request);

std::optional<FCCCommandProcessStatus> driveDirectorUntil(
    int input_descriptor,
    int status_descriptor,
    uint64_t& sequence,
    std::chrono::milliseconds timeout,
    DirectorInputRequest request,
    const std::function<bool(const FCCCommandProcessStatus&)>& matches) {
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    auto next_input = std::chrono::steady_clock::now();
    bool send_selection = request != DirectorInputRequest::NONE;
    while (std::chrono::steady_clock::now() < deadline) {
        const auto now = std::chrono::steady_clock::now();
        if (now >= next_input) {
            const StatusCode send_status =
                sendFreshInput(input_descriptor, sequence,
                               send_selection ? request : DirectorInputRequest::NONE);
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

DirectorProcessInput freshInput(uint64_t sequence, DirectorInputRequest request) {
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
    if (request == DirectorInputRequest::ENGAGE_ALTITUDE) {
        pilot_interfaces::MCPModeRequest selection;
        selection.requested_mode = AutopilotMode::ALTITUDE_HOLD;
        selection.target_type = pilot_interfaces::MCPModeTargetType::VERTICAL;
        selection.action = pilot_interfaces::MCPModeAction::ENGAGE;
        selection.target_altitude_ft = 12000U;
        selection.timestamp_ms = 0U;
        input.selection = selection;
    } else if (request == DirectorInputRequest::DISENGAGE) {
        pilot_interfaces::MCPModeRequest selection;
        selection.requested_mode = AutopilotMode::NONE;
        selection.target_type = pilot_interfaces::MCPModeTargetType::BOTH;
        selection.action = pilot_interfaces::MCPModeAction::DISENGAGE;
        selection.timestamp_ms = 0U;
        input.selection = selection;
    }
    return input;
}

StatusCode sendFreshInput(int descriptor, uint64_t& sequence,
                          DirectorInputRequest request) {
    ++sequence;
    return sendDirectorInput(descriptor, freshInput(sequence, request));
}

DirectorProcessInput freshLNavInput(uint64_t sequence, bool request_lnav) {
    DirectorProcessInput input = freshInput(sequence, DirectorInputRequest::NONE);
    input.state.nav_valid = true;
    input.state.position.latitude = 34.0;
    input.state.position.longitude = -118.0;
    if (request_lnav) {
        pilot_interfaces::MCPModeRequest selection;
        selection.requested_mode = AutopilotMode::LNAV;
        selection.target_type = pilot_interfaces::MCPModeTargetType::LATERAL;
        selection.action = pilot_interfaces::MCPModeAction::ENGAGE;
        selection.timestamp_ms = 0U;
        input.selection = selection;
    }
    return input;
}

FlightPlan processFlightPlan(const std::string& identifier, bool revised = false) {
    FlightPlan plan;
    plan.flight_plan_id = identifier;
    plan.departure_airport = "KAAA";
    plan.arrival_airport = "KBBB";
    plan.active_waypoint_index = 0;
    plan.total_distance_nm = 150.0;
    plan.total_flight_time = std::chrono::hours(1);
    for (uint32_t index = 0; index < 3; ++index) {
        Waypoint waypoint;
        waypoint.identifier = "P" + std::to_string(index + 1) + "A";
        waypoint.position = Position(
            34.0 + index * 1.0, -118.0 + index * 1.0,
            1000.0 + index * 1000.0, true);
        waypoint.type = WaypointType::INTERSECTION;
        waypoint.leg_type = index == 0
            ? LegType::INITIAL_FIX : LegType::TRACK_TO_FIX;
        waypoint.target_speed = 220.0;
        waypoint.target_altitude = 8000.0 + index * 1000.0;
        waypoint.course_to_waypoint = revised ? 135.0 : 125.0;
        waypoint.distance_nm = 40.0 + index * 10.0;
        plan.waypoints.push_back(waypoint);
    }
    return plan;
}

FCCLateralGuidance processLateralGuidance(double heading) {
    FCCLateralGuidance guidance;
    guidance.desired_track = heading;
    guidance.target_heading = heading;
    guidance.cross_track_error_nm = 0.1;
    guidance.track_angle_error_deg = 0.5;
    guidance.roll_steering_command_deg = 1.0;
    guidance.waypoint_bearing = heading;
    guidance.waypoint_distance_nm = 15.0;
    guidance.guidance_valid = true;
    return guidance;
}

FCCVerticalGuidance processVerticalGuidance() {
    FCCVerticalGuidance guidance;
    guidance.target_altitude = 12000.0;
    guidance.target_vertical_speed_fpm = 500.0;
    guidance.vertical_deviation_ft = 50.0;
    guidance.flight_path_angle_deg = 1.0;
    guidance.pitch_steering_command_deg = 1.0;
    guidance.distance_to_tod_nm = 30.0;
    guidance.guidance_valid = true;
    return guidance;
}

struct DirectorNavigationFeed {
    int descriptor;
    AFDMFCCCommandInterface& receiver;
    uint64_t input_sequence = 0;
    uint64_t batch_sequence = 0;
    uint16_t guidance_sequence = 0;
    uint16_t revision = 0;
    uint8_t leg = 0;

    StatusCode sendWords(std::vector<avionics::ARINC429Word> words) {
        const auto acquired = std::chrono::steady_clock::now();
        for (auto& word : words) word.timestamp = acquired;
        const auto limit = FCCFMSNavigationInterface::MAX_EXTERNAL_WORD_BATCH;
        for (size_t offset = 0; offset < words.size(); offset += limit) {
            auto end = words.begin() + std::min(offset + limit, words.size());
            const auto result = sendDirectorFMSWords(
                descriptor, ++batch_sequence, {words.begin() + offset, end});
            if (result != StatusCode::OK) return result;
        }
        return StatusCode::OK;
    }

    StatusCode sendPlan(const FlightPlan& plan) {
        leg = 0;
        guidance_sequence = 0;
        const auto words = fcc_fms_arinc429::encodeFlightPlan(plan, ++revision);
        return words ? sendWords(*words) : StatusCode::ERROR_INVALID_PARAMETER;
    }

    StatusCode sendGuidance(std::optional<double> heading, uint16_t sequence) {
        const auto words = fcc_fms_arinc429::encodeGuidance(
            heading ? processLateralGuidance(*heading) : FCCLateralGuidance{},
            heading ? processVerticalGuidance() : FCCVerticalGuidance{},
            sequence, revision, leg);
        return words ? sendWords(*words) : StatusCode::ERROR_INVALID_PARAMETER;
    }

    bool releaseHeadingHold() {
        auto input = freshLNavInput(++input_sequence, false);
        input.selection.emplace();
        input.selection->action = pilot_interfaces::MCPModeAction::DISENGAGE;
        return sendDirectorInput(descriptor, input) == StatusCode::OK &&
               awaitMode(AutopilotMode::NONE);
    }

    // Supply independent measurements and guidance until the FCC sees the expected command.
    bool awaitMode(AutopilotMode expected, std::optional<double> heading = std::nullopt,
                   bool select_lnav = false) {
        const auto start = std::chrono::steady_clock::now();
        auto next_state = start;
        auto next_guidance = start;
        AFDMFCCCommandMessage message;
        while (std::chrono::steady_clock::now() < start + 3s) {
            const auto now = std::chrono::steady_clock::now();
            if (heading && now >= next_guidance) {
                if (sendGuidance(heading, ++guidance_sequence) != StatusCode::OK) return false;
                next_guidance = now + 30ms;
            }
            if (now >= next_state) {
                // Give the receiver time to assemble the route before the pilot selection.
                const bool select = select_lnav && now >= start + 40ms;
                if (sendDirectorInput(descriptor, freshLNavInput(++input_sequence, select)) !=
                    StatusCode::OK) return false;
                if (select) select_lnav = false;
                next_state = now + 10ms;
            }
            if (receiver.receive(message, 5ms) != StatusCode::OK || select_lnav) continue;
            const auto mode = static_cast<AutopilotMode>(message.active_mode);
            if (mode != expected) continue;
            if (mode == AutopilotMode::LNAV) {
                if (!(message.flags & AFDMFCCCommandInterface::FLAG_TARGET_HEADING_VALID) ||
                    !heading || std::abs(message.target_heading_deg - *heading) > 0.001) continue;
            }
            return true;
        }
        ADD_FAILURE() << "Expected mode " << static_cast<uint32_t>(expected)
                      << " but received mode " << message.active_mode
                      << " with heading " << message.target_heading_deg
                      << " on revision " << revision;
        return false;
    }
};

}

TEST(AFDMFCCProcessIntegrationTest, ExecRolesExchangeCommandsAndReportTimeoutAndRevoke) {
    RecordProperty("requirements", "VR-AFDM-01 FR-AFDM-01 FR-AFDM-03 IR-AFDM-02 SR-AFDM-06 IR-FCC-03");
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
        children.input_descriptor, children.status_descriptor, input_sequence, 3s,
        DirectorInputRequest::ENGAGE_ALTITUDE,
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
    EXPECT_FALSE(receiveFCCStatus(children.status_descriptor, 750ms));
    ASSERT_EQ(kill(children.director, SIGCONT), 0);

    auto disarmed = driveDirectorUntil(
        children.input_descriptor, children.status_descriptor, input_sequence, 3s,
        DirectorInputRequest::NONE,
        [&](const FCCCommandProcessStatus& status) {
            return status.event == FCCCommandProcessEvent::COMMAND_ACCEPTED &&
                   status.active_mode == AutopilotMode::NONE &&
                   status.authority_generation > accepted->authority_generation;
        });
    ASSERT_TRUE(disarmed);

    auto pilot_disarmed = driveDirectorUntil(
        children.input_descriptor, children.status_descriptor, input_sequence, 3s,
        DirectorInputRequest::DISENGAGE,
        [&](const FCCCommandProcessStatus& status) {
            return status.event == FCCCommandProcessEvent::COMMAND_ACCEPTED &&
                   status.active_mode == AutopilotMode::NONE &&
                   status.command_sequence > disarmed->command_sequence;
        });
    ASSERT_TRUE(pilot_disarmed);

    auto recovered = driveDirectorUntil(
        children.input_descriptor, children.status_descriptor, input_sequence, 3s,
        DirectorInputRequest::ENGAGE_ALTITUDE,
        [](const FCCCommandProcessStatus& status) {
            return status.event == FCCCommandProcessEvent::COMMAND_ACCEPTED &&
                   status.active_mode == AutopilotMode::ALTITUDE_HOLD;
        });
    ASSERT_TRUE(recovered);
    EXPECT_GT(recovered->command_sequence, pilot_disarmed->command_sequence);
    EXPECT_GT(recovered->authority_generation, accepted->authority_generation);
    EXPECT_EQ(recovered->authority_generation, pilot_disarmed->authority_generation);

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

TEST(AFDMFCCProcessIntegrationTest, RejectsInvalidFMSBatchesBeforeTransmission) {
    RecordProperty("requirements", "IR-AFDM-04 IR-FCC-06");
    ChildProcessGuard endpoints;
    int pair[2];
    ASSERT_TRUE(makeDatagramPair(pair));
    endpoints.input_descriptor = pair[0];
    endpoints.status_descriptor = pair[1];
    const auto frame = fcc_fms_arinc429::encodeGuidance(
        processLateralGuidance(95.0), processVerticalGuidance(), 1, 1, 0);
    ASSERT_TRUE(frame);
    auto word = frame->front();
    auto invalid = word;
    const auto now = std::chrono::steady_clock::now();
    word.timestamp = now;
    EXPECT_EQ(sendDirectorFMSWords(pair[0], 0, {word}), StatusCode::ERROR_INVALID_PARAMETER);
    EXPECT_EQ(sendDirectorFMSWords(pair[0], 1, {}), StatusCode::ERROR_INVALID_PARAMETER);
    std::vector<avionics::ARINC429Word> oversized(
        FCCFMSNavigationInterface::MAX_EXTERNAL_WORD_BATCH + 1, word);
    EXPECT_EQ(sendDirectorFMSWords(pair[0], 1, oversized), StatusCode::ERROR_INVALID_PARAMETER);
    for (auto timestamp : {TimePoint{}, now + 1s, now - 1ms}) {
        invalid.timestamp = timestamp;
        EXPECT_EQ(sendDirectorFMSWords(pair[0], 1, {word, invalid}),
                  StatusCode::ERROR_INVALID_PARAMETER);
    }
    invalid.timestamp = now;
    invalid.setLabel(0);
    EXPECT_EQ(sendDirectorFMSWords(pair[0], 1, {invalid}), StatusCode::ERROR_INVALID_PARAMETER);
    pollfd pending{pair[1], POLLIN, 0};
    EXPECT_EQ(poll(&pending, 1, 0), 0);
}

TEST(AFDMFCCProcessIntegrationTest, DirectorReceivesSequencedFMSWordsAndWithdrawsGuidance) {
    RecordProperty("requirements", "IR-AFDM-04 IR-FCC-06 SR-AFDM-06");
    ASSERT_EQ(setenv("AP_HARDWARE_MODE", "simulation", 1), 0);
    ASSERT_EQ(setenv("AP_AUDIO_BACKEND", "simulator", 1), 0);
    ASSERT_EQ(setenv("SDL_AUDIODRIVER", "dummy", 1), 0);
    ASSERT_EQ(setenv("SDL_VIDEODRIVER", "dummy", 1), 0);

    ChildProcessGuard child;
    int input_pair[2] = {-1, -1};
    int director_output[2] = {-1, -1};
    ASSERT_TRUE(makeDatagramPair(input_pair));
    ASSERT_EQ(pipe(director_output), 0);
    ASSERT_TRUE(setCloseOnExec(director_output[0]));
    ASSERT_TRUE(setCloseOnExec(director_output[1]));

    std::shared_ptr<AFDMFCCCommandInterface> publisher;
    std::shared_ptr<AFDMFCCCommandInterface> receiver;
    ASSERT_EQ(AFDMFCCCommandInterface::createConnectedEndpoints(publisher, receiver),
              StatusCode::OK);
    ASSERT_EQ(publisher->initialize(), StatusCode::OK);
    ASSERT_EQ(receiver->initialize(), StatusCode::OK);
    int publisher_descriptor = -1;
    ASSERT_EQ(publisher->duplicateTransportDescriptor(false, publisher_descriptor),
              StatusCode::OK);
    ASSERT_EQ(spawnApplicationRole("director_process", publisher_descriptor,
                                   input_pair[1], director_output[1], child.director), 0);
    close(publisher_descriptor);
    close(input_pair[1]);
    input_pair[1] = -1;
    close(director_output[1]);
    director_output[1] = -1;
    child.input_descriptor = input_pair[0];
    input_pair[0] = -1;
    child.director_output_descriptor = director_output[0];
    director_output[0] = -1;
    ASSERT_EQ(publisher->closeTransportDescriptor(), StatusCode::OK);
    ASSERT_TRUE(waitForDirectorReady(child.director_output_descriptor, 5s));

    DirectorNavigationFeed feed{child.input_descriptor, *receiver};
    ASSERT_TRUE(feed.awaitMode(AutopilotMode::NONE, std::nullopt, true));
    ASSERT_EQ(feed.sendPlan(processFlightPlan("SPLIT01")), StatusCode::OK);
    ASSERT_TRUE(feed.awaitMode(AutopilotMode::LNAV, 95.0, true));

    ASSERT_EQ(feed.sendPlan(processFlightPlan("SPLIT02", true)), StatusCode::OK);
    ASSERT_TRUE(feed.awaitMode(AutopilotMode::HEADING_HOLD));
    ASSERT_TRUE(feed.releaseHeadingHold());
    feed.leg = 1;
    ASSERT_TRUE(feed.awaitMode(AutopilotMode::LNAV, 135.0, true));
    ASSERT_TRUE(feed.awaitMode(AutopilotMode::LNAV, 140.0));

    // A missing batch interrupts the current transfer even without an abort word.
    ++feed.batch_sequence;
    const auto partial = fcc_fms_arinc429::encodeFlightPlan(processFlightPlan("SPLIT03"), 3);
    ASSERT_TRUE(partial);
    ASSERT_EQ(feed.sendWords({partial->front()}), StatusCode::OK);
    ASSERT_TRUE(feed.awaitMode(AutopilotMode::HEADING_HOLD));
    ASSERT_TRUE(feed.releaseHeadingHold());

    ASSERT_EQ(feed.sendPlan(processFlightPlan("SPLIT03")), StatusCode::OK);
    ASSERT_TRUE(feed.awaitMode(AutopilotMode::LNAV, 110.0, true));
    ASSERT_EQ(feed.sendGuidance(std::nullopt, ++feed.guidance_sequence), StatusCode::OK);
    ASSERT_TRUE(feed.awaitMode(AutopilotMode::HEADING_HOLD));
    ASSERT_TRUE(feed.releaseHeadingHold());

    // A replay cannot restore a withdrawn command. New guidance still needs pilot selection.
    ASSERT_EQ(feed.sendGuidance(120.0, feed.guidance_sequence), StatusCode::OK);
    ASSERT_TRUE(feed.awaitMode(AutopilotMode::NONE, std::nullopt, true));
    ASSERT_TRUE(feed.awaitMode(AutopilotMode::NONE, 120.0));
    ASSERT_TRUE(feed.awaitMode(AutopilotMode::LNAV, 120.0, true));
    EXPECT_TRUE(ChildProcessGuard::stopAndReap(child.director));
}

}
}
