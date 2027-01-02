#ifndef AFDM_FCC_COMMAND_INTERFACE_H
#define AFDM_FCC_COMMAND_INTERFACE_H

#include "ap_types.h"
#include "fms_interface.h"

#include <array>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <mutex>
#include <optional>

namespace ap {

class AutopilotFlightDirector;
class FlightControlComputer;

struct AFDMFCCCommandContext {
    TimePoint timestamp{};
    std::optional<Feet> target_altitude_ft;
    std::optional<Degrees> target_heading_deg;
    std::optional<double> target_vertical_speed_fpm;
    Knots target_airspeed_kts = 0.0;
    bool autopilot_engaged = false;
    bool flight_director_active = false;
    AutopilotMode active_vertical_mode = AutopilotMode::NONE;
    AutopilotMode active_lateral_mode = AutopilotMode::NONE;
    AutopilotMode armed_vertical_mode = AutopilotMode::NONE;
    AutopilotMode armed_lateral_mode = AutopilotMode::NONE;
    FlightPhase current_flight_phase = FlightPhase::TAXI;
    bool autothrottle_engaged = false;
    bool mode_transition_in_progress = false;
    bool mode_status_valid = false;
    uint32_t flags = 0U;
    FMSPlanVersion approach_plan{};
};

struct AFDMGuidanceCommands {
    double pitch = 0.0;               // Pitch target in degrees
    double roll = 0.0;                // Roll target in degrees
    double yaw = 0.0;                 // Yaw target in degrees
    double pitch_rate_command = 0.0;  // Pitch rate target in degrees per second
    double roll_rate_command = 0.0;   // Roll rate target in degrees per second
    double yaw_rate_command = 0.0;    // Yaw rate target in degrees per second
    double speed_change_command = 0.0; // Speed change target in knots per second
    double pitch_angle_command = 0.0; // Pitch cue in degrees
    double bank_angle_command = 0.0;  // Bank cue in degrees
    bool valid = false;               // Guidance cue validity
};

struct AFDMFCCCommandMessage {
    uint32_t protocol_version = 3U;
    uint32_t message_type = 1U;
    uint32_t source_id = 0x4146444DU;
    uint32_t destination_id = 0x46434300U;
    uint64_t sequence_number = 0U;
    uint64_t timestamp_us = 0U;
    uint32_t active_mode = static_cast<uint32_t>(AutopilotMode::NONE);
    uint32_t active_vertical_mode = static_cast<uint32_t>(AutopilotMode::NONE);
    uint32_t active_lateral_mode = static_cast<uint32_t>(AutopilotMode::NONE);
    uint32_t armed_vertical_mode = static_cast<uint32_t>(AutopilotMode::NONE);
    uint32_t armed_lateral_mode = static_cast<uint32_t>(AutopilotMode::NONE);
    uint32_t current_flight_phase = static_cast<uint32_t>(FlightPhase::TAXI);
    bool autothrottle_engaged = false;
    bool mode_transition_in_progress = false;
    uint32_t flags = 0U;
    double target_altitude_ft = 0.0;
    double target_heading_deg = 0.0;
    double target_vertical_speed_fpm = 0.0;
    double target_airspeed_kts = 0.0;
    AFDMGuidanceCommands guidance_commands{};
    FMSPlanVersion approach_plan{};
    uint32_t checksum = 0U;
};

struct AFDMCommunicationLossStatus {
    bool latched = false;
    bool disarm_seen = false;
    uint64_t authority_generation = 0U;
    uint64_t epoch = 0U;
    uint64_t approach_loss_authority = 0U;
};

struct AFDMFCCAppliedModeStatus {
    // Reserve one display update interval within the 500 ms annunciation limit.
    static constexpr std::chrono::milliseconds MAX_AGE{400};
    uint64_t authority_generation = 0U;
    uint64_t command_sequence = 0U;
    uint64_t timestamp_us = 0U;
    AutopilotMode active_mode = AutopilotMode::NONE;
    AutopilotMode active_vertical_mode = AutopilotMode::NONE;
    AutopilotMode active_lateral_mode = AutopilotMode::NONE;
    AutopilotMode armed_vertical_mode = AutopilotMode::NONE;
    AutopilotMode armed_lateral_mode = AutopilotMode::NONE;
    bool autopilot_engaged = false;
    bool flight_director_active = false;
    bool autothrottle_engaged = false;
    bool mode_transition_in_progress = false;
};

class AFDMFCCCommandInterface final {
public:
    static constexpr uint32_t PROTOCOL_VERSION = 3U;
    static constexpr uint32_t MESSAGE_TYPE_CONTROL = 1U;
    static constexpr uint32_t MESSAGE_TYPE_APPLIED_MODE_STATUS = 2U;
    static constexpr uint32_t SOURCE_AFDM = 0x4146444DU;
    static constexpr uint32_t DESTINATION_FCC = 0x46434300U;
    static constexpr uint32_t SOURCE_FCC = 0x46434300U;
    static constexpr uint32_t DESTINATION_AFDM = 0x4146444DU;
    static constexpr std::size_t TRANSPORT_FRAME_SIZE = 235U;

    static constexpr uint32_t FLAG_AUTOPILOT_ENGAGED = 1U << 0U;
    static constexpr uint32_t FLAG_FLIGHT_DIRECTOR_ACTIVE = 1U << 1U;
    static constexpr uint32_t FLAG_TARGET_ALTITUDE_VALID = 1U << 2U;
    static constexpr uint32_t FLAG_TARGET_HEADING_VALID = 1U << 3U;
    static constexpr uint32_t FLAG_TARGET_VERTICAL_SPEED_VALID = 1U << 4U;
    static constexpr uint32_t FLAG_TARGET_AIRSPEED_VALID = 1U << 5U;
    static constexpr uint32_t FLAG_MODE_STATUS_VALID = 1U << 6U;

    enum class EndpointRole : uint8_t {
        LOCAL_QUEUE = 0U,
        DIRECTOR_PUBLISHER = 1U,
        FCC_RECEIVER = 2U
    };

    struct Config {
        std::size_t queue_capacity = 8U;
        std::chrono::milliseconds max_command_age{1000};
        std::chrono::milliseconds max_future_skew{50};
        std::chrono::milliseconds max_receive_silence{500};
    };

    struct Statistics {
        bool active = false;
        std::size_t queue_depth = 0U;
        uint64_t published_messages = 0U;
        uint64_t received_messages = 0U;
        uint64_t discarded_messages = 0U;
        uint64_t rejected_messages = 0U;
        uint64_t queue_full_events = 0U;
        uint64_t checksum_failures = 0U;
        uint64_t sequence_gap_events = 0U;
        uint64_t sequence_duplicate_events = 0U;
        uint64_t stale_messages = 0U;
        uint64_t invalid_messages = 0U;
        uint64_t last_published_sequence = 0U;
        uint64_t last_received_sequence = 0U;
        uint64_t authority_generation = 0U;
        // A validated revoke can arrive in the same poll as peer shutdown.
        uint64_t revoked_authority_generation = 0U;
        bool has_received_message = false;
        bool receive_stream_silent = false;
        uint64_t receive_silence_duration_ms = 0U;
        uint64_t max_receive_silence_ms = 0U;
        uint64_t transport_disconnects = 0U;
        uint64_t malformed_transport_frames = 0U;
        uint64_t unauthorized_transport_frames = 0U;
    };

    AFDMFCCCommandInterface();
    explicit AFDMFCCCommandInterface(const Config& config);
    ~AFDMFCCCommandInterface();

    static StatusCode createConnectedEndpoints(
        std::shared_ptr<AFDMFCCCommandInterface>& publisher,
        std::shared_ptr<AFDMFCCCommandInterface>& receiver,
        const Config& config);
    static StatusCode createConnectedEndpoints(
        std::shared_ptr<AFDMFCCCommandInterface>& publisher,
        std::shared_ptr<AFDMFCCCommandInterface>& receiver);
    static StatusCode adoptInheritedEndpoint(
        int descriptor,
        EndpointRole role,
        std::shared_ptr<AFDMFCCCommandInterface>& endpoint,
        const Config& config);
    StatusCode duplicateTransportDescriptor(bool inheritable, int& descriptor) const;
    StatusCode closeTransportDescriptor();
    EndpointRole getEndpointRole() const;
    static bool endpointsMatch(
        const std::shared_ptr<AFDMFCCCommandInterface>& publisher,
        const std::shared_ptr<AFDMFCCCommandInterface>& receiver);

    StatusCode initialize();
    StatusCode shutdown();
    bool isActive() const;

    bool isModeAuthorityClaimed() const;

    StatusCode publish(const AFDMGuidanceCommands& commands,
                       AutopilotMode active_mode,
                       const AFDMFCCCommandContext& context = {});

    StatusCode publishFrame(const AFDMFCCCommandMessage& message);

    StatusCode receive(AFDMFCCCommandMessage& message,
                       std::chrono::milliseconds timeout = {});

    StatusCode receiveLatest(AFDMFCCCommandMessage& message,
                             std::chrono::milliseconds timeout = {});

    StatusCode peek(AFDMFCCCommandMessage& message) const;

    StatusCode sendCommand(const AFDMGuidanceCommands& commands,
                           AutopilotMode active_mode,
                           const AFDMFCCCommandContext& context = {}) {
        return publish(commands, active_mode, context);
    }

    StatusCode receiveCommand(AFDMFCCCommandMessage& message,
                              std::chrono::milliseconds timeout = {}) {
        return receive(message, timeout);
    }

    Statistics getStatistics() const;

    std::optional<AFDMFCCAppliedModeStatus> getLatestAppliedModeStatus();

    static AFDMFCCCommandMessage createMessage(
        const AFDMGuidanceCommands& commands,
        AutopilotMode active_mode,
        const AFDMFCCCommandContext& context,
        uint64_t sequence_number);

    static uint64_t timePointToMicroseconds(const TimePoint& timestamp);
    static uint32_t calculateChecksum(const AFDMFCCCommandMessage& message);
    static bool isModeValid(uint32_t mode);

private:
    friend class AutopilotFlightDirector;
    friend class FlightControlComputer;

    static constexpr uint32_t TARGET_VALIDITY_FLAGS =
        FLAG_TARGET_ALTITUDE_VALID | FLAG_TARGET_HEADING_VALID |
        FLAG_TARGET_VERTICAL_SPEED_VALID | FLAG_TARGET_AIRSPEED_VALID;
    static constexpr uint32_t KNOWN_FLAGS =
        FLAG_AUTOPILOT_ENGAGED | FLAG_FLIGHT_DIRECTOR_ACTIVE |
        TARGET_VALIDITY_FLAGS | FLAG_MODE_STATUS_VALID;

    StatusCode claimModeAuthority(const AutopilotFlightDirector* owner);
    StatusCode releaseModeAuthority(const AutopilotFlightDirector* owner);
    StatusCode publishFromModeAuthority(
        const AutopilotFlightDirector* owner,
        const AFDMGuidanceCommands& commands,
        AutopilotMode active_mode,
        const AFDMFCCCommandContext& context);
    StatusCode receiveLatestForFCC(AFDMFCCCommandMessage& message, uint64_t& authority,
                                   Statistics& before_receive);
    StatusCode reportAppliedModeStatus(const AFDMFCCAppliedModeStatus& status);
    StatusCode invalidateAppliedModeStatus();
    StatusCode invalidateAppliedModeStatusLocked();
    Statistics statisticsLocked() const;
    uint64_t currentAuthority(TimePoint deadline = TimePoint::max()) const;
    StatusCode selectEmergencyBank(const AutopilotFlightDirector* owner, Degrees bank);
    bool permitsEmergencyBank(uint64_t authority, uint64_t sequence, Degrees bank) const;
    StatusCode publishInternal(
        const AutopilotFlightDirector* owner,
        const AFDMGuidanceCommands& commands,
        AutopilotMode active_mode,
        const AFDMFCCCommandContext& context);
    StatusCode receiveOne(AFDMFCCCommandMessage& message,
                          std::chrono::milliseconds timeout,
                          bool use_latest,
                          uint64_t* authority = nullptr,
                          Statistics* before_receive = nullptr);
    StatusCode sendTransportFrame(uint32_t frame_type,
                                  const AFDMFCCCommandMessage* message,
                                  uint64_t authority,
                                  uint64_t bank_first_sequence,
                                  uint64_t bank_expiration_us,
                                  Degrees bank);
    void pollTransportLocked();
    void pollAppliedModeStatusLocked();
    // Retain distinct applied states between director cycles. Status refreshes
    // maintain freshness without moving the start of an annunciation.
    struct AppliedModeChanges {
        std::array<AFDMFCCAppliedModeStatus, 64> entries{};
        std::size_t count = 0;
        bool overflow = false;
        bool invalidated = false;
    };
    void clearAppliedModeStatusLocked();
    void acceptAppliedModeStatusLocked(const AFDMFCCAppliedModeStatus& status);
    std::optional<AFDMFCCAppliedModeStatus> readAppliedModeStatus(AppliedModeChanges* changes);
    static AFDMFCCAppliedModeStatus appliedModeStatusFromMessage(
        const AFDMFCCCommandMessage& message, uint64_t authority);
    static AFDMFCCCommandMessage appliedModeStatusMessage(
        const AFDMFCCAppliedModeStatus& status);
    StatusCode validateAppliedModeStatusMessage(
        const AFDMFCCCommandMessage& message, uint64_t authority,
        uint64_t now_us) const;
    StatusCode appliedModeTimestampStatus(uint64_t timestamp_us, uint64_t now_us) const;
    void markTransportDisconnectedLocked();
    void expireRemoteAuthorityLocked(TimePoint now);
    bool isTransportEndpoint() const;
    static bool hasValidModeAxes(const AFDMFCCCommandMessage& message);
    StatusCode validateMessage(const AFDMFCCCommandMessage& message,
                               uint64_t now_us,
                               bool enforce_age) const;
    void recordValidationFailure(StatusCode status);
    StatusCode acceptSequence(const AFDMFCCCommandMessage& message,
                              bool allow_gap);
    void discardQueuedMessages();

    Config config_;
    // Only used by integrations that own both ends in this process.
    std::weak_ptr<AFDMFCCCommandInterface> paired_receiver_;
    EndpointRole endpoint_role_ = EndpointRole::LOCAL_QUEUE;
    int transport_descriptor_ = -1;
    bool transport_disconnected_ = false;
    mutable std::mutex mutex_;
    std::condition_variable condition_;
    std::array<AFDMFCCCommandMessage, 64U> messages_{};
    std::size_t queue_head_ = 0U;
    std::size_t queue_size_ = 0U;
    bool initialized_ = false;
    uint64_t next_sequence_number_ = 1U;
    uint64_t last_published_sequence_ = 0U;
    uint64_t last_received_sequence_ = 0U;
    TimePoint last_received_at_{};
    const AutopilotFlightDirector* mode_authority_owner_ = nullptr;
    uint64_t authority_generation_ = 0U;
    // The actuator permit reads the owner generation without taking the queue mutex.
    std::atomic<uint64_t> active_authority_{0U};
    Degrees emergency_bank_ = 0.0;
    TimePoint emergency_bank_selected_at_{};
    uint64_t first_emergency_bank_sequence_ = 0U;
    uint64_t remote_authority_generation_ = 0U;
    uint64_t highest_remote_authority_generation_ = 0U;
    Degrees remote_emergency_bank_ = 0.0;
    uint64_t remote_bank_first_sequence_ = 0U;
    TimePoint remote_bank_expiry_{};
    TimePoint latest_transport_arrival_at_{};
    bool remote_silence_expired_ = false;
    std::optional<AFDMFCCAppliedModeStatus> latest_applied_mode_status_;
    AppliedModeChanges applied_mode_changes_;
    uint64_t applied_status_sequence_floor_ = 0U;
    Statistics statistics_;
};

} // namespace ap

#endif
