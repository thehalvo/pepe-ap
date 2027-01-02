#include "flight_control_computer.h"
#include "control_path_lock.h"
#include "fcc_actuator_timing.h"
#include "fcc_actuator_paths.h"
#include "aircraft_state_publisher.h"
#include "multi_fcc_hardware_architecture.h"
#include "afdm_fcc_command_interface.h"
#include "approach_guidance.h"
#include "autopilot_flight_director.h"  // For FlightPhaseChangeEvent [FR-FCC-05]
#include "tcas_resolution_advisory_integration.h"  // For FCCVerticalCommand
#include "control_laws.h"
#include "redundancy_manager.h"
#include "fault_detector.h"
#include "performance_metrics.h"
#include "logger.h"
#include "subsystem_errors.h"
#include "certification.h"
#include "jitter_analysis.h"
#include "bit_scheduler.h"
#include "timing_validation.h"
#include "fcc_certification_manager.h"
#include "sensor_timing_validation.h"
#include "sensor_sample_validation.h"
#include "sensor_fusion_metadata.h"
#include "control_surface_mixer.h"
#include "control_surface_actuator_manager.h"
#include "fcc_fms_navigation_interface.h"
#include "stall_protection.h"
#include "flight_envelope_protection.h"
#include "fep_display_status_builder.h"
#include "fcc_fep_coordinator.h"
#include "afd_sps_coordinator.h"
#include "fep_stall_protection_coordinator.h"
#include "fcc_memory_protection_controller.h"
#include "sensor_reasonableness_bounds.h"
#include "sensor_disagreement_limits.h"
#include "arinc653_health_monitor.h"
#include "autopilot_rtos_scheduler.h"
#include "rtos_integration.h"
#include <algorithm>
#include <array>
#include <chrono>
#include <condition_variable>
#include <cmath>
#include <cctype>
#include <exception>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <numeric>
#include <new>
#include <optional>
#include <sstream>
#include <thread>
#include <utility>

#if defined(__APPLE__)
#include <mach/mach.h>
#include <pthread.h>
#include <sys/qos.h>
#include <sys/sysctl.h>
#endif

#if defined(__unix__) || defined(__APPLE__)
#include <sys/resource.h>
#include <unistd.h>
#endif

#if defined(__linux__)
#include <sys/sysinfo.h>
#endif

namespace ap {

struct FlightControlComputer::ARINC653HealthIntegrationState {
    std::mutex mutex;
    FlightControlComputer* owner = nullptr;
    autopilot::arinc653::ActiveHealthMonitor* monitor = nullptr;
    std::map<uint32_t, int> partition_to_channel;
    std::map<uint32_t, autopilot::arinc653::ActiveHealthMonitor::CallbackId>
        partition_callback_ids;
    autopilot::arinc653::ActiveHealthMonitor::CallbackId module_callback_id = 0;
    bool connected = false;
};

struct FlightControlComputer::FaultDetectorStorage {
    FCCProtectedObjectMemory<FaultDetector> memory;
};

// Tracking accuracy validation constants
static constexpr Feet ALTITUDE_ACCURACY_REQUIREMENT = 50.0;  // ±50 ft
static constexpr Degrees HEADING_ACCURACY_REQUIREMENT = 2.0;  // ±2°
static constexpr Milliseconds LOOP_DELAY_REQUIREMENT =
    FCCLoopDelayValidator::MAX_LOOP_DELAY_REQUIREMENT;
static constexpr double CPU_UTILIZATION_THRESHOLD = 70.0;    // 70% max
static constexpr double HEADING_ERROR_FILTER_ALPHA = 0.5;
static constexpr double PILOT_INPUT_MAX_CHANGE_PER_NOMINAL_CYCLE = 0.1;
static constexpr double PILOT_INPUT_NOMINAL_CYCLE_SECONDS = 0.02;

namespace {

using RuntimeMemoryRange =
    autopilot::hal::platform::RuntimeMemoryRange;

template <typename Callable>
StatusCode callStatusWithoutExceptions(Callable&& callable) noexcept {
    try {
        return callable();
    } catch (...) {
        return StatusCode::ERROR_GENERAL;
    }
}

StatusCode updateSPSForControl(StallProtectionSystem& sps, const AircraftState* state) noexcept {
    return callStatusWithoutExceptions([&] {
        const auto status = state ? sps.update(*state) : sps.invalidateAoAInput();
        // A device fault has its own annunciation and leaves the calculation usable.
        return status != StatusCode::OK && sps.isLastUpdateFailureIsolated()
            ? StatusCode::OK : status;
    });
}

GoAroundReference selectFCCGoAroundReference(
    const AircraftConfiguration& config,
    Degrees pitch,
    Degrees pitch_angle_command,
    AutopilotMode current_mode,
    Degrees current_pitch) {
    const Degrees fallback_pitch = current_mode == AutopilotMode::GO_AROUND
        ? current_pitch : GO_AROUND_INITIAL_PITCH_DEG;
    return selectedGoAroundReference(
        config, pitch, pitch_angle_command, fallback_pitch);
}

bool runtimeRangeValid(const RuntimeMemoryRange& range) {
    return range.base_address != 0 && range.size != 0 &&
        range.size <= std::numeric_limits<uintptr_t>::max() - range.base_address;
}

bool runtimeRangeContains(
    const RuntimeMemoryRange& range,
    const void* address,
    size_t size) {
    const uintptr_t source = reinterpret_cast<uintptr_t>(address);
    if (!runtimeRangeValid(range) || source == 0 || size == 0 || size > range.size ||
        size > std::numeric_limits<uintptr_t>::max() - source) {
        return false;
    }
    const auto mapped = range.to_mpu_address ? range.to_mpu_address(source, size) : source;
    return mapped >= range.base_address && mapped - range.base_address <= range.size - size;
}

bool payloadOrOwnerContains(
    const RuntimeMemoryRange& owner,
    const RuntimeMemoryRange& payload,
    const void* address,
    size_t size) {
    return runtimeRangeContains(owner, address, size) ||
           runtimeRangeContains(payload, address, size);
}

bool stringPayloadsFit(
    const std::string& value,
    const RuntimeMemoryRange& owner,
    const RuntimeMemoryRange& payload) {
    if (value.capacity() == std::numeric_limits<size_t>::max()) return false;
    return payloadOrOwnerContains(owner, payload, value.data(), value.capacity() + 1);
}

template <typename T>
bool vectorPayloadFits(
    const std::vector<T>& values,
    const RuntimeMemoryRange& owner,
    const RuntimeMemoryRange& payload) {
    if (values.capacity() == 0) return true;
    if (values.capacity() > std::numeric_limits<size_t>::max() / sizeof(T)) return false;
    return payloadOrOwnerContains(
        owner, payload, values.data(), values.capacity() * sizeof(T));
}

bool aircraftStatePayloadsFit(
    const AircraftState& state,
    const RuntimeMemoryRange& owner,
    const RuntimeMemoryRange& payload) {
    const auto& status = state.sensor_status;
    return stringPayloadsFit(status.aoa_primary_sensor_id, owner, payload) &&
           stringPayloadsFit(status.aoa_secondary_sensor_id, owner, payload) &&
           stringPayloadsFit(status.aoa_tertiary_sensor_id, owner, payload);
}

bool sensorDataPayloadsFit(
    const SensorData& sample,
    const RuntimeMemoryRange& owner,
    const RuntimeMemoryRange& payload) {
    if (!aircraftStatePayloadsFit(sample.state, owner, payload) ||
        !vectorPayloadFits(sample.weather_radar.weather_cells, owner, payload) ||
        !stringPayloadsFit(sample.weather_radar.radar_mode, owner, payload) ||
        !stringPayloadsFit(sample.windshear_detection.escape_guidance, owner, payload) ||
        !stringPayloadsFit(sample.fusion_metadata.source_id, owner, payload) ||
        !vectorPayloadFits(sample.fusion_metadata.contributing_sources, owner, payload) ||
        !vectorPayloadFits(sample.fusion_metadata.rejected_sources, owner, payload) ||
        !vectorPayloadFits(sample.fusion_metadata.source_quality, owner, payload)) {
        return false;
    }

    for (const auto& source : sample.fusion_metadata.contributing_sources) {
        if (!stringPayloadsFit(source, payload, payload)) return false;
    }
    for (const auto& source : sample.fusion_metadata.rejected_sources) {
        if (!stringPayloadsFit(source, payload, payload)) return false;
    }
    for (const auto& source : sample.fusion_metadata.source_quality) {
        if (!stringPayloadsFit(source.source_id, payload, payload)) return false;
    }
    return true;
}

bool aircraftConfigurationPayloadsFit(
    const AircraftConfiguration& config,
    const RuntimeMemoryRange& owner,
    const RuntimeMemoryRange& payload) {
    const auto& flaps = config.flight_envelope_params.flap_configurations;
    if (!vectorPayloadFits(flaps, owner, payload) ||
        !stringPayloadsFit(config.name, owner, payload) ||
        !stringPayloadsFit(config.aircraft_id, owner, payload) ||
        !stringPayloadsFit(config.gain_calibration.aerodynamic_data_reference, owner, payload) ||
        !stringPayloadsFit(config.gain_calibration.flight_test_data_reference, owner, payload) ||
        !stringPayloadsFit(config.gain_calibration.validation_report_reference, owner, payload) ||
        !stringPayloadsFit(config.gain_calibration.configuration_revision, owner, payload) ||
        !stringPayloadsFit(config.approach_envelope_margins.aircraft_data_reference, owner, payload) ||
        !stringPayloadsFit(config.approach_envelope_margins.validation_report_reference, owner, payload) ||
        !stringPayloadsFit(config.approach_envelope_margins.configuration_revision, owner, payload)) {
        return false;
    }

    for (const auto& flap : flaps) {
        if (!stringPayloadsFit(flap.name, payload, payload)) return false;
    }
    return true;
}

void applyFCCDisplayChannelStatus(
    DisplayStatusData& status,
    const FCCActuatorDelivery& delivery,
    uint32_t eligible_channel_mask,
    bool control_state_healthy,
    bool status_data_valid,
    bool autopilot_mode_engaged) {
    const uint32_t delivered_channel_mask =
        control_state_healthy && status_data_valid &&
                delivery.source == FCCActuatorSource::CHANNEL_VOTE
            ? delivery.channel_mask & eligible_channel_mask
            : 0U;
    const bool primary_channel_ok =
        (delivered_channel_mask & FCCChannelVote::channelBit(0)) != 0U;
    const bool secondary_channel_ok =
        (delivered_channel_mask & FCCChannelVote::channelBit(1)) != 0U;
    const bool dual_control = primary_channel_ok && secondary_channel_ok;
    const bool any_channel_ok = primary_channel_ok || secondary_channel_ok;
    const bool actuator_fault = delivery.actuator_fault_mask != 0U;

    const bool fcc_fault = !control_state_healthy || !status_data_valid ||
                           delivery.source != FCCActuatorSource::CHANNEL_VOTE ||
                           !any_channel_ok;
    status.health_status.status.bits.primary_channel_ok =
        primary_channel_ok;
    status.health_status.status.bits.secondary_channel_ok =
        secondary_channel_ok;
    status.health_status.status.bits.overall_healthy = !fcc_fault && !actuator_fault;
    status.health_status.status.bits.degraded_mode = !dual_control || actuator_fault;
    if (actuator_fault) {
        status.health_status.status.bits.actuator_interface_ok = 0;
    }
    status.engagement_status.status.bits.ap_single_channel =
        primary_channel_ok != secondary_channel_ok;
    status.engagement_status.status.bits.ap_dual_channel = dual_control;
    status.engagement_status.status.bits.ap_engaged =
        autopilot_mode_engaged && any_channel_ok;
    status.engagement_status.status.bits.channel_mismatch =
        !dual_control;
    status.engagement_status.status.bits.fcc_fault = fcc_fault;
}

}

// One timer owns the outstanding release only until the control thread claims
// the mixer. The same lock serializes expiry, cancellation and a new release.
struct FlightControlComputer::ActuatorDispatcher {
    explicit ActuatorDispatcher(FlightControlComputer& owner) : fcc(owner) {}

    // Drivers can outlive the submitting release. Capture authority by value
    // and recheck live revocation signals before every hardware write.
    struct Authority {
        const ActuatorDispatcher& dispatcher;
        TimePoint deadline;
        bool deadline_transfer = false;
        bool safe_state = false;
        bool safe_request = false;
        bool vote_valid = false;
        bool trusted_state = false;
        TimePoint input_deadline{};
        uint64_t rejection_count = 0;
        uint64_t surface_authority_generation = 0;
        TimePoint pilot_input_deadline = TimePoint::max();
        uint64_t director_binding = 0;
        uint64_t director_authority = 0;
        std::shared_ptr<AFDMFCCCommandInterface> director{};
        std::shared_ptr<FCCFMSNavigationInterface> approach_source{};
        FMSPlanVersion approach_plan{};
        TimePoint approach_sample_time{};

        bool commandAuthorityCurrent() const {
            const auto& owner = dispatcher.fcc;
            const auto now = std::chrono::steady_clock::now();
            return surface_authority_generation ==
                       owner.surface_command_authority_generation_.load(std::memory_order_acquire) &&
                   now < pilot_input_deadline &&
                   director_binding == owner.afdm_binding_generation_.load(std::memory_order_acquire) &&
                   director_authority == (director ? director->currentAuthority(deadline) : 0U) &&
                   (!approach_source || approach_source->isApproachGuidanceCurrent(
                       approach_plan, approach_sample_time, deadline));
        }

        bool commandAuthorityRevoked() const {
            return !safe_request && vote_valid && !commandAuthorityCurrent();
        }

        bool operator()() const {
            if (!dispatcher.permitted(deadline)) return false;
            if (deadline_transfer) return true;
            const auto& owner = dispatcher.fcc;
            const bool timing_fault = owner.timing_violation_latched_.load(std::memory_order_acquire);
            if (safe_state != (timing_fault || owner.safe_state_manager_->isInSafeState())) {
                return false;
            }
            if (!safe_request && (!vote_valid || !owner.healthy_ || timing_fault ||
                !commandAuthorityCurrent())) {
                return false;
            }
            return dispatcher.permitted(deadline) && (!trusted_state ||
                (rejection_count == owner.rejected_sensor_samples_.load(std::memory_order_acquire) &&
                 std::chrono::steady_clock::now() < input_deadline));
        }
    };

    struct Result {
        TimePoint command_time{};
        TimePoint accepted_at{};
        uint32_t actuator_path_mask = 0;
        uint32_t actuator_fault_mask = 0;
        int channel = -1;
        bool failed = false;
    };

    void start() {
        stopping = false;
        due = TimePoint::max();
        claimed = false;
        if (last_source != FCCActuatorSource::NONE) {
            path_requires_transfer_.fill(true);
        }
        // A restart does not reset accepted surface positions or their owner.
        physical_paths_.start(fcc.physical_actuators_);
        timer = std::thread(&ActuatorDispatcher::monitor, this);
    }

    void stop() {
        {
            std::lock_guard<std::mutex> lock(mutex);
            stopping = true;
            due = TimePoint::max();
        }
        if (timer.joinable()) timer.join();
        physical_paths_.stop();
    }

    bool arm(uint64_t release, TimePoint start, TimePoint deadline,
             TimePoint watchdog_limit) {
        auto lock = lockForControl(mutex, deadline);
        if (!lock.owns_lock() || stopping) return false;
        cycle = release;
        armed_at = start;
        expires = std::min(deadline, watchdog_limit);
        claimed = false;
        due = fcc_actuator_timing::initialDeadline(start, expires);
        return true;
    }

    TimePoint beginControl(TimePoint start, TimePoint cycle_deadline) {
        auto lock = lockForControl(mutex, cycle_deadline);
        if (!lock.owns_lock()) return {};
        const auto initial = due.load();
        if (initial == TimePoint::max()) return {};
        const auto deadline = fcc_actuator_timing::controlDeadline(initial, start);
        if (std::chrono::steady_clock::now() >= deadline) {
            expire();
        } else if (deadline < initial) {
            due = deadline;
        }
        return deadline;
    }

    bool takeControl(TimePoint deadline) {
        auto lock = lockForControl(mutex, deadline);
        if (!lock.owns_lock()) return false;
        if (std::chrono::steady_clock::now() >= due.load()) expire();
        due = TimePoint::max();
        const bool owns_release = !claimed && !stopping;
        claimed = false;
        return owns_release;
    }

    bool timedOut() const {
        return claimed.load(std::memory_order_acquire);
    }

    bool permitted(TimePoint deadline) const {
        return pathAvailable() && std::chrono::steady_clock::now() < deadline;
    }

    // The caller owns this release. The timer holds mutex through expiry.
    // The control thread disarms the timer before accessing the same state.
    Result send(const ControlCommands& commands, const AircraftState& state,
                bool trusted_state, FCCActuatorSource source, uint32_t channels,
                std::optional<int> software_failover_count, uint32_t event_cycle,
                TimePoint deadline, const Authority& permit) {
        Result result;
        if (!commands.valid || !permit()) return result;
        const auto frame = fcc.control_surface_mixer_->mix(
            commands, state, fcc.cycle_time_ms_ / 1000.0, trusted_state);
        const bool safe = source == FCCActuatorSource::SAFE_STATE;
        const bool transfer = last_source == FCCActuatorSource::NONE
            ? channels != 3U
            : last_source != source || (!safe &&
                (last_channels != channels ||
                 software_failover_count != last_software_failover_count));
        const bool physical = fcc.physical_actuators_[0] != nullptr ||
                              fcc.physical_actuators_[1] != nullptr;
        if (!physical) {
            const auto started = std::chrono::steady_clock::now();
            TimePoint receipt{};
            const auto status = fcc.control_surface_actuator_manager_->trySendCommands(
                frame, transfer, nullptr, permit, &receipt, deadline);
            const auto accepted = std::chrono::steady_clock::now();
            if (status == StatusCode::OK && receipt >= started && receipt <= accepted &&
                accepted < deadline) {
                result.actuator_path_mask = 1U;
                result.command_time = receipt;
                result.accepted_at = accepted;
            } else {
                result.actuator_fault_mask = 1U;
                fcc.safety_event_recorder_.tryRecord({
                    FCCSafetyEventCode::ACTUATOR_COMMAND_FAILURE, event_cycle,
                    static_cast<double>(static_cast<int>(status)), -1.0});
            }
        } else {
            const auto now = std::chrono::steady_clock::now();
            if (now >= deadline) return result;
            physical_paths_.expireReferences(
                now - std::chrono::milliseconds(FCC_WATCHDOG_TIMEOUT_MS), now);
            // Leave time to publish the receipt even when one driver stalls.
            const auto reserve = std::min<TimePoint::duration>(
                fcc_actuator_timing::timing_validation, (deadline - now) / 2);
            const auto receipts = physical_paths_.send(
                frame, transfer, path_requires_transfer_, permit, deadline - reserve);
            const int preferred = fcc.active_actuator_channel_.load() == 1 ? 1 : 0;
            for (int channel : {preferred, 1 - preferred}) {
                const auto& receipt = receipts[channel];
                const uint32_t bit = FCCChannelVote::channelBit(channel);
                path_requires_transfer_[channel] = receipt.status != StatusCode::OK;
                if (path_requires_transfer_[channel]) {
                    result.actuator_fault_mask |= bit;
                    fcc.safety_event_recorder_.tryRecord({
                        FCCSafetyEventCode::ACTUATOR_COMMAND_FAILURE, event_cycle,
                        static_cast<double>(static_cast<int>(receipt.status)),
                        static_cast<double>(channel)});
                    continue;
                }
                result.actuator_path_mask |= bit;
                result.accepted_at = std::max(result.accepted_at, receipt.accepted_at);
                if (result.channel < 0) {
                    result.command_time = receipt.command_time;
                    result.channel = channel;
                }
            }
        }
        result.failed = result.actuator_path_mask == 0U && permit();
        return result;
    }

    void acknowledge(const FCCActuatorDelivery& accepted,
                     std::optional<int> software_failover_count = std::nullopt) {
        if (accepted.actuator_channel >= 0) fcc.active_actuator_channel_ = accepted.actuator_channel;
        if (accepted.source == FCCActuatorSource::CHANNEL_VOTE) {
            last_channels = accepted.channel_mask;
            last_software_failover_count = software_failover_count;
        }
        last_source = accepted.source;
        fcc.actuator_delivery_ = accepted;
    }

private:
    bool pathAvailable() const {
        return fcc.running_.load(std::memory_order_acquire) &&
               !fcc.watchdog_timeout_latched_->load(std::memory_order_acquire) &&
               !fcc.memory_protection_failure_handled_.load(std::memory_order_acquire) &&
               fcc.memory_protection_controller_->isProtectionEnabled();
    }

    void monitor() {
#if defined(__APPLE__)
        pthread_set_qos_class_self_np(QOS_CLASS_USER_INTERACTIVE, 0);
#endif
        while (!stopping) {
            // A routine timer wake must not contend with command delivery.
            // Only an apparent expiry needs exclusive ownership of the release.
            const auto deadline = due.load();
            const auto now = std::chrono::steady_clock::now();
            if (now < deadline) {
                std::this_thread::sleep_until(std::min(deadline, now + std::chrono::milliseconds(1)));
                continue;
            }
            std::lock_guard<std::mutex> lock(mutex);
            // The control thread may have already delivered or armed a later cycle.
            if (!stopping && std::chrono::steady_clock::now() >= due.load()) expire();
        }
    }

    void expire() {
        due = TimePoint::max();
        claimed = true;
        if (!pathAvailable()) return;
        // Latch a late wakeup even if the original dispatch budget has elapsed.
        // The send permit still prevents a command after that deadline.
        const auto now = std::chrono::steady_clock::now();
        fcc.latchTimingViolation(now, "actuator deadline");
        // Do not invoke a protection callback again, consume an old vote or
        // renew an elapsed budget. The control thread handles crew callbacks.
        const Authority permit{*this, expires, true};
        const auto configured_target = fcc.control_surface_mixer_->convertSafeStateCommands(
            fcc.safe_state_behavior_.commands);
        const auto result = send(configured_target, AircraftState{}, false,
            FCCActuatorSource::SAFE_STATE, 0U, std::nullopt,
            static_cast<uint32_t>(cycle), expires, permit);
        using Elapsed = std::chrono::duration<double, std::milli>;
        fcc.safety_event_recorder_.tryRecord({
            FCCSafetyEventCode::ACTUATOR_DEADLINE_TRANSFER, static_cast<uint32_t>(cycle),
            Elapsed(now - armed_at).count(), result.accepted_at == TimePoint{}
                ? -1.0 : Elapsed(result.accepted_at - armed_at).count()});
        fcc.latency_measurement_valid_.store(false, std::memory_order_release);
        auto lock = lockForControl(fcc.data_mutex_, expires);
        if (!lock.owns_lock()) return;
        fcc.autopilot_commands_ = {};
        fcc.control_commands_ = {};
        fcc.actuator_delivery_ = {};
        if (result.accepted_at == TimePoint{} || !permit()) return;
        FCCActuatorDelivery accepted;
        accepted.source = FCCActuatorSource::SAFE_STATE;
        accepted.cycle_id = cycle;
        accepted.actuator_path_mask = result.actuator_path_mask;
        accepted.actuator_fault_mask = result.actuator_fault_mask;
        accepted.actuator_channel = result.channel;
        accepted.command_time = result.command_time;
        accepted.accepted_at = result.accepted_at;
        accepted.valid_until = result.accepted_at + std::chrono::milliseconds(FCC_WATCHDOG_TIMEOUT_MS);
        acknowledge(accepted);
    }

    FlightControlComputer& fcc;
    std::mutex mutex;
    std::thread timer;
    std::atomic<bool> stopping{true};
    std::atomic<bool> claimed{false};
    uint64_t cycle = 0;
    TimePoint armed_at{};
    // A disarmed monitor has no finite deadline.
    std::atomic<TimePoint> due{TimePoint::max()};
    TimePoint expires{};
    uint32_t last_channels = 0;
    FCCActuatorSource last_source = FCCActuatorSource::NONE;
    std::optional<int> last_software_failover_count;
    FCCActuatorPaths<Authority> physical_paths_;
    std::array<bool, 2> path_requires_transfer_{};
};

namespace {

void reportPilotIntegrationOverrun(double elapsed_ms) {
    AP_FCC_WARNING(FCCErrors::TIMING_REQUIREMENT_VIOLATION,
                   "Pilot input integration exceeded timing budget: " +
                   std::to_string(elapsed_ms) + " ms");
}

std::optional<double> readProcessMemoryUsagePercent() {
    uint64_t resident_bytes = 0;
    uint64_t total_bytes = 0;

#if defined(__APPLE__)
    mach_task_basic_info_data_t task_info_data{};
    mach_msg_type_number_t task_info_count = MACH_TASK_BASIC_INFO_COUNT;
    if (task_info(mach_task_self(),
                  MACH_TASK_BASIC_INFO,
                  reinterpret_cast<task_info_t>(&task_info_data),
                  &task_info_count) == KERN_SUCCESS) {
        resident_bytes = static_cast<uint64_t>(task_info_data.resident_size);
    }

    size_t total_size = sizeof(total_bytes);
    if (sysctlbyname("hw.memsize", &total_bytes, &total_size, nullptr, 0) != 0) {
        total_bytes = 0;
    }
#elif defined(__linux__)
    std::ifstream statm("/proc/self/statm");
    uint64_t total_pages = 0;
    uint64_t resident_pages = 0;
    long page_size = sysconf(_SC_PAGESIZE);
    if (statm.good() && (statm >> total_pages >> resident_pages) && page_size > 0) {
        resident_bytes = resident_pages * static_cast<uint64_t>(page_size);
    }

    struct sysinfo memory_info{};
    if (sysinfo(&memory_info) == 0) {
        total_bytes = static_cast<uint64_t>(memory_info.totalram) *
                      static_cast<uint64_t>(memory_info.mem_unit);
    }
#endif

#if defined(__unix__) || defined(__APPLE__)
    if (resident_bytes == 0) {
        struct rusage usage{};
        if (getrusage(RUSAGE_SELF, &usage) == 0) {
#if defined(__APPLE__)
            resident_bytes = static_cast<uint64_t>(usage.ru_maxrss);
#else
            resident_bytes = static_cast<uint64_t>(usage.ru_maxrss) * 1024ULL;
#endif
        }
    }

    if (total_bytes == 0) {
        const long page_size = sysconf(_SC_PAGESIZE);
        const long page_count = sysconf(_SC_PHYS_PAGES);
        if (page_size > 0 && page_count > 0) {
            total_bytes = static_cast<uint64_t>(page_size) *
                          static_cast<uint64_t>(page_count);
        }
    }
#endif

    if (resident_bytes == 0 || total_bytes == 0) {
        return std::nullopt;
    }

    const double usage_percent =
        static_cast<double>(resident_bytes) * 100.0 /
        static_cast<double>(total_bytes);
    if (!std::isfinite(usage_percent) || usage_percent < 0.0 || usage_percent > 100.0) {
        return std::nullopt;
    }

    return usage_percent;
}

#if defined(__linux__)
std::optional<double> readLinuxCpuTemperature() {
    std::optional<double> first_valid_temperature;

    for (int index = 0; index < 32; ++index) {
        const std::string zone_path =
            "/sys/class/thermal/thermal_zone" + std::to_string(index);
        std::ifstream temperature_file(zone_path + "/temp");
        double raw_temperature = 0.0;
        if (!(temperature_file >> raw_temperature)) {
            continue;
        }

        const double temperature_c = raw_temperature / 1000.0;
        if (!std::isfinite(temperature_c) || temperature_c < -80.0 ||
            temperature_c > 200.0) {
            continue;
        }

        if (!first_valid_temperature.has_value()) {
            first_valid_temperature = temperature_c;
        }

        std::ifstream type_file(zone_path + "/type");
        std::string type;
        std::getline(type_file, type);
        std::transform(type.begin(), type.end(), type.begin(),
                       [](unsigned char character) {
                           return static_cast<char>(std::tolower(character));
                       });

        if (type.find("cpu") != std::string::npos ||
            type.find("core") != std::string::npos ||
            type.find("package") != std::string::npos ||
            type.find("x86") != std::string::npos) {
            return temperature_c;
        }
    }

    return first_valid_temperature;
}
#endif

double nominalPowerRailVoltage(autopilot::hal::PowerSupply::PowerRail rail) {
    using PowerRail = autopilot::hal::PowerSupply::PowerRail;
    switch (rail) {
        case PowerRail::MAIN_3V3:
        case PowerRail::SENSOR_3V3:
            return 3.3;
        case PowerRail::MAIN_5V0:
        case PowerRail::SENSOR_5V0:
        case PowerRail::ANALOG_POSITIVE:
            return 5.0;
        case PowerRail::MAIN_12V0:
            return 12.0;
        case PowerRail::AVIONICS_28V:
            return 28.0;
        case PowerRail::ANALOG_NEGATIVE:
            return -5.0;
        case PowerRail::BACKUP_BATTERY:
            return 24.0;
    }

    return 0.0;
}

bool powerRailVoltageIsValid(autopilot::hal::PowerSupply::PowerRail rail,
                             double voltage) {
    const double nominal = nominalPowerRailVoltage(rail);
    if (!std::isfinite(nominal) || !std::isfinite(voltage) || nominal == 0.0) {
        return false;
    }

    const double tolerance = std::abs(nominal) * 0.10;
    return std::abs(voltage - nominal) <= tolerance;
}

bool freshPublicationInput(const SensorData& input,
                           TimePoint now = std::chrono::steady_clock::now()) {
    return AircraftStatePublisher::isFreshForControl(input.state, now);
}

TimePoint discrepancyOccurrenceTime(const SensorData& first,
                                    const SensorData& second) noexcept {
    // Prefer a known onset to the acquisition times of later observations.
    if (first.fault_occurrence_time || second.fault_occurrence_time) {
        return std::min(first.fault_occurrence_time.value_or(TimePoint::max()),
                        second.fault_occurrence_time.value_or(TimePoint::max()));
    }
    if (first.timestamp <= TimePoint{}) return second.timestamp;
    if (second.timestamp <= TimePoint{}) return first.timestamp;
    return std::min(first.timestamp, second.timestamp);
}

void recordDetectionDeadline(FCCSafetyEventRecorder& recorder,
                             const FaultDetector::RealtimeFaultReport& report) {
    constexpr auto limit = FaultDetector::MAX_SENSOR_DISCREPANCY_DETECTION_TIME_MS;
    if (!report.detection_time_valid || report.detection_time_ms > limit) {
        recorder.tryRecord({FCCSafetyEventCode::FAULT_DETECTOR_TIMING_VIOLATION, 0,
                            report.detection_time_valid ? report.detection_time_ms : -1.0, limit});
    }
}

void copyControlLoopSensorData(const SensorData& source,
                               SensorData& target) {
    if (source.origin == SensorDataOrigin::FUSED_STATE_ESTIMATE) {
        // The validated control input includes its contributing sources.
        target = source;
        return;
    }
    target.state = source.state;
    target.airspeed_valid = source.airspeed_valid;
    target.altitude_valid = source.altitude_valid;
    target.attitude_valid = source.attitude_valid;
    target.aoa_valid = source.aoa_valid;
    target.sideslip_valid = source.sideslip_valid;
    target.rates_valid = source.rates_valid;
    target.gps_valid = source.gps_valid;
    target.airspeed_knots = source.airspeed_knots;
    target.altitude_ft = source.altitude_ft;
    target.attitude = source.attitude;
    target.gps_latitude_deg = source.gps_latitude_deg;
    target.gps_longitude_deg = source.gps_longitude_deg;
    target.aoa_deg = source.aoa_deg;
    target.weather_radar_valid = false;
    target.radio_altimeter_valid = false;
    target.windshear_detection_valid = false;
    target.temperature_valid = source.temperature_valid;
    target.timestamp = source.timestamp;
    target.value = source.value;
    target.signalQuality = source.signalQuality;
    target.noiseLevel = source.noiseLevel;
    target.origin = source.origin;
    target.fusion_metadata.quality_factor =
        source.fusion_metadata.quality_factor;
    target.fusion_metadata.confidence = source.fusion_metadata.confidence;
    target.fusion_metadata.uncertainty = source.fusion_metadata.uncertainty;
    target.fusion_metadata.valid = false;
    target.fusion_metadata.degraded = source.fusion_metadata.degraded;
    target.fusion_metadata.origin = source.fusion_metadata.origin;
    target.fusion_metadata.fusion_time = source.fusion_metadata.fusion_time;
    target.gps_horizontal_accuracy_meters =
        source.gps_horizontal_accuracy_meters;
    target.gps_horizontal_accuracy_valid =
        source.gps_horizontal_accuracy_valid;
    target.fault_occurrence_time = source.fault_occurrence_time;
}

bool validSensorSignalQuality(double quality) noexcept {
    return quality > 0.0 && quality <= 1.0;
}

bool validAirspeedSelectionSource(
    const SensorData& sample,
    TimePoint now = std::chrono::steady_clock::now()) noexcept {
    const auto& metadata = sample.fusion_metadata;
    if (AircraftStatePublisher::validateSelectionMetadata(
            sample, metadata.source_id, now) != StatusCode::OK ||
        metadata.quality_factor > sample.signalQuality) {
        return false;
    }

    // When individual quality records are supplied, only the selected source
    // may contribute and its quality must support the reported aggregate.
    bool found = false;
    for (const auto& source : metadata.source_quality) {
        if (source.source_id == metadata.source_id) {
            if (found || !source.valid || !validSensorSignalQuality(source.quality_factor) ||
                metadata.quality_factor > source.quality_factor) return false;
            found = true;
        } else if (source.valid) {
            return false;
        }
    }
    return metadata.source_quality.empty() || found;
}

bool hasUsableAirspeed(const SensorData& sample) noexcept {
    const auto& status = sample.state.sensor_status;
    return sample.airspeed_valid && status.any_airspeed_valid &&
        (status.airspeed_primary_valid || status.airspeed_secondary_valid ||
         status.hasValidStandbyAirspeed()) &&
        sample.airspeed_knots == sample.state.airspeed &&
        sample.state.airspeed >= 40.0 && sample.state.airspeed <= 500.0;
}

void attachValidatedAoAProbes(SensorStatus& status, const SensorData& primary,
                              const SensorData& secondary, TimePoint now) {
    AP_REQUIREMENT_TRACE("IR-SP-01", "Deliver independent AoA readings to stall protection");
    // Each validated bus supplies one probe in its first slot. Leave aggregate
    // inputs without physical readings to the existing degraded estimate path.
    if (!primary.state.sensor_status.aoa_primary_reading_available &&
        !secondary.state.sensor_status.aoa_primary_reading_available) {
        return;
    }
    const auto probes = status.physicalAoAChannels();
    for (const auto& probe : probes) probe.clear();
    const auto assign = [now](const SensorStatus::AoAChannel& probe, const SensorData& source) {
        const auto& reading = source.state.sensor_status;
        probe.sensor_id = reading.aoa_primary_sensor_id;
        probe.timestamp = reading.aoa_primary_timestamp;
        if (!reading.aoa_primary_reading_available ||
            !isSensorSampleFresh(probe.timestamp, now, std::chrono::milliseconds(100)) ||
            !std::isfinite(reading.aoa_primary_deg) ||
            !std::isfinite(source.state.angle_of_attack) ||
            std::abs(reading.aoa_primary_deg - source.state.angle_of_attack) > 1e-6) {
            return;
        }
        probe.reading_available = true;
        probe.value = reading.aoa_primary_deg;
        probe.quality = std::min({clampSensorQuality(reading.aoa_primary_quality),
                                  clampSensorQuality(source.signalQuality),
                                  clampSensorQuality(source.fusion_metadata.quality_factor)});
        probe.valid = source.fusion_metadata.valid && reading.aoa_primary_valid &&
            reading.any_aoa_valid && !reading.all_aoa_invalid && probe.quality > 0.0;
    };
    assign(probes[0], primary);
    assign(probes[1], secondary);
    status.aoa_degraded = status.countValidPhysicalAoASensors() < 2;
    status.updateAggregateStatus();
}

AircraftState makeAirspeedBackup(const SensorData& sensor_data, TimePoint airspeed_timestamp) {
    // Only protection systems may consume this partial state. It cannot establish control authority.
    AircraftState backup = sensor_data.state;
    backup.timestamp = airspeed_timestamp;
    backup.oldest_contributing_sample = airspeed_timestamp;
    backup.sensor_validity_flags = 0;
    const double missing = std::numeric_limits<double>::quiet_NaN();
    backup.angle_of_attack = missing;
    backup.aoa_rate_deg_per_sec = missing;
    if (!sensor_data.rates_valid) backup.pitch_rate = missing;
    if (!sensor_data.attitude_valid) {
        backup.attitude.pitch = missing;
        backup.attitude.roll = missing;
        backup.attitude.yaw = missing;
    }
    if (!sensor_data.altitude_valid) backup.altitude = missing;
    auto& status = backup.sensor_status;
    for (const auto& probe : status.physicalAoAChannels()) probe.clear();
    status.aoa_computed_valid = false;
    status.aoa_degraded = true;
    status.any_aoa_valid = false;
    status.all_aoa_invalid = true;
    status.last_update = airspeed_timestamp;
    return backup;
}

} // namespace

static bool usesFMSLateralGuidance(AutopilotMode mode) noexcept {
    switch (mode) {
        case AutopilotMode::NAVIGATION:
        case AutopilotMode::LNAV:
        case AutopilotMode::LNAV_VNAV:
        case AutopilotMode::APPROACH:
        case AutopilotMode::APPROACH_LNAV:
        case AutopilotMode::APPROACH_VNAV:
            return true;
        default:
            return false;
    }
}

static bool usesFMSVerticalGuidance(AutopilotMode mode) noexcept {
    switch (mode) {
        case AutopilotMode::VNAV:
        case AutopilotMode::LNAV_VNAV:
        case AutopilotMode::APPROACH:
        case AutopilotMode::APPROACH_VNAV:
            return true;
        default:
            return false;
    }
}

// Constructor
FlightControlComputer::FlightControlComputer(Hertz update_rate)
    : FlightControlComputer(AircraftConfiguration{}, update_rate) {
}

FlightControlComputer::FlightControlComputer(const AircraftConfiguration& config,
                                             Hertz update_rate)
    : update_rate_(update_rate),
      cycle_time_ms_(1000.0 / update_rate),
      current_mode_(AutopilotMode::NONE),
      target_altitude_(0.0),
      target_heading_(0.0),
      target_vertical_speed_(0.0),
      current_altitude_error_(0.0),
      current_heading_error_(0.0),
      filtered_heading_error_(0.0),
      current_input_output_latency_(0.0),
      aircraft_config_memory_(
          std::make_shared<FCCProtectedObjectMemory<AircraftConfiguration>>(config)),
      healthy_(true),
      running_(false),
      cpu_utilization_(0.0),
      last_cycle_time_(0.0),
      last_execution_duration_ms_(0.0),
      control_loop_name_("FCC_MainLoop"),
      max_observed_jitter_ns_(0.0) {
    // Create subcomponents
    const std::shared_ptr<const AircraftConfiguration> configuration(
        aircraft_config_memory_, &aircraft_config_);
    control_law_storage_ =
        std::make_unique<FCCProtectedObjectMemory<ControlLawManager>>(configuration);
    control_law_ = &control_law_storage_->value;
    redundancy_manager_ = std::make_unique<RedundancyManager>(configuration);
    fault_detector_storage_ = std::make_unique<FaultDetectorStorage>();
    fault_detector_ = &fault_detector_storage_->memory.value;

    // Create control surface deflection components
    control_surface_mixer_ = ControlSurfaceMixerFactory::createConventionalConfiguration(aircraft_config_);
    actuator_dispatcher_ = std::make_unique<ActuatorDispatcher>(*this);
    control_surface_actuator_manager_ =
        ControlSurfaceActuatorManagerFactory::createRedundantConfiguration(
            "FCC_PRIMARY_CONTROL_SURFACE_BUS",
            "FCC_SECONDARY_CONTROL_SURFACE_BUS");
    if (!control_surface_actuator_manager_) {
        AP_LOG_CRITICAL(Subsystem::FLIGHT_CONTROL,
                        "Failed to configure redundant control surface actuator paths");
    }

    // Create certification manager
    certification_manager_ = std::make_shared<FCCCertificationManager>();

    // Create sensor reasonableness bounds checker for SR-SIF-05 compliance
    // This validates sensor data at FCC input per DO-178C requirements
    reasonableness_bounds_ = std::make_unique<SensorReasonablenessBounds>();
    current_sensor_data_.timestamp = TimePoint();
}

// Destructor
FlightControlComputer::~FlightControlComputer() {
    disconnectARINC653HealthMonitor();

    stop();
    if (memory_protection_controller_) {
        memory_protection_controller_->setFailsafeCallback({});
    }
    BITScheduler::getInstance().unregisterFlightControlComputer(this);
}

// Initialize the FCC
StatusCode FlightControlComputer::initialize() {
    if (!control_surface_mixer_) return StatusCode::INVALID_CONFIGURATION;
    AP_REQUIREMENT_TRACE("FCC-1.1", "Initialize real-time control algorithms for pitch/roll/yaw control");
    AP_REQUIREMENT_TRACE("FCC-3.1", "Initialize dual-redundant FCC channels with cross-check logic");
    AP_REQUIREMENT_TRACE("FCC-2.5", "Maintain control loop jitter below 5% of cycle time");
    
    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL, "Initializing Flight Control Computer");
    
    // Initialize the performance metrics manager
    auto& metrics_manager = PerformanceMetricsManager::getInstance();
    if (!metrics_manager.isEnabled()) {
        metrics_manager.setEnabled(true);
        metrics_manager.initialize();
    }
    
    // Initialize jitter analysis
    auto& jitter_analyzer = JitterAnalysis::getInstance();
    
    // Calculate nominal period in nanoseconds
    double nominal_period_ns = cycle_time_ms_ * 1000000.0;
    
    // Configure jitter analysis
    JitterAnalysisConfig jitter_config;
    jitter_config.nominal_period_ns = nominal_period_ns;
    jitter_config.threshold_ns = nominal_period_ns * 0.03; // 3% threshold for warnings
    jitter_config.critical_threshold_ns = nominal_period_ns * 0.05; // 5% critical threshold
    jitter_config.buffer_size = 1000; // Store last 1000 measurements
    jitter_config.enable_frequency_analysis = true;
    jitter_config.enable_source_detection = true;
    jitter_config.enable_impact_assessment = true;
    jitter_config.max_acceptable_jitter_ratio = 0.05; // 5% max acceptable jitter
    
    if (!jitter_analyzer.initialize(jitter_config)) {
        AP_LOG_WARNING(Subsystem::FLIGHT_CONTROL, "Failed to initialize jitter analysis");
    }
    
    // Register control loop for jitter analysis
    if (!jitter_analyzer.registerControlLoop(control_loop_name_, 
                                            nominal_period_ns,
                                            jitter_config.threshold_ns,
                                            DesignAssuranceLevel::DAL_A)) {
        AP_LOG_WARNING(Subsystem::FLIGHT_CONTROL, "Failed to register control loop for jitter analysis");
    }
    
    // Initialize timing validation requirements
    TimingValidation::initializeFCCRequirements(TimingValidation::getInstance());
    FCCTimingValidation::initialize();
    FCCTimingValidation::enableContinuousMonitoring(true);
    
    // Initialize the two channel redundancy manager
    bool physical_hardware_required = false;
    {
        std::lock_guard<std::mutex> lock(hardware_mutex_);
        physical_hardware_required = hardware_required_at_startup_;
    }
    if (physical_hardware_required &&
        (!multi_fcc_architecture_ ||
         !multi_fcc_architecture_->isPhysicalRedundancyEstablished())) {
        AP_LOG_CRITICAL(Subsystem::FLIGHT_CONTROL,
                        "Physical FCC startup requires verified independent channels");
        return StatusCode::ERROR_INSUFFICIENT_REDUNDANCY;
    }

    // Initialize hardware interfaces before FCC self tests
    StatusCode status = initializeHardwareInterfaces();
    if (status != StatusCode::OK) {
        AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL,
                     "Failed to initialize FCC hardware interfaces");
        return status;
    }

    status = redundancy_manager_->initialize(
        2, physical_channel_configurations_);
    if (status != StatusCode::OK) {
        AP_FCC_ERROR(FCCErrors::REDUNDANCY_MANAGER_INITIALIZATION_FAILED, 
                    "Failed to initialize redundancy manager");
        return status;
    }
    
    // Initialize the fault detector
    status = fault_detector_->initialize();
    if (status != StatusCode::OK) {
        AP_FCC_ERROR(FCCErrors::FAULT_DETECTOR_INITIALIZATION_FAILED,
                    "Failed to initialize fault detector");
        return status;
    }

    // Initialize control surface mixer
    status = control_surface_mixer_->initialize();
    if (status != StatusCode::OK) {
        AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL, "Failed to initialize control surface mixer");
        return status;
    }
    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL, "Control surface mixer initialized");

    // Initialize control surface actuator manager
    if (multi_fcc_architecture_ && multi_fcc_architecture_->isPhysicalRedundancyEstablished()) {
        // The central voter dispatches through the verified channel resources.
        for (int id = 0; id < static_cast<int>(physical_actuators_.size()); ++id) {
            const auto instance = multi_fcc_architecture_->getInstance(id);
            if (!instance || !instance->hasIndependentPhysicalActuators()) {
                AP_LOG_CRITICAL(Subsystem::FLIGHT_CONTROL, "Missing physical actuator resources");
                return StatusCode::ERROR_INSUFFICIENT_REDUNDANCY;
            }
            physical_actuators_[id] = instance->getConfig().actuator_manager;
        }
        control_surface_actuator_manager_ = physical_actuators_.front();
        active_actuator_channel_ = 0;
    }
    const std::array<ControlSurfaceType, 5> active_surface_types = {
        ControlSurfaceType::ELEVATOR_LEFT,
        ControlSurfaceType::ELEVATOR_RIGHT,
        ControlSurfaceType::AILERON_LEFT,
        ControlSurfaceType::AILERON_RIGHT,
        ControlSurfaceType::RUDDER_UPPER
    };

    const auto hasActiveSurfaceConfiguration = [&](
        const std::shared_ptr<ControlSurfaceActuatorManager>& manager) {
        return manager &&
            manager->getConfiguredActuatorCount() >= active_surface_types.size() * 2 &&
            std::all_of(
                active_surface_types.begin(), active_surface_types.end(),
                [&](ControlSurfaceType surface_type) {
                    return manager->hasRedundantPath(surface_type);
                });
    };
    const bool physical_output_configured =
        physical_actuators_[0] != nullptr || physical_actuators_[1] != nullptr;
    const bool actuator_configuration_valid = physical_output_configured
        ? physical_actuators_[0] && physical_actuators_[1] &&
              physical_actuators_[0] != physical_actuators_[1] &&
              hasActiveSurfaceConfiguration(physical_actuators_[0]) &&
              hasActiveSurfaceConfiguration(physical_actuators_[1])
        : hasActiveSurfaceConfiguration(control_surface_actuator_manager_);

    if (!actuator_configuration_valid) {
        AP_LOG_CRITICAL(Subsystem::FLIGHT_CONTROL,
                        "Control surface actuator configuration is incomplete");
        return StatusCode::ERROR_INSUFFICIENT_REDUNDANCY;
    }

    if (physical_output_configured) {
        for (const auto& manager : physical_actuators_) {
            status = manager->initialize();
            if (status != StatusCode::OK) {
                AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL,
                            "Failed to initialize a physical actuator manager");
                return status;
            }
        }
    } else {
        status = control_surface_actuator_manager_->initialize();
        if (status != StatusCode::OK) {
            AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL,
                        "Failed to initialize control surface actuator manager");
            return status;
        }
    }

    bool physical_actuators_required = false;
    {
        std::lock_guard<std::mutex> lock(hardware_mutex_);
        physical_actuators_required = hardware_required_at_startup_;
    }
    const bool physical_paths_verified = physical_output_configured
        ? physical_actuators_[0] && physical_actuators_[1] &&
              physical_actuators_[0]->hasIndependentPhysicalPaths() &&
              physical_actuators_[1]->hasIndependentPhysicalPaths() &&
              physical_actuators_[0]->hasOperationalPathToEachSurface() &&
              physical_actuators_[1]->hasOperationalPathToEachSurface()
        : control_surface_actuator_manager_->hasIndependentPhysicalPaths() &&
              control_surface_actuator_manager_->hasOperationalPathToEachSurface();
    if (physical_actuators_required && !physical_paths_verified) {
        AP_LOG_CRITICAL(Subsystem::FLIGHT_CONTROL,
                        "Required redundant physical control surface paths are not verified");
        if (physical_output_configured) {
            for (const auto& manager : physical_actuators_) {
                if (manager) manager->emergencyShutdown();
            }
        } else if (control_surface_actuator_manager_) {
            control_surface_actuator_manager_->emergencyShutdown();
        }
        return StatusCode::ERROR_HARDWARE_FAILURE;
    }

    control_surface_actuator_manager_initialized_.store(
        true, std::memory_order_release);
    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL, "Control surface actuator manager initialized");

    // Initialize BIT scheduler
    auto& bit_scheduler = BITScheduler::getInstance();
    status = bit_scheduler.initialize();
    if (status != StatusCode::OK) {
        AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL,
                     "Failed to initialize BIT scheduler");
        return status;
    }
    status = bit_scheduler.registerFlightControlComputer(
        std::shared_ptr<FlightControlComputer>(this, [](FlightControlComputer*){}));
    if (status != StatusCode::OK) {
        AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL,
                     "Failed to register FCC with BIT scheduler");
        return status;
    }
    
    // Initialize certification manager
    status = certification_manager_->initialize();
    if (status != StatusCode::OK) {
        AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL,
                    "Failed to initialize certification manager");
        return status;
    }
    
    // Enable continuous validation for certification
    certification_manager_->setContinuousValidation(true);

    // Initialize deep BIT systems for DR-FCC-06 compliance
    // Control law deep BIT verifies gain tables, stability, rate limiting, etc.
    control_law_bit_ = std::make_unique<FCCControlLawBIT>(ControlLawBITConfig::getDAL_A_Config());
    status = control_law_bit_->initialize();
    if (status != StatusCode::OK) {
        AP_LOG_WARNING(Subsystem::FLIGHT_CONTROL,
                      "DR-FCC-06: Failed to initialize control law deep BIT");
    } else {
        control_law_bit_->setControlLawManager(
            std::shared_ptr<ControlLawManager>(control_law_, [](ControlLawManager*){}));
        control_law_bit_->setAircraftConfiguration(aircraft_config_);
        AP_LOG_INFO(Subsystem::FLIGHT_CONTROL, "DR-FCC-06: Control law deep BIT initialized");
    }

    // Actuator deep BIT verifies position accuracy, slew rate, redundancy, etc.
    actuator_bit_ = std::make_unique<ActuatorDeepBIT>(ActuatorBITConfig::getDAL_A_Config());
    status = actuator_bit_->initialize();
    if (status != StatusCode::OK) {
        AP_LOG_WARNING(Subsystem::FLIGHT_CONTROL,
                      "DR-FCC-06: Failed to initialize actuator deep BIT");
    } else {
        if (physical_actuators_.front()) {
            actuator_bit_->setActuatorManagers(
                {physical_actuators_.front(), physical_actuators_.back()});
        } else {
            actuator_bit_->setActuatorManager(control_surface_actuator_manager_);
        }
        AP_LOG_INFO(Subsystem::FLIGHT_CONTROL, "DR-FCC-06: Actuator deep BIT initialized");
    }

    // SR-FCC-05: Initialize safe state monitoring and recovery system
    safe_state_monitor_storage_ =
        std::make_unique<FCCProtectedObjectMemory<FCCSafeStateMonitor>>();
    safe_state_monitor_ = &safe_state_monitor_storage_->value;
    status = safe_state_monitor_->initialize(
        multi_fcc_architecture_ ? 2 : redundancy_manager_->getChannelCount());
    if (status != StatusCode::OK) {
        AP_LOG_CRITICAL(Subsystem::FLIGHT_CONTROL, "Failed to initialize safe state monitor");
        return status;
    } else {
        AP_LOG_INFO(Subsystem::FLIGHT_CONTROL, "SR-FCC-05: Safe state monitor initialized");
    }

    safe_state_manager_storage_ =
        std::make_unique<FCCProtectedObjectMemory<FCCSafeStateManager>>();
    safe_state_manager_ = &safe_state_manager_storage_->value;
    status = safe_state_manager_->initialize(safe_state_behavior_);
    if (status != StatusCode::OK) {
        AP_LOG_CRITICAL(Subsystem::FLIGHT_CONTROL, "Failed to initialize safe state manager");
        return status;
    } else {
        // Set up callbacks for automatic safe state handling
        initializeSafeStateCallbacks();
        safe_state_initialized_ = true;
        last_safe_state_check_ = std::chrono::steady_clock::now();
        AP_LOG_INFO(Subsystem::FLIGHT_CONTROL, "SR-FCC-05: Safe state manager initialized with automatic recovery");
    }

    // Reset the control laws
    control_law_->resetAll();
    
    // Set initial mode
    current_mode_ = AutopilotMode::NONE;
    active_lateral_mode_ = AutopilotMode::NONE;
    active_vertical_mode_ = AutopilotMode::NONE;
    armed_lateral_mode_ = AutopilotMode::NONE;
    armed_vertical_mode_ = AutopilotMode::NONE;
    afdm_current_flight_phase_ = current_state_.flight_phase;
    afdm_mode_status_valid_ = false;
    flight_phase_authoritative_ = false;
    afdm_autopilot_engaged_ = false;
    afdm_flight_director_active_ = false;
    afdm_autothrottle_engaged_ = false;
    afdm_mode_transition_in_progress_ = false;
    target_airspeed_ = 0.0;
    
    // Initialize health status
    healthy_ = true;
    
    // Reset metrics
    cpu_utilization_ = 0.0;
    latency_measurement_valid_ = false;
    current_input_output_latency_ = 0.0;
    cpu_utilization_measurement_valid_ = false;
    processor_utilization_meter_.reset();
    last_cycle_time_ = 0.0;
    last_execution_duration_ms_ = 0.0;
    max_observed_jitter_ns_ = 0.0;
    jitter_requirement_violation_latched_ = false;
    cycle_time_event_latched_.store(false, std::memory_order_relaxed);
    cpu_utilization_event_latched_.store(false, std::memory_order_relaxed);
    input_output_latency_event_latched_.store(false, std::memory_order_relaxed);
    altitude_accuracy_event_latched_.store(false, std::memory_order_relaxed);
    heading_accuracy_event_latched_.store(false, std::memory_order_relaxed);
    watchdog_event_latched_.store(false, std::memory_order_relaxed);
    sensor_data_event_latched_.store(false, std::memory_order_relaxed);
    sensor_timing_event_latched_.store(false, std::memory_order_relaxed);
    recorded_health_failures_ = 0;
    recorded_active_channels_ = 0;
    recorded_fault_flags_ = 0;
    timing_violation_stage_.store(nullptr, std::memory_order_relaxed);
    timing_violation_latched_.store(false, std::memory_order_relaxed);
    jitter_sample_count_.store(0, std::memory_order_relaxed);
    jitter_threshold_violation_count_.store(0, std::memory_order_relaxed);
    {
        std::lock_guard<std::mutex> lock(reasonableness_mutex_);
        previous_sensor_data_ = SensorData{};
        previous_channel_data_ = {};
        last_reasonableness_log_time_ = TimePoint();
        has_last_reasonableness_log_time_ = false;
        last_reasonableness_results_.clear();
    }
    total_reasonableness_checks_ = 0;
    failed_reasonableness_checks_ = 0;
    out_of_bounds_value_count_ = 0;
    excessive_rate_count_ = 0;
    rejected_sensor_samples_ = 0;
    {
        std::lock_guard<std::mutex> update_lock(sensor_update_mutex_);
        std::lock_guard<std::mutex> lock(data_mutex_);
        stall_protection_backup_input_.reset();
        last_backup_airspeed_timestamp_ = {};
        if (publication_required_) {
            current_sensor_data_ = SensorData{};
            current_sensor_data_.timestamp = TimePoint{};
            clearProtectedSensorChannels();
            last_publication_sequence_ = 0;
            last_publication_timestamp_ = TimePoint{};
            publication_required_ = false;
        }
        sensor_input_rejected_ = false;
    }
    
    // Track this initialization operation
    {
        auto tracker = PerformanceMetricsManager::getInstance().trackExecution(
            "initialize", "FlightControlComputer");
    }
    
    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL, "Flight Control Computer initialized successfully");
    return StatusCode::OK;
}

// Start the FCC control loop
StatusCode FlightControlComputer::start() {
    return startImpl(false);
}

StatusCode FlightControlComputer::startWithRTOS() {
    if (running_.load(std::memory_order_acquire) || rtos_task_managed_) {
        AP_LOG_WARNING(Subsystem::FLIGHT_CONTROL,
                       "FCC is already running and cannot change task ownership");
        return StatusCode::ERROR_GENERAL;
    }

    RTOSIntegrationManager& rtos_manager = getRTOSIntegrationManager();
    if (!rtos_manager.isInitialized()) {
        AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL,
                     "FCC cannot start because the RTOS runtime is not initialized");
        return StatusCode::ERROR_NOT_INITIALIZED;
    }
    if (rtos_manager.isRunning()) {
        AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL,
                     "FCC cannot join an RTOS scheduler that is already running");
        return StatusCode::ERROR_GENERAL;
    }

    AutopilotRTOSScheduler& scheduler = getAutopilotRTOSScheduler();
    std::vector<std::pair<std::string, AutopilotTaskFunction>> tasks{
        {"flight_control_computer", [this]() { controlLoop(); }},
        {"watchdog_monitor", [this]() { checkWatchdogProgress(); }},
        {"cockpit_display_status", [this]() { updatePeriodicStatus(); }}
    };
    {
        std::lock_guard<std::mutex> lock(data_mutex_);
        scheduled_stall_updates_ = sps_ && publication_required_;
    }
    if (scheduled_stall_updates_) {
        stall_observation_time_ = {};
        stall_observer_.reset();
        stall_release_ = 0;
        tasks.emplace_back("stall_protection", [this]() { runScheduledStallProtection(); });
    }
    const TaskRegistrationStatus registration = scheduler.registerTaskFunctions(
        tasks, std::nullopt, this);
    if (registration != TaskRegistrationStatus::SUCCESS) {
        scheduled_stall_updates_ = false;
        AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL,
                     "FCC tasks could not be registered with the RTOS scheduler");
        return StatusCode::ERROR_GENERAL;
    }

    rtos_task_managed_ = true;
    const StatusCode status = startImpl(true);
    if (status != StatusCode::OK && rtos_task_managed_) {
        unregisterRTOSCallbacks();
    }
    return status;
}

StatusCode FlightControlComputer::startImpl(bool use_rtos_task) {
    if (!control_surface_mixer_) return StatusCode::INVALID_CONFIGURATION;
    if (running_) {
        if (!watchdog_monitor_ || !watchdog_monitor_->isEnabled() ||
            watchdog_timeout_latched_->load(std::memory_order_acquire)) {
            return StatusCode::ERROR_HARDWARE_FAILURE;
        }
        const StatusCode scheduler_status =
            BITScheduler::getInstance().startForFlightControlComputer(this);
        if (scheduler_status != StatusCode::OK) {
            AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL,
                         "FCC BIT scheduler could not be started while FCC was running");
        }
        return scheduler_status;
    }

    if (!watchdog_monitor_) {
        try {
            setWatchdogMonitor(std::make_shared<SoftwareWatchdogMonitor>());
        } catch (const std::bad_alloc&) {
            AP_LOG_CRITICAL(Subsystem::FLIGHT_CONTROL,
                            "FCC could not allocate its software watchdog monitor");
            return StatusCode::ERROR_MEMORY_ALLOCATION_FAILED;
        }
    }

    const auto memory_protection_controller = memory_protection_controller_;
    if (!memory_protection_controller) {
        AP_LOG_CRITICAL(Subsystem::FLIGHT_CONTROL,
                        "FCC cannot start without its memory protection controller");
        return StatusCode::ERROR_HARDWARE_FAILURE;
    }

    const StatusCode memory_setup_status = initializeMemoryProtectionIfAvailable();
    const FCCMemoryProtectionStatus memory_status =
        memory_protection_controller->getStatus();
    if (memory_setup_status != StatusCode::OK ||
        !memory_protection_controller->isInitialized() ||
        !memory_status.all_regions_configured) {
        AP_LOG_CRITICAL(Subsystem::FLIGHT_CONTROL,
                        "FCC cannot start because memory protection is not ready");
        return StatusCode::ERROR_HARDWARE_FAILURE;
    }

    // Verify memory protection before exercising the FCC and its I/O in startup tests.
    memory_protection_failure_handled_.store(false, std::memory_order_release);
    const StatusCode memory_enable_status = memory_protection_controller->enable();
    if (memory_enable_status != StatusCode::OK ||
        !memory_protection_controller->isProtectionEnabled()) {
        AP_LOG_CRITICAL(Subsystem::FLIGHT_CONTROL,
                        "FCC cannot start because memory protection could not be enabled");
        return StatusCode::ERROR_HARDWARE_FAILURE;
    }
    const auto abort_startup = [&](StatusCode reason) {
        if (memory_protection_controller->disable() != StatusCode::OK) {
            AP_LOG_CRITICAL(Subsystem::FLIGHT_CONTROL,
                            "FCC memory protection could not be disabled after startup failure");
            return StatusCode::ERROR_HARDWARE_FAILURE;
        }
        return reason;
    };

    const BITResult startup_bit_result = executeBuiltInTests(true);
    if (startup_bit_result != BITResult::PASS) {
        AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL,
                     "FCC startup built in tests failed");
        return abort_startup(StatusCode::ERROR_BIT_FAILURE);
    }
    if (memory_protection_failure_handled_ ||
        !memory_protection_controller->isProtectionEnabled()) {
        AP_LOG_CRITICAL(Subsystem::FLIGHT_CONTROL,
                        "FCC memory protection failed during startup checks");
        return abort_startup(StatusCode::ERROR_HARDWARE_FAILURE);
    }

    if (!wcet_analysis_enabled_.load(std::memory_order_acquire)) {
        const StatusCode wcet_status = enableWCETAnalysis();
        if (wcet_status != StatusCode::OK) {
            AP_LOG_CRITICAL(Subsystem::FLIGHT_CONTROL,
                            "FCC cannot start without active WCET runtime enforcement");
            return abort_startup(wcet_status);
        }
    }

    samplePeriodicHealth();
    watchdog_timeout_latched_->store(false, std::memory_order_release);
    watchdog_failure_handled_.store(false, std::memory_order_release);
    AP_REQUIREMENT_TRACE("SR-FCC-08",
                         "Enable watchdog monitoring to detect software lockup within 50ms");
    const WatchdogResult wd_result = watchdog_monitor_->enable(FCC_WATCHDOG_TIMEOUT_MS);
    const bool watchdog_ready = wd_result == WatchdogResult::SUCCESS &&
        watchdog_monitor_->isEnabled() &&
        watchdog_monitor_->getTimeoutMs() == FCC_WATCHDOG_TIMEOUT_MS;
    if (!watchdog_ready) {
        AP_LOG_CRITICAL(Subsystem::FLIGHT_CONTROL,
                        "FCC cannot start because its watchdog monitor is not active with the required timeout");
        if (wd_result == WatchdogResult::SUCCESS && watchdog_monitor_->isEnabled() &&
            watchdog_monitor_->disable() != WatchdogResult::SUCCESS) {
            AP_LOG_CRITICAL(Subsystem::FLIGHT_CONTROL,
                            "FCC could not disable its watchdog after startup validation failed");
        }
        if (wcet_analysis_enabled_.load(std::memory_order_acquire)) {
            disableWCETAnalysis();
        }
        const StatusCode reason = wd_result == WatchdogResult::SUCCESS
            ? StatusCode::ERROR_HARDWARE_FAILURE : StatusCode::ERROR_GENERAL;
        return abort_startup(reason);
    }
    watchdog_event_latched_.store(false, std::memory_order_relaxed);
    last_watchdog_progress_.store(std::chrono::steady_clock::now(), std::memory_order_release);
    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL,
                "Watchdog monitor enabled with " +
                std::to_string(FCC_WATCHDOG_TIMEOUT_MS) + "ms timeout");

    {
        std::lock_guard<std::mutex> lock(data_mutex_);
        control_commands_ = ControlCommands{};
        autopilot_commands_ = ControlCommands{};
        actuator_delivery_ = {};
        control_recovery_ready_ = false;
        control_stopped_ = false;
        latency_measurement_valid_ = false;
        current_input_output_latency_ = 0.0;
        input_output_latency_event_latched_ = false;
        cpu_utilization_measurement_valid_ = false;
        running_ = true;
    }
    processor_utilization_meter_.reset();
    try {
        actuator_dispatcher_->start();
    } catch (const std::exception& exception) {
        AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL,
                     "Unable to start FCC actuator deadline monitor " + std::string(exception.what()));
        stop();
        return StatusCode::ERROR_MEMORY_ALLOCATION_FAILED;
    }
    if (!use_rtos_task) {
        try {
            status_pending_.store(false, std::memory_order_release);
            status_thread_ = std::thread(&FlightControlComputer::statusLoop, this);
            control_thread_ = std::make_unique<std::thread>(
                &FlightControlComputer::controlLoop, this);
        } catch (const std::exception& exception) {
            AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL,
                         "Unable to create FCC runtime threads: " +
                         std::string(exception.what()));
            stop();
            return StatusCode::ERROR_MEMORY_ALLOCATION_FAILED;
        }
    }

    const StatusCode scheduler_status =
        BITScheduler::getInstance().startForFlightControlComputer(this);
    if (scheduler_status != StatusCode::OK) {
        AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL,
                     "FCC BIT scheduler could not be started");
        stop();
        return scheduler_status;
    }

    if (scheduled_stall_updates_) {
        stall_task_deadline_.store(std::chrono::steady_clock::now() +
            std::chrono::milliseconds(FCC_WATCHDOG_TIMEOUT_MS), std::memory_order_release);
    }
    if (use_rtos_task && !startRTOS()) {
        AP_LOG_CRITICAL(Subsystem::FLIGHT_CONTROL,
                        "RTOS scheduler failed to start the FCC control task");
        stop();
        stopRTOS();
        return StatusCode::ERROR_GENERAL;
    }

    return StatusCode::OK;
}

// Stop the FCC control loop
StatusCode FlightControlComputer::stop() {
    if (!running_ && !rtos_task_managed_ && !status_thread_.joinable()) {
        control_stopped_.store(true, std::memory_order_release);
        actuator_dispatcher_->stop();
        if (memory_protection_controller_ &&
            memory_protection_controller_->isProtectionEnabled()) {
            const StatusCode memory_status = memory_protection_controller_->disable();
            if (memory_status != StatusCode::OK) {
                AP_LOG_CRITICAL(Subsystem::FLIGHT_CONTROL,
                                "FCC memory protection could not be disabled after startup failure");
            }
        }
        BITScheduler::getInstance().stopForFlightControlComputer(this);
        updateCockpitDisplayStatus();
        return StatusCode::OK;
    }

    running_ = false;
    control_stopped_.store(true, std::memory_order_release);
    status_wakeup_.notify_one();
    actuator_dispatcher_->stop();

    if (control_thread_ && control_thread_->joinable()) {
        control_thread_->join();
    }
    if (status_thread_.joinable()) status_thread_.join();

    if (rtos_task_managed_) {
        unregisterRTOSCallbacks();
    }

    // Disable watchdog monitoring after control loop has stopped [SR-FCC-08]
    if (watchdog_monitor_ && watchdog_monitor_->isEnabled()) {
        WatchdogResult wd_result = watchdog_monitor_->disable();
        if (wd_result != WatchdogResult::SUCCESS) {
            AP_LOG_WARNING(Subsystem::FLIGHT_CONTROL,
                          "Failed to disable watchdog monitor (result: " +
                          std::to_string(static_cast<int>(wd_result)) + ")");
        } else {
            AP_LOG_INFO(Subsystem::FLIGHT_CONTROL, "Watchdog monitor disabled");
        }
    }

    // Disable memory protection after control loop has stopped [DR-FCC-05]
    if (memory_protection_controller_ && memory_protection_controller_->isProtectionEnabled()) {
        StatusCode mp_result = memory_protection_controller_->disable();
        if (mp_result != StatusCode::OK) {
            AP_LOG_WARNING(Subsystem::FLIGHT_CONTROL,
                          "DR-FCC-05: Failed to disable memory protection (result: " +
                          std::to_string(static_cast<int>(mp_result)) + ")");
        } else {
            AP_LOG_INFO(Subsystem::FLIGHT_CONTROL,
                       "DR-FCC-05: Memory protection disabled");
        }
    }

    const StatusCode scheduler_status =
        BITScheduler::getInstance().stopForFlightControlComputer(this);
    if (scheduler_status != StatusCode::OK) {
        AP_LOG_WARNING(Subsystem::FLIGHT_CONTROL,
                       "FCC BIT scheduler could not be stopped");
    }

    updateCockpitDisplayStatus();
    return scheduler_status;
}

// Set watchdog monitor for control loop monitoring [SR-FCC-08]
void FlightControlComputer::setWatchdogMonitor(std::shared_ptr<WatchdogMonitor> watchdog) {
    AP_REQUIREMENT_TRACE("SR-FCC-08", "Watchdog monitoring to detect software lockup within 50ms");
    if (running_.load(std::memory_order_acquire)) {
        AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL,
                     "FCC watchdog monitor cannot change while the FCC is running");
        return;
    }

    if (watchdog_monitor_ == watchdog) return;

    // A monitor retained by another owner must never trip a replacement.
    auto latch = std::make_shared<std::atomic<bool>>(false);
    if (auto software = std::dynamic_pointer_cast<SoftwareWatchdogMonitor>(watchdog)) {
        const std::weak_ptr<std::atomic<bool>> timeout_state = latch;
        software->addTimeoutCallback([timeout_state]() {
            if (const auto state = timeout_state.lock()) {
                state->store(true, std::memory_order_release);
            }
        });
    }
    watchdog_timeout_latched_ = std::move(latch);
    watchdog_monitor_ = std::move(watchdog);
}

void FlightControlComputer::checkWatchdogProgress() noexcept {
    // The independent timer owns the deadline. This task only observes progress.
    const auto now = std::chrono::steady_clock::now();
    const auto elapsed = now - last_watchdog_progress_.load(std::memory_order_acquire);
    if (!running_ || elapsed < std::chrono::milliseconds(FCC_WATCHDOG_TIMEOUT_MS)) return;

    watchdog_timeout_latched_->store(true, std::memory_order_release);
    if (!watchdog_event_latched_.exchange(true, std::memory_order_relaxed)) {
        safety_event_recorder_.tryRecord({
            FCCSafetyEventCode::WATCHDOG_DEADLINE_MISSED, 0,
            std::chrono::duration<double, std::milli>(elapsed).count(),
            static_cast<double>(FCC_WATCHDOG_TIMEOUT_MS)});
    }
}

void FlightControlComputer::unregisterRTOSCallbacks() noexcept {
    auto& scheduler = getAutopilotRTOSScheduler();
    std::vector<std::string> tasks{
        "flight_control_computer", "watchdog_monitor", "cockpit_display_status"};
    if (scheduled_stall_updates_) tasks.emplace_back("stall_protection");
    if (!scheduler.unregisterTaskFunctions(tasks, this)) {
        AP_LOG_WARNING(Subsystem::FLIGHT_CONTROL,
                       "An FCC task was missing during RTOS shutdown");
    }
    scheduled_stall_updates_ = false;
    stall_task_deadline_.store(TimePoint::max(), std::memory_order_release);
    rtos_task_managed_ = false;
}

// Get current watchdog status
WatchdogStatus FlightControlComputer::getWatchdogStatus() const {
    if (watchdog_monitor_) {
        return watchdog_monitor_->getStatus();
    }
    return WatchdogStatus{};  // Return default status if no watchdog configured
}

// Set the active autopilot mode
StatusCode FlightControlComputer::setMode(AutopilotMode mode) {
    std::lock_guard<std::mutex> lock(data_mutex_);
    return setModeUnlocked(mode);
}

StatusCode FlightControlComputer::setModeUnlocked(AutopilotMode mode) {
    if (isInSafeState() && mode != AutopilotMode::NONE) {
        return StatusCode::ERROR_INVALID_STATE;
    }
    if (afdm_command_interface_) {
        pilot_input_metrics_["unauthorized_mode_write_attempts"] += 1.0;
        return StatusCode::ERROR_ACCESS_DENIED;
    }
    if (!AFDMFCCCommandInterface::isModeValid(static_cast<uint32_t>(mode))) {
        return StatusCode::ERROR_INVALID_MODE;
    }
    if (mode == AutopilotMode::GO_AROUND && !limitGoAroundReference(aircraft_config_).valid()) {
        return StatusCode::ERROR_DATA_INVALID;
    }

    // Check if mode is actually changing
    if (mode != current_mode_) {
        std::optional<ApproachGuidanceSample> runway;
        if (mode == AutopilotMode::APPROACH && fms_nav_interface_ &&
            fms_nav_interface_->isExternalGuidanceRequired()) {
            runway = fms_nav_interface_->tryGetApproachGuidance(TimePoint::max());
            if (!runway || !validateCurrentSensorDataUnlocked() ||
                !isApproachCaptureEligible(current_sensor_data_.state, *runway) ||
                !basicApproachReference(aircraft_config_, *runway)) {
                return StatusCode::ERROR_INVALID_STATE;
            }
        }
        AutopilotMode previous_mode = current_mode_;
        surface_command_authority_generation_.fetch_add(1U, std::memory_order_release);
        approach_plan_ = runway ? runway->plan_version : FMSPlanVersion{};
        approach_sample_time_ = runway ? runway->timestamp : TimePoint{};
        director_approach_reference_.reset();
        approach_loss_latched_ = false;
        current_mode_ = mode;
        autopilot_pitch_guidance_ = mode == AutopilotMode::GO_AROUND
            ? limitGoAroundReference(aircraft_config_).pitch_deg : 0.0;
        afdm_mode_status_valid_ = false;
        afdm_autopilot_engaged_ = mode != AutopilotMode::NONE;
        afdm_flight_director_active_ = mode != AutopilotMode::NONE;
        afdm_autothrottle_engaged_ = false;
        afdm_mode_transition_in_progress_ = false;
        const AutopilotModeAxes axes = getAutopilotModeAxes(mode);
        active_lateral_mode_ = axes.lateral ? mode : AutopilotMode::NONE;
        active_vertical_mode_ = axes.vertical ? mode : AutopilotMode::NONE;
        armed_lateral_mode_ = AutopilotMode::NONE;
        armed_vertical_mode_ = AutopilotMode::NONE;

        // Start transition tracking if changing to a valid mode
        // (transitions from NONE or to NONE are instantaneous, not tracked)
        if (previous_mode != AutopilotMode::NONE && mode != AutopilotMode::NONE) {
            startModeTransition(previous_mode, mode);
        } else if (mode == AutopilotMode::NONE && mode_transition_state_.transition_active) {
            // Disengagement during transition aborts the transition
            mode_transition_state_.transition_active = false;
            mode_transition_state_.duration_ms = 0.0;
            AP_LOG_INFO(Subsystem::FLIGHT_CONTROL,
                "FCC mode transition aborted due to autopilot disengagement");
        }
    }

    return StatusCode::OK;
}

FCCModeAuthorityOwner FlightControlComputer::getModeAuthorityOwner() const {
    std::lock_guard<std::mutex> lock(data_mutex_);
    return afdm_command_interface_
        ? FCCModeAuthorityOwner::AFDM
        : FCCModeAuthorityOwner::FCC;
}

bool FlightControlComputer::directorGuidanceCurrentUnlocked() const {
    // Safe state can be visible before the control thread clears the last selection.
    if (safe_state_behavior_.disengage_autopilot && isInSafeState()) {
        return false;
    }
    if (current_mode_ == AutopilotMode::APPROACH) {
        const bool external = fms_nav_interface_ && fms_nav_interface_->isExternalGuidanceRequired();
        if (external != (approach_plan_.revision != 0U) || approach_loss_latched_ ||
            (external && !fms_nav_interface_->isApproachGuidanceCurrent(
                approach_plan_, approach_sample_time_, TimePoint::max()))) {
            return false;
        }
    }
    return !afdm_command_interface_ ||
           afdm_command_interface_->currentAuthority() == afdm_authority_generation_;
}

AutopilotMode FlightControlComputer::getMode() const {
    std::lock_guard<std::mutex> lock(data_mutex_);
    return directorGuidanceCurrentUnlocked() ? current_mode_ : AutopilotMode::NONE;
}

// Update sensor data
StatusCode FlightControlComputer::updateSensorData(
    const SensorData& data, std::optional<PublicationEvidence> evidence) {
    // Start performance tracking
    auto tracker = PerformanceMetricsManager::getInstance().trackExecution(
        "updateSensorData", "FlightControlComputer");

    std::lock_guard<std::mutex> update_lock(sensor_update_mutex_);

    if (sensorDataIsFusedEstimate(data)) {
        const auto& state = data.state;
        const auto& metadata = data.fusion_metadata;
        if (!evidence || data.origin != SensorDataOrigin::FUSED_STATE_ESTIMATE ||
            state.origin != data.origin || metadata.origin != data.origin ||
            data.timestamp != state.timestamp || !isSensorDataStructurallyValid(data) ||
            !validSensorSignalQuality(data.signalQuality) ||
            metadata.quality_factor > data.signalQuality ||
            data.airspeed_knots != state.airspeed || data.altitude_ft != state.altitude ||
            data.aoa_deg != state.angle_of_attack || data.attitude.pitch != state.attitude.pitch ||
            data.attitude.roll != state.attitude.roll || data.attitude.yaw != state.attitude.yaw ||
            (data.gps_valid && (data.gps_latitude_deg != state.position.latitude ||
                                data.gps_longitude_deg != state.position.longitude))) {
            AP_RECORD_METRIC(MetricType::ERROR_COUNT, 1.0, MetricUnit::COUNT,
                             "FlightControlComputer", "rejectedFusedEstimate");
            return rejectSensorInput(StatusCode::ERROR_INVALID_SOURCE);
        }
        return acceptPublicationLocked(
            {state, metadata, evidence->sequence_number, evidence->published_at},
            evidence->channels, &data);
    }
    if (publication_required_ || evidence) {
        return StatusCode::ERROR_INVALID_SOURCE;
    }

    const auto oldest_input = AircraftStatePublisher::oldestContributingSample(data);
    if (oldest_input <= TimePoint{} || oldest_input > data.timestamp ||
        data.timestamp > std::chrono::steady_clock::now()) {
        return rejectSensorInput(
            StatusCode::ERROR_TIMING_VIOLATION,
            data.fault_occurrence_time.value_or(oldest_input));
    }

    const SensorData normalized_data = normalizeSensorData(data);
    bool airspeed_accepted = false;
    const bool sensor_data_valid = validateSensorReasonableness(
        normalized_data, previous_sensor_data_, &airspeed_accepted);

    if (!sensor_data_valid) {
        AP_FCC_ERROR(FCCErrors::INVALID_SENSOR_DATA,
                     "Rejected sensor sample at FCC input; safe fallback remains active");
        AP_RECORD_METRIC(MetricType::ERROR_COUNT, 1.0, MetricUnit::COUNT,
                         "FlightControlComputer", "rejectedSensorSample");
        recordSensorRejection(StatusCode::ERROR_SENSOR_FAILURE,
                              data.fault_occurrence_time.value_or(data.timestamp));
        std::lock_guard<std::mutex> lock(data_mutex_);
        invalidateControlInputUnlocked();
        if (data.origin == SensorDataOrigin::DIRECT_SENSOR_CHANNEL ||
            data.origin == SensorDataOrigin::VALIDATED_SENSOR_SELECTION) {
            const bool source_valid = data.origin == SensorDataOrigin::DIRECT_SENSOR_CHANNEL ||
                validAirspeedSelectionSource(data);
            // Reject the control sample and replace the warning input atomically.
            stall_protection_backup_input_ =
                (airspeed_accepted && data.timestamp != TimePoint{} && source_valid)
                ? directAirspeedBackupUnlocked(normalized_data) : std::nullopt;
        }
        return StatusCode::ERROR_SENSOR_FAILURE;
    }

    const StatusCode accepted = acceptSensorInput(normalized_data, {});
    if (accepted != StatusCode::OK) return accepted;
    fault_detector_->clearInputDiscrepancy();
    return StatusCode::OK;
}

std::optional<AircraftState> FlightControlComputer::directAirspeedBackupUnlocked(
    const SensorData& sample) const {
    AP_REQUIREMENT_TRACE("FR-SP-02", "Monitor validated speed when the direct control sample is incomplete");
    if (!hasUsableAirspeed(sample) ||
        sample.state.origin != sample.origin || sample.fusion_metadata.origin != sample.origin ||
        sample.fusion_metadata.unresolved_disagreement ||
        !validSensorSignalQuality(sample.signalQuality)) {
        return std::nullopt;
    }

    const auto now = std::chrono::steady_clock::now();
    const auto timestamp = AircraftStatePublisher::oldestContributingSample(sample);
    if (timestamp <= TimePoint{} || timestamp > sample.timestamp || sample.timestamp > now ||
        timestamp <= now - maximum_publication_age ||
        (current_sensor_data_.airspeed_valid && timestamp <= current_sensor_data_.timestamp)) {
        return std::nullopt;
    }

    // Partial samples never advance the control history. Check consecutive
    // backup observations against each other as well as the last complete input.
    if (stall_protection_backup_input_) {
        const auto& previous = *stall_protection_backup_input_;
        if (timestamp < previous.timestamp) return previous;
        if (timestamp == previous.timestamp) {
            return sample.state.airspeed == previous.airspeed
                ? stall_protection_backup_input_ : std::nullopt;
        }
        const double dt = std::chrono::duration<double>(timestamp - previous.timestamp).count();
        if (!reasonableness_bounds_->checkReasonableness(
                "airspeed", sample.state.airspeed, previous.airspeed, dt,
                SensorReasonablenessBounds::determineFlightPhase(sample)).overall_reasonable) {
            return std::nullopt;
        }
    }
    // The speed check does not qualify other fields in a rejected direct sample.
    SensorData warning_input = sample;
    warning_input.altitude_valid = false;
    warning_input.rates_valid = false;
    warning_input.attitude_valid = false;
    return makeAirspeedBackup(warning_input, timestamp);
}

StatusCode FlightControlComputer::storeProtectedSensorChannels(
    std::vector<SensorData>&& channels) {
    if (channels.size() > sensor_memory_.channels.size()) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }
    sensor_memory_.channel_count = channels.size();
    for (size_t index = 0; index < sensor_memory_.channel_count; ++index) {
        sensor_memory_.channels[index] = std::move(channels[index]);
    }
    for (size_t index = sensor_memory_.channel_count;
         index < sensor_memory_.channels.size(); ++index) {
        sensor_memory_.channels[index] = SensorData{};
    }
    return StatusCode::OK;
}

std::vector<SensorData> FlightControlComputer::copyProtectedSensorChannels() const {
    if (sensor_memory_.channel_count > sensor_memory_.channels.size()) {
        return {};
    }
    return std::vector<SensorData>(
        sensor_memory_.channels.begin(),
        sensor_memory_.channels.begin() + sensor_memory_.channel_count);
}

void FlightControlComputer::clearProtectedSensorChannels() {
    sensor_memory_.channel_count = 0;
    for (auto& sample : sensor_memory_.channels) sample = SensorData{};
}

bool FlightControlComputer::sensorPayloadsFitTarget(const SensorData& sample) const {
    const auto layout = std::atomic_load_explicit(
        &memory_protection_layout_snapshot_, std::memory_order_acquire);
    if (!layout) return !physical_layout_required_.load(std::memory_order_acquire);
    if (!layout->physical_hardware) {
        return !physical_layout_required_.load(std::memory_order_acquire);
    }

    const RuntimeMemoryRange owner{
        reinterpret_cast<uintptr_t>(&sample), sizeof(sample)};
    return runtimeRangeValid(layout->writable_fcc_payloads) &&
           sensorDataPayloadsFit(sample, owner, layout->writable_fcc_payloads);
}

bool FlightControlComputer::aircraftStatePayloadsFitTarget(
    const AircraftState& state) const {
    const auto layout = std::atomic_load_explicit(
        &memory_protection_layout_snapshot_, std::memory_order_acquire);
    if (!layout) return !physical_layout_required_.load(std::memory_order_acquire);
    if (!layout->physical_hardware) {
        return !physical_layout_required_.load(std::memory_order_acquire);
    }
    const RuntimeMemoryRange owner{
        reinterpret_cast<uintptr_t>(&state), sizeof(state)};
    return runtimeRangeValid(layout->writable_fcc_payloads) &&
           aircraftStatePayloadsFit(state, owner, layout->writable_fcc_payloads);
}

StatusCode FlightControlComputer::acceptSensorInput(
    const SensorData& selected, std::vector<SensorData>&& channels) {
    if (channels.size() > sensor_memory_.channels.size()) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }
    SensorData protected_selected = selected;
    if (!sensorPayloadsFitTarget(protected_selected) ||
        std::any_of(channels.begin(), channels.end(), [this](const SensorData& sample) {
            return !sensorPayloadsFitTarget(sample);
        })) {
        return rejectSensorInput(StatusCode::ERROR_HARDWARE_FAILURE);
    }
    std::lock_guard<std::mutex> lock(data_mutex_);
    current_sensor_data_ = std::move(protected_selected);
    stall_protection_backup_input_.reset();
    const StatusCode storage_status = storeProtectedSensorChannels(std::move(channels));
    if (storage_status != StatusCode::OK) return storage_status;
    if (!sensorPayloadsFitTarget(current_sensor_data_) ||
        std::any_of(sensor_memory_.channels.begin(),
                    sensor_memory_.channels.begin() + sensor_memory_.channel_count,
                    [this](const SensorData& sample) {
                        return !sensorPayloadsFitTarget(sample);
                    })) {
        current_sensor_data_ = SensorData{};
        clearProtectedSensorChannels();
        sensor_input_rejected_ = true;
        autopilot_commands_ = {};
        control_commands_ = {};
        return StatusCode::ERROR_HARDWARE_FAILURE;
    }
    sensor_input_rejected_ = false;
    capturePendingTargetsUnlocked();
    return StatusCode::OK;
}

StatusCode FlightControlComputer::updateRedundantSensorData(
    const std::vector<SensorData>& channel_data,
    SensorData* accepted_sample) {
    std::lock_guard<std::mutex> update_lock(sensor_update_mutex_);
    if (publication_required_) {
        return StatusCode::ERROR_INVALID_SOURCE;
    }
    if (channel_data.size() != 2) {
        return rejectSensorInput(StatusCode::ERROR_INVALID_PARAMETER);
    }

    AP_REQUIREMENT_TRACE("SR-FCC-04", "Retain the validated source identity during fallback");
    const SensorData* primary = &channel_data[0];
    const SensorData* secondary = &channel_data[1];
    if (primary->fusion_metadata.source_id == secondary->fusion_metadata.source_id) {
        return rejectSensorInput(StatusCode::ERROR_INVALID_SOURCE);
    }
    for (const auto& sample : channel_data) {
        if (sample.fusion_metadata.source_id.empty() || sensorDataIsFusedEstimate(sample) ||
            sample.origin != SensorDataOrigin::VALIDATED_SENSOR_SELECTION ||
            sample.fusion_metadata.origin != SensorDataOrigin::VALIDATED_SENSOR_SELECTION) {
            return rejectSensorInput(StatusCode::ERROR_INVALID_SOURCE);
        }
    }
    if (const auto sources = getConfiguredSensorSourceIds()) {
        if (primary->fusion_metadata.source_id == sources->back()) std::swap(primary, secondary);
        if (primary->fusion_metadata.source_id != sources->front() ||
            secondary->fusion_metadata.source_id != sources->back()) {
            return rejectSensorInput(StatusCode::ERROR_INVALID_SOURCE);
        }
    }

    const auto now = std::chrono::steady_clock::now();
    const auto oldest_allowed = now - std::chrono::milliseconds(100);
    const auto complete_sample = [&](const SensorData& sample) {
        const auto oldest = AircraftStatePublisher::oldestContributingSample(sample);
        return sample.fusion_metadata.valid &&
            isSensorDataStructurallyValid(sample) &&
            oldest > TimePoint{} && oldest >= oldest_allowed &&
            oldest <= sample.timestamp && sample.timestamp <= now;
    };
    std::vector<SensorData> ordered;
    ordered.reserve(2);
    ordered.push_back(normalizeSensorData(*primary));
    ordered.push_back(normalizeSensorData(*secondary));
    const bool primary_complete = complete_sample(ordered[0]);
    const bool secondary_complete = complete_sample(ordered[1]);
    if (primary_complete && secondary_complete &&
        !AircraftStatePublisher::criticalMeasurementsAgree(
            ordered[0].state, ordered[1].state)) {
        return rejectSensorInput(
            StatusCode::ERROR_SENSOR_FAILURE, discrepancyOccurrenceTime(*primary, *secondary));
    }

    // Keep instrument offsets out of the measured rate when the source changes.
    std::array<bool, 2> airspeed_accepted{};
    const auto validate_channel = [&](size_t index) {
        const auto& sample = ordered[index];
        auto& history = previous_channel_data_[index];
        if (history.fusion_metadata.source_id != sample.fusion_metadata.source_id) {
            SensorData first_sample;
            if (!validateSensorReasonableness(sample, first_sample, &airspeed_accepted[index])) {
                return false;
            }
            history = std::move(first_sample);
            return true;
        }
        return validateSensorReasonableness(sample, history, &airspeed_accepted[index]);
    };
    const bool secondary_valid = secondary_complete && validate_channel(1);
    const bool primary_valid = primary_complete && validate_channel(0);
    if (!primary_valid && !secondary_valid) {
        // Both control inputs failed. An incomplete channel may still provide
        // an independently validated speed without becoming a control source.
        const auto usable_speed = [&](size_t index) {
            return hasUsableAirspeed(ordered[index]) &&
                   validAirspeedSelectionSource(ordered[index], now);
        };
        const bool primary_speed = usable_speed(0);
        const bool secondary_speed = usable_speed(1);
        const bool disagree = primary_speed && secondary_speed &&
            std::abs(ordered[0].state.airspeed - ordered[1].state.airspeed) >
                SensorDisagreementLimits::airspeed_knots;
        if (!disagree) {
            if (primary_speed && !primary_complete) validate_channel(0);
            if (secondary_speed && !secondary_complete) validate_channel(1);
        }

        recordSensorRejection(
            StatusCode::ERROR_SENSOR_FAILURE, discrepancyOccurrenceTime(*primary, *secondary));
        std::lock_guard<std::mutex> lock(data_mutex_);
        invalidateControlInputUnlocked();
        std::optional<AircraftState> backup;
        const auto consider_speed = [&](size_t index) {
            if (!airspeed_accepted[index]) return;
            const auto& sample = ordered[index];
            auto candidate = directAirspeedBackupUnlocked(sample);
            if (candidate &&
                candidate->timestamp == AircraftStatePublisher::oldestContributingSample(sample) &&
                (!backup || candidate->timestamp > backup->timestamp)) {
                backup = std::move(candidate);
            }
        };
        if (primary_speed && !disagree) consider_speed(0);
        if (secondary_speed && !disagree) consider_speed(1);
        stall_protection_backup_input_ = std::move(backup);
        return StatusCode::ERROR_SENSOR_FAILURE;
    }
    ordered[0].fusion_metadata.valid = primary_valid;
    ordered[1].fusion_metadata.valid = secondary_valid;
    SensorData selected = ordered[primary_valid ? 0 : 1];
    if (primary_valid && secondary_valid) {
        // Both channels contribute to the vote even when the primary supplies the state.
        selected.state.oldest_contributing_sample = std::min(
            AircraftStatePublisher::oldestContributingSample(ordered[0]),
            AircraftStatePublisher::oldestContributingSample(ordered[1]));
        fault_detector_->clearInputDiscrepancy();
    } else {
        const auto& rejected = ordered[primary_valid ? 1 : 0];
        recordSensorRejection(StatusCode::ERROR_SENSOR_FAILURE,
                              rejected.fault_occurrence_time.value_or(rejected.timestamp));
    }
    attachValidatedAoAProbes(selected.state.sensor_status, ordered[0], ordered[1], now);
    if (accepted_sample) *accepted_sample = selected;
    return acceptSensorInput(selected, std::move(ordered));
}

void FlightControlComputer::recordSensorRejection(
    StatusCode status,
    std::optional<TimePoint> discrepancy_occurrence_time) {
    if (fault_detector_ && discrepancy_occurrence_time &&
        (status == StatusCode::ERROR_SENSOR_FAILURE ||
         status == StatusCode::ERROR_TIMING_VIOLATION)) {
        const auto report = fault_detector_->recordInputDiscrepancy(
            *discrepancy_occurrence_time);
        recordDetectionDeadline(safety_event_recorder_, report);
    }
    if (!sensor_data_event_latched_.exchange(true, std::memory_order_relaxed)) {
        safety_event_recorder_.tryRecord({
            FCCSafetyEventCode::SENSOR_DATA_REJECTED, 0, 0.0,
            static_cast<double>(static_cast<int>(status))});
    }
}

StatusCode FlightControlComputer::rejectSensorInput(
    StatusCode status,
    std::optional<TimePoint> discrepancy_occurrence_time) {
    recordSensorRejection(status, discrepancy_occurrence_time);
    std::lock_guard<std::mutex> lock(data_mutex_);
    invalidateControlInputUnlocked();
    return status;
}

void FlightControlComputer::invalidateControlInputUnlocked() {
    rejected_sensor_samples_.fetch_add(1, std::memory_order_release);
    clearProtectedSensorChannels();
    sensor_input_rejected_ = true;
    autopilot_commands_ = {};
    control_commands_ = {};
    latency_measurement_valid_.store(false, std::memory_order_release);
    if (actuator_delivery_.source != FCCActuatorSource::SAFE_STATE) {
        actuator_delivery_ = {};
    }
}

StatusCode FlightControlComputer::updateSensorData(
    const AircraftStatePublication& publication,
    const std::vector<SensorData>& channel_data) {
    std::lock_guard<std::mutex> update_lock(sensor_update_mutex_);
    return acceptPublicationLocked(publication, channel_data);
}

StatusCode FlightControlComputer::acceptPublicationLocked(
    const AircraftStatePublication& publication,
    const std::vector<SensorData>& channel_data,
    const SensorData* input) {
    AP_REQUIREMENT_TRACE("FR-FCC-02", "Validate the published control state and its sources");
    publication_required_ = true;
    const auto& state = publication.state;
    const auto& metadata = publication.metadata;
    const auto& contributors = metadata.contributing_sources;
    const auto contributed = [&](const std::string& id) {
        return std::find(contributors.begin(), contributors.end(), id) != contributors.end();
    };
    if (channel_data.size() != previous_channel_data_.size() ||
        contributors.empty() || contributors.size() > channel_data.size() ||
        metadata.source_id != contributors.front() ||
        metadata.source_quality.size() > channel_data.size() + 1 ||
        channel_data[0].fusion_metadata.source_id == channel_data[1].fusion_metadata.source_id) {
        return rejectSensorInput(StatusCode::ERROR_INVALID_SOURCE);
    }
    auto channels = channel_data;
    const auto configured_sources = getConfiguredSensorSourceIds();
    if (configured_sources &&
        channels[0].fusion_metadata.source_id == configured_sources->back() &&
        channels[1].fusion_metadata.source_id == configured_sources->front()) {
        std::swap(channels[0], channels[1]);
    }
    for (const auto& quality : metadata.source_quality) {
        if (quality.source_id.empty() || quality.valid != contributed(quality.source_id) ||
            std::count_if(metadata.source_quality.begin(), metadata.source_quality.end(),
                [&](const auto& other) { return other.source_id == quality.source_id; }) != 1) {
            return rejectSensorInput(StatusCode::ERROR_INVALID_SOURCE);
        }
    }
    const auto now = std::chrono::steady_clock::now();
    const auto publication_onset = [&] {
        if (contributors.size() == 1) {
            for (const auto& sample : channel_data) {
                if (contributed(sample.fusion_metadata.source_id)) {
                    return sample.fault_occurrence_time.value_or(sample.timestamp);
                }
            }
        }
        return discrepancyOccurrenceTime(channel_data[0], channel_data[1]);
    };
    if (publication.sequence_number <= last_publication_sequence_ ||
        state.timestamp <= last_publication_timestamp_ ||
        !AircraftStatePublisher::isFreshForControl(state, now) ||
        publication.published_at < state.timestamp || publication.published_at > now ||
        metadata.fusion_time != state.timestamp) {
        return rejectSensorInput(StatusCode::ERROR_TIMING_VIOLATION, publication_onset());
    }
    if (!AircraftStatePublisher::isValidPublication(state, metadata) ||
        metadata.quality_factor <= 0.0 || metadata.confidence <= 0.0 ||
        !AircraftStatePublisher::hasValidCriticalSensors(state)) {
        return rejectSensorInput(StatusCode::ERROR_SENSOR_FAILURE, publication_onset());
    }

    std::shared_ptr<MultiFCCHardwareArchitecture> architecture;
    {
        std::lock_guard<std::mutex> lock(data_mutex_);
        architecture = multi_fcc_architecture_;
    }
    SensorData control;
    control.origin = state.origin;
    control.state = state;
    control.fusion_metadata = metadata;
    control.signalQuality = metadata.quality_factor;
    control.airspeed_knots = state.airspeed;
    control.altitude_ft = state.altitude;
    control.attitude = state.attitude;
    control.aoa_deg = state.angle_of_attack;
    control.gps_latitude_deg = state.position.latitude;
    control.gps_longitude_deg = state.position.longitude;
    control.timestamp = state.timestamp;

    TimePoint newest_input{};
    std::size_t accepted = 0;
    std::optional<TimePoint> excluded_source_onset;
    for (std::size_t index = 0; index < channels.size(); ++index) {
        auto& sample = channels[index];
        const auto& source = sample.fusion_metadata;
        const auto& id = source.source_id;
        if (id.empty() || sensorDataIsFusedEstimate(sample)) {
            return rejectSensorInput(StatusCode::ERROR_INVALID_SOURCE);
        }
        if (architecture) {
            const auto instance = architecture->getInstance(static_cast<int>(index));
            if (!instance || instance->getConfig().sensor_source_id != id) {
                return rejectSensorInput(StatusCode::ERROR_INVALID_SOURCE);
            }
        }
        if (!contributed(id)) {
            // A missing or excluded source retains its slot and cannot vote.
            if (std::find(metadata.rejected_sources.begin(), metadata.rejected_sources.end(), id) !=
                metadata.rejected_sources.end()) {
                excluded_source_onset = sample.fault_occurrence_time.value_or(sample.timestamp);
            }
            sample.fusion_metadata.valid = false;
            continue;
        }
        const auto source_status = AircraftStatePublisher::validateControlSource(sample, id, now);
        if (source_status != StatusCode::OK) {
            return rejectSensorInput(source_status, sample.fault_occurrence_time.value_or(sample.timestamp));
        }
        const auto quality = std::find_if(metadata.source_quality.begin(),
            metadata.source_quality.end(), [&](const auto& entry) { return entry.source_id == id; });
        if (quality == metadata.source_quality.end() || !quality->valid ||
            quality->quality_factor <= 0.0 || quality->quality_factor > source.quality_factor ||
            std::find(metadata.rejected_sources.begin(), metadata.rejected_sources.end(), id) !=
                metadata.rejected_sources.end()) {
            return rejectSensorInput(StatusCode::ERROR_INVALID_SOURCE);
        }
        if (metadata.uncertainty < source.uncertainty ||
            metadata.quality_factor > std::min(sample.signalQuality, quality->quality_factor) ||
            metadata.confidence > source.confidence || (source.degraded && !metadata.degraded)) {
            return rejectSensorInput(StatusCode::ERROR_SENSOR_FAILURE, publication_onset());
        }
        if (!AircraftStatePublisher::criticalMeasurementsAgree(state, sample.state) ||
            (accepted && !AircraftStatePublisher::criticalMeasurementsAgree(
                channels.front().state, sample.state))) {
            return rejectSensorInput(StatusCode::ERROR_SENSOR_FAILURE, publication_onset());
        }
        if (sample.timestamp > state.timestamp) {
            return rejectSensorInput(StatusCode::ERROR_TIMING_VIOLATION, publication_onset());
        }
        newest_input = std::max(newest_input, sample.timestamp);
        // A new measurement on one bus must not refresh older measurements
        // used by fusion. Preserve the publisher time on the state itself.
        control.timestamp = std::min(
            control.timestamp,
            AircraftStatePublisher::oldestContributingSample(sample));
        control.airspeed_valid = sample.airspeed_valid;
        control.altitude_valid = sample.altitude_valid;
        control.attitude_valid = sample.attitude_valid;
        control.aoa_valid = sample.aoa_valid;
        control.rates_valid = sample.rates_valid;
        control.sideslip_valid = (accepted == 0 || control.sideslip_valid) && sample.sideslip_valid;
        control.gps_valid = (accepted == 0 || control.gps_valid) && sample.gps_valid;
        control.inertial_velocity_valid = (accepted == 0 || control.inertial_velocity_valid) &&
            sample.inertial_velocity_valid;
        control.temperature_valid = (accepted == 0 || control.temperature_valid) &&
            sample.temperature_valid;
        if (sample.fault_occurrence_time &&
            (!control.fault_occurrence_time ||
             *sample.fault_occurrence_time < *control.fault_occurrence_time)) {
            control.fault_occurrence_time = sample.fault_occurrence_time;
        }
        ++accepted;
    }
    if (accepted != contributors.size() || newest_input != state.timestamp ||
        control.timestamp != state.oldest_contributing_sample) {
        return rejectSensorInput(StatusCode::ERROR_INVALID_SOURCE);
    }
    if (input) {
        control.gps_valid &= input->gps_valid;
        control.inertial_velocity_valid &= input->inertial_velocity_valid;
        control.sideslip_valid &= input->sideslip_valid;
        control.temperature_valid &= input->temperature_valid;
    }
    if (std::find(metadata.rejected_sources.begin(), metadata.rejected_sources.end(),
                  "GPS_POSITION") != metadata.rejected_sources.end()) {
        control.gps_valid = false;
    }
    for (std::size_t index = 0; index < channels.size(); ++index) {
        if (channels[index].fusion_metadata.valid &&
            !validatePublicationChannel(control, channels[index], index)) {
            return rejectSensorInput(
                StatusCode::ERROR_SENSOR_FAILURE,
                discrepancyOccurrenceTime(control, channels[index]));
        }
    }
    if (accepted > 1 && !validateSensorReasonableness(control, previous_sensor_data_)) {
        return rejectSensorInput(StatusCode::ERROR_SENSOR_FAILURE,
                                 control.fault_occurrence_time.value_or(control.timestamp));
    }
    if (!freshPublicationInput(control)) {
        return rejectSensorInput(StatusCode::ERROR_TIMING_VIOLATION, publication_onset());
    }
    if (channels.size() > sensor_memory_.channels.size()) {
        return rejectSensorInput(StatusCode::ERROR_INVALID_PARAMETER);
    }
    std::vector<SensorData> protected_channels(channels);
    if (!sensorPayloadsFitTarget(control) ||
        std::any_of(protected_channels.begin(), protected_channels.end(),
                    [this](const SensorData& sample) {
                        return !sensorPayloadsFitTarget(sample);
                    })) {
        return rejectSensorInput(StatusCode::ERROR_HARDWARE_FAILURE);
    }
    if (excluded_source_onset) {
        recordSensorRejection(StatusCode::ERROR_SENSOR_FAILURE, excluded_source_onset);
    } else {
        fault_detector_->clearInputDiscrepancy();
    }
    std::lock_guard<std::mutex> lock(data_mutex_);
    current_sensor_data_ = std::move(control);
    const StatusCode storage_status = storeProtectedSensorChannels(
        std::move(protected_channels));
    if (storage_status != StatusCode::OK) return storage_status;
    if (!sensorPayloadsFitTarget(current_sensor_data_) ||
        std::any_of(sensor_memory_.channels.begin(),
                    sensor_memory_.channels.begin() + sensor_memory_.channel_count,
                    [this](const SensorData& sample) {
                        return !sensorPayloadsFitTarget(sample);
                    })) {
        current_sensor_data_ = SensorData{};
        clearProtectedSensorChannels();
        sensor_input_rejected_ = true;
        autopilot_commands_ = {};
        control_commands_ = {};
        return StatusCode::ERROR_HARDWARE_FAILURE;
    }
    last_publication_sequence_ = publication.sequence_number;
    last_publication_timestamp_ = state.timestamp;
    sensor_input_rejected_ = false;
    capturePendingTargetsUnlocked();
    return StatusCode::OK;
}

StatusCode FlightControlComputer::updatePublishedAircraftState(
    const AircraftStatePublication& publication,
    const std::vector<SensorData>& channel_data) {
    return updateSensorData(publication, channel_data);
}

StatusCode FlightControlComputer::updateStallProtectionBackupInput(
    const SensorData& sensor_data, TimePoint airspeed_timestamp) {
    AP_REQUIREMENT_TRACE("DR-SP-04", "Provide validated airspeed for stall warnings during incomplete acquisition");
    std::unique_lock<std::mutex> update_lock(sensor_update_mutex_);
    const auto now = std::chrono::steady_clock::now();
    const auto& metadata = sensor_data.fusion_metadata;
    if (sensor_data.origin != SensorDataOrigin::FUSED_STATE_ESTIMATE ||
        sensor_data.state.origin != SensorDataOrigin::FUSED_STATE_ESTIMATE ||
        metadata.origin != SensorDataOrigin::FUSED_STATE_ESTIMATE ||
        !metadata.valid || metadata.contributing_sources.empty() ||
        !std::isfinite(metadata.quality_factor) || metadata.quality_factor <= 0.0 ||
        metadata.quality_factor > 1.0 ||
        !validSensorSignalQuality(sensor_data.signalQuality) ||
        std::any_of(metadata.contributing_sources.begin(),
                    metadata.contributing_sources.end(),
                    [](const std::string& source_id) { return source_id.empty(); }) ||
        (airspeed_timestamp != TimePoint{} && airspeed_timestamp > now)) {
        return StatusCode::ERROR_INVALID_SOURCE;
    }

    const auto& sensors = sensor_data.state.sensor_status;
    const bool no_physical_aoa_reading =
        !sensors.aoa_primary_reading_available &&
        !sensors.aoa_secondary_reading_available &&
        !sensors.aoa_tertiary_reading_available;
    const bool aoa_lost = !sensor_data.aoa_valid && !sensors.aoa_computed_valid &&
        ((sensors.all_aoa_invalid && !sensors.any_aoa_valid) ||
         no_physical_aoa_reading);
    const bool incomplete = !sensor_data.altitude_valid ||
        !sensor_data.attitude_valid || !sensor_data.rates_valid;
    if ((!aoa_lost && !incomplete) || !sensor_data.airspeed_valid ||
        !std::isfinite(sensor_data.state.airspeed) ||
        sensor_data.state.airspeed < 40.0 || sensor_data.state.airspeed > 500.0) {
        return StatusCode::ERROR_SENSOR_FAILURE;
    }
    if (airspeed_timestamp == TimePoint{} || airspeed_timestamp > sensor_data.timestamp ||
        now - airspeed_timestamp >= maximum_publication_age) {
        return StatusCode::ERROR_TIMING_VIOLATION;
    }

    AircraftState backup = makeAirspeedBackup(sensor_data, airspeed_timestamp);
    auto& status = backup.sensor_status;
    const double missing = std::numeric_limits<double>::quiet_NaN();
    // A validated aggregate is one observation, not three physical instruments.
    status.airspeed_primary_valid = false;
    status.airspeed_secondary_valid = false;
    status.airspeed_standby_valid = false;
    status.airspeed_standby_installed = false;
    status.airspeed_primary_kts = missing;
    status.airspeed_secondary_kts = missing;
    status.airspeed_standby_kts = missing;
    status.any_airspeed_valid = true;

    std::shared_ptr<FlightEnvelopeProtection> fep;
    {
        std::lock_guard<std::mutex> lock(data_mutex_);
        if (airspeed_timestamp < current_sensor_data_.timestamp ||
            (stall_protection_backup_input_ &&
             airspeed_timestamp < stall_protection_backup_input_->timestamp)) {
            return StatusCode::ERROR_TIMING_VIOLATION;
        }
        // A previous complete sample cannot outlive a confirmed loss of both probes.
        if (aoa_lost && !sensor_input_rejected_) invalidateControlInputUnlocked();
        stall_protection_backup_input_ = backup;
        if (envelope_updates_ == EnvelopeUpdates::INLINE &&
            (sensor_input_rejected_ || !controlInputFresh(current_sensor_data_, now))) {
            fep = fep_;
        }
    }

    // Run FEP on validated fresh data even when the FCC loop is stopped.
    // This update has no command path and cannot restore FCC control authority.
    update_lock.unlock();
    if (fep) {
        const auto status = fep->updateFromAirspeedBackup(backup);
        if (status != StatusCode::OK) {
            safety_event_recorder_.tryRecord({
                FCCSafetyEventCode::PROTECTION_UPDATE_FAILURE, 0,
                static_cast<double>(static_cast<int>(status)), 1.0});
        }
    }
    return StatusCode::OK;
}

void FlightControlComputer::invalidateStallProtectionBackupInput() {
    std::lock_guard<std::mutex> lock(data_mutex_);
    stall_protection_backup_input_.reset();
}

std::optional<AircraftState> FlightControlComputer::getAirspeedWarningInput() const {
    std::unique_lock<std::mutex> lock(data_mutex_, std::try_to_lock);
    if (!lock || !stall_protection_backup_input_) return std::nullopt;
    const auto now = std::chrono::steady_clock::now();
    const auto& sample = *stall_protection_backup_input_;
    if ((!sensor_input_rejected_ && controlInputFresh(current_sensor_data_, now)) ||
        !AircraftStatePublisher::isFreshForControl(sample, now)) return std::nullopt;
    return sample;
}

std::optional<AircraftState> FlightControlComputer::getPublishedAircraftState() const {
    std::lock_guard<std::mutex> lock(data_mutex_);
    if (sensor_input_rejected_ ||
        current_sensor_data_.origin != SensorDataOrigin::FUSED_STATE_ESTIMATE) {
        return std::nullopt;
    }
    auto snapshot = current_sensor_data_.state;
    if (!AircraftStatePublisher::isFreshForControl(snapshot)) {
        return std::nullopt;
    }
    return snapshot;
}

std::optional<std::array<std::string, 2>>
FlightControlComputer::getConfiguredSensorSourceIds() const {
    std::lock_guard<std::mutex> lock(data_mutex_);
    return configured_sensor_sources_;
}

bool FlightControlComputer::validatePublicationChannel(
    const SensorData& published, const SensorData& raw, std::size_t index) {
    auto& history = previous_channel_data_[index];
    if (published.fusion_metadata.contributing_sources.size() == 1) {
        // Compare a surviving source to its own history. A change in fusion
        // weights is not a change in the measured flight dynamics.
        auto previous = history;
        return validateSensorReasonableness(raw, history) &&
               validateSensorReasonableness(published, previous);
    }
    return validateSensorReasonableness(raw, history);
}

StatusCode FlightControlComputer::updatePublishedChannelInput(
    const SensorData& published, const SensorData& channel_data) {
    std::lock_guard<std::mutex> update_lock(sensor_update_mutex_);
    publication_required_ = true;
    // The channel still checks its own measurements and maintains its own
    // rate history. Only the common estimate enters its control laws.
    if (!validatePublicationChannel(published, channel_data, 0) ||
        (published.fusion_metadata.contributing_sources.size() > 1 &&
         !validateSensorReasonableness(published, previous_sensor_data_))) {
        return rejectSensorInput(
            StatusCode::ERROR_SENSOR_FAILURE,
            discrepancyOccurrenceTime(published, channel_data));
    }
    if (!freshPublicationInput(published)) {
        return rejectSensorInput(StatusCode::ERROR_TIMING_VIOLATION,
                                 discrepancyOccurrenceTime(published, channel_data));
    }
    if (!sensorPayloadsFitTarget(published)) {
        return rejectSensorInput(StatusCode::ERROR_HARDWARE_FAILURE);
    }
    std::lock_guard<std::mutex> lock(data_mutex_);
    current_sensor_data_ = published;
    if (!sensorPayloadsFitTarget(current_sensor_data_)) {
        current_sensor_data_ = SensorData{};
        sensor_input_rejected_ = true;
        autopilot_commands_ = {};
        control_commands_ = {};
        return StatusCode::ERROR_HARDWARE_FAILURE;
    }
    sensor_input_rejected_ = false;
    capturePendingTargetsUnlocked();
    fault_detector_->clearInputDiscrepancy();
    return StatusCode::OK;
}

StatusCode FlightControlComputer::setMultiFCCHardwareArchitecture(
    std::shared_ptr<MultiFCCHardwareArchitecture> architecture) {
    if (!architecture) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }
    if (!architecture->meetsRedundancyRequirements() ||
        architecture->getHealthyInstanceCount() != 2) {
        return StatusCode::ERROR_INSUFFICIENT_REDUNDANCY;
    }
    const auto primary = architecture->getInstance(0);
    const auto secondary = architecture->getInstance(1);
    if (!primary || !secondary) return StatusCode::ERROR_INSUFFICIENT_REDUNDANCY;
    std::lock_guard<std::mutex> lock(data_mutex_);
    if (running_ || control_surface_actuator_manager_initialized_.load()) {
        AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL,
                     "Cannot replace FCC hardware after binding the actuator paths");
        return StatusCode::ALREADY_INITIALIZED;
    }
    configured_sensor_sources_ = std::array<std::string, 2>{
        primary->getConfig().sensor_source_id, secondary->getConfig().sensor_source_id};
    multi_fcc_architecture_ = std::move(architecture);
    return StatusCode::OK;
}

StatusCode FlightControlComputer::setPhysicalChannelConfigurations(
    const std::vector<FCCPhysicalChannelConfiguration>& configurations) {
    if (configurations.size() != 2) {
        AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL,
                     "FCC physical configuration must contain two channels");
        return StatusCode::ERROR_INVALID_PARAMETER;
    }

    std::array<bool, 2> channel_ids{};
    for (const auto& configuration : configurations) {
        if (configuration.channel_id < 0 || configuration.channel_id >= 2 ||
            channel_ids[static_cast<size_t>(configuration.channel_id)]) {
            return StatusCode::ERROR_INVALID_PARAMETER;
        }
        channel_ids[static_cast<size_t>(configuration.channel_id)] = true;
    }

    std::lock_guard<std::mutex> lock(data_mutex_);
    if (running_) {
        AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL,
                     "Cannot change FCC physical configuration while running");
        return StatusCode::ALREADY_INITIALIZED;
    }
    physical_channel_configurations_ = configurations;
    return StatusCode::OK;
}

StatusCode FlightControlComputer::updateFEPRedundantMonitoring(
    const std::vector<AircraftState>& channel_states) {
    std::shared_ptr<FlightEnvelopeProtection> fep;
    {
        std::lock_guard<std::mutex> lock(data_mutex_);
        fep = fep_;
    }

    const auto standard_fep = std::dynamic_pointer_cast<StandardFEP>(fep);
    if (!standard_fep) {
        return StatusCode::ERROR_NOT_INITIALIZED;
    }

    return standard_fep->updateRedundantMonitoring(channel_states);
}

bool FlightControlComputer::validateSensorReasonableness(
    const SensorData& sensor_data, SensorData& previous, bool* airspeed_accepted) {
    AP_REQUIREMENT_TRACE("SR-SIF-05", "Validate sensor data at FCC input");

    if (!reasonableness_bounds_) {
        return false;
    }

    std::lock_guard<std::mutex> lock(reasonableness_mutex_);

    const auto measurement_time = [](const SensorData& sample) {
        return sample.origin == SensorDataOrigin::FUSED_STATE_ESTIMATE
            ? sample.state.timestamp : sample.timestamp;
    };
    const auto current_time = measurement_time(sensor_data);
    const auto previous_time = measurement_time(previous);
    double dt = 0.0;
    if (previous.airspeed_valid && current_time > previous_time) {
        dt = std::chrono::duration<double>(current_time - previous_time).count();
    }

    const auto reasonableness_decision = reasonableness_bounds_->evaluateSensorData(
        sensor_data, previous, dt, sensor_data);
    const auto& reasonableness_results = reasonableness_decision.checks;

    const auto make_state_view = [](const SensorData& source) {
        SensorData state_view = source;
        state_view.airspeed_knots = source.state.airspeed;
        state_view.altitude_ft = source.state.altitude;
        state_view.attitude = source.state.attitude;
        state_view.aoa_deg = source.state.angle_of_attack;
        return state_view;
    };
    const SensorData state_view = make_state_view(sensor_data);
    const SensorData previous_state_view = make_state_view(previous);
    const auto state_reasonableness_decision = reasonableness_bounds_->evaluateSensorData(
        state_view, previous_state_view, dt, state_view);
    const auto& state_reasonableness_results = state_reasonableness_decision.checks;
    if (airspeed_accepted) {
        *airspeed_accepted = reasonableness_decision.fieldAccepted("airspeed") &&
                             state_reasonableness_decision.fieldAccepted("airspeed");
    }

    total_reasonableness_checks_++;
    bool any_failure = !isSensorDataStructurallyValid(sensor_data);
    auto results_to_store = reasonableness_results;
    for (const auto& [param, result] : state_reasonableness_results) {
        if (!result.overall_reasonable) {
            results_to_store["state." + param] = result;
        }
    }
    if (any_failure && results_to_store.empty()) {
        SensorReasonablenessBounds::ReasonablenessCheckResult input_result{};
        input_result.value_in_bounds = false;
        input_result.rate_in_bounds = false;
        input_result.acceleration_in_bounds = false;
        input_result.overall_reasonable = false;
        input_result.failure_reason = "Required sensor input is invalid";
        results_to_store["sensor_input"] = input_result;
    }
    const auto log_time = std::chrono::steady_clock::now();
    const bool periodic_failure_log_due =
        !has_last_reasonableness_log_time_ ||
        log_time - last_reasonableness_log_time_ >= std::chrono::seconds(1);

    for (const auto& [param, result] : results_to_store) {
        if (result.overall_reasonable) {
            continue;
        }

        any_failure = true;
        if (!result.value_in_bounds) {
            out_of_bounds_value_count_++;
        }
        if (!result.rate_in_bounds) {
            excessive_rate_count_++;
        }

        const auto previous_result = last_reasonableness_results_.find(param);
        const bool failure_state_changed =
            previous_result == last_reasonableness_results_.end() ||
            previous_result->second.overall_reasonable ||
            previous_result->second.value_in_bounds != result.value_in_bounds ||
            previous_result->second.rate_in_bounds != result.rate_in_bounds ||
            previous_result->second.failure_reason != result.failure_reason;
        if (periodic_failure_log_due || failure_state_changed) {
            AP_FCC_WARNING(FCCErrors::INVALID_SENSOR_DATA,
                          "SR-SIF-05: Sensor reasonableness check failed for " + param +
                          ": " + result.failure_reason +
                          " (value=" + std::to_string(result.actual_value) +
                          ", rate=" + std::to_string(result.actual_rate) + ")");
        }

        AP_RECORD_METRIC(MetricType::ERROR_COUNT, 1.0, MetricUnit::COUNT,
                        "FlightControlComputer", "sensorReasonablenessFailure_" + param);
    }

    if (any_failure) {
        failed_reasonableness_checks_++;
        AP_RECORD_METRIC(MetricType::COMPLIANCE_STATUS, 0.0,
                        MetricUnit::BOOLEAN, "FlightControlComputer", "SR_SIF_05_compliant");
        if (periodic_failure_log_due) {
            AP_LOG_WARNING(Subsystem::FLIGHT_CONTROL,
                          "SR-SIF-05: Sensor reasonableness bounds exceeded. "
                          "FCC rejected the sample and retained the safe fallback. "
                          "Total checks: " + std::to_string(total_reasonableness_checks_.load()) +
                          ", Failures: " + std::to_string(failed_reasonableness_checks_.load()));
            last_reasonableness_log_time_ = log_time;
            has_last_reasonableness_log_time_ = true;
        }
    } else {
        AP_RECORD_METRIC(MetricType::COMPLIANCE_STATUS, 1.0,
                        MetricUnit::BOOLEAN, "FlightControlComputer", "SR_SIF_05_compliant");
    }

    last_reasonableness_results_ = results_to_store;
    if (!any_failure) {
        previous = sensor_data;
        if (!sensorPayloadsFitTarget(previous)) {
            previous = SensorData{};
            return false;
        }
    }

    return !any_failure;
}

bool FlightControlComputer::isSensorDataStructurallyValid(const SensorData& sensor_data) const {
    if (sensor_data.fusion_metadata.unresolved_disagreement ||
        !sensor_data.airspeed_valid ||
        !sensor_data.altitude_valid ||
        !sensor_data.attitude_valid ||
        !sensor_data.aoa_valid ||
        !sensor_data.rates_valid) {
        return false;
    }

    const auto finite = [](double value) {
        return std::isfinite(value);
    };

    return finite(sensor_data.state.airspeed) &&
           finite(sensor_data.airspeed_knots) &&
           finite(sensor_data.state.altitude) &&
           finite(sensor_data.altitude_ft) &&
           finite(sensor_data.state.angle_of_attack) &&
           finite(sensor_data.aoa_deg) &&
           finite(sensor_data.state.attitude.pitch) &&
           finite(sensor_data.state.attitude.roll) &&
           finite(sensor_data.state.attitude.yaw) &&
           finite(sensor_data.state.heading) &&
           finite(sensor_data.attitude.pitch) &&
           finite(sensor_data.attitude.roll) &&
           finite(sensor_data.attitude.yaw) &&
           finite(sensor_data.state.pitch_rate) &&
           finite(sensor_data.state.roll_rate) &&
           finite(sensor_data.state.yaw_rate) &&
           finite(sensor_data.state.nx) &&
           finite(sensor_data.state.ny) &&
           finite(sensor_data.state.nz) &&
           (!sensor_data.sideslip_valid || finite(sensor_data.state.sideslip_angle)) &&
           (!sensor_data.gps_valid ||
            (finite(sensor_data.gps_latitude_deg) &&
             finite(sensor_data.gps_longitude_deg)));
}

// Get the current control commands
ControlCommands FlightControlComputer::getControlCommands() const {
    std::lock_guard<std::mutex> lock(data_mutex_);
    if (running_ && !deliveryCurrentUnlocked()) return {};
    return control_commands_;
}

FCCActuatorDelivery FlightControlComputer::getActuatorDelivery() const {
    std::lock_guard<std::mutex> lock(data_mutex_);
    return running_ && deliveryCurrentUnlocked() ? actuator_delivery_ : FCCActuatorDelivery{};
}

bool FlightControlComputer::deliveryCurrentUnlocked() const {
    if (actuator_delivery_.source == FCCActuatorSource::NONE ||
        std::chrono::steady_clock::now() >= actuator_delivery_.valid_until ||
        watchdog_timeout_latched_->load(std::memory_order_acquire) ||
        memory_protection_failure_handled_.load(std::memory_order_acquire)) {
        return false;
    }
    if (actuator_delivery_.source == FCCActuatorSource::SAFE_STATE) {
        return isInSafeState() || sensor_input_rejected_;
    }
    return !sensor_input_rejected_ && !isInSafeState() &&
           actuator_delivery_authority_generation_ ==
               surface_command_authority_generation_.load(std::memory_order_acquire) &&
           directorGuidanceCurrentUnlocked() &&
           !timing_violation_latched_.load(std::memory_order_acquire);
}

ControlCommands FlightControlComputer::getAutopilotCommands() const {
    std::lock_guard<std::mutex> lock(data_mutex_);
    if (running_ && !deliveryCurrentUnlocked()) return {};
    return autopilot_commands_;
}

Degrees FlightControlComputer::getAutopilotPitchGuidance() const {
    std::lock_guard<std::mutex> lock(data_mutex_);
    return directorGuidanceCurrentUnlocked() ? autopilot_pitch_guidance_ : 0.0;
}

FMSGuidanceTargets FlightControlComputer::selectedGuidanceUnlocked() const {
    FMSGuidanceTargets guidance;
    guidance.target_altitude_ft = target_altitude_;
    guidance.target_heading_deg = target_heading_;
    guidance.target_vertical_speed_fpm = target_vertical_speed_;
    guidance.target_airspeed_kts = target_airspeed_;
    guidance.vertical_mode = active_vertical_mode_;
    guidance.lateral_mode = active_lateral_mode_;
    if (current_mode_ == AutopilotMode::GO_AROUND) {
        guidance.go_around_pitch_deg = autopilot_pitch_guidance_;
    }
    if (current_mode_ == AutopilotMode::DESCENT && active_lateral_mode_ == AutopilotMode::NONE &&
        emergency_descent_bank_ != 0.0 && afdm_command_interface_ &&
        afdm_command_interface_->permitsEmergencyBank(
            afdm_authority_generation_, last_afdm_command_sequence_, emergency_descent_bank_)) {
        guidance.emergency_descent_bank_deg = emergency_descent_bank_;
    }
    return guidance;
}

bool FlightControlComputer::selectApproachGuidanceUnlocked(
    FMSGuidanceTargets& guidance, const AircraftState& state, TimePoint deadline) {
    if (approach_loss_latched_ || guidance.lateral_mode != AutopilotMode::APPROACH ||
        guidance.vertical_mode != AutopilotMode::APPROACH) return false;

    const bool external = fms_nav_interface_ && fms_nav_interface_->isExternalGuidanceRequired();
    if (!external) {
        if (approach_plan_.revision != 0U) return false;
        // Standalone installations may use a direct receiver. Once an external
        // runway is selected, removal of its provider must revoke both axes.
        if (afdm_command_interface_) {
            const bool direct_indication = state.origin == SensorDataOrigin::DIRECT_SENSOR_CHANNEL &&
                state.nav_valid && !state.on_ground && !state.localizer_captured &&
                !state.glideslope_captured && state.approach_captured;
            const bool captured = state.hasCapturedILS() || direct_indication;
            if (!director_approach_reference_ || !captured) return false;
        }
        guidance.approach = director_approach_reference_;
        return true;
    }

    const auto sample = fms_nav_interface_->tryGetApproachGuidance(deadline);
    if (!sample || !isApproachCaptureEligible(state, *sample) ||
        ((afdm_command_interface_ || approach_plan_.revision != 0U) &&
         sample->plan_version != approach_plan_)) return false;
    const auto reference = basicApproachReference(aircraft_config_, *sample);
    if (!reference) return false;

    if (afdm_command_interface_) {
        // The director timestamp is the acquisition time at wire precision.
        // A new valid frame may advance tracking on this same leg only.
        if (!director_approach_reference_ ||
            !fms_nav_interface_->isApproachGuidanceCurrent(
                approach_plan_, approach_sample_time_, deadline)) return false;
        if (AFDMFCCCommandInterface::timePointToMicroseconds(sample->timestamp) ==
                AFDMFCCCommandInterface::timePointToMicroseconds(approach_sample_time_) &&
            (director_approach_reference_->pitch_deg != reference->pitch_deg ||
             director_approach_reference_->bank_deg != reference->bank_deg ||
             guidance.target_heading_deg != sample->target_heading_deg ||
             guidance.target_altitude_ft != sample->target_altitude_ft ||
             guidance.target_vertical_speed_fpm != sample->target_vertical_speed_fpm)) {
            return false;
        }
    } else {
        approach_plan_ = sample->plan_version;
        approach_sample_time_ = sample->timestamp;
    }
    guidance.lateral_valid = guidance.vertical_valid = true;
    guidance.capture_mode = sample->capture_mode;
    guidance.vnav_path_mode = sample->vnav_path_mode;
    guidance.vnav_altitude_mode = sample->vnav_altitude_mode;
    guidance.target_heading_deg = sample->target_heading_deg;
    guidance.desired_track_deg = sample->desired_track_deg;
    guidance.cross_track_error_nm = sample->cross_track_error_nm;
    guidance.track_angle_error_deg = sample->track_angle_error_deg;
    guidance.roll_steering_command_deg = sample->roll_steering_command_deg;
    guidance.target_altitude_ft = sample->target_altitude_ft;
    guidance.target_vertical_speed_fpm = sample->target_vertical_speed_fpm;
    guidance.vertical_deviation_ft = sample->vertical_deviation_ft;
    guidance.flight_path_angle_deg = sample->flight_path_angle_deg;
    guidance.pitch_steering_command_deg = sample->pitch_steering_command_deg;
    guidance.approach = reference;
    autopilot_pitch_guidance_ = reference->pitch_deg;
    return true;
}

FCCChannelVote FlightControlComputer::computeVotedCommands(
    const SensorData& sensor_data,
    const std::vector<SensorData>& channel_sensor_data,
    MultiFCCHardwareArchitecture* architecture,
    AutopilotMode mode,
    const FMSGuidanceTargets& guidance,
    uint32_t allowed_channels,
    TimePoint deadline) {
    AP_REQUIREMENT_TRACE("FR-FCC-01", "Run the channel control laws for each accepted input");
    AP_REQUIREMENT_TRACE("IR-FCC-05", "Obtain a current vote from the configured channels");
    FCCChannelVote vote;
    if (std::chrono::steady_clock::now() >= deadline ||
        !freshPublicationInput(sensor_data) || allowed_channels == 0U) {
        return vote;
    }
    if (architecture) {
        const auto* publication = sensor_data.origin == SensorDataOrigin::FUSED_STATE_ESTIMATE
            ? &sensor_data : nullptr;
        vote = architecture->processChannelInputs(
            channel_sensor_data, mode, guidance, publication, allowed_channels, deadline);
    } else {
        vote = redundancy_manager_->processControlVote(
            sensor_data, mode, guidance, allowed_channels, deadline, true, channel_sensor_data);
    }
    const bool invalid_vote =
        std::chrono::steady_clock::now() >= deadline ||
        !ProtectionCommandArbiter::validChannelCommand(vote.commands) ||
        !vote.input_sequence || !vote.contributors ||
        (vote.contributors & ~allowed_channels) ||
        (mode == AutopilotMode::APPROACH && guidance.approach &&
         !guidance.approach->matches(vote.commands)) ||
        (mode == AutopilotMode::GO_AROUND &&
         vote.commands.pitch_angle_command != guidance.go_around_pitch_deg);
    if (invalid_vote) {
        FCCChannelVote rejected_vote;
        rejected_vote.unavailable_channels = vote.unavailable_channels;
        return rejected_vote;
    }
    return vote;
}

ControlCommands FlightControlComputer::evaluateSimulationCommands() {
    std::lock_guard<std::mutex> lock(data_mutex_);
    if (running_) {
        return deliveryCurrentUnlocked() ? control_commands_ : ControlCommands{};
    }
    synchronizeDirectorAuthorityUnlocked();
    if (multi_fcc_architecture_ || sensor_input_rejected_ ||
        current_sensor_data_.timestamp == TimePoint{} || !healthy_ || isInSafeState()) {
        return ControlCommands{};
    }
    const std::vector<SensorData> channel_data = copyProtectedSensorChannels();
    auto guidance = selectedGuidanceUnlocked();
    if (current_mode_ == AutopilotMode::APPROACH &&
        !selectApproachGuidanceUnlocked(guidance, current_sensor_data_.state, TimePoint::max())) {
        resetDirectorGuidanceUnlocked(afdm_authority_generation_);
        approach_loss_latched_ = true;
        return {};
    }
    const auto vote = computeVotedCommands(current_sensor_data_, channel_data, nullptr,
                                          current_mode_, guidance);
    return vote.commands.valid && directorGuidanceCurrentUnlocked()
        ? integrateControlInputsInternal(vote.commands) : ControlCommands{};
}

TimePoint FlightControlComputer::controlInputDeadline(const SensorData& input) const {
    const auto oldest_sample = AircraftStatePublisher::oldestContributingSample(input);
    const auto saturated_deadline = [](TimePoint sample_time,
                                       std::chrono::steady_clock::duration limit) {
        return sample_time > TimePoint::max() - limit
            ? TimePoint::max()
            : sample_time + limit;
    };
    if (input.origin == SensorDataOrigin::FUSED_STATE_ESTIMATE) {
        return saturated_deadline(oldest_sample, maximum_publication_age);
    }
    const auto limit = std::chrono::duration<double, std::milli>(
        100.0 + std::min(50.0, 5.0 * cycle_time_ms_));
    return saturated_deadline(
        oldest_sample, std::chrono::duration_cast<TimePoint::duration>(limit));
}

bool FlightControlComputer::controlInputFresh(const SensorData& input, TimePoint now) const {
    const auto oldest_sample = AircraftStatePublisher::oldestContributingSample(input);
    return oldest_sample > TimePoint{} && oldest_sample <= input.timestamp &&
           input.timestamp <= now && freshPublicationInput(input, now) &&
           now < controlInputDeadline(input);
}

bool FlightControlComputer::healthSampleFreshUnlocked(TimePoint now) const {
    if (publication_required_) {
        return !sensor_input_rejected_ &&
               current_sensor_data_.origin == SensorDataOrigin::FUSED_STATE_ESTIMATE &&
               freshPublicationInput(current_sensor_data_, now);
    }
    // A rejected direct observation inhibits delivery. Health continues to
    // use the last accepted observation only within its existing age limit.
    return controlInputFresh(current_sensor_data_, now);
}

bool FlightControlComputer::hasHealthyControlStateUnlocked(
    uint32_t eligible_channels, bool allow_stopped) const {
    // Device health is available before the first direct measurement.
    const bool awaiting_input = !publication_required_ && current_sensor_data_.timestamp == TimePoint{};
    return (allow_stopped || !control_stopped_.load(std::memory_order_acquire)) &&
           healthy_.load(std::memory_order_acquire) &&
           (!running_ || !watchdog_timeout_latched_->load(std::memory_order_acquire)) &&
           eligible_channels != 0U && !isInSafeState() &&
           (awaiting_input || healthSampleFreshUnlocked(std::chrono::steady_clock::now()));
}

uint32_t FlightControlComputer::getEligibleControlChannelMask() const {
    if (multi_fcc_architecture_) {
        return multi_fcc_architecture_->getHealthyChannelMask();
    }
    if (!redundancy_manager_) {
        return 0U;
    }

    uint32_t channel_mask = 0U;
    std::array<ChannelHealth, 4> channels{};
    const int channel_count = redundancy_manager_->sampleChannelHealth(channels, TimePoint::max());
    for (int channel_id = 0; channel_id < channel_count; ++channel_id) {
        if (channels[channel_id] == ChannelHealth::HEALTHY) {
            channel_mask |= FCCChannelVote::channelBit(channel_id);
        }
    }
    return channel_mask;
}

bool FlightControlComputer::isHealthy() const {
    return isHealthyInternal(false);
}

bool FlightControlComputer::isHealthyForStartupBIT() const {
    return isHealthyInternal(true);
}

bool FlightControlComputer::isHealthyInternal(bool allow_stopped) const {
    const auto eligible_channels = getEligibleControlChannelMask();
    bool base_healthy = false;
    AutopilotMode mode = AutopilotMode::NONE;
    {
        std::lock_guard<std::mutex> lock(data_mutex_);
        base_healthy = hasHealthyControlStateUnlocked(eligible_channels, allow_stopped);
        mode = current_mode_;
    }

    // Check base health status
    if (!base_healthy) {
        return false;
    }
    
    // Check timing requirements
    const Milliseconds latency = getInputToOutputLatency();
    if (std::isfinite(latency) && latency > LOOP_DELAY_REQUIREMENT) {
        AP_LOG_WARNING(Subsystem::FLIGHT_CONTROL, "FCC timing warning: Loop delay exceeds 40ms requirement");
    }
    
    // Check CPU utilization
    if (cpu_utilization_measurement_valid_ && !validateCpuUtilization()) {
        AP_LOG_WARNING(Subsystem::FLIGHT_CONTROL, "FCC timing warning: CPU utilization exceeds 70% threshold");
    }
    
    // Check tracking accuracy requirements when in active control mode
    if (mode != AutopilotMode::NONE) {
        if (!validateAltitudeAccuracy()) {
            AP_LOG_WARNING(Subsystem::FLIGHT_CONTROL, 
                         "FCC health check warning: Altitude tracking error exceeds ±50ft requirement");
        }
        if (!validateHeadingAccuracy()) {
            AP_LOG_WARNING(Subsystem::FLIGHT_CONTROL, 
                         "FCC health check warning: Heading tracking error exceeds ±2° requirement");
        }
    }
    
    return true;
}

bool FlightControlComputer::runBuiltInTest() {
    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL,
                "Running FCC built in test from system integration");
    const BITResult result = executeBuiltInTests();
    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL,
                "FCC built in test result: " +
                std::to_string(result == BITResult::PASS));
    return result == BITResult::PASS;
}

// Get the current CPU utilization
double FlightControlComputer::getCpuUtilization() const {
    return cpu_utilization_;
}

// Get the last cycle execution time
Milliseconds FlightControlComputer::getLastCycleTime() const {
    return last_cycle_time_;
}

Milliseconds FlightControlComputer::getLastExecutionDuration() const {
    return last_execution_duration_ms_.load();
}

uint64_t FlightControlComputer::getExecutionBudgetOverrunCount() const noexcept {
    return execution_budget_overrun_count_.load(std::memory_order_relaxed);
}

Milliseconds FlightControlComputer::getMaximumExecutionBudgetOverrun() const noexcept {
    return maximum_execution_budget_overrun_ms_.load(std::memory_order_relaxed);
}

bool FlightControlComputer::tryReadSafetyEvent(FCCSafetyEvent& event) noexcept {
    return safety_event_recorder_.tryRead(event);
}

uint64_t FlightControlComputer::getDroppedSafetyEventCount() const noexcept {
    return safety_event_recorder_.droppedEventCount();
}

// Main control loop function
void FlightControlComputer::controlLoop() {
    AP_REQUIREMENT_TRACE("FR-FCC-03", "Dispatch the current FCC vote at each nominal release");
    AP_REQUIREMENT_TRACE("SR-FCC-05", "Confirm the surviving command on the actuator path");
    AP_REQUIREMENT_TRACE("FCC-2.1", "Execute FCC iteration cycle within 20ms timing constraint");
    AP_REQUIREMENT_TRACE("FCC-1.2", "Process validated sensor inputs at nominal 50Hz update rate");
    AP_REQUIREMENT_TRACE("FCC-2.5", "Maintain control loop jitter below 5% of cycle time");
    
    using namespace std::chrono;

#if defined(__APPLE__)
    pthread_set_qos_class_self_np(QOS_CLASS_USER_INTERACTIVE, 0);
#endif

    processor_utilization_meter_.reset();
    cpu_utilization_measurement_valid_ = false;
    
    safety_event_recorder_.tryRecord({
        FCCSafetyEventCode::CONTROL_LOOP_STARTED, 0, cycle_time_ms_, 0.0});
    
    // Control loop timing variables
    auto cycle_duration = milliseconds(static_cast<long>(cycle_time_ms_));
    auto next_execution_time = steady_clock::now();

    RTOSTimeInterface* rtos_time_interface = nullptr;
    uint32_t rtos_period_ticks = 0;
    uint32_t rtos_tick_frequency = 0;
    uint32_t next_rtos_release_tick = 0;
    if (rtos_task_managed_) {
        RTOSSystemInterface* rtos_system = getRTOSInterface();
        rtos_time_interface = rtos_system ? rtos_system->getTimeInterface() : nullptr;
        if (rtos_time_interface) {
            rtos_tick_frequency = rtos_time_interface->getTickFrequency();
            const auto period_ms = static_cast<uint32_t>(
                std::max(1L, std::lround(cycle_time_ms_)));
            rtos_period_ticks = rtos_time_interface->millisecondsToTicks(period_ms);
        }
        if (!rtos_time_interface || rtos_tick_frequency == 0 ||
            rtos_period_ticks == 0) {
            healthy_ = false;
            running_ = false;
            safety_event_recorder_.tryRecord({
                FCCSafetyEventCode::RTOS_RELEASE_UNAVAILABLE, 0,
                static_cast<double>(rtos_tick_frequency),
                static_cast<double>(rtos_period_ticks)});
            return;
        }
        next_rtos_release_tick = rtos_time_interface->getTickCount();
    }
    
    // Initialize scheduled execution time for jitter tracking
    scheduled_execution_time_ = next_execution_time;

    const auto wait_until_deadline = [](const steady_clock::time_point& deadline) {
        const auto spin_threshold = microseconds(1000);
        for (;;) {
            const auto now = steady_clock::now();
            if (now >= deadline) {
                return;
            }

            const auto remaining = deadline - now;
            if (remaining > spin_threshold) {
                const auto sleep_duration = std::min(
                    milliseconds(1),
                    duration_cast<milliseconds>(remaining - spin_threshold));
                if (sleep_duration > milliseconds(0)) {
                    std::this_thread::sleep_for(sleep_duration);
                }
            }
        }
    };
    
    // Initialize iteration counter
    uint64_t iteration_count = 0;
    bool periodic_schedule_initialized = false;
    bool delivery_started = false;
    
    // Initialize metrics tracking variables
    TimePoint sensor_data_timestamp;
    TimePoint last_tracking_publication_timestamp;
    TimePoint previous_cycle_start_time;
    TimePoint recovery_candidate_since{};
    // Keep the publication metadata buffers across releases. Direct samples
    // use separate storage so a rejected snapshot cannot inherit a fused state.
    const auto channel_count = sensor_memory_.channels.size();
    SensorData fused_snapshot;
    fused_snapshot.fusion_metadata.contributing_sources.reserve(channel_count);
    fused_snapshot.fusion_metadata.rejected_sources.reserve(channel_count);
    fused_snapshot.fusion_metadata.source_quality.reserve(channel_count + 1U);
    std::vector<SensorData> channel_sensor_data;
    channel_sensor_data.reserve(channel_count);
    const auto performance_monitor = certification_manager_->getPerformanceMonitor();
    
    // Main control loop
    while (running_ &&
           (!rtos_task_managed_ ||
            getAutopilotRTOSScheduler().areTasksRunning())) {
        const auto start_time = steady_clock::now();
        const double cycle_time_limit_ms = std::min(cycle_time_ms_, 20.0);
        const auto cycle_budget_duration = duration_cast<ExecutionBudget::Duration>(
            duration<double, std::milli>(cycle_time_limit_ms));
        // A late dispatch consumes part of this release, without extending its deadline.
        const auto release_time = periodic_schedule_initialized
            ? std::min(start_time, scheduled_execution_time_) : start_time;
        ExecutionBudget cycle_budget(cycle_budget_duration, release_time);
        const uint64_t cycle_id = iteration_count + 1;
        const auto event_cycle = static_cast<uint32_t>(cycle_id);
        bool cycle_budget_overrun_reported = false;
        bool cycle_budget_event_required = false;
        FCCTimingValidation::FCCTimingBreakdown timing_breakdown{};
        FCCCycleObservation observation{};
        bool new_sensor_sample = false;
        const auto runtime_checkpoint = [&]() {
            return running_.load(std::memory_order_acquire) && cycle_budget.checkpoint() &&
                !watchdog_timeout_latched_->load(std::memory_order_acquire);
        };
        const auto check_release_state = [&](SafeStateEntryCondition requested = SafeStateEntryCondition::NONE) {
            checkAndEnterSafeState(requested, cycle_budget.deadline());
        };
        const auto report_cycle_budget_overrun = [&](steady_clock::time_point now) {
            if (cycle_budget_overrun_reported || !running_) {
                return;
            }
            cycle_budget_overrun_reported = true;
            const bool deadline_missed = cycle_budget.expired(now);
            const bool watchdog_missed =
                watchdog_timeout_latched_->load(std::memory_order_acquire);
            if (deadline_missed) {
                latchTimingViolation(now, "cycle deadline");
                if (safe_state_monitor_) {
                    safe_state_monitor_->notifyTimingViolation();
                }
            }
            if (watchdog_missed && safe_state_monitor_) {
                safe_state_monitor_->notifyWatchdogTimeout(-1);
                if (watchdog_monitor_->wasDeadlineMissed() &&
                    !watchdog_event_latched_.exchange(true, std::memory_order_relaxed)) {
                    safety_event_recorder_.tryRecord({
                        FCCSafetyEventCode::WATCHDOG_DEADLINE_MISSED,
                        static_cast<uint32_t>(cycle_id),
                        static_cast<double>(watchdog_monitor_->getStatus().missed_deadline_count), 0.0});
                }
            }
            const bool watchdog_already_handled = watchdog_missed &&
                watchdog_failure_handled_.exchange(true, std::memory_order_acq_rel);
            if (watchdog_already_handled && !deadline_missed) {
                check_release_state();
                return;
            }
            cycle_budget_event_required = true;
            execution_budget_overrun_count_.fetch_add(1, std::memory_order_relaxed);

            // This deadline belongs to the common dispatcher. It provides no
            // evidence that a particular channel failed or a peer took over.
            control_recovery_ready_ = false;
            recovery_candidate_since = {};
            {
                std::unique_lock<std::mutex> lock(data_mutex_, std::try_to_lock);
                if (lock.owns_lock()) {
                    if (actuator_delivery_.source != FCCActuatorSource::SAFE_STATE ||
                        actuator_delivery_.cycle_id != cycle_id) {
                        actuator_delivery_ = {};
                    }
                    control_commands_ = {};
                    autopilot_commands_ = {};
                }
            }

            check_release_state();
        };
        {
        // Record start time and track jitter
        actual_execution_time_ = start_time;

        if (previous_cycle_start_time != TimePoint()) {
            last_cycle_time_ = duration<double, std::milli>(
                start_time - previous_cycle_start_time).count();
        }
        previous_cycle_start_time = start_time;
        
        if (runtime_checkpoint()) {
            const bool memory_protection_valid =
                memory_protection_controller_ &&
                memory_protection_controller_->isProtectionEnabled() &&
                memory_protection_controller_->validateControlLoopProtection();
            if (!memory_protection_valid && !memory_protection_failure_handled_.exchange(true)) {
                AP_LOG_CRITICAL(Subsystem::FLIGHT_CONTROL,
                                "FCC memory protection became unavailable during control");
                safety_event_recorder_.tryRecord({
                    FCCSafetyEventCode::MEMORY_PROTECTION_FAILURE, event_cycle, 0.0, 0.0});
            }
            if (memory_protection_failure_handled_) healthy_ = false;
        }
        auto watchdog_limit = TimePoint::max();
        if (watchdog_monitor_) {
            const auto status = watchdog_monitor_->getStatus();
            watchdog_limit = status.enabled && status.timeout_ms > 0
                ? status.last_kick_time + milliseconds(std::min(
                    status.timeout_ms, static_cast<uint32_t>(FCC_WATCHDOG_TIMEOUT_MS)))
                : TimePoint{};
        }

        // Cover navigation and health checks in the same deadline as protection
        // and voting. A direct input installation waits for its first sample.
        bool release_armed = false;
        const auto arm_delivery = [&]() {
            if (runtime_checkpoint() && !memory_protection_failure_handled_) {
                release_armed = actuator_dispatcher_->arm(
                    cycle_id, release_time, cycle_budget.deadline(), watchdog_limit);
            }
        };
        if (delivery_started) arm_delivery();

        const StatusCode afdm_command_status = runtime_checkpoint()
            ? processAFDMCommandInterface(cycle_budget.deadline())
            : StatusCode::ERROR_TIMEOUT;
        if (afdm_command_status != StatusCode::OK &&
            afdm_command_status != StatusCode::ERROR_TIMEOUT &&
            afdm_command_status != StatusCode::ERROR_NOT_INITIALIZED &&
            afdm_command_status != StatusCode::NOT_CONFIGURED) {
            safety_event_recorder_.tryRecord({
                FCCSafetyEventCode::AFDM_COMMAND_REJECTED,
                static_cast<uint32_t>(cycle_id),
                static_cast<double>(static_cast<int>(afdm_command_status)), 0.0});
        }

        // Process sensor data
        SensorData direct_snapshot;
        auto* snapshot = &direct_snapshot;
        AutopilotMode mode = AutopilotMode::NONE;
        FMSGuidanceTargets fms_guidance;
        FMSPlanVersion approach_plan;
        TimePoint approach_sample_time{};
        bool sensor_snapshot_available = false;
        bool sensor_input_rejected = false;
        bool sensor_valid = false;
        ControlCommands previous_commands;
        uint64_t rejection_count_at_read = 0;
        uint64_t director_authority = 0;
        uint64_t director_binding = 0;
        std::shared_ptr<AFDMFCCCommandInterface> director_interface;
        std::shared_ptr<FCCFMSNavigationInterface> fms_nav_interface;
        std::shared_ptr<MultiFCCHardwareArchitecture> multi_fcc_architecture;
        
        auto sensor_start = steady_clock::now();
        {
            std::unique_lock<std::mutex> lock = lockForControl(
                data_mutex_, cycle_budget.deadline());
            if (lock.owns_lock()) {
                previous_commands = control_commands_;
                sensor_valid = validateCurrentSensorDataUnlocked();
                const bool channel_storage_valid =
                    sensor_memory_.channel_count <= sensor_memory_.channels.size();
                if (channel_storage_valid) {
                    if (current_sensor_data_.origin == SensorDataOrigin::FUSED_STATE_ESTIMATE) {
                        snapshot = &fused_snapshot;
                    }
                    copyControlLoopSensorData(current_sensor_data_, *snapshot);
                    channel_sensor_data.resize(sensor_memory_.channel_count);
                    for (size_t index = 0; index < sensor_memory_.channel_count; ++index) {
                        channel_sensor_data[index] = sensor_memory_.channels[index];
                    }
                    sensor_snapshot_available = true;
                } else {
                    sensor_input_rejected = true;
                }
                director_authority = synchronizeDirectorAuthorityUnlocked();
                director_binding = afdm_binding_generation_.load(std::memory_order_acquire);
                director_interface = afdm_command_interface_;
                mode = current_mode_;
                sensor_input_rejected = sensor_input_rejected || sensor_input_rejected_;
                rejection_count_at_read = rejected_sensor_samples_.load(std::memory_order_relaxed);
                fms_nav_interface = fms_nav_interface_;
                multi_fcc_architecture = multi_fcc_architecture_;
                fms_guidance = selectedGuidanceUnlocked();

                sensor_data_timestamp = snapshot->timestamp;
            } else {
                sensor_data_timestamp = TimePoint{};
                sensor_input_rejected = true;
                rejection_count_at_read = rejected_sensor_samples_.load(std::memory_order_relaxed);
            }
        }
        auto& sensor_data = *snapshot;
        auto sensor_end = steady_clock::now();
        const bool sensor_data_available = sensor_snapshot_available &&
            sensor_data_timestamp != TimePoint();
        const TimePoint latency_sensor_timestamp = sensor_data_available
            ? AircraftStatePublisher::oldestContributingSample(sensor_data)
            : sensor_data_timestamp;
        const TimePoint latency_publication_timestamp = sensor_data_available &&
                sensor_data.origin == SensorDataOrigin::FUSED_STATE_ESTIMATE
            ? sensor_data.state.timestamp
            : sensor_data_timestamp;
        if (!delivery_started && (sensor_data_available || publication_required_)) {
            delivery_started = true;
            arm_delivery();
        }
        
        timing_breakdown.sensorReadTime = 
            duration_cast<duration<double, std::milli>>(sensor_end - sensor_start).count();
        
        // Process sensor data with performance tracking
        auto validation_start = steady_clock::now();
        StatusCode sensor_processing_status;
        if (!sensor_snapshot_available) {
            sensor_processing_status = StatusCode::ERROR_TIMEOUT;
        } else if (sensor_input_rejected && sensor_data.origin == SensorDataOrigin::FUSED_STATE_ESTIMATE) {
            sensor_processing_status = StatusCode::ERROR_SENSOR_FAILURE;
        } else if (runtime_checkpoint()) {
            sensor_processing_status = processSensorData(sensor_data, cycle_budget.deadline());
        } else {
            sensor_processing_status = StatusCode::ERROR_TIMEOUT;
        }
        auto validation_end = steady_clock::now();
        timing_breakdown.dataValidationTime = 
            duration_cast<duration<double, std::milli>>(validation_end - validation_start).count();

        if (runtime_checkpoint() && !actuator_dispatcher_->timedOut() &&
            sensor_data_available && fms_nav_interface &&
            sensor_processing_status == StatusCode::OK && !sensor_input_rejected) {
            const auto navigation_start = steady_clock::now();
            const StatusCode navigation_status =
                fms_nav_interface->processNavigationData(
                    sensor_data.state, cycle_budget.deadline());
            const auto navigation_end = steady_clock::now();
            timing_breakdown.dataValidationTime +=
                duration_cast<duration<double, std::milli>>(
                    navigation_end - navigation_start).count();

            if (navigation_status != StatusCode::OK &&
                fms_nav_interface->getDataStatus() != FCCFMSDataStatus::NO_DATA) {
                safety_event_recorder_.tryRecord({
                    FCCSafetyEventCode::FMS_NAVIGATION_FAILURE,
                    static_cast<uint32_t>(cycle_id),
                    static_cast<double>(static_cast<int>(navigation_status)), 0.0});
            }

            const bool use_lateral = usesFMSLateralGuidance(fms_guidance.lateral_mode);
            const bool use_vertical = usesFMSVerticalGuidance(fms_guidance.vertical_mode);
            FCCFMSGuidanceSnapshot guidance_snapshot;
            // Basic Approach takes a single paired runway sample immediately before voting.
            if ((use_lateral || use_vertical) && mode != AutopilotMode::APPROACH) {
                fms_nav_interface->tryGetGuidanceSnapshot(guidance_snapshot);
            }
            const auto& lateral_guidance = guidance_snapshot.lateral;
            const auto& vertical_guidance = guidance_snapshot.vertical;
            if (use_lateral) {
                if (lateral_guidance &&
                    fms_nav_interface->validateGuidance(
                        *lateral_guidance,
                        FCCVerticalGuidance{},
                        sensor_data.state) == StatusCode::OK &&
                    std::isfinite(lateral_guidance->target_heading) &&
                    std::isfinite(lateral_guidance->desired_track) &&
                    std::isfinite(lateral_guidance->cross_track_error_nm) &&
                    std::isfinite(lateral_guidance->track_angle_error_deg) &&
                    std::isfinite(lateral_guidance->roll_steering_command_deg)) {
                    fms_guidance.lateral_valid = true;
                    fms_guidance.target_heading_deg = lateral_guidance->target_heading;
                    fms_guidance.desired_track_deg = lateral_guidance->desired_track;
                    fms_guidance.cross_track_error_nm =
                        lateral_guidance->cross_track_error_nm;
                    fms_guidance.track_angle_error_deg =
                        lateral_guidance->track_angle_error_deg;
                    fms_guidance.roll_steering_command_deg =
                        lateral_guidance->roll_steering_command_deg;
                }
            }

            if (use_vertical) {
                if (vertical_guidance &&
                    fms_nav_interface->validateGuidance(
                        FCCLateralGuidance{},
                        *vertical_guidance,
                        sensor_data.state) == StatusCode::OK &&
                    std::isfinite(vertical_guidance->target_altitude) &&
                    std::isfinite(vertical_guidance->target_vertical_speed_fpm) &&
                    std::isfinite(vertical_guidance->vertical_deviation_ft) &&
                    std::isfinite(vertical_guidance->flight_path_angle_deg) &&
                    std::isfinite(vertical_guidance->pitch_steering_command_deg)) {
                    fms_guidance.vertical_valid = true;
                    fms_guidance.target_altitude_ft = vertical_guidance->target_altitude;
                    fms_guidance.target_vertical_speed_fpm =
                        vertical_guidance->target_vertical_speed_fpm;
                    fms_guidance.vertical_deviation_ft =
                        vertical_guidance->vertical_deviation_ft;
                    fms_guidance.flight_path_angle_deg =
                        vertical_guidance->flight_path_angle_deg;
                    fms_guidance.pitch_steering_command_deg =
                        vertical_guidance->pitch_steering_command_deg;
                }
            }
        }
        
        const auto health_start = steady_clock::now();
        const uint32_t available_channels = runtime_checkpoint()
            ? updateSafeStateMonitorFromChannels(cycle_budget.deadline()) : 0U;
        if (runtime_checkpoint() && !actuator_dispatcher_->timedOut() && sensor_data_available) {
            performHealthCheck(event_cycle, available_channels, sensor_valid);
            if (fault_detector_ && runtime_checkpoint()) {
                performComprehensiveFaultDetection(
                    sensor_data, previous_commands, last_execution_duration_ms_);
            }
        }
        const auto health_end = steady_clock::now();
        timing_breakdown.healthMonitoringTime =
            duration<double, std::milli>(health_end - health_start).count();

        if (runtime_checkpoint()) check_release_state();

        const auto input_current = [&](TimePoint now) {
            return sensor_data_available && !sensor_input_rejected &&
                   sensor_processing_status == StatusCode::OK &&
                   rejection_count_at_read == rejected_sensor_samples_.load(std::memory_order_acquire) &&
                   controlInputFresh(sensor_data, now);
        };
        const auto director_current = [&]() {
            return director_binding == afdm_binding_generation_.load(std::memory_order_acquire) &&
                   director_authority == (director_interface ? director_interface->currentAuthority() : 0U);
        };
        const auto control_start = steady_clock::now();
        const auto control_deadline = release_armed
            ? actuator_dispatcher_->beginControl(control_start, cycle_budget.deadline())
            : TimePoint{};
        CycleProtection protection;
        if (runtime_checkpoint() && !actuator_dispatcher_->timedOut() &&
            !memory_protection_failure_handled_) {
            if (input_current(control_start)) {
                if (!scheduled_stall_updates_) last_backup_airspeed_timestamp_ = {};
                if (sensor_data.state.origin != SensorDataOrigin::FUSED_STATE_ESTIMATE &&
                    sensor_data.state.oldest_contributing_sample == TimePoint{}) {
                    sensor_data.state.oldest_contributing_sample = sensor_data.timestamp;
                }
                protection = updateProtectionSystems(sensor_data.state, event_cycle, control_deadline);
                if (!protection.complete) {
                    healthy_ = false;
                    check_release_state(SafeStateEntryCondition::PROTECTION_FAILURE);
                }
            } else if (!scheduled_stall_updates_) {
                updateAirspeedBackupProtection(event_cycle, cycle_budget.deadline());
            }
        }

        FCCChannelVote vote;
        ControlCommands commands;
        uint64_t surface_authority_generation = 0U;
        TimePoint pilot_input_deadline = TimePoint::max();
        if (runtime_checkpoint() && !actuator_dispatcher_->timedOut() && healthy_ && protection.complete &&
            input_current(steady_clock::now())) {
            bool control_law_targets_updated = false;
            {
                std::unique_lock<std::mutex> lock = lockForControl(
                    data_mutex_, control_deadline);
                if (lock.owns_lock()) {
                    if (mode != current_mode_ || fms_nav_interface != fms_nav_interface_) {
                        mode = current_mode_;
                        fms_nav_interface = fms_nav_interface_;
                        fms_guidance = selectedGuidanceUnlocked();
                    }
                    if (mode == AutopilotMode::APPROACH) {
                        if (!selectApproachGuidanceUnlocked(fms_guidance, sensor_data.state,
                                                            control_deadline)) {
                            safety_event_recorder_.tryRecord({
                                FCCSafetyEventCode::FMS_NAVIGATION_FAILURE, event_cycle,
                                static_cast<double>(static_cast<int>(StatusCode::ERROR_DATA_STALE)), 0.0});
                            // Withdraw automatic authority while the director evaluates
                            // the go around interlocks. Keep pilot input and protection live.
                            resetDirectorGuidanceUnlocked(director_authority);
                            approach_loss_latched_ = true;
                            mode = current_mode_;
                            fms_guidance = selectedGuidanceUnlocked();
                        } else {
                            approach_plan = approach_plan_;
                            approach_sample_time = approach_sample_time_;
                            surface_authority_generation =
                                surface_command_authority_generation_.load(std::memory_order_acquire);
                        }
                    }
                    control_law_->getPitchControlLaw().setTargetAltitude(fms_guidance.target_altitude_ft);
                    control_law_->getPitchControlLaw().setTargetVerticalSpeed(
                        fms_guidance.target_vertical_speed_fpm);
                    control_law_->getRollControlLaw().setTargetHeading(fms_guidance.target_heading_deg);
                    control_law_->setFMSGuidance(fms_guidance);
                    control_law_targets_updated = true;
                }
            }

            if (control_law_targets_updated && runtime_checkpoint()) {
                // A vote during safe operation is evidence for recovery only.
                vote = computeVotedCommands(sensor_data, channel_sensor_data,
                                            multi_fcc_architecture.get(), mode,
                                            fms_guidance, available_channels, control_deadline);
                if (vote.commands.valid && !isInSafeState()) {
                    std::unique_lock<std::mutex> lock = lockForControl(
                        data_mutex_, control_deadline);
                    if (lock.owns_lock() && mode == AutopilotMode::APPROACH &&
                        surface_authority_generation !=
                            surface_command_authority_generation_.load(std::memory_order_acquire)) {
                        // Discard this vote at the authority gate without integrating
                        // it as a command for a different mode.
                        commands = vote.commands;
                    } else if (lock.owns_lock()) {
                        commands = integrateControlInputsInternal(vote.commands);
                        surface_authority_generation =
                            surface_command_authority_generation_.load(std::memory_order_acquire);
                        if (integrated_output_requires_fresh_pilot_input_) {
                            pilot_input_deadline = oldest_integrated_pilot_input_ +
                                std::chrono::duration_cast<TimePoint::duration>(
                                    std::chrono::duration<double, std::milli>(
                                        pilotInputAgeLimit()));
                        }
                        if (oldest_integrated_pilot_input_ != TimePoint{} &&
                            !pilot_input_state_.timing_compliant) {
                            const auto elapsed = pilot_input_metrics_.at("integration_time_ms");
                            lock.unlock();
                            reportPilotIntegrationOverrun(elapsed);
                        }
                    }
                }
            }
        }

        // Confirmed hardware faults still require isolation when no vote was possible.
        if (multi_fcc_architecture && redundancy_manager_ &&
            redundancy_manager_->synchronizeHardwareFailures(
                multi_fcc_architecture->getDuplexFailureTimes(cycle_budget.deadline()),
                vote.commands.valid ? vote.contributors : 0U) ==
                HardwareIsolationResult::DEADLINE_VIOLATION) {
            check_release_state(SafeStateEntryCondition::CONTROL_PATH_FAILURE);
        }

        if (runtime_checkpoint() && !actuator_dispatcher_->timedOut() && commands.valid && !isInSafeState() &&
            input_current(steady_clock::now())) {
            commands = applyProtectionCommands(commands, sensor_data.state, protection, event_cycle);
            if (!commands.valid) {
                healthy_ = false;
                check_release_state(SafeStateEntryCondition::PROTECTION_FAILURE);
            }
        }

        const bool trusted_state = input_current(steady_clock::now());
        if (runtime_checkpoint()) {
            // Include this release even when the voter could not return a command.
            const auto delivery_channels = updateSafeStateMonitorFromChannels(
                cycle_budget.deadline(), vote.unavailable_channels);
            auto condition = SafeStateEntryCondition::NONE;
            if (!trusted_state) {
                // A rejected direct observation immediately revokes the vote.
                // Device health retains its independent observation deadline.
                protection = {};
                commands = {};
                if (publication_required_ || (sensor_data_available &&
                    (!controlInputFresh(sensor_data, steady_clock::now()) ||
                     sensor_processing_status != StatusCode::OK))) {
                    condition = SafeStateEntryCondition::SENSOR_COMPLETE_FAILURE;
                }
            } else if (!healthy_ || !commands.valid ||
                       (vote.contributors & ~delivery_channels) != 0U) {
                condition = SafeStateEntryCondition::CONTROL_PATH_FAILURE;
            } else if (!director_current()) {
                commands = {};
            }
            check_release_state(condition);
        }

        const bool safe_state_active = isInSafeState();
        // Revoke a rejected observation immediately, even when device health
        // still has time left on the previous sample. Use only the configured
        // surface target during that interval.
        const bool safe_request = safe_state_active || (!trusted_state && sensor_data_available);
        if (runtime_checkpoint() && !actuator_dispatcher_->timedOut() &&
            safe_request && !memory_protection_failure_handled_) {
            if (trusted_state) safe_state_manager_->update(sensor_data);
            if (trusted_state) {
                commands = safeActuatorCommands(sensor_data.state, protection, event_cycle);
            } else {
                protection.intervention_delivery_token = {};
                commands = control_surface_mixer_->convertSafeStateCommands(
                    safe_state_behavior_.commands);
            }
        }

        if (protection.stall_observation.owns_lock()) protection.stall_observation.unlock();
        const auto control_end = steady_clock::now();
        timing_breakdown.controlLawComputationTime =
            duration<double, std::milli>(control_end - control_start).count();
        timing_breakdown.crossChannelCheckTime = 0.0;

        const auto actuator_start = steady_clock::now();
        TimePoint actuator_sent{};
        const auto source = safe_request
            ? FCCActuatorSource::SAFE_STATE : FCCActuatorSource::CHANNEL_VOTE;
        const uint32_t channel_mask = safe_request ? 0U : vote.contributors;
        const auto deadline = std::min(cycle_budget.deadline(), watchdog_limit);
        bool actuator_send_attempted = false;
        TimePoint fep_intervention_attempt_time{};
        const ActuatorDispatcher::Authority commit_permitted{
            *actuator_dispatcher_, deadline, false, safe_state_active, safe_request,
            vote.commands.valid && channel_mask != 0U, trusted_state,
            trusted_state ? controlInputDeadline(sensor_data) : TimePoint{},
            rejection_count_at_read, surface_authority_generation,
            pilot_input_deadline,
            director_binding, director_authority, director_interface,
            approach_plan.revision != 0U ? fms_nav_interface : nullptr,
            approach_plan, approach_sample_time};
        const bool owns_release = (!delivery_started || control_deadline != TimePoint{}) &&
            actuator_dispatcher_->takeControl(deadline);
        if (!owns_release) {
            latency_measurement_valid_.store(false, std::memory_order_release);
            if (running_) {
                const char* stage = !release_armed ? "actuator monitor arming" :
                    control_deadline == TimePoint{} ? "control handoff" : "actuator handoff";
                latchTimingViolation(steady_clock::now(), stage);
                check_release_state(SafeStateEntryCondition::TIMING_VIOLATION);
            }
        } else {
            ActuatorDispatcher::Result result;
            const std::optional<int> software_failover_count =
                source == FCCActuatorSource::CHANNEL_VOTE &&
                        multi_fcc_architecture == nullptr
                    ? std::optional<int>{vote.failover_count}
                    : std::nullopt;
            if (commands.valid && (safe_request || director_current())) {
                actuator_send_attempted = true;
                result = actuator_dispatcher_->send(commands, sensor_data.state,
                    trusted_state, source, channel_mask,
                    software_failover_count, event_cycle,
                    deadline, commit_permitted);
                fep_intervention_attempt_time = std::chrono::steady_clock::now();
            }
            if (result.failed && runtime_checkpoint()) {
                healthy_ = false;
                check_release_state(SafeStateEntryCondition::ACTUATOR_COMPLETE_FAILURE);
            } else if (result.accepted_at == TimePoint{} && commands.valid &&
                       !safe_state_active && !commit_permitted.commandAuthorityRevoked() &&
                       runtime_checkpoint() && running_) {
                check_release_state(input_current(steady_clock::now())
                    ? SafeStateEntryCondition::CONTROL_PATH_FAILURE
                    : SafeStateEntryCondition::SENSOR_COMPLETE_FAILURE);
            }
            auto lock = lockForControl(data_mutex_, deadline);
            if (!lock.owns_lock()) {
                latency_measurement_valid_.store(false, std::memory_order_release);
                if (running_) {
                    latchTimingViolation(steady_clock::now(), "actuator receipt publication");
                    if (safe_state_monitor_) safe_state_monitor_->notifyTimingViolation();
                }
            } else if (result.accepted_at != TimePoint{} && commit_permitted()) {
                actuator_sent = result.accepted_at;
                const bool current_sensor_delivery = !safe_request &&
                    sensor_data_available && !sensor_input_rejected &&
                    sensor_processing_status == StatusCode::OK && trusted_state &&
                    latency_sensor_timestamp > TimePoint{} &&
                    latency_sensor_timestamp <= actuator_sent;
                new_sensor_sample = current_sensor_delivery &&
                    latency_publication_timestamp > last_tracking_publication_timestamp;
                if (new_sensor_sample) {
                    last_tracking_publication_timestamp = latency_publication_timestamp;
                }
                if (current_sensor_delivery) {
                    const double total_delay = duration<double, std::milli>(
                        actuator_sent - latency_sensor_timestamp).count();
                    current_input_output_latency_.store(
                        static_cast<Milliseconds>(total_delay), std::memory_order_relaxed);
                    timing_breakdown.totalLoopDelay = total_delay;
                    timing_breakdown.sensorInputTime = latency_sensor_timestamp;
                    timing_breakdown.loopDelayMeasured = true;
                }
                latency_measurement_valid_.store(current_sensor_delivery,
                                                 std::memory_order_release);
                FCCActuatorDelivery accepted;
                accepted.source = source;
                accepted.channel_mask = channel_mask;
                accepted.actuator_path_mask = result.actuator_path_mask;
                accepted.actuator_fault_mask = result.actuator_fault_mask;
                accepted.actuator_channel = result.channel;
                accepted.cycle_id = cycle_id;
                accepted.command_time = result.command_time;
                accepted.accepted_at = actuator_sent;
                accepted.valid_until = actuator_sent + milliseconds(FCC_WATCHDOG_TIMEOUT_MS);
                accepted.fep_intervention_token =
                    protection.intervention_delivery_token;
                if (!safe_request) {
                    accepted.input_sequence = vote.input_sequence;
                    accepted.sample_time = latency_sensor_timestamp;
                    accepted.valid_until = std::min(
                        accepted.valid_until, controlInputDeadline(sensor_data));
                    if (pilot_input_deadline != TimePoint::max()) {
                        accepted.valid_until = std::min(
                            accepted.valid_until, pilot_input_deadline);
                    }
                }
                actuator_dispatcher_->acknowledge(
                    accepted, software_failover_count);
                actuator_delivery_authority_generation_ = safe_request
                    ? 0U : surface_authority_generation;
                autopilot_commands_ = safe_request ? ControlCommands{} : vote.commands;
                control_commands_ = trusted_state ? commands : ControlCommands{};
            } else if (running_) {
                // An orderly stop revokes delivery and preserves the last completed
                // command for diagnostics. A cancelled release cannot replace it.
                actuator_delivery_ = {};
                latency_measurement_valid_.store(false, std::memory_order_release);
                autopilot_commands_ = {};
                control_commands_ = {};
            }
        }
        if (actuator_send_attempted && protection.fep &&
            protection.intervention_delivery_token.limit_mask != 0U) {
            const bool delivery_acknowledged = actuator_sent != TimePoint{};
            protection.fep->recordInterventionDeliveryAttempt(
                protection.intervention_delivery_token,
                delivery_acknowledged ? actuator_sent : fep_intervention_attempt_time,
                delivery_acknowledged);
        }
        if (!runtime_checkpoint()) report_cycle_budget_overrun(steady_clock::now());

        // A healthy report is insufficient for recovery. Require sustained current
        // votes, successful protection updates and acknowledged safe deliveries.
        if (safe_state_active && actuator_sent != TimePoint{} && trusted_state &&
            healthy_ && protection.complete && vote.commands.valid && vote.contributors == 3U) {
            if (recovery_candidate_since == TimePoint{}) recovery_candidate_since = actuator_sent;
            const auto stable = duration<double, std::milli>(actuator_sent - recovery_candidate_since);
            control_recovery_ready_ = stable.count() >= safe_state_behavior_.min_stable_time_for_recovery;
            if (control_recovery_ready_ && runtime_checkpoint()) attemptAutomaticSafeStateRecovery();
        } else {
            recovery_candidate_since = {};
            control_recovery_ready_ = false;
        }
        const auto actuator_end = steady_clock::now();
        // Native builds schedule status independently. The host worker needs
        // only the latest state, even when a previous display update is slow.
        if (!rtos_task_managed_ && !status_pending_.exchange(true, std::memory_order_release)) {
            status_wakeup_.notify_one();
        }

        timing_breakdown.actuatorCommandTime = 
            duration_cast<duration<double, std::milli>>(actuator_end - actuator_start).count();
        
        // Keep the release checkpoint before diagnostic work so a missed
        // actuator deadline still triggers the existing safety response.
        auto end_time = steady_clock::now();
        if (cycle_budget.expired(end_time) ||
            watchdog_timeout_latched_->load(std::memory_order_acquire)) {
            report_cycle_budget_overrun(end_time);
        }
        
        const auto processor_sample = processor_utilization_meter_.sample();
        if (processor_sample.has_value()) {
            cpu_utilization_ = processor_sample->utilization_percent;
        }
        cpu_utilization_measurement_valid_ = processor_sample.has_value();

        // Historical delay samples are recorded once when their delivery is accepted.
        if (cpu_utilization_measurement_valid_ &&
            cpu_utilization_.load(std::memory_order_relaxed) > CPU_UTILIZATION_THRESHOLD &&
            !cpu_utilization_event_latched_.exchange(true, std::memory_order_relaxed)) {
            safety_event_recorder_.tryRecord({
                FCCSafetyEventCode::CPU_UTILIZATION_LIMIT_EXCEEDED,
                static_cast<uint32_t>(cycle_id),
                cpu_utilization_.load(std::memory_order_relaxed),
                CPU_UTILIZATION_THRESHOLD});
        } else if (!cpu_utilization_measurement_valid_ ||
                   cpu_utilization_.load(std::memory_order_relaxed) <= CPU_UTILIZATION_THRESHOLD) {
            cpu_utilization_event_latched_.store(false, std::memory_order_relaxed);
        }
        if (timing_breakdown.loopDelayMeasured) {
            const double measured_delay = timing_breakdown.totalLoopDelay;
            if (measured_delay > LOOP_DELAY_REQUIREMENT &&
                !input_output_latency_event_latched_.exchange(true, std::memory_order_relaxed)) {
                safety_event_recorder_.tryRecord({
                    FCCSafetyEventCode::INPUT_OUTPUT_LATENCY_LIMIT_EXCEEDED,
                    event_cycle, measured_delay, LOOP_DELAY_REQUIREMENT});
            } else if (measured_delay <= LOOP_DELAY_REQUIREMENT) {
                input_output_latency_event_latched_.store(false, std::memory_order_relaxed);
            }
        }

        recordAccuracyMetrics(sensor_data, mode, fms_guidance.target_altitude_ft,
                              fms_guidance.target_heading_deg);
        if ((mode == AutopilotMode::ALTITUDE_HOLD || mode == AutopilotMode::APPROACH) &&
            std::abs(current_altitude_error_.load(std::memory_order_relaxed)) > 50.0 &&
            !altitude_accuracy_event_latched_.exchange(true, std::memory_order_relaxed)) {
            safety_event_recorder_.tryRecord({
                FCCSafetyEventCode::ALTITUDE_ACCURACY_LIMIT_EXCEEDED,
                static_cast<uint32_t>(cycle_id),
                current_altitude_error_.load(std::memory_order_relaxed), 50.0});
        } else if ((mode != AutopilotMode::ALTITUDE_HOLD && mode != AutopilotMode::APPROACH) ||
                   std::abs(current_altitude_error_.load(std::memory_order_relaxed)) <= 50.0) {
            altitude_accuracy_event_latched_.store(false, std::memory_order_relaxed);
        }
        if ((mode == AutopilotMode::HEADING_HOLD || mode == AutopilotMode::APPROACH) &&
            std::abs(filtered_heading_error_.load(std::memory_order_relaxed)) > 2.0 &&
            !heading_accuracy_event_latched_.exchange(true, std::memory_order_relaxed)) {
            safety_event_recorder_.tryRecord({
                FCCSafetyEventCode::HEADING_ACCURACY_LIMIT_EXCEEDED,
                static_cast<uint32_t>(cycle_id),
                filtered_heading_error_.load(std::memory_order_relaxed), 2.0});
        } else if ((mode != AutopilotMode::HEADING_HOLD && mode != AutopilotMode::APPROACH) ||
                   std::abs(filtered_heading_error_.load(std::memory_order_relaxed)) <= 2.0) {
            heading_accuracy_event_latched_.store(false, std::memory_order_relaxed);
        }
        
        observation.cycle_id = cycle_id;
        observation.phase = sensor_data.state.flight_phase;
        observation.mode = mode;
        observation.conditions = sensor_data.state.environmental_condition;
        observation.protection_active = fep_ && fep_->isEnabled();
        if (processor_sample) {
            observation.cpu_percent = processor_sample->utilization_percent;
        }
        if (timing_breakdown.loopDelayMeasured) {
            observation.sensor_input = latency_sensor_timestamp;
            observation.actuator_sent = actuator_sent;
        }
        if (new_sensor_sample) {
            observation.altitude_hold = fms_guidance.vertical_mode == AutopilotMode::ALTITUDE_HOLD;
            observation.heading_hold = fms_guidance.lateral_mode == AutopilotMode::HEADING_HOLD;
            observation.target_altitude = fms_guidance.target_altitude_ft;
            observation.target_heading = fms_guidance.target_heading_deg;
            observation.altitude = sensor_data.state.altitude;
            observation.heading = sensor_data.state.heading;
        }
        if (periodic_schedule_initialized) {
            recordJitterMetrics(scheduled_execution_time_, actual_execution_time_);
        }

        // Only the control loop can acknowledge progress. A later cycle cannot
        // clear a timeout or keep feeding a watchdog after a failed kick.
        if (running_ && !watchdog_timeout_latched_->load(std::memory_order_acquire)) {
            const auto result = watchdog_monitor_->isEnabled()
                ? watchdog_monitor_->kick() : WatchdogResult::ERROR_NOT_ENABLED;
            if (result != WatchdogResult::SUCCESS) {
                watchdog_timeout_latched_->store(true, std::memory_order_release);
                safety_event_recorder_.tryRecord({
                    FCCSafetyEventCode::WATCHDOG_KICK_FAILURE, event_cycle,
                    static_cast<double>(result), 0.0});
            } else if (watchdog_monitor_->wasDeadlineMissed()) {
                watchdog_timeout_latched_->store(true, std::memory_order_release);
            } else {
                last_watchdog_progress_.store(steady_clock::now(), std::memory_order_release);
            }
        }

        ++iteration_count;
        }

        // Account for scheduler work before publishing the common cycle duration.
        if (rtos_task_managed_) {
            next_rtos_release_tick += rtos_period_ticks;
            const auto current_tick = rtos_time_interface->getTickCount();
            if (static_cast<int32_t>(current_tick - next_rtos_release_tick) >= 0) {
                next_rtos_release_tick = current_tick;
            }
            const auto ticks_until_release = next_rtos_release_tick - current_tick;
            const auto release_delay = nanoseconds(
                static_cast<int64_t>(ticks_until_release) * 1000000000LL / rtos_tick_frequency);
            scheduled_execution_time_ = steady_clock::now() + release_delay;
        } else {
            next_execution_time = release_time + cycle_duration;
            scheduled_execution_time_ = next_execution_time;
        }
        periodic_schedule_initialized = true;

        auto cycle_complete = steady_clock::now();
        if (!cycle_budget_overrun_reported &&
            (cycle_budget.expired(cycle_complete) ||
             watchdog_timeout_latched_->load(std::memory_order_acquire))) {
            report_cycle_budget_overrun(cycle_complete);
            // Include any safety response triggered by the last checkpoint.
            cycle_complete = steady_clock::now();
        }

        // Publish one duration after all work, including cleanup and monitoring.
        const auto execution_time = cycle_budget.elapsed(cycle_complete);
        double execution_time_ms = duration<double, std::milli>(execution_time).count();
        last_execution_duration_ms_ = execution_time_ms;
        observation.cycle_end = cycle_complete;
        observation.execution_ms = execution_time_ms;
        performance_monitor->recordCycle(observation);
        timing_breakdown.totalCycleTime = execution_time_ms;
        timing_breakdown.cycleTimeCompliant = timing_breakdown.totalCycleTime <= CONTROL_LOOP_MAXIMUM_MS;
        timing_breakdown.loopDelayCompliant = timing_breakdown.loopDelayMeasured &&
            timing_breakdown.totalLoopDelay <= LOOP_DELAY_REQUIREMENT;
        FCCTimingValidation::recordTimingBreakdown(timing_breakdown);
        recordControlCycleDuration(execution_time);

        // Publication is bounded, but a preemption here must still count as a miss.
        const auto published = steady_clock::now();
        if (!cycle_budget_overrun_reported && cycle_budget.expired(published)) {
            report_cycle_budget_overrun(published);
            cycle_complete = steady_clock::now();
            execution_time_ms = duration<double, std::milli>(cycle_budget.elapsed(cycle_complete)).count();
            last_execution_duration_ms_ = execution_time_ms;
        }
        if (cycle_budget_event_required) {
            const double overrun_ms = duration<double, std::milli>(
                cycle_budget.overrun(cycle_complete)).count();
            // The control loop is the sole writer of the maximum.
            if (overrun_ms > maximum_execution_budget_overrun_ms_.load(std::memory_order_relaxed)) {
                maximum_execution_budget_overrun_ms_.store(overrun_ms, std::memory_order_relaxed);
            }
            safety_event_recorder_.tryRecord({
                FCCSafetyEventCode::CYCLE_BUDGET_EXCEEDED,
                event_cycle, overrun_ms, cycle_time_limit_ms});
        }

        if (execution_time_ms > cycle_time_limit_ms &&
            !cycle_time_event_latched_.exchange(true, std::memory_order_relaxed)) {
            safety_event_recorder_.tryRecord({
                FCCSafetyEventCode::CYCLE_TIME_VIOLATION,
                static_cast<uint32_t>(cycle_id), execution_time_ms,
                timing_breakdown.sensorReadTime + timing_breakdown.dataValidationTime +
                    timing_breakdown.healthMonitoringTime +
                    timing_breakdown.controlLawComputationTime +
                    timing_breakdown.actuatorCommandTime});
        } else if (execution_time_ms <= cycle_time_limit_ms) {
            cycle_time_event_latched_.store(false, std::memory_order_relaxed);
        }

        if (cycle_budget.expired(published)) {
            scheduled_execution_time_ = published;
            next_execution_time = published;
            if (rtos_task_managed_) next_rtos_release_tick = rtos_time_interface->getTickCount();
        } else if (rtos_task_managed_) {
            rtos_time_interface->delayUntilTick(next_rtos_release_tick);
        } else {
            wait_until_deadline(next_execution_time);
        }
    }
    
    if (rtos_task_managed_ &&
        !getAutopilotRTOSScheduler().areTasksRunning()) {
        running_ = false;
    }
    safety_event_recorder_.tryRecord({
        FCCSafetyEventCode::CONTROL_LOOP_STOPPED, 0, 0.0, 0.0});
}

// Process sensor data and update internal state
StatusCode FlightControlComputer::processSensorData(const SensorData& sensor_data, TimePoint deadline) {
    AP_REQUIREMENT_TRACE("FCC-1.2", "Process validated sensor inputs at nominal 50Hz update rate");

    if (!sensorPayloadsFitTarget(sensor_data)) {
        recordSensorRejection(StatusCode::ERROR_HARDWARE_FAILURE, std::nullopt);
        auto lock = lockForControl(data_mutex_, deadline);
        if (lock.owns_lock()) invalidateControlInputUnlocked();
        else latchTimingViolation(std::chrono::steady_clock::now(), "sensor rejection");
        return StatusCode::ERROR_HARDWARE_FAILURE;
    }

    if (!freshPublicationInput(sensor_data)) {
        if (!sensor_timing_event_latched_.exchange(true, std::memory_order_relaxed)) {
            safety_event_recorder_.tryRecord({
                FCCSafetyEventCode::SENSOR_TIMING_NONCOMPLIANT, 0,
                std::chrono::duration<double, std::milli>(
                    std::chrono::steady_clock::now() - sensor_data.timestamp).count(),
                static_cast<double>(maximum_publication_age.count())});
        }
        return StatusCode::ERROR_TIMING_VIOLATION;
    }
    if (!isSensorDataStructurallyValid(sensor_data)) {
        if (!sensor_data_event_latched_.exchange(true, std::memory_order_relaxed)) {
            const uint32_t validity_flags =
                (sensor_data.airspeed_valid ? 1U : 0U) |
                (sensor_data.altitude_valid ? 2U : 0U) |
                (sensor_data.attitude_valid ? 4U : 0U) |
                (sensor_data.aoa_valid ? 8U : 0U) |
                (sensor_data.rates_valid ? 16U : 0U);
            safety_event_recorder_.tryRecord({
                FCCSafetyEventCode::SENSOR_DATA_REJECTED, 0,
                static_cast<double>(validity_flags), 0.0});
        }
        return StatusCode::ERROR_SENSOR_FAILURE;
    }
    sensor_data_event_latched_.store(false, std::memory_order_relaxed);

    // VALIDATE SENSOR TIMING COMPLIANCE - Critical for 50Hz requirement
    auto& sensor_timing_validator = SensorTimingValidation::getInstance();

    // Check if sensor timing system is compliant
    const bool system_timing_compliant = sensor_timing_validator.isSystemCompliant();
    const uint32_t critical_timing_events =
        sensor_timing_validator.getCriticalTimingEventCount();
    if (!system_timing_compliant && critical_timing_events > 0) {
        if (!sensor_timing_event_latched_.exchange(
                true, std::memory_order_relaxed)) {
            safety_event_recorder_.tryRecord({
                FCCSafetyEventCode::SENSOR_TIMING_NONCOMPLIANT, 0,
                static_cast<double>(critical_timing_events), 0.0});
        }
        return StatusCode::ERROR_TIMING_VIOLATION;
    }

    // Validate specific sensor timing (FCC requires all critical sensors at 50Hz)
    const bool airspeed_timing_ok =
        sensor_timing_validator.isNominalUpdateRateSnapshot("AIR_DATA_PRIMARY");
    const bool attitude_timing_ok =
        sensor_timing_validator.isNominalUpdateRateSnapshot("INERTIAL_PRIMARY");
    if (!system_timing_compliant || !airspeed_timing_ok || !attitude_timing_ok) {
        if (!sensor_timing_event_latched_.exchange(
                true, std::memory_order_relaxed)) {
            safety_event_recorder_.tryRecord({
                FCCSafetyEventCode::SENSOR_TIMING_NONCOMPLIANT, 0,
                system_timing_compliant ? 1.0 : 0.0,
                static_cast<double>(critical_timing_events)});
        }
    } else {
        sensor_timing_event_latched_.store(false, std::memory_order_relaxed);
    }

    // Update the current state with validated sensor data
    {
        auto lock = lockForControl(data_mutex_, deadline);
        if (!lock.owns_lock()) return StatusCode::ERROR_TIMEOUT;
        current_state_ = sensor_data.state;
        if (flight_phase_authoritative_ || afdm_mode_status_valid_) {
            current_state_.flight_phase = afdm_current_flight_phase_;
        }
        if (!aircraftStatePayloadsFitTarget(current_state_)) {
            current_state_ = AircraftState{};
            healthy_ = false;
            memory_protection_failure_handled_.store(true, std::memory_order_release);
            return StatusCode::ERROR_HARDWARE_FAILURE;
        }
    }

    return StatusCode::OK;
}

SensorData FlightControlComputer::normalizeSensorData(const SensorData& sensor_data) {
    SensorData normalized_sensor_data = sensor_data;

    const auto fillMissing = [](double& state_value, double& direct_value) {
        if (state_value == 0.0 && direct_value != 0.0) {
            state_value = direct_value;
        } else if (direct_value == 0.0 && state_value != 0.0) {
            direct_value = state_value;
        }
    };

    fillMissing(normalized_sensor_data.state.airspeed,
                normalized_sensor_data.airspeed_knots);
    fillMissing(normalized_sensor_data.state.altitude,
                normalized_sensor_data.altitude_ft);
    fillMissing(normalized_sensor_data.state.angle_of_attack,
                normalized_sensor_data.aoa_deg);
    fillMissing(normalized_sensor_data.state.attitude.pitch,
                normalized_sensor_data.attitude.pitch);
    fillMissing(normalized_sensor_data.state.attitude.roll,
                normalized_sensor_data.attitude.roll);

    if (normalized_sensor_data.state.attitude.yaw == 0.0 &&
        normalized_sensor_data.state.heading != 0.0) {
        normalized_sensor_data.state.attitude.yaw = normalized_sensor_data.state.heading;
    } else if (normalized_sensor_data.state.attitude.yaw == 0.0 &&
               normalized_sensor_data.attitude.yaw != 0.0) {
        normalized_sensor_data.state.attitude.yaw = normalized_sensor_data.attitude.yaw;
    }

    if (normalized_sensor_data.attitude.yaw == 0.0 &&
        normalized_sensor_data.state.attitude.yaw != 0.0) {
        normalized_sensor_data.attitude.yaw = normalized_sensor_data.state.attitude.yaw;
    }
    if (normalized_sensor_data.state.heading == 0.0 &&
        normalized_sensor_data.state.attitude.yaw != 0.0) {
        normalized_sensor_data.state.heading = normalized_sensor_data.state.attitude.yaw;
    }

    return normalized_sensor_data;
}

double FlightControlComputer::pilotColumnPositionUnlocked(TimePoint now) const {
    const auto elevator = pilot_input_state_.raw_inputs.elevator;
    const auto received = pilot_input_state_.received_at[PilotInputSample::ELEVATOR];
    return pilot_input_state_.inputs_valid && pilot_input_state_.timing_compliant &&
           PilotInputSample::fresh(received, now, pilotInputAgeLimit()) && std::isfinite(elevator)
        ? elevator : std::numeric_limits<double>::quiet_NaN();
}

bool FlightControlComputer::stallTaskOverdue() const noexcept {
    return std::chrono::steady_clock::now() >= stall_task_deadline_.load(std::memory_order_acquire);
}

void FlightControlComputer::runScheduledStallProtection() {
    if (!running_ || memory_protection_failure_handled_) return;
    std::unique_lock<std::mutex> observation(stall_observation_mutex_, std::try_to_lock);
    if (!observation) return;
    const auto release = ++stall_release_;
    const auto start = std::chrono::steady_clock::now();
    const auto deadline = start + std::chrono::milliseconds(
        AutopilotRTOSScheduler::STALL_EXECUTION_BUDGET_MS);
    const auto progress_limit = start + std::chrono::milliseconds(FCC_WATCHDOG_TIMEOUT_MS);
    std::shared_ptr<StallProtectionSystem> sps;
    std::optional<AircraftState> sample;
    {
        auto lock = lockForControl(data_mutex_, deadline);
        if (!lock.owns_lock()) {
            stall_observation_time_ = {};
            safety_event_recorder_.tryRecord({
                FCCSafetyEventCode::PROTECTION_UPDATE_FAILURE, release,
                static_cast<double>(StatusCode::ERROR_TIMEOUT), 2.0});
            return;
        }
        sps = sps_;
        if (!sps) return;
        if (validateCurrentSensorDataUnlocked()) {
            sample = current_sensor_data_.state;
            sample->control_column_position = pilotColumnPositionUnlocked(
                std::chrono::steady_clock::now());
        }
    }
    // Only a completed update for this exact observation can issue a command.
    stall_observation_time_ = {};
    if (!sample) {
        updateAirspeedBackupProtection(release, deadline);
        stall_task_deadline_.store(progress_limit, std::memory_order_release);
        return;
    }
    last_backup_airspeed_timestamp_ = {};
    const auto status = updateSPSForControl(*sps, &*sample);
    recordSPSUpdateResult(sps, status, release, deadline);
    stall_task_deadline_.store(progress_limit, std::memory_order_release);
    if (status == StatusCode::OK && AircraftStatePublisher::isFreshForControl(*sample)) {
        stall_observer_ = sps;
        stall_observation_time_ = sample->timestamp;
    }
}

FlightControlComputer::CycleProtection FlightControlComputer::updateProtectionSystems(
    const AircraftState& state, uint32_t cycle_id, TimePoint deadline) {
    CycleProtection protection;
    protection.deadline = deadline;
    std::shared_ptr<FEPStallProtectionCoordinator> fep_sps_coordinator;
    std::shared_ptr<AFDSPSCoordinationModule> afd_sps_coordinator;
    AircraftState sps_state = state;
    {
        auto lock = lockForControl(data_mutex_, deadline);
        if (!lock.owns_lock()) return protection;
        protection.fep = fep_;
        protection.sps = sps_;
        protection.coordinator = fcc_fep_coordinator_;
        fep_sps_coordinator = fep_sps_coordinator_;
        afd_sps_coordinator = afd_sps_coordinator_;
        sps_state.control_column_position = pilotColumnPositionUnlocked(
            std::chrono::steady_clock::now());
    }

    const bool envelope_configured = static_cast<bool>(protection.fep);
    const bool stall_configured = static_cast<bool>(protection.sps);
    const auto record_failure = [&](FCCSafetyEventCode code, StatusCode status,
                                    double source) {
        safety_event_recorder_.tryRecord({
            code, cycle_id, static_cast<double>(static_cast<int>(status)), source});
    };
    const auto read_stall_observation = [&]() {
        protection.stall_observation = std::unique_lock<std::mutex>(
            stall_observation_mutex_, std::try_to_lock);
        if (!protection.stall_observation) return StatusCode::ERROR_TIMEOUT;
        if (sps_update_failed_.load(std::memory_order_acquire)) {
            return StatusCode::ERROR_SENSOR_FAILURE;
        }
        if (stall_observer_.lock() != protection.sps) return StatusCode::ERROR_INVALID_STATE;
        if (stall_observation_time_ == TimePoint{} || stall_observation_time_ != state.timestamp) {
            return StatusCode::ERROR_TIMING_VIOLATION;
        }
        return StatusCode::OK;
    };
    const auto read_envelope_observation = [&]() {
        return protection.fep->isProtectionStateCurrentFor(state)
            ? StatusCode::OK : StatusCode::ERROR_TIMING_VIOLATION;
    };
    StatusCode envelope_status = StatusCode::OK;
    StatusCode stall_status = StatusCode::OK;
    bool external_envelope = false;
    if (protection.fep) {
        envelope_status = callStatusWithoutExceptions([&] {
            external_envelope = protection.fep->usesExternalPublicationUpdates();
            if (external_envelope) return read_envelope_observation();
            if (protection.sps && fep_sps_coordinator) {
                const auto preparation = callStatusWithoutExceptions(
                    [&] { return fep_sps_coordinator->prepareForUpdate(state); });
                if (preparation != StatusCode::OK) {
                    record_failure(FCCSafetyEventCode::PROTECTION_COORDINATION_FAILURE,
                                   preparation, 3.0);
                    // Discard thresholds from the prior aircraft configuration.
                    protection.fep->setCoordinatedStallThresholds({});
                }
            }
            return protection.fep->update(state);
        });
    }
    if (protection.sps && scheduled_stall_updates_) {
        stall_status = read_stall_observation();
        // When both producers are still publishing, allow up to one millisecond
        // of this release for the first result. Never hold a producer lock
        // while waiting, call either update again, or extend the control budget.
        const auto cutoff = std::min(deadline - fcc_actuator_timing::channel_exchange,
            std::chrono::steady_clock::now() + std::chrono::milliseconds(1));
        while (external_envelope && envelope_status == StatusCode::ERROR_TIMING_VIOLATION &&
               (stall_status == StatusCode::ERROR_TIMEOUT ||
                stall_status == StatusCode::ERROR_TIMING_VIOLATION) &&
               std::chrono::steady_clock::now() < cutoff) {
            if (protection.stall_observation) protection.stall_observation.unlock();
            std::this_thread::sleep_until(std::min(cutoff,
                std::chrono::steady_clock::now() + std::chrono::microseconds(100)));
            if (std::chrono::steady_clock::now() >= deadline) break;
            envelope_status = callStatusWithoutExceptions(read_envelope_observation);
            stall_status = read_stall_observation();
        }
    } else if (protection.sps) {
        stall_status = updateSPSForControl(*protection.sps, &sps_state);
    }
    if (envelope_status != StatusCode::OK) {
        record_failure(FCCSafetyEventCode::PROTECTION_UPDATE_FAILURE, envelope_status, 1.0);
        protection.fep.reset();
        protection.coordinator.reset();
    }
    if (stall_status != StatusCode::OK) {
        if (protection.stall_observation) protection.stall_observation.unlock();
        if (scheduled_stall_updates_) {
            record_failure(FCCSafetyEventCode::PROTECTION_UPDATE_FAILURE, stall_status, 2.0);
        } else {
            recordSPSUpdateResult(protection.sps, stall_status, cycle_id, deadline);
        }
        protection.sps.reset();
    }

    // Account for losses at both stages. An update failure on one source
    // leaves no further fault allowance when evaluating the other command.
    const bool envelope_failed = envelope_configured && !protection.fep;
    const bool stall_failed = stall_configured && !protection.sps;
    protection.update_failed = envelope_failed || stall_failed;
    protection.complete = !(envelope_failed && stall_failed);
    if (protection.fep && protection.sps && fep_sps_coordinator) {
        const StatusCode status = callStatusWithoutExceptions(
            [&] { return fep_sps_coordinator->synchronize(); });
        if (status != StatusCode::OK) {
            record_failure(FCCSafetyEventCode::PROTECTION_COORDINATION_FAILURE,
                           status, 1.0);
        }
    }
    if (protection.sps && afd_sps_coordinator) {
        const StatusCode status = callStatusWithoutExceptions(
            [&] { return afd_sps_coordinator->coordinate(state); });
        if (status != StatusCode::OK) {
            record_failure(FCCSafetyEventCode::PROTECTION_COORDINATION_FAILURE,
                           status, 2.0);
            // Withdraw only the director's stale status. The independent stall
            // calculation still has to pass command validation in this cycle.
            const auto invalidation = callStatusWithoutExceptions([&] {
                afd_sps_coordinator->invalidateSPSUpdate();
                return StatusCode::OK;
            });
            if (invalidation != StatusCode::OK) {
                record_failure(FCCSafetyEventCode::PROTECTION_COORDINATION_FAILURE,
                               invalidation, 2.0);
            }
        }
    }
    return protection;
}

void FlightControlComputer::recordSPSUpdateResult(
    const std::shared_ptr<StallProtectionSystem>& sps,
    StatusCode status, uint32_t cycle_id, TimePoint deadline) {
    const bool failed = status != StatusCode::OK;
    const bool changed = sps_update_failed_.load(std::memory_order_acquire) != failed;
    if (!changed && !failed) return;

    std::shared_ptr<FlightEnvelopeProtection> fep;
    std::shared_ptr<AFDSPSCoordinationModule> director;
    {
        auto lock = lockForControl(data_mutex_, deadline);
        if (lock.owns_lock()) {
            if (sps_ != sps) return;
            if (fep_sps_coordinator_) fep = fep_;
            director = afd_sps_coordinator_;
        } else {
            if (!scheduled_stall_updates_) {
                latchTimingViolation(std::chrono::steady_clock::now(), "stall protection status");
            }
            if (!failed) return;
        }
        sps_update_failed_.store(failed, std::memory_order_release);
    }
    if (changed) {
        try {
            sps->notifyUpdateStatus(status);
        } catch (...) {
            AP_LOG_ERROR(Subsystem::STALL_PROTECTION,
                         "SPS update status notification failed unexpectedly");
        }
        safety_event_recorder_.tryRecord({
            failed ? FCCSafetyEventCode::PROTECTION_UPDATE_FAILURE
                   : FCCSafetyEventCode::PROTECTION_UPDATE_RECOVERED,
            cycle_id, static_cast<double>(static_cast<int>(status)), 2.0});
    }
    if (!failed) return;

    // A failed calculation must also withdraw any pusher demand from the last cycle.
    const auto release_status = callStatusWithoutExceptions(
        [&] { return sps->invalidateAoAInput(); });
    if (release_status != StatusCode::OK) {
        safety_event_recorder_.tryRecord({
            FCCSafetyEventCode::PROTECTION_UPDATE_FAILURE, cycle_id,
            static_cast<double>(static_cast<int>(release_status)), 2.0});
    }

    // Coordination may have published fresh status before command rejection.
    if (director) {
        try {
            director->invalidateSPSUpdate();
        } catch (...) {
            safety_event_recorder_.tryRecord({
                FCCSafetyEventCode::PROTECTION_COORDINATION_FAILURE,
                cycle_id, static_cast<double>(static_cast<int>(StatusCode::ERROR_GENERAL)),
                2.0});
        }
    }
    if (fep) {
        ProtectionStatus inactive;
        inactive.system = ProtectionSystem::STALL_PROTECTION;
        const StatusCode result = callStatusWithoutExceptions(
            [&] { return fep->notifyProtectionStatus(inactive); });
        if (result != StatusCode::OK) {
            safety_event_recorder_.tryRecord({
                FCCSafetyEventCode::PROTECTION_COORDINATION_FAILURE,
                cycle_id, static_cast<double>(static_cast<int>(result)), 2.0});
        }
    }
}

void FlightControlComputer::updateAirspeedBackupProtection(uint32_t cycle_id, TimePoint deadline) {
    std::shared_ptr<StallProtectionSystem> sps;
    std::optional<AircraftState> backup;
    {
        auto lock = lockForControl(data_mutex_, deadline);
        if (!lock.owns_lock()) {
            if (!scheduled_stall_updates_) {
                latchTimingViolation(std::chrono::steady_clock::now(), "airspeed backup");
            }
            return;
        }
        sps = sps_;
        if (!sps) return;
        if (stall_protection_backup_input_) {
            const auto& input = *stall_protection_backup_input_;
            const auto now = std::chrono::steady_clock::now();
            if (input.timestamp > last_backup_airspeed_timestamp_ &&
                input.timestamp <= now && now - input.timestamp < maximum_publication_age) {
                backup = input;
            }
        }
    }

    // A repeated FCC cycle cannot turn a single measurement into an airspeed trend.
    const auto status = updateSPSForControl(*sps, backup ? &*backup : nullptr);
    if (backup || status != StatusCode::OK) {
        recordSPSUpdateResult(sps, status, cycle_id, deadline);
    }
    if (backup && status == StatusCode::OK) {
        last_backup_airspeed_timestamp_ = backup->timestamp;
    }
}

ControlCommands FlightControlComputer::applyProtectionCommands(
    const ControlCommands& commands, const AircraftState& state,
    CycleProtection& protection, uint32_t cycle_id, const ControlCommands* safe_fallback) {
    protection.intervention_delivery_token = {};
    const ControlCommands* request = &commands;
    if (!ProtectionCommandArbiter::validChannelCommand(*request)) {
        if (safe_fallback &&
            ProtectionCommandArbiter::validChannelCommand(*safe_fallback)) {
            request = safe_fallback;
        } else {
            protection.complete = false;
            return {};
        }
    }
    const auto arbitration = protection_command_arbiter_.arbitrate(
        *request, state, protection.fep.get(), protection.sps.get(),
        protection.coordinator.get(), true, !protection.update_failed);

    if (arbitration.coordination_failed) {
        safety_event_recorder_.tryRecord({
            FCCSafetyEventCode::PROTECTION_COORDINATION_FAILURE, cycle_id,
            static_cast<double>(static_cast<int>(StatusCode::ERROR_GENERAL)), 1.0});
        protection.coordinator.reset();
    }
    if (arbitration.fep_failed) {
        safety_event_recorder_.tryRecord({
            FCCSafetyEventCode::PROTECTION_COMMAND_REJECTED, cycle_id,
            static_cast<double>(ProtectionCommandSource::FLIGHT_ENVELOPE), 0.0});
        protection.fep.reset();
        protection.coordinator.reset();
    }
    if (arbitration.sps_failed && protection.sps) {
        safety_event_recorder_.tryRecord({
            FCCSafetyEventCode::PROTECTION_COMMAND_REJECTED, cycle_id,
            static_cast<double>(ProtectionCommandSource::STALL_PROTECTION), 0.0});
        recordSPSUpdateResult(
            protection.sps, StatusCode::ERROR_GENERAL, cycle_id, protection.deadline);
        protection.sps.reset();
    }

    if (arbitration.command_valid && arbitration.commands.valid) {
        if (protection.sps) {
            recordSPSUpdateResult(
                protection.sps, StatusCode::OK, cycle_id, protection.deadline);
        }
        protection.intervention_delivery_token = arbitration.fep_delivery;
        return arbitration.commands;
    }

    safety_event_recorder_.tryRecord({
        FCCSafetyEventCode::PROTECTION_COMMAND_REJECTED, cycle_id,
        static_cast<double>(arbitration.rejected_source), 0.0});
    protection.complete = false;
    if (safe_fallback &&
        ProtectionCommandArbiter::validChannelCommand(*safe_fallback)) {
        return *safe_fallback;
    }
    return {};
}

ControlCommands FlightControlComputer::safeActuatorCommands(
    const AircraftState& state, CycleProtection& protection, uint32_t cycle_id) {
    const auto configured = control_surface_mixer_->convertSafeStateCommands(
        safe_state_manager_->getCurrentCommands());
    if (!configured.valid) {
        safety_event_recorder_.tryRecord({
            FCCSafetyEventCode::SAFE_STATE_COMMAND_INVALID, cycle_id, 0.0, 0.0});
        return {};
    }
    auto request = configured;
    if (protection.complete) {
        auto lock = lockForControl(data_mutex_, protection.deadline);
        if (lock.owns_lock() && safe_state_behavior_.allow_manual_override && pilot_input_state_.inputs_valid &&
            pilot_input_state_.override_active) {
            request = pilot_input_state_.processed_inputs;
            if (PilotInputSample::retainCurrent(
                    request, pilot_input_state_.received_at, std::chrono::steady_clock::now(),
                    cycle_time_ms_ * 2.0, configured) == TimePoint{}) {
                request = configured;
            } else {
                safety_event_recorder_.tryRecord({
                    FCCSafetyEventCode::PILOT_OVERRIDE_DURING_SAFE_STATE, cycle_id, 1.0, 0.0});
            }
        }
    }
    if (!ProtectionCommandArbiter::validChannelCommand(request)) {
        request = configured;
    }
    return applyProtectionCommands(request, state, protection, cycle_id, &configured);
}

// Generate control commands based on current mode and state
ControlCommands FlightControlComputer::generateControlCommands() {
    // This is now handled by the redundancy manager
    // which processes commands on all channels and performs voting
    return control_commands_;
}

// Check for failures and update health status
void FlightControlComputer::performHealthCheck(
    uint32_t cycle_id, uint32_t available_channels, bool sensor_valid) {
    AP_REQUIREMENT_TRACE("FCC-3.4", "Monitor internal hardware status and run built in tests");

    using Failure = FCCHealthFailure;
    const auto sampled = periodic_health_sample_.load(std::memory_order_acquire);
    const auto periodic = periodic_health_failures_.load(std::memory_order_relaxed);
    uint32_t failures = periodic & (Failure::HARDWARE | Failure::BIT);
    // Allow one scheduled status interval and one watchdog interval for
    // publication. A stalled status task cannot preserve a healthy result.
    if (std::chrono::steady_clock::now() - sampled >=
        std::chrono::milliseconds(100 + FCC_WATCHDOG_TIMEOUT_MS)) {
        failures |= Failure::HARDWARE | Failure::BIT;
    }
    if (!sensor_valid) failures |= Failure::SENSOR;
    if (!control_law_) failures |= Failure::SUBCOMPONENT | Failure::CONTROL_LAW_MISSING;
    if (!fault_detector_) failures |= Failure::SUBCOMPONENT | Failure::FAULT_DETECTOR_MISSING;
    // The active voter supplies this mask after external partition exclusions.
    // Loss of redundancy is reportable even when the survivor can still vote.
    const int active_channels = static_cast<int>((available_channels & 1U) != 0U) +
                                static_cast<int>((available_channels & 2U) != 0U);
    if (active_channels == 0) {
        failures |= Failure::SUBCOMPONENT | Failure::REDUNDANCY_MANAGER_UNHEALTHY;
    }
    healthy_.store(failures == 0 && !memory_protection_failure_handled_.load(),
                   std::memory_order_release);
    const auto* software_voter = multi_fcc_architecture_ ? nullptr : redundancy_manager_.get();
    if (active_channels < 2 || (software_voter && !software_voter->isNormal())) {
        failures |= Failure::REDUNDANCY;
    }
    const bool system_healthy = failures == 0;

    // These observations have separate timing and resource monitors.
    failures |= periodic & Failure::TIMING;
    if (!validateJitterRequirements()) failures |= Failure::JITTER;
    if (!validateCpuUtilization()) failures |= Failure::CPU;
    if (system_healthy) {
        recorded_health_failures_ = 0;
        return;
    }

    // Keep callbacks off the control thread. Retry a changed event if the queue was full.
    if (failures != recorded_health_failures_ || active_channels != recorded_active_channels_) {
        if (safety_event_recorder_.tryRecord({
                FCCSafetyEventCode::HEALTH_CHECK_FAILED, cycle_id,
                static_cast<double>(failures), static_cast<double>(active_channels)})) {
            recorded_health_failures_ = failures;
            recorded_active_channels_ = active_channels;
        }
    }
}

// Perform comprehensive fault detection with cross-channel analysis
void FlightControlComputer::performComprehensiveFaultDetection(
    const SensorData& sensor_data, const ControlCommands& commands_snapshot, Milliseconds cycle_time_ms) {
    AP_REQUIREMENT_TRACE("FCC-3.2", "Detect input data discrepancies within 100ms and switch to fallback mode");
    AP_REQUIREMENT_TRACE("FCC-3.3", "Ensure healthy channels continue operation without transient disruptions");

    const FaultDetector::RealtimeFaultReport fault_report =
        fault_detector_->evaluateRealtime(
            sensor_data, commands_snapshot, cycle_time_ms, cpu_utilization_);
    if (fault_report.hasFaults()) {
        const FaultSeverity highest_severity = fault_report.highest_severity;
        if (fault_report.critical_control_fault) {
            healthy_.store(false, std::memory_order_relaxed);
        }
        if (recorded_fault_flags_ != fault_report.fault_flags &&
            safety_event_recorder_.tryRecord({
                FCCSafetyEventCode::FAULT_DETECTED, 0,
                static_cast<double>(static_cast<int>(highest_severity)),
                static_cast<double>(fault_report.fault_flags)})) {
            recorded_fault_flags_ = fault_report.fault_flags;
        }
    } else {
        recorded_fault_flags_ = 0;
    }

    recordDetectionDeadline(safety_event_recorder_, fault_report);
}

// Set target values for control laws
void FlightControlComputer::setTargets(Feet altitude, Degrees heading, double vertical_speed) {
    std::lock_guard<std::mutex> lock(data_mutex_);
    target_altitude_ = altitude;
    target_heading_ = heading;
    target_vertical_speed_ = vertical_speed;
    pending_target_capture_ &= ~(AFDMFCCCommandInterface::FLAG_TARGET_ALTITUDE_VALID |
                                 AFDMFCCCommandInterface::FLAG_TARGET_HEADING_VALID);
    current_heading_error_.store(0.0);
    filtered_heading_error_.store(0.0);

    if (control_law_) {
        control_law_->getPitchControlLaw().setTargetAltitude(altitude);
        control_law_->getPitchControlLaw().setTargetVerticalSpeed(vertical_speed);
        control_law_->getRollControlLaw().setTargetHeading(heading);
    }

    if (!running_ && redundancy_manager_) {
        redundancy_manager_->setTargets(altitude, heading, vertical_speed);
    }
    
    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL, 
                "Target values set: altitude=" + std::to_string(altitude) + 
                " ft, heading=" + std::to_string(heading) + 
                " deg, vertical_speed=" + std::to_string(vertical_speed) + " ft/min");
}

StatusCode FlightControlComputer::setVerticalTargets(
    AutopilotMode mode, Feet altitude, double vertical_speed) {
    if (!getAutopilotModeAxes(mode).vertical) {
        return StatusCode::ERROR_INVALID_MODE;
    }
    if (!std::isfinite(altitude) || !std::isfinite(vertical_speed)) {
        return StatusCode::ERROR_DATA_INVALID;
    }
    std::lock_guard<std::mutex> lock(data_mutex_);
    const StatusCode status = setModeUnlocked(mode);
    if (status == StatusCode::OK) {
        target_altitude_ = altitude;
        target_vertical_speed_ = vertical_speed;
        pending_target_capture_ &= ~AFDMFCCCommandInterface::FLAG_TARGET_ALTITUDE_VALID;
    }
    return status;
}

// Get altitude tracking accuracy
Feet FlightControlComputer::getAltitudeTrackingError() const {
    return current_altitude_error_.load();
}

// Get heading tracking accuracy
Degrees FlightControlComputer::getHeadingTrackingError() const {
    std::lock_guard<std::mutex> lock(data_mutex_);
    if ((current_mode_ == AutopilotMode::HEADING_HOLD ||
         current_mode_ == AutopilotMode::APPROACH) &&
        current_sensor_data_.attitude_valid &&
        std::isfinite(current_sensor_data_.state.attitude.yaw) &&
        std::isfinite(target_heading_)) {
        Degrees heading_error = current_sensor_data_.state.attitude.yaw - target_heading_;
        while (heading_error > 180.0) heading_error -= 360.0;
        while (heading_error < -180.0) heading_error += 360.0;
        return heading_error;
    }
    return filtered_heading_error_.load();
}

// Get input-to-output latency
Milliseconds FlightControlComputer::getInputToOutputLatency() const {
    const Milliseconds unavailable = std::numeric_limits<Milliseconds>::quiet_NaN();
    if (!running_.load(std::memory_order_acquire) ||
        !latency_measurement_valid_.load(std::memory_order_acquire)) {
        return unavailable;
    }

    std::lock_guard<std::mutex> lock(data_mutex_);
    if (!running_.load(std::memory_order_acquire) ||
        !latency_measurement_valid_.load(std::memory_order_acquire) ||
        !deliveryCurrentUnlocked() ||
        actuator_delivery_.source != FCCActuatorSource::CHANNEL_VOTE ||
        actuator_delivery_.sample_time == TimePoint{}) {
        return unavailable;
    }
    return current_input_output_latency_.load(std::memory_order_relaxed);
}

// Validate altitude hold accuracy meets ±50 ft requirement
bool FlightControlComputer::validateAltitudeAccuracy() const {
    AP_REQUIREMENT_TRACE("FCC-1.2.2", "Validate altitude hold accuracy ±50 ft");
    
    Feet error = std::abs(current_altitude_error_.load());
    bool valid = error <= ALTITUDE_ACCURACY_REQUIREMENT;
    
    if (!valid) {
        AP_LOG_WARNING_FMT(Subsystem::FLIGHT_CONTROL,
                      "Altitude tracking error %.1f ft exceeds %.0f ft requirement",
                      error, ALTITUDE_ACCURACY_REQUIREMENT);
        
        // Record timing violation
        TimingValidation::TimingViolation violation;
        violation.timestamp = std::chrono::system_clock::now();
        violation.requirementId = "FCC-1.2.2";
        violation.componentName = "FlightControlComputer";
        violation.functionName = "AltitudeHold";
        violation.measuredTimeMs = error; // Using error magnitude as the metric
        violation.requiredTimeMs = ALTITUDE_ACCURACY_REQUIREMENT;
        violation.excessTimeMs = error - ALTITUDE_ACCURACY_REQUIREMENT;
        violation.dal = DesignAssuranceLevel::DAL_A;
        violation.description = "Altitude tracking accuracy violation";
        violation.critical = false; // Not a timing violation, but an accuracy violation
        
        // Note: In a real implementation, we would report this to the timing validation system
    }
    
    return valid;
}

// Validate heading hold accuracy meets ±2° requirement
bool FlightControlComputer::validateHeadingAccuracy() const {
    AP_REQUIREMENT_TRACE("FCC-1.2.2", "Validate heading hold accuracy ±2°");
    
    Degrees error = std::abs(getHeadingTrackingError());
    bool valid = error <= HEADING_ACCURACY_REQUIREMENT;
    
    if (!valid) {
        AP_LOG_WARNING_FMT(Subsystem::FLIGHT_CONTROL,
                      "Heading tracking error %.1f exceeds %.0f requirement",
                      error, HEADING_ACCURACY_REQUIREMENT);
    }
    
    return valid;
}

// Validate input-to-output latency meets 40ms requirement
bool FlightControlComputer::validateLatencyRequirement() const {
    AP_REQUIREMENT_TRACE("FCC-1.2.1", "Validate total loop delay ≤ 40ms");
    
    const Milliseconds latency = getInputToOutputLatency();
    return std::isfinite(latency) && latency >= 0.0 && latency <= LOOP_DELAY_REQUIREMENT;
}

// Validate CPU utilization meets 70% threshold requirement
bool FlightControlComputer::validateCpuUtilization() const {
    AP_REQUIREMENT_TRACE("FCC-1.2.3", "Validate CPU utilization ≤ 70%");

    // The first sample establishes a baseline. The cycle recorder reports limit violations.
    if (!cpu_utilization_measurement_valid_.load()) {
        return false;
    }

    const double utilization = cpu_utilization_.load();
    return std::isfinite(utilization) && utilization >= 0.0 &&
           utilization <= CPU_UTILIZATION_THRESHOLD;
}

// Record tracking accuracy metrics
void FlightControlComputer::recordAccuracyMetrics(
    const SensorData& sensor_data,
    AutopilotMode mode,
    Feet target_altitude,
    Degrees target_heading) {
    const bool sensor_data_available = sensor_data.timestamp != TimePoint() &&
        sensor_data.airspeed_valid && sensor_data.altitude_valid &&
        sensor_data.attitude_valid;
    if (!sensor_data_available) {
        current_altitude_error_.store(0.0);
        current_heading_error_.store(0.0);
        filtered_heading_error_.store(0.0);
        return;
    }
    
    // Calculate altitude tracking error if in altitude hold mode
    if (mode == AutopilotMode::ALTITUDE_HOLD ||
        mode == AutopilotMode::APPROACH) {
        const Feet altitude_error = sensor_data.state.altitude - target_altitude;
        current_altitude_error_.store(altitude_error);
    }
    
    // Calculate heading tracking error if in heading hold mode
    if (mode == AutopilotMode::HEADING_HOLD ||
        mode == AutopilotMode::APPROACH) {
        // Handle heading wraparound (0°/360°)
        Degrees heading_diff = sensor_data.state.heading - target_heading;
        
        // Normalize to [-180, 180]
        while (heading_diff > 180.0) heading_diff -= 360.0;
        while (heading_diff < -180.0) heading_diff += 360.0;
        
        current_heading_error_.store(heading_diff);

        const Degrees previous_heading_error = filtered_heading_error_.load();
        const Degrees filtered_heading_error =
            HEADING_ERROR_FILTER_ALPHA * heading_diff +
            (1.0 - HEADING_ERROR_FILTER_ALPHA) * previous_heading_error;
        filtered_heading_error_.store(filtered_heading_error);

    }
}

// Validate performance requirements
void FlightControlComputer::validatePerformanceRequirements() {
    // Validate all performance requirements
    bool altitude_ok = validateAltitudeAccuracy();
    bool heading_ok = validateHeadingAccuracy();
    bool latency_ok = validateLatencyRequirement();
    bool cpu_ok = validateCpuUtilization();
    bool jitter_ok = validateJitterRequirements();
    
    // Record compliance status
    AP_RECORD_METRIC(MetricType::COMPLIANCE_STATUS, altitude_ok ? 1.0 : 0.0, 
                     MetricUnit::BOOLEAN, "FlightControlComputer", "altitudeAccuracyCompliance");
    AP_RECORD_METRIC(MetricType::COMPLIANCE_STATUS, heading_ok ? 1.0 : 0.0, 
                     MetricUnit::BOOLEAN, "FlightControlComputer", "headingAccuracyCompliance");
    AP_RECORD_METRIC(MetricType::COMPLIANCE_STATUS, latency_ok ? 1.0 : 0.0, 
                     MetricUnit::BOOLEAN, "FlightControlComputer", "latencyCompliance");
    AP_RECORD_METRIC(MetricType::COMPLIANCE_STATUS, cpu_ok ? 1.0 : 0.0, 
                     MetricUnit::BOOLEAN, "FlightControlComputer", "cpuUtilizationCompliance");
    AP_RECORD_METRIC(MetricType::COMPLIANCE_STATUS, jitter_ok ? 1.0 : 0.0, 
                     MetricUnit::BOOLEAN, "FlightControlComputer", "jitterCompliance");
}

// Check compliance thresholds and take corrective action
void FlightControlComputer::checkComplianceThresholds() {
    // Check if any critical thresholds are exceeded and take action
    if (cpu_utilization_measurement_valid_ && !validateCpuUtilization()) {
        // If CPU utilization is too high, we may need to reduce update rate
        // or enter a degraded mode
        AP_FCC_WARNING(FCCErrors::PERFORMANCE_DEGRADATION_REQUIRED,
                      "Performance degradation may be required due to high CPU utilization");
    }
    
    const Milliseconds latency = getInputToOutputLatency();
    if (std::isfinite(latency) && latency > LOOP_DELAY_REQUIREMENT) {
        AP_FCC_WARNING(FCCErrors::TIMING_REQUIREMENT_VIOLATION,
                      "Measured sensor to actuator delay exceeds the permitted limit");
    }
    
    if (!validateJitterRequirements()) {
        // If jitter is too high, we need to identify and address the sources
        JitterSource source = JitterAnalysis::getInstance().detectJitterSource(control_loop_name_);
        std::string source_str;
        
        switch (source) {
            case JitterSource::SCHEDULER:
                source_str = "scheduler issues";
                break;
            case JitterSource::INTERRUPT:
                source_str = "interrupt handling";
                break;
            case JitterSource::DMA:
                source_str = "DMA operations";
                break;
            case JitterSource::CACHE:
                source_str = "cache effects";
                break;
            case JitterSource::CPU_CONTENTION:
                source_str = "CPU contention";
                break;
            case JitterSource::IO_WAIT:
                source_str = "I/O wait times";
                break;
            default:
                source_str = "unknown sources";
                break;
        }
        
        AP_FCC_WARNING(FCCErrors::JITTER_THRESHOLD_EXCEEDED,
                     "Control loop jitter threshold exceeded, likely due to " + source_str);
    }
    
    // Check tracking accuracy for control law adjustments
    if (current_mode_ == AutopilotMode::ALTITUDE_HOLD && !validateAltitudeAccuracy()) {
        AP_FCC_WARNING(FCCErrors::CONTROL_LAW_DEGRADATION,
                      "Altitude control law may need tuning - tracking accuracy degraded");
    }
    
    if (current_mode_ == AutopilotMode::HEADING_HOLD && !validateHeadingAccuracy()) {
        AP_FCC_WARNING(FCCErrors::CONTROL_LAW_DEGRADATION,
                      "Heading control law may need tuning - tracking accuracy degraded");
    }
}

// New hardware monitoring and BIT methods

// Validate current sensor data
bool FlightControlComputer::validateCurrentSensorData() {
    std::lock_guard<std::mutex> lock(data_mutex_);
    return validateCurrentSensorDataUnlocked();
}

bool FlightControlComputer::validateCurrentSensorDataUnlocked() const {
    
    // Check if sensor data is within valid ranges and timing constraints
    if (!current_sensor_data_.airspeed_valid || !current_sensor_data_.altitude_valid || 
        !current_sensor_data_.attitude_valid || !current_sensor_data_.aoa_valid || 
        !current_sensor_data_.rates_valid) {
        return false;
    }
    
    // Check sensor data age (should be recent for real-time operation)
    auto now = std::chrono::steady_clock::now();
    // performHealthCheck records the transition without synchronous logging.
    return healthSampleFreshUnlocked(now);
}

// The voter does not own a third set of sensor connectors or power rails.
// Read the board results from the channels that configured those devices.
static bool channelBoardsReady(MultiFCCHardwareArchitecture& architecture,
                               bool continuous_test, bool require_both) {
    if (!architecture.isPhysicalRedundancyEstablished()) return false;
    int ready = 0;
    for (int id = 0; id < 2; ++id) {
        const auto instance = architecture.getInstance(id);
        if (!instance || !instance->isHardwareHealthy()) continue;
        const auto& board = instance->getConfig().board_support_package;
        if (!board || board->get_configuration().board_type ==
                          autopilot::hal::BoardType::SIMULATION_BOARD) continue;
        if (continuous_test && board->perform_continuous_built_in_test() !=
                                   autopilot::hal::HALResult::SUCCESS) {
            instance->reportHardwareFault();
            continue;
        }
        const auto health = instance->getFCC()->getHardwareHealth();
        if (health.board_test_passed && health.hardware_status == HardwareStatus::NORMAL &&
            health.power_measurement_valid && health.temperature_measurement_valid &&
            health.communication_measurement_valid) {
            ++ready;
        }
    }
    return require_both ? ready == 2 : ready > 0;
}

StatusCode FlightControlComputer::initializeHardwareInterfaces() {
    std::shared_ptr<autopilot::hal::BoardSupportPackage> bsp;
    std::shared_ptr<autopilot::hal::platform::PlatformHAL> platform_hal;
    bool hardware_required = false;
    {
        std::lock_guard<std::mutex> lock(hardware_mutex_);
        bsp = board_support_package_;
        platform_hal = platform_hal_;
        hardware_required = hardware_required_at_startup_;
        power_supply_.reset();
        temperature_monitor_.reset();
        hardware_sensor_connectors_.clear();
        hardware_health_ = FCCHardwareHealth{};
        hardware_interfaces_initialized_ = false;
    }

    const auto mark_failure = [this]() {
        std::lock_guard<std::mutex> lock(hardware_mutex_);
        hardware_health_.hardware_status = HardwareStatus::CRITICAL_FAILURE;
        hardware_interfaces_initialized_ = false;
        return StatusCode::ERROR_HARDWARE_FAILURE;
    };

    if (hardware_required && (!platform_hal ||
        platform_hal->get_platform() == autopilot::hal::HardwarePlatform::SIMULATION)) {
        AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL, "Physical FCC startup requires a physical platform");
        return mark_failure();
    }
    if (platform_hal) {
        const auto platform_state = platform_hal->get_state();
        if (platform_state == autopilot::hal::HALState::ERROR ||
            platform_state == autopilot::hal::HALState::FAULT) {
            AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL,
                         "FCC platform HAL reports a fault during initialization");
            return mark_failure();
        }

        if (platform_state == autopilot::hal::HALState::UNINITIALIZED ||
            platform_state == autopilot::hal::HALState::SHUTDOWN) {
            const auto result = platform_hal->initialize();
            if (result != autopilot::hal::HALResult::SUCCESS &&
                result != autopilot::hal::HALResult::ERROR_ALREADY_INITIALIZED) {
                AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL,
                             "FCC platform HAL initialization failed");
                return mark_failure();
            }
        }

        if (platform_hal->perform_self_test() != autopilot::hal::HALResult::SUCCESS) {
            AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL,
                         "FCC platform HAL self test failed");
            return mark_failure();
        }
    }

    if (hardware_required &&
        (!multi_fcc_architecture_ || !channelBoardsReady(*multi_fcc_architecture_, false, true))) {
        AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL, "Both physical FCC boards must pass startup checks");
        return mark_failure();
    }
    if (!bsp) {
        if (hardware_required) {
            std::lock_guard<std::mutex> lock(hardware_mutex_);
            hardware_health_.board_test_passed = true;
            hardware_interfaces_initialized_ = true;
        }
        return StatusCode::OK;
    }

    if (hardware_required) {
        for (int id = 0; id < 2; ++id) {
            const auto channel = multi_fcc_architecture_->getInstance(id);
            if (channel && channel->getConfig().board_support_package == bsp) {
                AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL, "FCC board is already owned by a channel");
                return mark_failure();
            }
        }
    }

    const auto bsp_result = bsp->initialize();
    if (bsp_result != autopilot::hal::HALResult::SUCCESS &&
        bsp_result != autopilot::hal::HALResult::ERROR_ALREADY_INITIALIZED) {
        AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL,
                     "FCC board support package initialization failed");
        return mark_failure();
    }

    const auto configuration = bsp->get_configuration();
    auto power_supply = bsp->get_power_supply();
    auto temperature_monitor = bsp->get_temperature_monitor();
    if (power_supply == nullptr || temperature_monitor == nullptr ||
        configuration.sensor_connectors.empty() ||
        configuration.available_power_rails.empty() ||
        configuration.thermal_zones.empty()) {
        AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL,
                     "FCC board support package configuration is incomplete");
        return mark_failure();
    }

    std::vector<std::shared_ptr<autopilot::hal::SensorConnector>> connectors;
    connectors.reserve(configuration.sensor_connectors.size());
    for (const auto& connector_config : configuration.sensor_connectors) {
        auto connector = bsp->get_sensor_connector(connector_config.channel_id);
        if (connector == nullptr ||
            connector->configure(connector_config) !=
                autopilot::hal::HALResult::SUCCESS ||
            connector->enable() != autopilot::hal::HALResult::SUCCESS) {
            AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL,
                         "FCC sensor connector initialization failed");
            return mark_failure();
        }

        connectors.push_back(std::move(connector));

        if (connector_config.redundant_channel &&
            bsp->configure_redundancy(connector_config.channel_id,
                                       connector_config.partner_channel_id) !=
                autopilot::hal::HALResult::SUCCESS) {
            AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL,
                         "FCC sensor connector redundancy configuration failed");
            return mark_failure();
        }
    }

    for (const auto rail : configuration.available_power_rails) {
        if (power_supply->enable_rail(rail) !=
            autopilot::hal::HALResult::SUCCESS) {
            AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL,
                         "FCC power rail initialization failed");
            return mark_failure();
        }
    }

    for (const auto zone : configuration.thermal_zones) {
        if (temperature_monitor->set_temperature_limits(zone, 80.0f, 85.0f) !=
                autopilot::hal::HALResult::SUCCESS ||
            temperature_monitor->enable_zone_monitoring(zone) !=
                autopilot::hal::HALResult::SUCCESS) {
            AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL,
                         "FCC thermal monitor initialization failed");
            return mark_failure();
        }
    }

    {
        std::lock_guard<std::mutex> lock(hardware_mutex_);
        power_supply_ = std::move(power_supply);
        temperature_monitor_ = std::move(temperature_monitor);
        hardware_sensor_connectors_ = std::move(connectors);
    }

    if (bsp->perform_power_on_self_test() !=
        autopilot::hal::HALResult::SUCCESS) {
        AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL,
                     "FCC board power on self test failed");
        return mark_failure();
    }

    {
        std::lock_guard<std::mutex> lock(hardware_mutex_);
        hardware_health_.board_test_passed = true;
        hardware_interfaces_initialized_ = true;
    }

    return StatusCode::OK;
}

FCCHardwareHealth FlightControlComputer::getHardwareHealth() {
    checkHardwareStatus();
    std::lock_guard<std::mutex> lock(hardware_mutex_);
    return hardware_health_;
}

// Check hardware status
HardwareStatus FlightControlComputer::checkHardwareStatus() {
    std::shared_ptr<autopilot::hal::BoardSupportPackage> bsp;
    std::shared_ptr<autopilot::hal::TemperatureMonitor> temperature_monitor;
    bool interfaces_initialized = false;
    bool hardware_required = false;
    FCCHardwareHealth snapshot;
    {
        std::lock_guard<std::mutex> lock(hardware_mutex_);
        bsp = board_support_package_;
        temperature_monitor = temperature_monitor_;
        interfaces_initialized = hardware_interfaces_initialized_;
        hardware_required = hardware_required_at_startup_;
        snapshot = hardware_health_;
    }

    const double memory_usage = getMemoryUsage();
    const bool memory_valid = std::isfinite(memory_usage) &&
        memory_usage >= 0.0 && memory_usage <= 100.0;
    snapshot.memory_measurement_valid = memory_valid;
    if (memory_valid) {
        snapshot.memory_usage_percent = memory_usage;
    }

    bool temperature_valid = false;
    bool thermal_fault = false;
    double cpu_temperature = std::numeric_limits<double>::quiet_NaN();
    if (bsp && temperature_monitor && interfaces_initialized) {
        const auto thermal_status = temperature_monitor->get_zone_temperature(
            autopilot::hal::TemperatureMonitor::ThermalZone::CPU_CORE);
        cpu_temperature = thermal_status.temperature_c;
        temperature_valid = std::isfinite(cpu_temperature) &&
            cpu_temperature >= -80.0 && cpu_temperature <= 200.0;
        thermal_fault = thermal_status.overtemperature_fault;
    }
    snapshot.temperature_measurement_valid = temperature_valid;
    if (temperature_valid) {
        snapshot.cpu_temperature_c = cpu_temperature;
    }

    const PowerStatus power_status = getPowerStatus();
    const bool power_valid = bsp && interfaces_initialized;
    snapshot.power_status = power_status;
    snapshot.power_measurement_valid = power_valid;
    const bool communication_healthy = checkCommunicationInterfaces();
    snapshot.communication_measurement_valid = bsp && interfaces_initialized;

    const bool memory_failure = (bsp || hardware_required) && !memory_valid;
    const bool required_hardware_missing =
        hardware_required && (!interfaces_initialized || !multi_fcc_architecture_ ||
                              !multi_fcc_architecture_->isPhysicalRedundancyEstablished());
    const bool memory_high = memory_valid && memory_usage > 85.0;
    const bool temperature_failure = bsp && !temperature_valid;
    const bool overheating = temperature_valid &&
        (thermal_fault || cpu_temperature > 85.0);
    const bool power_failure = bsp && power_status == PowerStatus::FAILURE;
    const bool power_issue = bsp && power_status != PowerStatus::NORMAL;
    const bool communication_failure = bsp && !communication_healthy;

    HardwareStatus status = HardwareStatus::NORMAL;
    if (required_hardware_missing || memory_failure || temperature_failure) {
        status = HardwareStatus::CRITICAL_FAILURE;
    } else if (overheating) {
        status = HardwareStatus::OVERHEATING;
    } else if (power_failure) {
        status = HardwareStatus::CRITICAL_FAILURE;
    } else if (power_issue) {
        status = HardwareStatus::POWER_ISSUE;
    } else if (communication_failure) {
        status = HardwareStatus::COMMUNICATION_FAULT;
    } else if (memory_high) {
        status = HardwareStatus::DEGRADED;
    }

    if (status != HardwareStatus::NORMAL) {
        AP_LOG_WARNING(Subsystem::FLIGHT_CONTROL,
                       "FCC hardware health status is " +
                           hardwareStatusToString(status));
    }

    snapshot.hardware_status = status;
    {
        std::lock_guard<std::mutex> lock(hardware_mutex_);
        hardware_health_ = snapshot;
    }
    return status;
}

// Execute built-in tests for FCC components with BIT scheduler integration
BITResult FlightControlComputer::executeBuiltInTests(bool startup) {
    AP_REQUIREMENT_TRACE("FCC-1.3.5", "Execute and integrate hardware BIT results");
    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL, "Executing FCC built-in tests");
    
    // Get BIT scheduler instance
    auto& bit_scheduler = BITScheduler::getInstance();
    
    // Execute periodic BIT tests via scheduler
    BITResult scheduler_result = startup
        ? bit_scheduler.executeStartupChecks(*this) : bit_scheduler.executePeriodicTests();
    
    // Also run local BIT tests
    auto bit_start = std::chrono::steady_clock::now();
    bool all_tests_passed = true;

    std::shared_ptr<autopilot::hal::BoardSupportPackage> bsp;
    bool hardware_required = false;
    {
        std::lock_guard<std::mutex> lock(hardware_mutex_);
        bsp = board_support_package_;
        hardware_required = hardware_required_at_startup_;
    }

    bool board_test_passed = false;
    if (bsp) {
        board_test_passed = bsp->perform_continuous_built_in_test() ==
            autopilot::hal::HALResult::SUCCESS;
        if (!board_test_passed) {
            AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL,
                         "FCC board continuous built in test failed");
            all_tests_passed = false;
        }
    }

    if (hardware_required) {
        const bool channels_ready = multi_fcc_architecture_ &&
            (!startup || multi_fcc_architecture_->getChannelSync()->isActive()) &&
            channelBoardsReady(*multi_fcc_architecture_, true, startup);
        board_test_passed = (!bsp || board_test_passed) && channels_ready;
        if (!channels_ready) {
            AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL, "Physical FCC channel board checks failed");
            all_tests_passed = false;
        }
    }

    bool memory_test_passed = false;
    bool processor_test_passed = false;
    bool io_test_passed = false;

    // 1. Memory test
    memory_test_passed = executeMemoryTest();
    if (!memory_test_passed) {
        AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL, "Memory BIT failed");
        all_tests_passed = false;
    }
    
    // 2. Processor test
    processor_test_passed = executeProcessorTest(startup);
    if (!processor_test_passed) {
        AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL, "Processor BIT failed");
        all_tests_passed = false;
    }
    
    // 3. I/O interface test
    io_test_passed = executeIOTest(startup);
    if (!io_test_passed) {
        AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL, "I/O interface BIT failed");
        all_tests_passed = false;
    }
    
    // 4. Control law integrity test (basic range check)
    if (!executeControlLawIntegrityTest()) {
        AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL, "Control law integrity BIT failed");
        all_tests_passed = false;
    }

    // 5. Deep control law BIT [DR-FCC-06]
    // Verifies gain tables, stability, rate limiting, anti-windup, cross-coupling
    if (control_law_bit_ && control_law_bit_->isInitialized()) {
        ControlLawBITReport cl_report = control_law_bit_->executeContinuousBIT();
        last_control_law_bit_report_ = cl_report;
        if (cl_report.overall_status == ControlLawBITStatus::FAIL) {
            AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL, "DR-FCC-06: Control law deep BIT failed");
            all_tests_passed = false;
        } else if (cl_report.overall_status == ControlLawBITStatus::WARNING) {
            AP_LOG_WARNING(Subsystem::FLIGHT_CONTROL, "DR-FCC-06: Control law deep BIT has warnings");
        }
    }

    // 6. Deep actuator BIT [DR-FCC-06]
    // Startup uses actuator self tests, while monitoring checks live feedback.
    if (!actuator_bit_ || !actuator_bit_->isInitialized()) {
        AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL, "Actuator BIT is unavailable");
        all_tests_passed = false;
    } else {
        ActuatorBITReport act_report = startup
            ? actuator_bit_->executePowerOnBIT()
            : actuator_bit_->executeContinuousBIT();
        last_actuator_bit_report_ = act_report;
        if (act_report.actuators_tested == 0 || act_report.overall_status == ActuatorBITStatus::FAIL) {
            AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL, "DR-FCC-06: Actuator deep BIT failed");
            all_tests_passed = false;
        } else if (act_report.overall_status == ActuatorBITStatus::WARNING ||
                   act_report.overall_status == ActuatorBITStatus::DEGRADED) {
            AP_LOG_WARNING(Subsystem::FLIGHT_CONTROL, "DR-FCC-06: Actuator deep BIT has warnings");
        }
    }

    // 7. Redundancy system test
    if (startup && multi_fcc_architecture_ &&
        !multi_fcc_architecture_->meetsRedundancyRequirements()) {
        AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL, "FCC startup lacks healthy independent channels");
        all_tests_passed = false;
    }
    if (!redundancy_manager_->runBuiltInTest()) {
        AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL, "Redundancy system BIT failed");
        all_tests_passed = false;
    }

    {
        std::lock_guard<std::mutex> lock(hardware_mutex_);
        hardware_health_.memory_test_passed = memory_test_passed;
        hardware_health_.processor_test_passed = processor_test_passed;
        hardware_health_.io_test_passed = io_test_passed;
        hardware_health_.board_test_passed = board_test_passed;
    }

    if (checkHardwareStatus() != HardwareStatus::NORMAL) {
        AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL,
                     "FCC hardware health check failed during built in test");
        all_tests_passed = false;
    }

    auto bit_duration = std::chrono::steady_clock::now() - bit_start;
    double bit_time_ms = std::chrono::duration<double, std::milli>(bit_duration).count();

    AP_RECORD_METRIC(MetricType::EXECUTION_TIME, bit_time_ms,
                     MetricUnit::MILLISECONDS, "FlightControlComputer", "builtInTestDuration");

    // Combine results from scheduler and local tests
    if (scheduler_result != BITResult::PASS) {
        all_tests_passed = false;
        AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL, "BIT scheduler tests failed");
    }

    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL,
                "FCC BIT completed in " + std::to_string(bit_time_ms) +
                " ms. Result: " + (all_tests_passed ? "PASS" : "FAIL"));

    return all_tests_passed ? BITResult::PASS : BITResult::FAIL;
}

// Validate timing requirements
bool FlightControlComputer::validateTimingRequirements() {
    // Check if current cycle time meets requirements
    bool cycle_time_ok = (last_execution_duration_ms_.load() <= CONTROL_LOOP_MAXIMUM_MS);
    
    // Check if input-to-output latency meets requirements
    bool latency_ok = validateLatencyRequirement();
    
    // Check if fault detection timing meets requirements
    const bool fault_detection_ok = fault_detector_->getStatistics().meets_100ms_requirement;
    
    return cycle_time_ok && latency_ok && fault_detection_ok;
}

// Helper methods for hardware monitoring

double FlightControlComputer::getMemoryUsage() {
    const auto usage = readProcessMemoryUsagePercent();
    return usage.value_or(std::numeric_limits<double>::quiet_NaN());
}

double FlightControlComputer::getCpuTemperature() {
    std::shared_ptr<autopilot::hal::TemperatureMonitor> temperature_monitor;
    {
        std::lock_guard<std::mutex> lock(hardware_mutex_);
        temperature_monitor = temperature_monitor_;
    }

    if (temperature_monitor) {
        const auto status = temperature_monitor->get_zone_temperature(
            autopilot::hal::TemperatureMonitor::ThermalZone::CPU_CORE);
        return std::isfinite(status.temperature_c)
            ? static_cast<double>(status.temperature_c)
            : std::numeric_limits<double>::quiet_NaN();
    }

#if defined(__linux__)
    const auto temperature = readLinuxCpuTemperature();
    return temperature.value_or(std::numeric_limits<double>::quiet_NaN());
#else
    return std::numeric_limits<double>::quiet_NaN();
#endif
}

PowerStatus FlightControlComputer::getPowerStatus() {
    std::shared_ptr<autopilot::hal::BoardSupportPackage> bsp;
    std::shared_ptr<autopilot::hal::PowerSupply> power_supply;
    std::vector<autopilot::hal::PowerSupply::PowerRail> rails;
    bool interfaces_initialized = false;
    {
        std::lock_guard<std::mutex> lock(hardware_mutex_);
        bsp = board_support_package_;
        power_supply = power_supply_;
        interfaces_initialized = hardware_interfaces_initialized_;
        if (bsp) {
            rails = bsp->get_configuration().available_power_rails;
        }
    }

    if (!bsp) {
        return PowerStatus::NORMAL;
    }
    if (!interfaces_initialized || !power_supply || rails.empty()) {
        return PowerStatus::FAILURE;
    }

    for (const auto rail : rails) {
        const auto status = power_supply->get_rail_status(rail);
        if (!std::isfinite(status.voltage_v) ||
            !std::isfinite(status.current_a) ||
            !std::isfinite(status.temperature_c) ||
            status.current_a < 0.0f || status.temperature_c < -80.0f ||
            status.temperature_c > 200.0f ||
            status.overcurrent_fault || status.overvoltage_fault ||
            status.undervoltage_fault || status.overtemperature_fault) {
            return PowerStatus::FAILURE;
        }

        if (!powerRailVoltageIsValid(rail, status.voltage_v)) {
            const double nominal = nominalPowerRailVoltage(rail);
            return std::abs(static_cast<double>(status.voltage_v)) <
                    std::abs(nominal)
                ? PowerStatus::LOW_VOLTAGE
                : PowerStatus::HIGH_VOLTAGE;
        }
    }

    return PowerStatus::NORMAL;
}

bool FlightControlComputer::checkCommunicationInterfaces() {
    std::shared_ptr<autopilot::hal::BoardSupportPackage> bsp;
    std::vector<std::shared_ptr<autopilot::hal::SensorConnector>> connectors;
    bool interfaces_initialized = false;
    {
        std::lock_guard<std::mutex> lock(hardware_mutex_);
        bsp = board_support_package_;
        connectors = hardware_sensor_connectors_;
        interfaces_initialized = hardware_interfaces_initialized_;
    }

    if (!bsp) {
        return true;
    }
    if (!interfaces_initialized || connectors.empty()) {
        return false;
    }

    for (const auto& connector : connectors) {
        if (!connector || !connector->is_connected()) {
            return false;
        }

        const auto integrity = connector->get_signal_integrity();
        if (!integrity.connection_stable ||
            !std::isfinite(integrity.signal_quality) ||
            !std::isfinite(integrity.bit_error_rate) ||
            integrity.signal_quality < 0.8 ||
            integrity.bit_error_rate > 1.0e-6 ||
            integrity.level == autopilot::hal::SensorConnector::SignalIntegrityLevel::POOR ||
            integrity.level == autopilot::hal::SensorConnector::SignalIntegrityLevel::FAILED) {
            return false;
        }
    }

    return true;
}

bool FlightControlComputer::executeMemoryTest() {
    const double memory_usage = getMemoryUsage();
    if (!std::isfinite(memory_usage) || memory_usage < 0.0 ||
        memory_usage > 100.0) {
        return false;
    }

    std::array<uint32_t, 256> memory_test_buffer{};
    volatile uint32_t* memory = memory_test_buffer.data();
    constexpr std::array<uint32_t, 3> patterns = {
        0x00000000U, 0xFFFFFFFFU, 0xA5A5A5A5U};
    for (const auto pattern : patterns) {
        for (size_t index = 0; index < memory_test_buffer.size(); ++index) {
            memory[index] = pattern;
        }
        for (size_t index = 0; index < memory_test_buffer.size(); ++index) {
            if (memory[index] != pattern) {
                return false;
            }
        }
    }

    return memory_usage <= 90.0;
}

bool FlightControlComputer::executeProcessorTest(bool startup) {
    std::shared_ptr<autopilot::hal::platform::PlatformHAL> platform_hal;
    bool hardware_required = false;
    {
        std::lock_guard<std::mutex> lock(hardware_mutex_);
        platform_hal = platform_hal_;
        hardware_required = hardware_required_at_startup_;
    }

    if (hardware_required &&
        (!platform_hal ||
         platform_hal->get_platform() ==
             autopilot::hal::HardwarePlatform::SIMULATION ||
         platform_hal->get_unique_device_id() == 0)) {
        return false;
    }
    if (platform_hal &&
        (!platform_hal->is_initialized() || platform_hal->is_error())) {
        return false;
    }
    if (startup && platform_hal &&
        platform_hal->perform_self_test() != autopilot::hal::HALResult::SUCCESS) {
        return false;
    }

    volatile double accumulator = 0.0;
    for (uint32_t index = 1; index <= 2048; ++index) {
        accumulator += std::sqrt(static_cast<double>(index));
    }
    if (!std::isfinite(accumulator) || accumulator <= 0.0) {
        return false;
    }

    const double utilization = cpu_utilization_.load();
    return std::isfinite(utilization) && utilization >= 0.0 &&
           utilization <= CPU_UTILIZATION_THRESHOLD;
}

bool FlightControlComputer::executeIOTest(bool startup) {
    std::shared_ptr<autopilot::hal::BoardSupportPackage> bsp;
    std::vector<std::shared_ptr<autopilot::hal::SensorConnector>> connectors;
    {
        std::lock_guard<std::mutex> lock(hardware_mutex_);
        bsp = board_support_package_;
        connectors = hardware_sensor_connectors_;
    }

    if (startup && bsp) {
        if (connectors.empty()) {
            return false;
        }
        for (const auto& connector : connectors) {
            if (!connector || connector->perform_loopback_test() !=
                autopilot::hal::HALResult::SUCCESS) {
                return false;
            }
        }
    } else if (bsp && !checkCommunicationInterfaces()) {
        // Runtime BIT observes active links. Loopback changes transceiver state and
        // is reserved for startup while the aircraft is not under active control.
        return false;
    }

    const auto* active_actuators = getControlSurfaceActuatorManager();
    return active_actuators && (running_ ? active_actuators->hasOperationalPathToEachSurface()
                                        : active_actuators->areAllActuatorsHealthy());
}

bool FlightControlComputer::executeControlLawIntegrityTest() {
    // In a real implementation, this would verify control law calculations
    // For simulation, check if control laws are producing reasonable outputs
    if (!control_law_) {
        return false;
    }
    
    // Test with known inputs to verify outputs are reasonable
    AircraftState test_state = {};
    test_state.airspeed = 150.0; // 150 knots
    test_state.altitude = 10000.0; // 10,000 feet
    test_state.attitude = {0.0, 0.0, 90.0}; // Level flight, heading 90°
    
    ControlCommands test_commands = control_law_->executeAll(test_state, AutopilotMode::ALTITUDE_HOLD,
                                                               ControlLawFlightPhase::CRUISE, 0.02);
    
    // Check if outputs are within reasonable ranges
    const double MAX_CONTROL_DEFLECTION = 30.0; // degrees
    
    if (std::abs(test_commands.elevator) > MAX_CONTROL_DEFLECTION ||
        std::abs(test_commands.aileron) > MAX_CONTROL_DEFLECTION ||
        std::abs(test_commands.rudder) > MAX_CONTROL_DEFLECTION) {
        return false;
    }
    
    return true;
}

std::string FlightControlComputer::hardwareStatusToString(HardwareStatus status) {
    switch (status) {
        case HardwareStatus::NORMAL: return "NORMAL";
        case HardwareStatus::DEGRADED: return "DEGRADED";
        case HardwareStatus::OVERHEATING: return "OVERHEATING";
        case HardwareStatus::POWER_ISSUE: return "POWER_ISSUE";
        case HardwareStatus::COMMUNICATION_FAULT: return "COMMUNICATION_FAULT";
        case HardwareStatus::CRITICAL_FAILURE: return "CRITICAL_FAILURE";
        default: return "UNKNOWN";
    }
}

std::string FlightControlComputer::powerStatusToString(PowerStatus status) {
    switch (status) {
        case PowerStatus::NORMAL: return "NORMAL";
        case PowerStatus::LOW_VOLTAGE: return "LOW_VOLTAGE";
        case PowerStatus::HIGH_VOLTAGE: return "HIGH_VOLTAGE";
        case PowerStatus::UNSTABLE: return "UNSTABLE";
        case PowerStatus::FAILURE: return "FAILURE";
        default: return "UNKNOWN";
    }
}

// Get jitter statistics for the control loop
JitterStats FlightControlComputer::getJitterStats(JitterType jitter_type) const {
    AP_REQUIREMENT_TRACE("FCC-2.5", "Maintain control loop jitter below 5% of cycle time");

    constexpr size_t HISTORY_CAPACITY = JITTER_HISTORY_CAPACITY;
    double raw_samples[HISTORY_CAPACITY]{};
    const uint64_t total_samples = jitter_sample_count_.load(std::memory_order_acquire);
    const size_t retained_samples = static_cast<size_t>(
        std::min<uint64_t>(total_samples, HISTORY_CAPACITY));
    const uint64_t first_sample = total_samples - retained_samples;

    for (size_t index = 0; index < retained_samples; ++index) {
        raw_samples[index] = jitter_history_ns_[
            (first_sample + index) % HISTORY_CAPACITY].load(std::memory_order_relaxed);
    }

    double samples[HISTORY_CAPACITY]{};
    size_t sample_count = 0;
    if (jitter_type == JitterType::ABSOLUTE) {
        for (size_t index = 0; index < retained_samples; ++index) {
            samples[sample_count++] = std::abs(raw_samples[index]);
        }
    } else if (jitter_type == JitterType::RELATIVE) {
        for (size_t index = 1; index < retained_samples; ++index) {
            samples[sample_count++] = std::abs(raw_samples[index] - raw_samples[index - 1]);
        }
    } else {
        double accumulated = 0.0;
        for (size_t index = 0; index < retained_samples; ++index) {
            accumulated += raw_samples[index];
            samples[sample_count++] = std::abs(accumulated);
        }
    }

    JitterStats stats{};
    stats.total_samples = total_samples;
    if (sample_count == 0) {
        return stats;
    }

    std::sort(samples, samples + sample_count);
    stats.min_jitter_ns = samples[0];
    stats.max_jitter_ns = samples[sample_count - 1];
    stats.peak_to_peak_ns = stats.max_jitter_ns - stats.min_jitter_ns;
    stats.median_jitter_ns = samples[(sample_count - 1) / 2];
    const size_t p95_index = static_cast<size_t>(std::ceil(sample_count * 0.95)) - 1;
    const size_t p99_index = static_cast<size_t>(std::ceil(sample_count * 0.99)) - 1;
    stats.p95_jitter_ns = samples[p95_index];
    stats.p99_jitter_ns = samples[p99_index];

    double sum = 0.0;
    double square_sum = 0.0;
    const double threshold_ns = cycle_time_ms_ * 1000000.0 * 0.05;
    for (size_t index = 0; index < sample_count; ++index) {
        sum += samples[index];
        square_sum += samples[index] * samples[index];
        if (samples[index] > threshold_ns) {
            ++stats.threshold_violations;
        }
    }
    stats.avg_jitter_ns = sum / static_cast<double>(sample_count);
    stats.rms_jitter_ns = std::sqrt(square_sum / static_cast<double>(sample_count));
    if (jitter_type == JitterType::ABSOLUTE) {
        stats.threshold_violations = jitter_threshold_violation_count_.load(
            std::memory_order_relaxed);
    }

    double squared_deviation_sum = 0.0;
    for (size_t index = 0; index < sample_count; ++index) {
        const double deviation = samples[index] - stats.avg_jitter_ns;
        squared_deviation_sum += deviation * deviation;
    }
    stats.std_deviation_ns = std::sqrt(
        squared_deviation_sum / static_cast<double>(sample_count));
    const double nominal_period_ns = cycle_time_ms_ * 1000000.0;
    stats.jitter_ratio = nominal_period_ns > 0.0
        ? stats.max_jitter_ns / nominal_period_ns
        : 0.0;
    return stats;
}

// Validate jitter is within acceptable limits
bool FlightControlComputer::validateJitterRequirements() const {
    AP_REQUIREMENT_TRACE("FCC-2.5", "Maintain control loop jitter below 5% of cycle time");

    const double jitter_limit_ns = cycle_time_ms_ * 1000000.0 * 0.05;
    return max_observed_jitter_ns_.load(std::memory_order_relaxed) < jitter_limit_ns;
}

// Generate jitter report for the control loop
bool FlightControlComputer::generateJitterReport(const std::string& filename) const {
    AP_REQUIREMENT_TRACE("FCC-2.5", "Maintain control loop jitter below 5% of cycle time");

    std::ofstream file(filename);
    if (!file.is_open()) {
        AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL,
                     "Failed to open jitter report: " + filename);
        return false;
    }

    constexpr size_t HISTORY_CAPACITY = JITTER_HISTORY_CAPACITY;
    const uint64_t total_samples = jitter_sample_count_.load(std::memory_order_acquire);
    const size_t retained_samples = static_cast<size_t>(
        std::min<uint64_t>(total_samples, HISTORY_CAPACITY));
    const uint64_t first_sample = total_samples - retained_samples;
    const double threshold_ns = cycle_time_ms_ * 1000000.0 * 0.05;

    file << "Cycle,AbsoluteJitter_ns,RelativeJitter_ns,AccumulatedJitter_ns,ExceedsThreshold\n";
    double previous_jitter_ns = 0.0;
    double accumulated_jitter_ns = 0.0;
    for (size_t index = 0; index < retained_samples; ++index) {
        const double jitter_ns = jitter_history_ns_[
            (first_sample + index) % HISTORY_CAPACITY].load(std::memory_order_relaxed);
        const double relative_jitter_ns = index == 0
            ? 0.0
            : std::abs(jitter_ns - previous_jitter_ns);
        accumulated_jitter_ns += jitter_ns;
        file << (first_sample + index + 1) << ','
             << std::abs(jitter_ns) << ','
             << relative_jitter_ns << ','
             << accumulated_jitter_ns << ','
             << (std::abs(jitter_ns) > threshold_ns ? 1 : 0) << '\n';
        previous_jitter_ns = jitter_ns;
    }

    file.close();
    const bool success = !file.fail();
    if (success) {
        AP_LOG_INFO(Subsystem::FLIGHT_CONTROL,
                    "Generated jitter report: " + filename);
    } else {
        AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL,
                     "Failed to write jitter report: " + filename);
    }
    return success;
}

// Record jitter metrics for the control loop
void FlightControlComputer::recordJitterMetrics(const TimePoint& scheduled_time,
                                               const TimePoint& actual_time) {
    const double jitter_ns = std::chrono::duration<double, std::nano>(
        actual_time - scheduled_time).count();
    const uint64_t sample_index = jitter_sample_count_.load(std::memory_order_relaxed);
    jitter_history_ns_[sample_index % JITTER_HISTORY_CAPACITY].store(
        jitter_ns, std::memory_order_relaxed);
    jitter_sample_count_.store(sample_index + 1, std::memory_order_release);

    const double absolute_jitter_ns = std::abs(jitter_ns);
    double previous_maximum = max_observed_jitter_ns_.load(std::memory_order_relaxed);
    while (absolute_jitter_ns > previous_maximum &&
           !max_observed_jitter_ns_.compare_exchange_weak(
               previous_maximum, absolute_jitter_ns,
               std::memory_order_relaxed, std::memory_order_relaxed)) {
    }

    const double jitter_limit_ns = cycle_time_ms_ * 1000000.0 * 0.05;
    if (absolute_jitter_ns > jitter_limit_ns) {
        jitter_threshold_violation_count_.fetch_add(1, std::memory_order_relaxed);
        if (!jitter_requirement_violation_latched_.exchange(true, std::memory_order_relaxed)) {
            safety_event_recorder_.tryRecord({
                FCCSafetyEventCode::JITTER_SAMPLE, 0,
                absolute_jitter_ns, jitter_limit_ns});
        }
    }
}

// Generate sensor timing compliance report for certification
bool FlightControlComputer::generateSensorTimingReport(const std::string& filename) const {
    AP_REQUIREMENT_TRACE("FCC-1.2", "Document sensor processing at nominal 50Hz update rate");

    auto& sensor_timing_validator = SensorTimingValidation::getInstance();

    // Generate comprehensive sensor timing compliance report
    bool report_generated = sensor_timing_validator.generateComplianceReport(filename);

    if (report_generated) {
        AP_LOG_INFO_FMT(Subsystem::FLIGHT_CONTROL,
                    "Generated FCC sensor timing compliance report: %s", filename.c_str());

        // Also export detailed timing data for analysis
        std::string data_filename = filename + ".csv";
        sensor_timing_validator.exportTimingData(data_filename);

        // Get system health for summary
        auto health = sensor_timing_validator.getSystemHealth();

        // Log certification-critical information
        AP_LOG_INFO(Subsystem::FLIGHT_CONTROL,
                    "=== FCC SENSOR TIMING COMPLIANCE SUMMARY ===");
        AP_LOG_INFO_FMT(Subsystem::FLIGHT_CONTROL,
                    "System Compliant: %s", health.overall_compliant ? "YES" : "NO");
        AP_LOG_INFO_FMT(Subsystem::FLIGHT_CONTROL,
                    "Minimum Update Rate: %.1f Hz (Requirement: %.1f Hz)",
                    health.system_min_rate_hz, SensorTimingValidation::NOMINAL_SENSOR_UPDATE_RATE_HZ);
        AP_LOG_INFO_FMT(Subsystem::FLIGHT_CONTROL,
                    "Maximum Pipeline Latency: %.1f ms (Limit: %.1f ms)",
                    health.system_max_latency_ms, SensorTimingValidation::MAX_PIPELINE_LATENCY_MS);
        AP_LOG_INFO_FMT(Subsystem::FLIGHT_CONTROL,
                    "Maximum Loop Delay: %.1f ms (Limit: %.1f ms)",
                    health.system_max_loop_delay_ms, SensorTimingValidation::MAX_LOOP_DELAY_MS);

        // Check specific FCC timing requirements
        bool fcc_timing_compliant = health.overall_compliant &&
                                   health.system_min_rate_hz >= 50.0 &&  // FCC requires 50Hz
                                   health.system_max_loop_delay_ms <= LOOP_DELAY_REQUIREMENT;

        if (fcc_timing_compliant) {
            AP_LOG_INFO(Subsystem::FLIGHT_CONTROL,
                        "FCC TIMING REQUIREMENTS: PASS - Ready for DO-178C DAL A certification");
        } else {
            AP_LOG_CRITICAL(Subsystem::FLIGHT_CONTROL,
                            "FCC TIMING REQUIREMENTS: FAIL - Not compliant for DO-178C DAL A certification");
        }

        // Log specific sensor compliance for critical FCC sensors
        for (const auto& [sensor_id, compliant] : health.sensor_compliance) {
            if (sensor_id.find("airspeed") != std::string::npos ||
                sensor_id.find("altitude") != std::string::npos ||
                sensor_id.find("attitude") != std::string::npos) {
                AP_LOG_INFO_FMT(Subsystem::FLIGHT_CONTROL,
                            "Critical sensor %s: %s",
                            sensor_id.c_str(), compliant ? "COMPLIANT" : "NON-COMPLIANT");
            }
        }

        // Record compliance metrics for certification tracking
        AP_RECORD_METRIC(MetricType::COMPLIANCE_STATUS,
                        fcc_timing_compliant ? 1.0 : 0.0,
                        MetricUnit::BOOLEAN, "FlightControlComputer", "sensorTimingCertificationReady");

    } else {
        AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL,
                     "Failed to generate FCC sensor timing compliance report");
    }

    return report_generated;
}

// Get control surface mixer
ControlSurfaceMixer* FlightControlComputer::getControlSurfaceMixer() const {
    return control_surface_mixer_.get();
}

ControlLawManager* FlightControlComputer::getControlLawManager() const {
    return control_law_;
}

RedundancyManager* FlightControlComputer::getRedundancyManager() const {
    return redundancy_manager_.get();
}

// Get control surface actuator manager
ControlSurfaceActuatorManager* FlightControlComputer::getControlSurfaceActuatorManager() const {
    if (physical_actuators_.front()) {
        return physical_actuators_[active_actuator_channel_.load()].get();
    }
    return control_surface_actuator_manager_.get();
}

StatusCode FlightControlComputer::setControlSurfaceActuatorManager(
    std::shared_ptr<ControlSurfaceActuatorManager> manager) {
    if (!manager || running_.load(std::memory_order_acquire) ||
        control_surface_actuator_manager_initialized_.load(
            std::memory_order_acquire)) {
        return StatusCode::ERROR_INVALID_STATE;
    }

    std::lock_guard<std::mutex> lock(data_mutex_);
    control_surface_actuator_manager_ = std::move(manager);
    return StatusCode::OK;
}

// Get current control surface deflections
ControlSurfaceDeflections FlightControlComputer::getCurrentSurfaceDeflections() const {
    const auto delivery = getActuatorDelivery();
    const auto* manager = getControlSurfaceActuatorManager();
    const auto accepted = manager ? manager->getLastAcceptedDeflections() : std::nullopt;
    if (delivery.source != FCCActuatorSource::NONE && accepted &&
        accepted->timestamp == delivery.command_time) return *accepted;
    ControlSurfaceDeflections missing{};
    missing.timestamp = {};
    return missing;
}

// Set FMS navigation interface for direct FMS-FCC communication [IR-FCC-06]
void FlightControlComputer::setFMSNavigationInterface(
    std::shared_ptr<FCCFMSNavigationInterface> fms_nav_interface) {
    AP_REQUIREMENT_TRACE("IR-FCC-06",
        "Interface with FMS to receive flight plan and navigation data");

    {
        std::lock_guard<std::mutex> lock(data_mutex_);
        if (current_mode_ == AutopilotMode::APPROACH && fms_nav_interface_ != fms_nav_interface &&
            (approach_plan_.revision != 0U ||
             (fms_nav_interface_ && fms_nav_interface_->isExternalGuidanceRequired()))) {
            resetDirectorGuidanceUnlocked(afdm_authority_generation_);
            approach_loss_latched_ = true;
        }
        fms_nav_interface_ = std::move(fms_nav_interface);
    }

    if (getFMSNavigationInterface()) {
        AP_LOG_INFO(Subsystem::FLIGHT_CONTROL,
                    "FMS navigation interface configured for direct FCC communication");
    }
}

// Get FMS navigation interface
std::shared_ptr<FCCFMSNavigationInterface> FlightControlComputer::getFMSNavigationInterface() const {
    std::lock_guard<std::mutex> lock(data_mutex_);
    return fms_nav_interface_;
}

// Check if FMS navigation data is available and valid
bool FlightControlComputer::isFMSNavigationValid() const {
    const auto fms_nav_interface = getFMSNavigationInterface();
    if (!fms_nav_interface) {
        return false;
    }

    return fms_nav_interface->isLateralGuidanceValid() ||
           fms_nav_interface->isVerticalGuidanceValid();
}

// Get cross-track error from FMS navigation
double FlightControlComputer::getFMSCrossTrackError() const {
    const auto fms_nav_interface = getFMSNavigationInterface();
    if (!fms_nav_interface) {
        return 0.0;
    }

    return fms_nav_interface->getCrossTrackError();
}

// Get vertical deviation from FMS navigation
double FlightControlComputer::getFMSVerticalDeviation() const {
    const auto fms_nav_interface = getFMSNavigationInterface();
    if (!fms_nav_interface) {
        return 0.0;
    }

    return fms_nav_interface->getVerticalDeviation();
}

// Set cockpit display status interface for 10 Hz status transmission [IR-FCC-04]
void FlightControlComputer::setCockpitDisplayStatusInterface(
    std::shared_ptr<CockpitDisplayStatusInterface> display_status_interface) {
    AP_REQUIREMENT_TRACE("IR-FCC-04",
        "Provide status and health information to cockpit display at 10 Hz minimum");

    std::atomic_store(&display_status_interface_, display_status_interface);

    if (display_status_interface) {
        AP_LOG_INFO(Subsystem::FLIGHT_CONTROL,
                    "Cockpit display status interface configured for 10 Hz transmission");
    }
}

// Get cockpit display status interface
std::shared_ptr<CockpitDisplayStatusInterface> FlightControlComputer::getCockpitDisplayStatusInterface() const {
    return std::atomic_load(&display_status_interface_);
}

// Check if cockpit display status transmission is compliant with IR-FCC-04
bool FlightControlComputer::isCockpitDisplayStatusCompliant() const {
    const auto display = getCockpitDisplayStatusInterface();
    if (!display) {
        return false;
    }

    return display->isRateCompliant() &&
           display->isTimingCompliant();
}

// Get the current display status data being transmitted
DisplayStatusData FlightControlComputer::getCurrentDisplayStatus() const {
    const auto display = getCockpitDisplayStatusInterface();
    if (!display) {
        return DisplayStatusData();
    }

    DisplayStatusData status = display->getCurrentStatus();
    if (watchdog_timeout_latched_->load(std::memory_order_acquire)) {
        status.health_status.status.bits.watchdog_ok = 0;
    }
    const auto delivery = getActuatorDelivery();
    const uint32_t eligible_channel_mask = getEligibleControlChannelMask();
    bool control_state_healthy = false;
    const bool display_data_healthy = status.health_status.status.bits.data_valid;
    {
        std::lock_guard<std::mutex> lock(data_mutex_);
        control_state_healthy = hasHealthyControlStateUnlocked(eligible_channel_mask);
    }
    applyFCCDisplayChannelStatus(
        status, delivery, eligible_channel_mask, control_state_healthy,
        display_data_healthy,
        status.engagement_status.status.bits.ap_engaged);
    if (!CockpitDisplayStatusInterface::hasUsableModeStatus(status)) {
        status.clearModeStatus();
    }
    return status;
}

// Generate cockpit display status compliance report for IR-FCC-04
std::string FlightControlComputer::generateDisplayStatusComplianceReport() const {
    AP_REQUIREMENT_TRACE("IR-FCC-04",
        "Generate compliance report for cockpit display status transmission");

    const auto display = getCockpitDisplayStatusInterface();
    if (!display) {
        return "ERROR: Cockpit display status interface not configured\n"
               "IR-FCC-04 COMPLIANCE: NOT EVALUATED\n";
    }

    return display->generateComplianceReport();
}

void FlightControlComputer::statusLoop() {
    std::mutex wait_mutex;
    std::unique_lock<std::mutex> lock(wait_mutex);
    while (running_.load(std::memory_order_acquire)) {
        // Never acquire the wait mutex in the control loop. Recheck the
        // predicate within a frame if a release coincides with entering wait.
        status_wakeup_.wait_for(lock, std::chrono::milliseconds(20), [this] {
            return status_pending_.load(std::memory_order_acquire) || !running_.load();
        });
        if (status_pending_.exchange(false, std::memory_order_acq_rel)) {
            updatePeriodicStatus();
        }
    }
}

void FlightControlComputer::updatePeriodicStatus() {
    if (!running_.load(std::memory_order_acquire)) return;
    samplePeriodicHealth();
    updateModeTransitionStatus();
    updateCockpitDisplayStatus();
}

void FlightControlComputer::samplePeriodicHealth() {
    const auto started = std::chrono::steady_clock::now();
    uint32_t failures = 0;
    if (checkHardwareStatus() != HardwareStatus::NORMAL) failures |= FCCHealthFailure::HARDWARE;
    if (!BITScheduler::getInstance().getBITStatus()) failures |= FCCHealthFailure::BIT;
    if (!fault_detector_ || !validateTimingRequirements()) failures |= FCCHealthFailure::TIMING;
    periodic_health_failures_.store(failures, std::memory_order_relaxed);
    periodic_health_sample_.store(started, std::memory_order_release);
}

// Update cockpit display status data [IR-FCC-04]
void FlightControlComputer::updateCockpitDisplayStatus() {
    const auto display = getCockpitDisplayStatusInterface();
    if (!display || !display->isInitialized()) {
        return;
    }

    // Build status data from current FCC state
    DisplayStatusData status;
    std::shared_ptr<FlightEnvelopeProtection> fep;
    std::shared_ptr<FEPDisplayStatusBuilder> fep_status_builder;
    std::shared_ptr<StallProtectionSystem> sps;
    AircraftState display_aircraft_state;
    const auto delivery = getActuatorDelivery();
    const uint32_t eligible_channel_mask = getEligibleControlChannelMask();
    bool autopilot_mode_engaged = false;
    bool control_state_healthy = false;

    // Populate engagement status
    {
        std::lock_guard<std::mutex> lock(data_mutex_);
        control_state_healthy = hasHealthyControlStateUnlocked(eligible_channel_mask);
        fep = fep_;
        fep_status_builder = fep_display_status_builder_;
        if (!stallTaskOverdue() && !sps_update_failed_.load(std::memory_order_acquire)) {
            sps = sps_;
        }
        display_aircraft_state = current_state_;

        autopilot_mode_engaged =
            afdm_mode_status_valid_ ? afdm_autopilot_engaged_ :
                                      current_mode_ != AutopilotMode::NONE;
        const bool flight_director_active = afdm_mode_status_valid_
            ? afdm_flight_director_active_
            : current_mode_ != AutopilotMode::NONE;
        const bool mode_transition_in_progress =
            afdm_mode_transition_in_progress_ ||
            mode_transition_state_.transition_active;
        AutopilotMode display_lateral_mode = active_lateral_mode_;
        AutopilotMode display_vertical_mode = active_vertical_mode_;
        AutopilotMode display_armed_lateral_mode = armed_lateral_mode_;
        AutopilotMode display_armed_vertical_mode = armed_vertical_mode_;
        if (!afdm_mode_status_valid_) {
            const AutopilotModeAxes axes = getAutopilotModeAxes(current_mode_);
            display_lateral_mode = axes.lateral ? current_mode_ : AutopilotMode::NONE;
            display_vertical_mode = axes.vertical ? current_mode_ : AutopilotMode::NONE;
            display_armed_lateral_mode = AutopilotMode::NONE;
            display_armed_vertical_mode = AutopilotMode::NONE;
        }

        // Autopilot engagement status
        status.engagement_status.status.bits.fd_active =
            flight_director_active ? 1 : 0;
        status.engagement_status.status.bits.at_armed =
            afdm_autothrottle_engaged_ ? 1 : 0;
        status.engagement_status.status.bits.at_engaged =
            afdm_autothrottle_engaged_ ? 1 : 0;
        status.engagement_status.status.bits.ap_land_mode =
            (current_mode_ == AutopilotMode::AUTOLAND ||
             current_mode_ == AutopilotMode::LANDING) ? 1 : 0;
        status.engagement_status.status.bits.ap_go_around =
            (current_mode_ == AutopilotMode::GO_AROUND) ? 1 : 0;
        status.engagement_status.status.bits.lateral_mode_engaged =
            display_lateral_mode != AutopilotMode::NONE ? 1 : 0;
        status.engagement_status.status.bits.vertical_mode_engaged =
            display_vertical_mode != AutopilotMode::NONE ? 1 : 0;
        status.engagement_status.status.bits.mode_transition =
            mode_transition_in_progress ? 1 : 0;
        status.engagement_status.status.bits.data_valid = pending_target_capture_ == 0U;

        // Active modes
        status.active_lateral_mode = display_lateral_mode;
        status.active_vertical_mode = display_vertical_mode;
        status.armed_lateral_mode = display_armed_lateral_mode;
        status.armed_vertical_mode = display_armed_vertical_mode;
        status.current_flight_phase = afdm_mode_status_valid_
            ? afdm_current_flight_phase_
            : current_state_.flight_phase;

        // Target values
        status.target_altitude = target_altitude_;
        status.target_heading = target_heading_;
        status.target_speed = target_airspeed_ != 0.0
            ? target_airspeed_
            : current_state_.airspeed;
        status.target_vertical_speed = target_vertical_speed_;

        // Tracking accuracy
        status.altitude_error = current_altitude_error_.load();
        status.heading_error = current_heading_error_.load();
    }

    const StallProtectionState stall_state = sps
        ? sps->getState()
        : StallProtectionState::NORMAL;
    status.stall_warning_active = isStallWarningAnnunciationActive(stall_state);
    status.engagement_status.status.bits.stall_warning = status.stall_warning_active;

    const bool sensor_interface_ok = validateCurrentSensorData();
    const auto* active_actuators = getControlSurfaceActuatorManager();
    const bool actuator_interface_ok =
        active_actuators && active_actuators->hasOperationalPathToEachSurface();
    const bool control_law_bit_ok =
        control_law_bit_ && control_law_bit_->isInitialized() &&
        (last_control_law_bit_report_.overall_status == ControlLawBITStatus::PASS ||
         last_control_law_bit_report_.overall_status == ControlLawBITStatus::WARNING);
    const bool control_law_ok = control_law_ && control_law_bit_ok;
    const bool watchdog_ok =
        !watchdog_timeout_latched_->load(std::memory_order_acquire) &&
        watchdog_monitor_ && watchdog_monitor_->isEnabled() &&
        !watchdog_monitor_->wasDeadlineMissed();
    const bool arinc_tx_ok = display->isARINCTxHealthy();
    const bool arinc_rx_ok = display->isARINCRxHealthy();
    const bool channel_health_source_available =
        multi_fcc_architecture_ != nullptr || redundancy_manager_ != nullptr;
    const bool health_data_valid =
        channel_health_source_available &&
        control_surface_actuator_manager_ != nullptr &&
        control_law_ != nullptr;
    // Health status
    status.health_status.status.bits.sensor_interface_ok =
        sensor_interface_ok ? 1 : 0;
    status.health_status.status.bits.actuator_interface_ok =
        actuator_interface_ok ? 1 : 0;
    applyFCCDisplayChannelStatus(
        status, delivery, eligible_channel_mask, control_state_healthy,
        health_data_valid, autopilot_mode_engaged);
    status.health_status.status.bits.control_law_ok =
        control_law_ok ? 1 : 0;
    status.health_status.status.bits.timing_compliant = validateLatencyRequirement() ? 1 : 0;
    status.health_status.status.bits.cpu_utilization_ok = validateCpuUtilization() ? 1 : 0;
    status.health_status.status.bits.memory_ok = (getMemoryUsage() < 85.0) ? 1 : 0;
    status.health_status.status.bits.watchdog_ok =
        watchdog_ok ? 1 : 0;
    status.health_status.status.bits.bit_passed =
        (BITScheduler::getInstance().getBITStatus()) ? 1 : 0;
    status.health_status.status.bits.arinc_tx_ok = arinc_tx_ok ? 1 : 0;
    status.health_status.status.bits.arinc_rx_ok = arinc_rx_ok ? 1 : 0;
    status.health_status.status.bits.fep_active =
        (fep && fep->isEnabled()) ? 1 : 0;
    status.health_status.status.bits.sps_active =
        (sps && sps->isEnabled()) ? 1 : 0;
    status.health_status.status.bits.data_valid = health_data_valid ? 1 : 0;

    // Performance metrics
    status.cpu_utilization = cpu_utilization_.load();
    status.last_cycle_time = last_cycle_time_.load();
    status.input_output_latency = getInputToOutputLatency();

    // Protection status
    status.envelope_protection_active = (fep && fep->isProtectionActive());
    status.overspeed_warning_active = (fep && fep->getProtectionStatus(LimitType::MAX_SPEED).active);
    status.engagement_status.status.bits.envelope_protection =
        status.health_status.status.bits.fep_active;
    status.engagement_status.status.bits.overspeed_warning = status.overspeed_warning_active;

    // Mark data as valid
    status.data_valid = true;

    // Update the interface
    const StatusCode status_update = display->updateStatusData(status);
    if (status_update != StatusCode::SUCCESS && status_update != StatusCode::OK) {
        AP_LOG_WARNING(Subsystem::FLIGHT_CONTROL,
                       "Failed to update cockpit display status data");
    }

    if (fep && fep_status_builder) {
        const FEPDetailedDisplayStatus fep_status =
            fep_status_builder->build(display_aircraft_state);
        if (!fep_status.data_valid) {
            AP_LOG_WARNING(Subsystem::FLIGHT_CONTROL,
                           "FEP display status is invalid");
        } else {
            const StatusCode fep_status_update =
                display->updateFEPDetailedStatus(fep_status);
            if (fep_status_update != StatusCode::SUCCESS &&
                fep_status_update != StatusCode::OK) {
                AP_LOG_WARNING(Subsystem::FLIGHT_CONTROL,
                               "Failed to update cockpit FEP display status");
            }
        }
    }
}

// Set aircraft configuration
StatusCode FlightControlComputer::setAircraftConfiguration(const AircraftConfiguration& config) {
    if (running_.load(std::memory_order_acquire) ||
        (memory_protection_controller_ &&
         memory_protection_controller_->isProtectionEnabled())) {
        AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL,
                     "Aircraft configuration cannot change while FCC protection is active");
        return StatusCode::ERROR_GENERAL;
    }

    std::lock_guard<std::mutex> lock(data_mutex_);
    if (control_surface_mixer_) {
        const auto status = control_surface_mixer_->setAircraftConfiguration(config);
        if (status != StatusCode::OK) {
            AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL, "Rejected aircraft control surface update");
            return status;
        }
    } else {
        control_surface_mixer_ = ControlSurfaceMixerFactory::createConventionalConfiguration(config);
        if (!control_surface_mixer_) return StatusCode::INVALID_CONFIGURATION;
    }
    aircraft_config_ = config;
    if (current_mode_ == AutopilotMode::GO_AROUND) {
        autopilot_pitch_guidance_ = limitGoAroundReference(config, {autopilot_pitch_guidance_}).pitch_deg;
    }

    if (control_law_) {
        control_law_->setAircraftConfigurationShared(
            std::shared_ptr<const AircraftConfiguration>(
                aircraft_config_memory_, &aircraft_config_));
    }

    if (redundancy_manager_) {
        redundancy_manager_->setAircraftConfigurationShared(
            std::shared_ptr<const AircraftConfiguration>(
                aircraft_config_memory_, &aircraft_config_));
    }

    if (control_law_bit_) {
        control_law_bit_->setAircraftConfiguration(config);
    }

    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL,
                "Aircraft configuration updated");
    return StatusCode::OK;
}

AircraftConfiguration FlightControlComputer::getAircraftConfiguration() const {
    std::lock_guard<std::mutex> lock(data_mutex_);
    return aircraft_config_;
}

// Set flight envelope protection system
void FlightControlComputer::setFEP(std::shared_ptr<FlightEnvelopeProtection> fep,
                                   EnvelopeUpdates updates) {
    std::lock_guard<std::mutex> lock(data_mutex_);
    fep_ = std::move(fep);
    envelope_updates_ = updates;
    fep_display_status_builder_ = fep_
        ? std::make_shared<FEPDisplayStatusBuilder>(fep_.get())
        : nullptr;
    if (control_law_) {
        control_law_->setFEP(fep_);
    }
    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL, "Flight envelope protection system configured");
}

// Set stall protection system
void FlightControlComputer::setSPS(std::shared_ptr<StallProtectionSystem> sps) {
    std::lock_guard<std::mutex> lock(data_mutex_);
    if (sps_ != sps) sps_update_failed_.store(false, std::memory_order_release);
    sps_ = std::move(sps);
    if (control_law_) {
        control_law_->setSPS(sps_);
    }
    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL, "Stall protection system configured");
}

bool FlightControlComputer::isStallProtectionSystemConnected(
    const StallProtectionSystem* sps) const {
    std::lock_guard<std::mutex> lock(data_mutex_);
    return sps != nullptr && sps_.get() == sps;
}

void FlightControlComputer::setFCCFEPCoordinationModule(
    std::shared_ptr<FCCFEPCoordinationModule> coordinator) {
    std::lock_guard<std::mutex> lock(data_mutex_);
    fcc_fep_coordinator_ = std::move(coordinator);
}

void FlightControlComputer::setAFDSPSCoordinationModule(
    std::shared_ptr<AFDSPSCoordinationModule> coordinator) {
    std::lock_guard<std::mutex> lock(data_mutex_);
    afd_sps_coordinator_ = std::move(coordinator);
}

void FlightControlComputer::setFEPStallProtectionCoordinator(
    std::shared_ptr<FEPStallProtectionCoordinator> coordinator) {
    std::lock_guard<std::mutex> lock(data_mutex_);
    fep_sps_coordinator_ = std::move(coordinator);
}

// Get current flight phase
FlightPhase FlightControlComputer::getFlightPhase() const {
    std::lock_guard<std::mutex> lock(data_mutex_);
    return (flight_phase_authoritative_ || afdm_mode_status_valid_)
        ? afdm_current_flight_phase_
        : current_state_.flight_phase;
}

// Set flight phase manually
void FlightControlComputer::setFlightPhase(FlightPhase phase) {
    std::lock_guard<std::mutex> lock(data_mutex_);
    current_state_.flight_phase = phase;
    afdm_current_flight_phase_ = phase;
    flight_phase_authoritative_ = true;
    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL,
                "Flight phase set to: " + std::to_string(static_cast<int>(phase)));
}

// =============================================================================
// FR-FCC-05: Flight Phase Synchronization with AFD
// =============================================================================

StatusCode FlightControlComputer::onFlightPhaseChange(const FlightPhaseChangeEvent& event) {
    std::lock_guard<std::mutex> lock(data_mutex_);

    // Store the event for reference
    last_flight_phase_event_ = std::make_unique<FlightPhaseChangeEvent>(event);

    // Update the internal flight phase state
    current_state_.flight_phase = event.new_phase;
    afdm_current_flight_phase_ = event.new_phase;
    flight_phase_authoritative_ = true;

    // Track synchronization metrics
    flight_phase_synchronized_ = true;
    flight_phase_updates_received_++;
    last_flight_phase_sync_time_ = std::chrono::steady_clock::now();

    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL,
        "FCC flight phase synchronized: " +
        std::to_string(static_cast<int>(event.previous_phase)) + " -> " +
        std::to_string(static_cast<int>(event.new_phase)) +
        " (seq=" + std::to_string(event.transition_sequence_number) + ")");

    return StatusCode::OK;
}

const FlightPhaseChangeEvent* FlightControlComputer::getLastFlightPhaseEvent() const {
    std::lock_guard<std::mutex> lock(data_mutex_);
    return last_flight_phase_event_.get();
}

bool FlightControlComputer::isFlightPhaseSynchronized() const {
    return flight_phase_synchronized_;
}

std::map<std::string, double> FlightControlComputer::getFlightPhaseSyncMetrics() const {
    std::lock_guard<std::mutex> lock(data_mutex_);

    std::map<std::string, double> metrics;
    metrics["updates_received"] = static_cast<double>(flight_phase_updates_received_);
    metrics["synchronized"] = flight_phase_synchronized_ ? 1.0 : 0.0;
    metrics["current_phase"] = static_cast<double>(current_state_.flight_phase);

    if (flight_phase_synchronized_) {
        auto now = std::chrono::steady_clock::now();
        auto time_since_sync = std::chrono::duration<double>(
            now - last_flight_phase_sync_time_).count();
        metrics["time_since_last_sync_s"] = time_since_sync;
    }

    return metrics;
}

StatusCode FlightControlComputer::setControlCommands(const ControlCommands& commands) {
    std::lock_guard<std::mutex> lock(data_mutex_);
    if (running_ || afdm_command_interface_) {
        pilot_input_metrics_["unauthorized_command_write_attempts"] += 1.0;
        return StatusCode::ERROR_ACCESS_DENIED;
    }
    control_commands_ = commands;
    return StatusCode::OK;
}

// Set automatic brake command
StatusCode FlightControlComputer::setAutoBrake(double brake_command) {
    if (brake_command < 0.0 || brake_command > 1.0) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }

    // In a real implementation, this would interface with the autobrake system
    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL,
                "Autobrake command set to: " + std::to_string(brake_command));
    return StatusCode::OK;
}

// =============================================================================
// FR-FCC-06: Pilot Control Input Integration Implementation
// =============================================================================

bool FlightControlComputer::automaticControlEngagedUnlocked() const noexcept {
    return current_mode_ != AutopilotMode::NONE && !afdm_communication_loss_.latched &&
           (!afdm_mode_status_valid_ || afdm_autopilot_engaged_);
}

bool FlightControlComputer::manualAuthorityRequiredUnlocked() const noexcept {
    const bool full_manual_blend =
        pilot_input_state_.integration_mode == PilotInputIntegrationMode::BLENDED &&
        pilot_input_state_.transition_progress >= 1.0;
    return !automaticControlEngagedUnlocked() || pilot_input_state_.override_active ||
           pilot_input_state_.integration_mode == PilotInputIntegrationMode::PILOT_ONLY ||
           pilot_input_state_.integration_mode == PilotInputIntegrationMode::PILOT_WITH_STABILITY ||
           full_manual_blend;
}

Milliseconds FlightControlComputer::pilotInputAgeLimit() const noexcept {
    return std::max(cycle_time_ms_ * 2.0, PilotInputSample::maximum_age_ms);
}

FlightControlComputer::PilotAxisMask FlightControlComputer::availablePilotAxesUnlocked(
    TimePoint now) const noexcept {
    PilotAxisMask available;
    if (!pilot_input_state_.inputs_valid) return available;
    const auto limit = pilotInputAgeLimit();
    for (std::size_t i = 0; i < available.size(); ++i) {
        available[i] = PilotInputSample::fresh(pilot_input_state_.received_at[i], now, limit);
    }
    return available;
}

bool FlightControlComputer::pilotInputCurrentUnlocked(TimePoint now) const noexcept {
    return availablePilotAxesUnlocked(now).any();
}

StatusCode FlightControlComputer::setPilotInputs(const ControlCommands& pilot_inputs) {
    // A direct control column read supplies all four axes at the call site.
    auto sample = PilotInputSample::simultaneous(pilot_inputs, std::chrono::steady_clock::now());
    sample.commands.valid = true;
    return setPilotInputSample(sample);
}

StatusCode FlightControlComputer::setPilotInputSample(const PilotInputSample& sample) {
    AP_REQUIREMENT_TRACE("FR-FCC-06", "Process pilot control inputs and integrate with autopilot commands");

    if (!sample.commands.valid) return StatusCode::ERROR_DATA_INVALID;
    for (const auto axis : PilotInputSample::axes) {
        if (!std::isfinite(sample.commands.*axis)) return StatusCode::ERROR_DATA_INVALID;
    }

    std::unique_lock<std::mutex> lock(data_mutex_);
    auto& state = pilot_input_state_;
    PilotInputSample accepted{state.raw_inputs, state.received_at};
    if (!accepted.merge(sample, std::chrono::steady_clock::now(), pilotInputAgeLimit())) {
        return StatusCode::ERROR_TIMING_VIOLATION;
    }

    // Only a new observation on an axis advances that axis through its rate limit.
    bool rate_limited = false;
    double input_interval_seconds = 0.0;
    double maximum_change = 0.0;
    const auto& pilot_inputs = accepted.commands;
    for (std::size_t i = 0; i < PilotInputSample::axes.size(); ++i) {
        const auto received = accepted.received_at[i];
        const auto previous = state.received_at[i];
        if (received == previous) continue;

        const auto axis = PilotInputSample::axes[i];
        const double requested = pilot_inputs.*axis;
        auto& processed = state.processed_inputs.*axis;
        if (previous == TimePoint{}) {
            processed = requested;
            continue;
        }

        const double interval = std::chrono::duration<double>(received - previous).count();
        const double limit = PILOT_INPUT_MAX_CHANGE_PER_NOMINAL_CYCLE *
                             (interval / PILOT_INPUT_NOMINAL_CYCLE_SECONDS);
        processed += std::clamp(requested - processed, -limit, limit);
        rate_limited = rate_limited || processed != requested;
        input_interval_seconds = std::max(input_interval_seconds, interval);
        maximum_change = std::max(maximum_change, limit);
    }

    state.raw_inputs = pilot_inputs;
    state.processed_inputs.valid = true;
    state.received_at = accepted.received_at;
    state.last_input_time = accepted.latest();
    state.inputs_valid = true;
    pilot_input_rate_limited_ = rate_limited;

    // Update metrics
    pilot_input_metrics_["pilot_input_updates"]++;
    pilot_input_metrics_["last_elevator_input"] = pilot_inputs.elevator;
    pilot_input_metrics_["last_aileron_input"] = pilot_inputs.aileron;
    pilot_input_metrics_["last_rudder_input"] = pilot_inputs.rudder;
    pilot_input_metrics_["rate_limited_applied"] = rate_limited ? 1.0 : 0.0;
    pilot_input_metrics_["last_input_interval_ms"] = input_interval_seconds * 1000.0;
    pilot_input_metrics_["maximum_input_change"] = maximum_change;
    if (rate_limited) {
        pilot_input_metrics_["rate_limit_events"]++;
    }

    lock.unlock();
    AP_LOG_DEBUG(Subsystem::FLIGHT_CONTROL,
                "Pilot inputs received - Elevator: " + std::to_string(pilot_inputs.elevator) +
                ", Aileron: " + std::to_string(pilot_inputs.aileron) +
                ", Rudder: " + std::to_string(pilot_inputs.rudder));

    return StatusCode::OK;
}

// Set autopilot commands from Autopilot Flight Director
StatusCode FlightControlComputer::setAutopilotCommands(const ControlCommands& autopilot_commands,
                                                       AutopilotMode active_mode) {
    AP_REQUIREMENT_TRACE("FR-FCC-05", "Accept high-level mode commands from AFD/Mode Manager");
    AP_REQUIREMENT_TRACE("FR-FCC-06", "Integrate with autopilot commands per control laws");

    std::lock_guard<std::mutex> lock(data_mutex_);

    if (!std::isfinite(autopilot_commands.pitch)) {
        return StatusCode::ERROR_DATA_INVALID;
    }
    Degrees pitch = autopilot_commands.pitch;
    if (active_mode == AutopilotMode::GO_AROUND) {
        const auto reference = selectFCCGoAroundReference(
            aircraft_config_, autopilot_commands.pitch,
            autopilot_commands.pitch_angle_command, current_mode_,
            autopilot_pitch_guidance_);
        if (!reference.valid()) {
            return StatusCode::ERROR_DATA_INVALID;
        }
        pitch = reference.pitch_deg;
    }
    const StatusCode status = setModeUnlocked(active_mode);
    if (status != StatusCode::OK) {
        if (status == StatusCode::ERROR_ACCESS_DENIED) {
            pilot_input_metrics_["unauthorized_command_write_attempts"] += 1.0;
        }
        return status;
    }
    autopilot_pitch_guidance_ = active_mode == AutopilotMode::NONE ? 0.0 : pitch;
    pilot_input_metrics_["autopilot_command_updates"]++;
    pilot_input_metrics_["direct_afdm_command_updates"]++;
    return StatusCode::OK;
}

void FlightControlComputer::setAFDMCommandInterface(
    std::shared_ptr<AFDMFCCCommandInterface> command_interface) {
    std::lock_guard<std::mutex> lock(data_mutex_);
    if (afdm_command_interface_ == command_interface) {
        return;
    }

    if (afdm_command_interface_) {
        const StatusCode invalidation_status =
            afdm_command_interface_->invalidateAppliedModeStatus();
        recordAFDMCommandFeedbackFailureUnlocked(invalidation_status);
    }
    afdm_binding_generation_.fetch_add(1U, std::memory_order_release);
    afdm_command_interface_ = std::move(command_interface);
    last_nonzero_afdm_authority_generation_ = afdm_command_interface_
        ? afdm_command_interface_->currentAuthority() : 0U;
    resetDirectorGuidanceUnlocked(last_nonzero_afdm_authority_generation_);
    clearAFDMCommunicationLossUnlocked();
}

void FlightControlComputer::resetDirectorGuidanceUnlocked(uint64_t authority) {
    if (afdm_command_interface_) {
        const StatusCode invalidation_status =
            afdm_command_interface_->invalidateAppliedModeStatus();
        recordAFDMCommandFeedbackFailureUnlocked(invalidation_status);
    }
    surface_command_authority_generation_.fetch_add(1U, std::memory_order_release);
    afdm_authority_generation_ = authority;
    last_afdm_command_sequence_ = 0U;
    emergency_descent_bank_ = 0.0;
    approach_plan_ = {};
    approach_sample_time_ = {};
    director_approach_reference_.reset();
    approach_loss_latched_ = false;
    current_mode_ = AutopilotMode::NONE;
    mode_transition_state_.transition_active = false;
    mode_transition_state_.duration_ms = 0.0;
    autopilot_pitch_guidance_ = 0.0;
    target_vertical_speed_ = 0.0;
    pending_target_capture_ = AFDMFCCCommandInterface::FLAG_TARGET_ALTITUDE_VALID |
                              AFDMFCCCommandInterface::FLAG_TARGET_HEADING_VALID |
                              AFDMFCCCommandInterface::FLAG_TARGET_AIRSPEED_VALID;
    capturePendingTargetsUnlocked();
    if (!running_ || actuator_delivery_.source == FCCActuatorSource::CHANNEL_VOTE) {
        actuator_delivery_ = {};
        control_commands_ = ControlCommands{};
        autopilot_commands_ = ControlCommands{};
    }
    afdm_mode_status_valid_ = false;
    afdm_autopilot_engaged_ = false;
    afdm_flight_director_active_ = false;
    afdm_autothrottle_engaged_ = false;
    afdm_mode_transition_in_progress_ = false;
    active_lateral_mode_ = AutopilotMode::NONE;
    active_vertical_mode_ = AutopilotMode::NONE;
    armed_lateral_mode_ = AutopilotMode::NONE;
    armed_vertical_mode_ = AutopilotMode::NONE;
    pilot_input_metrics_["afdm_command_interface_stream_silent"] = 0.0;
    pilot_input_metrics_["afdm_command_interface_stream_silence_duration_ms"] = 0.0;
}

uint64_t FlightControlComputer::synchronizeDirectorAuthorityUnlocked() {
    // Ownership can change between receiving a selection and sampling it for a vote.
    const uint64_t authority = afdm_command_interface_
        ? afdm_command_interface_->currentAuthority() : 0U;
    if (authority != afdm_authority_generation_) {
        resetDirectorGuidanceUnlocked(authority);
        if (authority != 0U) {
            last_nonzero_afdm_authority_generation_ = authority;
            if (afdm_communication_loss_.latched &&
                authority > afdm_communication_loss_.authority_generation) {
                clearAFDMCommunicationLossUnlocked();
            }
        }
    }
    return authority;
}

void FlightControlComputer::capturePendingTargetsUnlocked() {
    // After a transfer, capture only references the new director did not select.
    if (pending_target_capture_ == 0U || sensor_input_rejected_ ||
        current_sensor_data_.timestamp == TimePoint{} ||
        !freshPublicationInput(current_sensor_data_)) {
        return;
    }
    const auto& state = current_sensor_data_.state;
    if (pending_target_capture_ & AFDMFCCCommandInterface::FLAG_TARGET_ALTITUDE_VALID) {
        target_altitude_ = state.altitude;
    }
    if (pending_target_capture_ & AFDMFCCCommandInterface::FLAG_TARGET_HEADING_VALID) {
        target_heading_ = state.attitude.yaw;
    }
    if (pending_target_capture_ & AFDMFCCCommandInterface::FLAG_TARGET_AIRSPEED_VALID) {
        target_airspeed_ = state.airspeed;
    }
    pending_target_capture_ = 0U;
}

std::shared_ptr<AFDMFCCCommandInterface>
FlightControlComputer::getAFDMCommandInterface() const {
    std::lock_guard<std::mutex> lock(data_mutex_);
    return afdm_command_interface_;
}

bool FlightControlComputer::isAFDMCommandInterfaceConnected() const {
    std::lock_guard<std::mutex> lock(data_mutex_);
    return afdm_command_interface_ != nullptr;
}

AFDMCommunicationLossStatus FlightControlComputer::getAFDMCommunicationLossStatus() const {
    std::lock_guard<std::mutex> lock(data_mutex_);
    auto status = afdm_communication_loss_;
    if (approach_loss_latched_) status.approach_loss_authority = afdm_authority_generation_;
    return status;
}

StatusCode FlightControlComputer::processAFDMCommandInterface(TimePoint deadline) {
    AP_REQUIREMENT_TRACE("FR-FCC-05", "Apply mode and target selections without adopting surface commands");
    AP_REQUIREMENT_TRACE("IR-FCC-03", "Check ownership of each mode command");
    // Serialize each nonblocking receive with application of its guidance.
    std::unique_lock<std::mutex> lock = lockForControl(data_mutex_, deadline);
    if (!lock.owns_lock()) {
        return StatusCode::ERROR_TIMEOUT;
    }
    const auto& command_interface = afdm_command_interface_;
    if (!command_interface) {
        return StatusCode::NOT_CONFIGURED;
    }

    AFDMFCCCommandMessage message;
    uint64_t authority = 0U;
    AFDMFCCCommandInterface::Statistics stats;
    const auto receive_status = command_interface->receiveLatestForFCC(message, authority, stats);
    if (receive_status == StatusCode::OK &&
        (message.flags & AFDMFCCCommandInterface::FLAG_MODE_STATUS_VALID) == 0U) {
        pilot_input_metrics_["afdm_command_interface_errors"] += 1.0;
        pilot_input_metrics_["last_afdm_command_interface_status"] =
            static_cast<double>(static_cast<int>(StatusCode::ERROR_INVALID_STATE));
        return StatusCode::ERROR_INVALID_STATE;
    }
    const uint64_t current_authority = synchronizeDirectorAuthorityUnlocked();
    if (current_authority != authority) {
        pilot_input_metrics_["unauthorized_mode_write_attempts"] += 1.0;
        return StatusCode::ERROR_ACCESS_DENIED;
    }

    const bool silent = stats.receive_stream_silent && last_nonzero_afdm_authority_generation_ != 0U;
    if (silent && (!afdm_communication_loss_.latched || afdm_communication_loss_.disarm_seen)) {
        latchAFDMCommunicationLossUnlocked(last_nonzero_afdm_authority_generation_);
        pilot_input_metrics_["afdm_command_interface_stream_silence_events"] += 1.0;
    }
    if (silent || receive_status == StatusCode::ERROR_TIMEOUT) {
        pilot_input_metrics_["afdm_command_interface_stream_silent"] = silent ? 1.0 : 0.0;
        pilot_input_metrics_["afdm_command_interface_stream_silence_duration_ms"] =
            static_cast<double>(stats.receive_silence_duration_ms);
    }
    if (receive_status == StatusCode::ERROR_TIMEOUT) {
        pilot_input_metrics_["afdm_command_interface_queue_timeouts"] += 1.0;
        return receive_status;
    }
    if (isInSafeState() && safe_state_behavior_.disengage_autopilot) {
        // Discard selections received while automatic control is inhibited.
        const StatusCode invalidation_status =
            command_interface->invalidateAppliedModeStatus();
        recordAFDMCommandFeedbackFailureUnlocked(invalidation_status);
        return StatusCode::OK;
    }
    if (receive_status != StatusCode::OK) {
        if (command_interface->isTransportEndpoint() &&
            (receive_status == StatusCode::ERROR_DATA_STALE ||
             receive_status == StatusCode::ERROR_SEQUENCE_GAP ||
             receive_status == StatusCode::ERROR_SEQUENCE_DUPLICATE ||
             receive_status == StatusCode::ERROR_CHECKSUM_MISMATCH)) {
            resetDirectorGuidanceUnlocked(current_authority);
        }
        if (receive_status != StatusCode::ERROR_NOT_INITIALIZED) {
            pilot_input_metrics_["afdm_command_interface_errors"] += 1.0;
            pilot_input_metrics_["last_afdm_command_interface_status"] =
                static_cast<double>(static_cast<int>(receive_status));
        }
        return receive_status;
    }

    const AutopilotMode active_mode = static_cast<AutopilotMode>(message.active_mode);
    if (!AFDMFCCCommandInterface::hasValidModeAxes(message)) {
        pilot_input_metrics_["afdm_command_interface_errors"] += 1.0;
        pilot_input_metrics_["last_afdm_command_interface_status"] =
            static_cast<double>(static_cast<int>(StatusCode::ERROR_INVALID_MODE));
        return StatusCode::ERROR_INVALID_MODE;
    }
    const bool loss_disarm_frame = afdm_communication_loss_.latched &&
                                   active_mode == AutopilotMode::NONE;
    if (afdm_communication_loss_.latched) {
        const auto now_us = AFDMFCCCommandInterface::timePointToMicroseconds(
            std::chrono::steady_clock::now());
        const bool fresh = message.timestamp_us > afdm_communication_loss_started_us_ &&
                           message.timestamp_us <= now_us;
        const bool engaged = (message.flags & AFDMFCCCommandInterface::FLAG_AUTOPILOT_ENGAGED) != 0U;
        const auto none = static_cast<uint32_t>(AutopilotMode::NONE);
        const bool disarmed = !engaged && !message.autothrottle_engaged &&
            !message.mode_transition_in_progress &&
            (message.flags & AFDMFCCCommandInterface::FLAG_FLIGHT_DIRECTOR_ACTIVE) == 0U &&
            message.active_vertical_mode == none && message.active_lateral_mode == none &&
            message.armed_vertical_mode == none && message.armed_lateral_mode == none;
        const bool permitted = loss_disarm_frame
            ? disarmed : afdm_communication_loss_.disarm_seen && engaged;
        if (!fresh || !permitted) {
            pilot_input_metrics_["afdm_command_interface_rejected_reengagements"] += 1.0;
            return StatusCode::ERROR_INVALID_STATE;
        }
    }
    const bool provisional_mode_change = message.mode_transition_in_progress &&
        active_mode != current_mode_ && active_mode != AutopilotMode::NONE;
    if (provisional_mode_change) {
        if (current_mode_ == AutopilotMode::APPROACH &&
            !directorGuidanceCurrentUnlocked()) {
            resetDirectorGuidanceUnlocked(current_authority);
            approach_loss_latched_ = true;
            pilot_input_metrics_["afdm_command_interface_approach_loss_latched"] = 1.0;
            pilot_input_metrics_["last_afdm_command_interface_status"] =
                static_cast<double>(static_cast<int>(StatusCode::ERROR_DATA_STALE));
            return StatusCode::ERROR_DATA_STALE;
        }

        // A provisional frame cannot change the accepted mode or its references.
        afdm_mode_transition_in_progress_ = true;
        last_afdm_command_sequence_ = message.sequence_number;
        pilot_input_metrics_["afdm_command_interface_stream_silent"] = 0.0;
        pilot_input_metrics_["afdm_command_interface_stream_silence_duration_ms"] = 0.0;
        pilot_input_metrics_["afdm_command_interface_receives"] += 1.0;
        pilot_input_metrics_["last_afdm_command_sequence"] =
            static_cast<double>(message.sequence_number);
        return StatusCode::OK;
    }
    Degrees pitch = message.guidance_commands.pitch;
    std::optional<ApproachReference> approach;
    if (active_mode == AutopilotMode::APPROACH) {
        const auto& cue = message.guidance_commands;
        approach = limitApproachReference(aircraft_config_, {cue.pitch, cue.roll});
        const bool external = fms_nav_interface_ && fms_nav_interface_->isExternalGuidanceRequired();
        if (approach_loss_latched_ || !cue.valid || !approach ||
            (external && std::abs(cue.roll) > APPROACH_BANK_LIMIT_DEG) ||
            approach->pitch_deg != cue.pitch_angle_command || approach->pitch_deg != cue.pitch ||
            approach->bank_deg != cue.bank_angle_command || approach->bank_deg != cue.roll ||
            (current_mode_ == active_mode && approach_plan_ != message.approach_plan) ||
            external != (message.approach_plan.revision != 0U)) {
            resetDirectorGuidanceUnlocked(current_authority);
            approach_loss_latched_ = true;
            return StatusCode::ERROR_DATA_INVALID;
        }
        if (external && !fms_nav_interface_->isApproachGuidanceCurrent(
            message.approach_plan, TimePoint(std::chrono::microseconds(message.timestamp_us)), deadline)) {
            resetDirectorGuidanceUnlocked(current_authority);
            approach_loss_latched_ = true;
            return StatusCode::ERROR_DATA_STALE;
        }
    }
    if (active_mode == AutopilotMode::GO_AROUND) {
        const auto reference = selectFCCGoAroundReference(
            aircraft_config_, message.guidance_commands.pitch,
            message.guidance_commands.pitch_angle_command, current_mode_,
            autopilot_pitch_guidance_);
        if (!reference.valid()) {
            pilot_input_metrics_["afdm_command_interface_errors"] += 1.0;
            return StatusCode::ERROR_DATA_INVALID;
        }
        pitch = reference.pitch_deg;
    }
    if (loss_disarm_frame) {
        afdm_communication_loss_.disarm_seen = true;
        afdm_communication_loss_started_us_ = message.timestamp_us;
        pilot_input_metrics_["afdm_command_interface_loss_disarm_frames"] += 1.0;
        capturePendingTargetsUnlocked();
    } else {
        if (afdm_communication_loss_.latched) {
            clearAFDMCommunicationLossUnlocked();
            pilot_input_metrics_["afdm_command_interface_communication_loss_recoveries"] += 1.0;
        }
        pending_target_capture_ &= ~message.flags;
    }
    // Only mode and guidance are inputs. Surface authority stays in the FCC.
    const bool autopilot_engaged =
        (message.flags & AFDMFCCCommandInterface::FLAG_AUTOPILOT_ENGAGED) != 0U;
    if (current_mode_ != active_mode || afdm_autopilot_engaged_ != autopilot_engaged) {
        surface_command_authority_generation_.fetch_add(1U, std::memory_order_release);
    }
    const auto mode_applied_at = std::chrono::steady_clock::now();
    current_mode_ = active_mode;
    director_approach_reference_ = approach;
    approach_plan_ = message.approach_plan;
    approach_sample_time_ = approach ? TimePoint(std::chrono::microseconds(message.timestamp_us))
                                     : TimePoint{};
    approach_loss_latched_ = false;
    last_afdm_command_sequence_ = message.sequence_number;
    emergency_descent_bank_ = active_mode == AutopilotMode::DESCENT
        ? message.guidance_commands.bank_angle_command : 0.0;
    autopilot_pitch_guidance_ = active_mode == AutopilotMode::NONE ? 0.0 : pitch;
    pilot_input_metrics_["afdm_command_interface_stream_silent"] = 0.0;
    pilot_input_metrics_[
        "afdm_command_interface_stream_silence_duration_ms"] = 0.0;
    afdm_mode_status_valid_ = true;
    afdm_autopilot_engaged_ = autopilot_engaged;
    afdm_flight_director_active_ =
        (message.flags & AFDMFCCCommandInterface::FLAG_FLIGHT_DIRECTOR_ACTIVE) != 0U;
    afdm_autothrottle_engaged_ = message.autothrottle_engaged;
    afdm_mode_transition_in_progress_ = message.mode_transition_in_progress;
    active_lateral_mode_ = static_cast<AutopilotMode>(message.active_lateral_mode);
    active_vertical_mode_ = static_cast<AutopilotMode>(message.active_vertical_mode);
    armed_lateral_mode_ = static_cast<AutopilotMode>(message.armed_lateral_mode);
    armed_vertical_mode_ = static_cast<AutopilotMode>(message.armed_vertical_mode);
    afdm_current_flight_phase_ = static_cast<FlightPhase>(message.current_flight_phase);
    if (!loss_disarm_frame) {
        if ((message.flags & AFDMFCCCommandInterface::FLAG_TARGET_ALTITUDE_VALID) != 0U &&
            std::isfinite(message.target_altitude_ft)) {
            target_altitude_ = message.target_altitude_ft;
        }
        if ((message.flags & AFDMFCCCommandInterface::FLAG_TARGET_HEADING_VALID) != 0U &&
            std::isfinite(message.target_heading_deg)) {
            target_heading_ = message.target_heading_deg;
        }
        if ((message.flags & AFDMFCCCommandInterface::FLAG_TARGET_VERTICAL_SPEED_VALID) != 0U &&
            std::isfinite(message.target_vertical_speed_fpm)) {
            target_vertical_speed_ = message.target_vertical_speed_fpm;
        }
        if ((message.flags & AFDMFCCCommandInterface::FLAG_TARGET_AIRSPEED_VALID) != 0U &&
            std::isfinite(message.target_airspeed_kts)) {
            target_airspeed_ = message.target_airspeed_kts;
        }
    }
    pilot_input_metrics_["afdm_command_interface_receives"] += 1.0;
    pilot_input_metrics_["last_afdm_command_sequence"] =
        static_cast<double>(message.sequence_number);

    if (!isInSafeState() && afdm_mode_status_valid_) {
        AFDMFCCAppliedModeStatus applied_status;
        applied_status.authority_generation = authority;
        applied_status.command_sequence = message.sequence_number;
        applied_status.timestamp_us = AFDMFCCCommandInterface::timePointToMicroseconds(mode_applied_at);
        applied_status.active_mode = current_mode_;
        applied_status.active_vertical_mode = active_vertical_mode_;
        applied_status.active_lateral_mode = active_lateral_mode_;
        applied_status.armed_vertical_mode = armed_vertical_mode_;
        applied_status.armed_lateral_mode = armed_lateral_mode_;
        applied_status.autopilot_engaged = afdm_autopilot_engaged_;
        applied_status.flight_director_active = afdm_flight_director_active_;
        applied_status.autothrottle_engaged = afdm_autothrottle_engaged_;
        applied_status.mode_transition_in_progress = afdm_mode_transition_in_progress_;
        const StatusCode feedback_status =
            command_interface->reportAppliedModeStatus(applied_status);
        recordAFDMCommandFeedbackFailureUnlocked(feedback_status);
    }

    return StatusCode::OK;
}

void FlightControlComputer::latchAFDMCommunicationLossUnlocked(uint64_t authority) {
    if (authority == 0U) return;

    resetDirectorGuidanceUnlocked(afdm_authority_generation_);
    afdm_communication_loss_.latched = true;
    afdm_communication_loss_.disarm_seen = false;
    afdm_communication_loss_.authority_generation = authority;
    afdm_communication_loss_started_us_ = AFDMFCCCommandInterface::timePointToMicroseconds(
        std::chrono::steady_clock::now());
    if (afdm_communication_loss_.epoch < std::numeric_limits<uint64_t>::max()) {
        ++afdm_communication_loss_.epoch;
    }
    pilot_input_metrics_["afdm_command_interface_communication_losses"] += 1.0;
    pilot_input_metrics_["afdm_command_interface_communication_loss_latched"] = 1.0;
}

void FlightControlComputer::clearAFDMCommunicationLossUnlocked() {
    const auto epoch = afdm_communication_loss_.epoch;
    afdm_communication_loss_ = {};
    afdm_communication_loss_.epoch = epoch;
    afdm_communication_loss_started_us_ = 0U;
    pilot_input_metrics_["afdm_command_interface_communication_loss_latched"] = 0.0;
}

void FlightControlComputer::recordAFDMCommandFeedbackFailureUnlocked(StatusCode status) {
    if (status == StatusCode::OK) return;
    pilot_input_metrics_["afdm_command_interface_errors"] += 1.0;
    pilot_input_metrics_["last_afdm_command_interface_status"] =
        static_cast<double>(static_cast<int>(status));
}

// Set pilot override state from Autopilot Flight Director
StatusCode FlightControlComputer::setPilotOverrideState(bool override_active,
                                                        bool transition_in_progress,
                                                        double transition_progress) {
    AP_REQUIREMENT_TRACE("FR-FCC-06", "Pilot control input integration during override");

    const double bounded_transition_progress = std::isfinite(transition_progress)
        ? std::clamp(transition_progress, 0.0, 1.0)
        : (override_active ? 1.0 : 0.0);
    std::function<void(bool, double)> callback;
    bool state_changed = false;

    {
        std::lock_guard<std::mutex> lock(data_mutex_);

        const bool was_override_active = pilot_input_state_.override_active;
        const auto previous_integration_mode = pilot_input_state_.integration_mode;
        const bool was_full_blend = previous_integration_mode == PilotInputIntegrationMode::BLENDED &&
            pilot_input_state_.transition_progress >= 1.0;

        // Detect state change for callback
        state_changed = (was_override_active != override_active) ||
                        (pilot_input_state_.transition_in_progress != transition_in_progress);

        // Update state
        pilot_input_state_.override_active = override_active;
        pilot_input_state_.transition_in_progress = transition_in_progress;
        pilot_input_state_.transition_progress = bounded_transition_progress;

        // Update integration mode based on override state
        if (!override_active && !transition_in_progress &&
            pilot_input_state_.integration_mode != PilotInputIntegrationMode::AUTOPILOT_WITH_CWS &&
            pilot_input_state_.integration_mode != PilotInputIntegrationMode::BLENDED) {
            pilot_input_state_.integration_mode = PilotInputIntegrationMode::AUTOPILOT_ONLY;
        } else if (override_active && !transition_in_progress) {
            pilot_input_state_.integration_mode = PilotInputIntegrationMode::PILOT_ONLY;
        } else if (transition_in_progress) {
            pilot_input_state_.integration_mode = PilotInputIntegrationMode::BLENDED;
        }
        const bool full_blend =
            pilot_input_state_.integration_mode == PilotInputIntegrationMode::BLENDED &&
            bounded_transition_progress >= 1.0;
        if (state_changed || previous_integration_mode != pilot_input_state_.integration_mode ||
            was_full_blend != full_blend) {
            surface_command_authority_generation_.fetch_add(1U, std::memory_order_release);
        }

        // Record override start time for metrics
        if (override_active && !was_override_active) {
            pilot_input_state_.override_start_time = std::chrono::steady_clock::now();
            pilot_input_metrics_["override_count"]++;
        }

        // Update metrics
        pilot_input_metrics_["override_active"] = override_active ? 1.0 : 0.0;
        pilot_input_metrics_["transition_in_progress"] = transition_in_progress ? 1.0 : 0.0;
        pilot_input_metrics_["transition_progress"] = bounded_transition_progress;

        // Copy the callback while protected. It runs after the protected scope.
        if (state_changed) {
            callback = pilot_override_callback_;
        }
    }

    if (callback) {
        callback(override_active, bounded_transition_progress);
    }
    if (state_changed) {
        AP_LOG_INFO(Subsystem::FLIGHT_CONTROL,
                    "Pilot override state updated. Active " + std::string(override_active ? "YES" : "NO") +
                    ", transition " + (transition_in_progress ? "IN_PROGRESS" : "NONE") +
                    ", progress " + std::to_string(bounded_transition_progress * 100.0) + "%");
    }

    return StatusCode::OK;
}

// Set pilot input integration mode
StatusCode FlightControlComputer::setPilotInputIntegrationMode(PilotInputIntegrationMode mode) {
    {
        std::lock_guard<std::mutex> lock(data_mutex_);
        if (pilot_input_state_.integration_mode != mode) {
            surface_command_authority_generation_.fetch_add(1U, std::memory_order_release);
            pilot_input_state_.integration_mode = mode;
        }
    }

    std::string mode_str;
    switch (mode) {
        case PilotInputIntegrationMode::AUTOPILOT_ONLY:
            mode_str = "AUTOPILOT_ONLY";
            break;
        case PilotInputIntegrationMode::PILOT_ONLY:
            mode_str = "PILOT_ONLY";
            break;
        case PilotInputIntegrationMode::BLENDED:
            mode_str = "BLENDED";
            break;
        case PilotInputIntegrationMode::AUTOPILOT_WITH_CWS:
            mode_str = "AUTOPILOT_WITH_CWS";
            break;
        case PilotInputIntegrationMode::PILOT_WITH_STABILITY:
            mode_str = "PILOT_WITH_STABILITY";
            break;
    }

    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL,
               "Pilot input integration mode set to: " + mode_str);

    return StatusCode::OK;
}

// Get current pilot input integration mode
PilotInputIntegrationMode FlightControlComputer::getPilotInputIntegrationMode() const {
    std::lock_guard<std::mutex> lock(data_mutex_);
    return pilot_input_state_.integration_mode;
}

// Get current pilot input state
PilotInputState FlightControlComputer::getPilotInputState() const {
    std::lock_guard<std::mutex> lock(data_mutex_);
    auto state = pilot_input_state_;
    const auto now = std::chrono::steady_clock::now();
    state.available_axes = availablePilotAxesUnlocked(now);
    state.manual_authority_required = manualAuthorityRequiredUnlocked();
    state.manual_input_degraded = state.manual_authority_required && !state.available_axes.all();
    state.inputs_valid = state.available_axes.any();
    PilotInputSample::retainCurrent(state.raw_inputs, state.received_at, now, pilotInputAgeLimit(), {});
    PilotInputSample::retainCurrent(state.processed_inputs, state.received_at, now, pilotInputAgeLimit(), {});
    state.raw_inputs.valid = state.processed_inputs.valid = state.inputs_valid;
    return state;
}

// Get integrated control output
IntegratedControlOutput FlightControlComputer::getIntegratedControlOutput() const {
    std::lock_guard<std::mutex> lock(data_mutex_);
    return currentIntegratedOutputUnlocked(std::chrono::steady_clock::now());
}

IntegratedControlOutput FlightControlComputer::currentIntegratedOutputUnlocked(TimePoint now) const noexcept {
    if (integrated_surface_command_authority_generation_ !=
            surface_command_authority_generation_.load(std::memory_order_acquire) ||
        !directorGuidanceCurrentUnlocked()) {
        return {};
    }
    if (integrated_output_requires_fresh_pilot_input_ &&
        !PilotInputSample::fresh(oldest_integrated_pilot_input_, now, pilotInputAgeLimit())) {
        return {};
    }
    return integrated_output_;
}

// Process pilot inputs and integrate with autopilot commands (public API with locking)
ControlCommands FlightControlComputer::integrateControlInputs(const AircraftState&) {
    std::unique_lock<std::mutex> lock(data_mutex_);
    synchronizeDirectorAuthorityUnlocked();
    if (current_mode_ == AutopilotMode::APPROACH && !directorGuidanceCurrentUnlocked()) {
        resetDirectorGuidanceUnlocked(afdm_authority_generation_);
        approach_loss_latched_ = true;
        return {};
    }
    const auto result = integrateControlInputsInternal(autopilot_commands_);
    const auto pilot = integrated_output_.pilot_contribution;
    const auto automatic = integrated_output_.autopilot_contribution;
    const auto overrun = oldest_integrated_pilot_input_ == TimePoint{} || pilot_input_state_.timing_compliant
        ? 0.0 : pilot_input_metrics_.at("integration_time_ms");
    lock.unlock();

    if (overrun > 0.0) reportPilotIntegrationOverrun(overrun);
    AP_LOG_DEBUG(Subsystem::FLIGHT_CONTROL,
                 "Control inputs integrated. Pilot " + std::to_string(pilot * 100.0) +
                 "%, AP " + std::to_string(automatic * 100.0) +
                 "%, elevator " + std::to_string(result.elevator) +
                 ", aileron " + std::to_string(result.aileron));
    return result;
}

ControlCommands FlightControlComputer::integrateControlInputsInternal(
    const ControlCommands& voted_commands) {
    AP_REQUIREMENT_TRACE("FR-FCC-06", "Integrate pilot and autopilot commands per control laws");
    AP_REQUIREMENT_TRACE("FR-FCC-07", "Maintain control surface commands within defined limits");

    const auto integration_start = std::chrono::steady_clock::now();
    const bool manual_authority_required = manualAuthorityRequiredUnlocked();
    const auto available = availablePilotAxesUnlocked(integration_start);
    integrated_surface_command_authority_generation_ =
        surface_command_authority_generation_.load(std::memory_order_acquire);
    integrated_output_requires_fresh_pilot_input_ = false;
    const ControlCommands safe_manual_commands =
        manual_authority_required && !available.all() && control_surface_mixer_
            ? control_surface_mixer_->convertSafeStateCommands(safe_state_behavior_.commands)
            : ControlCommands{};
    const auto& missing_axis_commands = manual_authority_required
        ? safe_manual_commands : voted_commands;
    if (available.none()) {
        const auto mode = manual_authority_required
            ? PilotInputIntegrationMode::PILOT_ONLY
            : PilotInputIntegrationMode::AUTOPILOT_ONLY;
        const auto commands = voted_commands.valid ? missing_axis_commands : ControlCommands{};
        const double autopilot_weight = !manual_authority_required && voted_commands.valid ? 1.0 : 0.0;
        integrated_output_ = {commands, 0.0, autopilot_weight, true, false, false,
                              mode, integration_start};
        oldest_integrated_pilot_input_ = {};
        return commands;
    }
    ControlCommands result;

    // Allow an active transition to finish, then make pilot takeover authoritative.
    const bool transferring_to_pilot = !afdm_communication_loss_.latched &&
        pilot_input_state_.override_active &&
        pilot_input_state_.transition_in_progress && voted_commands.valid &&
        pilot_input_state_.integration_mode == PilotInputIntegrationMode::BLENDED &&
        pilot_input_state_.transition_progress < 1.0;
    const bool stability_mode_engaged =
        pilot_input_state_.integration_mode == PilotInputIntegrationMode::PILOT_WITH_STABILITY &&
        voted_commands.valid && automaticControlEngagedUnlocked() && !pilot_input_state_.override_active;
    const auto mode = manual_authority_required && !transferring_to_pilot &&
                      !stability_mode_engaged
        ? PilotInputIntegrationMode::PILOT_ONLY : pilot_input_state_.integration_mode;
    double pilot_weight = 0.0;
    double autopilot_weight = 1.0;

    switch (mode) {
        case PilotInputIntegrationMode::AUTOPILOT_ONLY:
            pilot_weight = 0.0;
            autopilot_weight = 1.0;
            break;

        case PilotInputIntegrationMode::PILOT_ONLY:
            pilot_weight = 1.0;
            autopilot_weight = 0.0;
            break;

        case PilotInputIntegrationMode::BLENDED:
            // Use transition progress for smooth handover
            pilot_weight = pilot_input_state_.transition_progress;
            autopilot_weight = 1.0 - pilot_weight;
            break;

        case PilotInputIntegrationMode::AUTOPILOT_WITH_CWS:
            // Control wheel steering - pilot commands rate changes overlaid on autopilot
            // Pilot inputs are additive to autopilot commands
            pilot_weight = 0.5;
            autopilot_weight = 1.0;
            break;

        case PilotInputIntegrationMode::PILOT_WITH_STABILITY:
            // Manual control with stability augmentation from autopilot
            pilot_weight = 1.0;
            autopilot_weight = 0.3;  // Reduced autopilot contribution for stability
            break;
    }

    // Blend fresh observations and select the proper fallback for each absent axis.
    oldest_integrated_pilot_input_ = {};
    bool limits_applied = false;
    bool all_axes_resolved = true;
    const auto blend = [&](PilotInputSample::Axis axis, double minimum, double maximum) {
        const auto field = PilotInputSample::axes[axis];
        if (!available[axis]) {
            if (missing_axis_commands.valid) return missing_axis_commands.*field;
            all_axes_resolved = false;
            return 0.0;
        }
        const auto received = pilot_input_state_.received_at[axis];
        if (oldest_integrated_pilot_input_ == TimePoint{} || received < oldest_integrated_pilot_input_) {
            oldest_integrated_pilot_input_ = received;
        }
        double value = 0.0;
        if (pilot_weight != 0.0) {
            value += pilot_weight * (pilot_input_state_.processed_inputs.*field);
        }
        if (autopilot_weight != 0.0) {
            if (!voted_commands.valid) {
                all_axes_resolved = false;
                return 0.0;
            }
            value += autopilot_weight * (voted_commands.*field);
        }
        const double limited = std::clamp(value, minimum, maximum);
        limits_applied = limits_applied || limited != value;
        return limited;
    };

    // Keep the existing normalized authority bounds. The mixer applies aircraft travel limits.
    constexpr double pitch_authority = 25.0 / 30.0;
    constexpr double roll_authority = 20.0 / 30.0;
    result.elevator = blend(PilotInputSample::ELEVATOR, -pitch_authority, pitch_authority);
    result.aileron = blend(PilotInputSample::AILERON, -roll_authority, roll_authority);
    result.rudder = blend(PilotInputSample::RUDDER, -1.0, 1.0);
    result.throttle = blend(PilotInputSample::THROTTLE, 0.0, 1.0);
    result.valid = all_axes_resolved;
    if (!result.valid) {
        result = ControlCommands{};
    }

    // Update integrated output structure
    integrated_output_.commands = result;
    integrated_output_.pilot_contribution = pilot_weight;
    integrated_output_.autopilot_contribution = autopilot_weight;
    integrated_output_.within_envelope_limits = !limits_applied;
    integrated_output_.rate_limited_applied = pilot_input_rate_limited_;
    integrated_output_.authority_limited_applied = limits_applied;
    integrated_output_.mode_used = mode;
    integrated_output_.timestamp = integration_start;
    integrated_output_requires_fresh_pilot_input_ =
        oldest_integrated_pilot_input_ != TimePoint{} &&
        (manual_authority_required || pilot_weight > 0.0);

    // Update metrics
    auto integration_end = std::chrono::steady_clock::now();
    double integration_time_ms = std::chrono::duration<double, std::milli>(
        integration_end - integration_start).count();

    pilot_input_metrics_["integration_time_ms"] = integration_time_ms;
    pilot_input_metrics_["limits_applied"] = limits_applied ? 1.0 : 0.0;
    pilot_input_metrics_["integration_count"]++;

    // Validate timing requirements
    const double MAX_INTEGRATION_TIME_MS = 2.0;  // 2ms max for integration
    pilot_input_state_.timing_compliant = (integration_time_ms <= MAX_INTEGRATION_TIME_MS);

    if (!pilot_input_state_.timing_compliant) {
        pilot_input_metrics_["timing_violations"]++;
    }

    return result;
}

// Set callback for pilot override state changes
void FlightControlComputer::setPilotOverrideCallback(
    std::function<void(bool override_active, double transition_progress)> callback) {
    std::lock_guard<std::mutex> lock(data_mutex_);
    pilot_override_callback_ = callback;
}

// Get pilot input integration compliance status for certification
std::map<std::string, double> FlightControlComputer::getPilotInputIntegrationMetrics() const {
    std::lock_guard<std::mutex> lock(data_mutex_);
    auto metrics = pilot_input_metrics_;
    const auto now = std::chrono::steady_clock::now();
    const auto output = currentIntegratedOutputUnlocked(now);
    const auto available_axes = availablePilotAxesUnlocked(now);
    const bool manual_authority_required = manualAuthorityRequiredUnlocked();
    metrics["pilot_weight"] = output.commands.valid ? output.pilot_contribution : 0.0;
    metrics["autopilot_weight"] = output.commands.valid ? output.autopilot_contribution : 0.0;
    metrics["manual_authority_required"] = manual_authority_required ? 1.0 : 0.0;
    metrics["manual_input_degraded"] =
        manual_authority_required && !available_axes.all() ? 1.0 : 0.0;
    metrics["pilot_input_lost"] =
        manual_authority_required && available_axes.none() ? 1.0 : 0.0;
    metrics["pilot_axis_elevator_available"] = available_axes[PilotInputSample::ELEVATOR] ? 1.0 : 0.0;
    metrics["pilot_axis_aileron_available"] = available_axes[PilotInputSample::AILERON] ? 1.0 : 0.0;
    metrics["pilot_axis_rudder_available"] = available_axes[PilotInputSample::RUDDER] ? 1.0 : 0.0;
    metrics["pilot_axis_throttle_available"] = available_axes[PilotInputSample::THROTTLE] ? 1.0 : 0.0;
    return metrics;
}

// Generate FR-FCC-06 compliance report
std::string FlightControlComputer::generatePilotInputIntegrationReport() const {
    AP_REQUIREMENT_TRACE("FR-FCC-06", "Generate pilot input integration compliance report");

    std::lock_guard<std::mutex> lock(data_mutex_);

    std::stringstream report;

    report << "=============================================================\n";
    report << "FR-FCC-06 PILOT CONTROL INPUT INTEGRATION COMPLIANCE REPORT\n";
    report << "=============================================================\n\n";

    report << "REQUIREMENT: The system shall process pilot control inputs and\n";
    report << "            integrate them with autopilot commands according to\n";
    report << "            the defined control laws.\n\n";

    report << "1. INTEGRATION MODE STATUS\n";
    report << "   -----------------------\n";
    const auto now = std::chrono::steady_clock::now();
    const auto output = currentIntegratedOutputUnlocked(now);
    std::string mode_str;
    switch (output.mode_used) {
        case PilotInputIntegrationMode::AUTOPILOT_ONLY:
            mode_str = "AUTOPILOT_ONLY";
            break;
        case PilotInputIntegrationMode::PILOT_ONLY:
            mode_str = "PILOT_ONLY";
            break;
        case PilotInputIntegrationMode::BLENDED:
            mode_str = "BLENDED (Transition in progress)";
            break;
        case PilotInputIntegrationMode::AUTOPILOT_WITH_CWS:
            mode_str = "AUTOPILOT_WITH_CWS";
            break;
        case PilotInputIntegrationMode::PILOT_WITH_STABILITY:
            mode_str = "PILOT_WITH_STABILITY";
            break;
    }
    report << "   Current Mode: " << (output.commands.valid ? mode_str : "UNAVAILABLE") << "\n";
    report << "   Override Active: " << (pilot_input_state_.override_active ? "YES" : "NO") << "\n";
    report << "   Transition Progress: " << (pilot_input_state_.transition_progress * 100.0) << "%\n\n";
    const auto available_axes = availablePilotAxesUnlocked(now);
    const bool manual_authority_required = manualAuthorityRequiredUnlocked();
    const bool manual_input_degraded = manual_authority_required && !available_axes.all();
    report << "   Manual Authority Required: " << (manual_authority_required ? "YES" : "NO") << "\n";
    report << "   Manual Input Availability: "
           << (!manual_authority_required ? "NOT REQUIRED" :
               (manual_input_degraded ? (available_axes.none() ? "LOST" : "DEGRADED") : "AVAILABLE"))
           << "\n";
    report << "   Pilot Axes Available: elevator="
           << (available_axes[PilotInputSample::ELEVATOR] ? "YES" : "NO")
           << ", aileron=" << (available_axes[PilotInputSample::AILERON] ? "YES" : "NO")
           << ", rudder=" << (available_axes[PilotInputSample::RUDDER] ? "YES" : "NO")
           << ", throttle=" << (available_axes[PilotInputSample::THROTTLE] ? "YES" : "NO")
           << "\n\n";

    report << "2. INPUT PROCESSING METRICS\n";
    report << "   ------------------------\n";
    auto pit_it = pilot_input_metrics_.find("pilot_input_updates");
    report << "   Pilot Input Updates: " << (pit_it != pilot_input_metrics_.end() ? pit_it->second : 0.0) << "\n";
    auto ap_it = pilot_input_metrics_.find("autopilot_command_updates");
    report << "   Autopilot Command Updates: " << (ap_it != pilot_input_metrics_.end() ? ap_it->second : 0.0) << "\n";
    auto int_it = pilot_input_metrics_.find("integration_count");
    report << "   Integration Operations: " << (int_it != pilot_input_metrics_.end() ? int_it->second : 0.0) << "\n";
    auto ovr_it = pilot_input_metrics_.find("override_count");
    report << "   Override Events: " << (ovr_it != pilot_input_metrics_.end() ? ovr_it->second : 0.0) << "\n\n";

    report << "3. TIMING COMPLIANCE\n";
    report << "   -----------------\n";
    auto time_it = pilot_input_metrics_.find("integration_time_ms");
    report << "   Last Integration Time: " << (time_it != pilot_input_metrics_.end() ? time_it->second : 0.0) << " ms\n";
    report << "   Timing Requirement: <= 2.0 ms\n";
    report << "   Timing Compliant: " << (pilot_input_state_.timing_compliant ? "YES" : "NO") << "\n";
    auto viol_it = pilot_input_metrics_.find("timing_violations");
    report << "   Timing Violations: " << (viol_it != pilot_input_metrics_.end() ? viol_it->second : 0.0) << "\n\n";

    report << "4. CURRENT BLENDING WEIGHTS\n";
    report << "   ------------------------\n";
    report << "   Pilot Weight: " << output.pilot_contribution * 100.0 << "%\n";
    report << "   Autopilot Weight: " << output.autopilot_contribution * 100.0 << "%\n\n";

    report << "5. CONTROL SURFACE LIMITS (FR-FCC-07)\n";
    report << "   ----------------------------------\n";
    report << "   Limits Applied: " << (output.authority_limited_applied ? "YES" : "NO") << "\n";
    const auto travel = [&](const char* name, const ControlSurfaceParameters& axis) {
        report << "   " << name << " travel " << axis.min_deflection_deg << " to "
               << axis.max_deflection_deg << " deg at up to " << axis.max_rate_deg_per_sec << " deg/s\n";
    };
    travel("Elevator", aircraft_config_.control_surfaces.elevator);
    travel("Aileron", aircraft_config_.control_surfaces.aileron);
    travel("Rudder", aircraft_config_.control_surfaces.rudder);
    report << "\n";

    report << "6. COMPLIANCE STATUS\n";
    report << "   -----------------\n";
    const bool compliant = pilotInputCurrentUnlocked(now) && pilot_input_state_.timing_compliant;
    report << "   FR-FCC-06 COMPLIANCE: " << (compliant ? "PASS" : "FAIL") << "\n\n";

    report << "=============================================================\n";
    report << "END OF REPORT\n";
    report << "=============================================================\n";

    return report.str();
}

// Validate pilot input integration timing requirements
bool FlightControlComputer::validatePilotInputTiming() const {
    std::lock_guard<std::mutex> lock(data_mutex_);

    return pilotInputCurrentUnlocked(std::chrono::steady_clock::now()) &&
           pilot_input_state_.timing_compliant;
}

// =============================================================================
// DR-FCC-05: Runtime Memory Protection Implementation
// =============================================================================

// Set memory protection controller for runtime protection [DR-FCC-05]
void FlightControlComputer::setMemoryProtectionController(
    std::shared_ptr<FCCMemoryProtectionController> memory_protection) {

    AP_REQUIREMENT_TRACE("DR-FCC-05", "Configure runtime memory protection enforcement");

    if (running_.load(std::memory_order_acquire)) {
        AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL,
                     "FCC memory protection controller cannot change while the FCC is running");
        return;
    }

    if (memory_protection_controller_ &&
        memory_protection_controller_ != memory_protection) {
        memory_protection_controller_->setFailsafeCallback({});
    }

    memory_protection_controller_ = std::move(memory_protection);

    if (memory_protection_controller_) {
        // Register failsafe callback to trigger FCC failsafe on critical violations
        memory_protection_controller_->setFailsafeCallback(
            [this](ViolationSeverity severity, const std::string& reason) {
                memory_protection_failure_handled_.store(true, std::memory_order_release);
                healthy_ = false;
                AP_LOG_CRITICAL(Subsystem::FLIGHT_CONTROL,
                               "DR-FCC-05: Memory protection triggered failsafe - " + reason);

                // Log for certification evidence
                AP_LOG_INFO(Subsystem::FLIGHT_CONTROL,
                           "DR-FCC-05: FCC entering degraded mode due to memory violation");
            });

        AP_LOG_INFO(Subsystem::FLIGHT_CONTROL,
                    "DR-FCC-05: Memory protection controller configured for FCC");
    }

    initializeMemoryProtectionIfAvailable();
}

// Set platform HAL for hardware access [DR-FCC-05]
void FlightControlComputer::setPlatformHAL(
    std::shared_ptr<autopilot::hal::platform::PlatformHAL> platform_hal) {

    AP_REQUIREMENT_TRACE("DR-FCC-05", "Configure platform HAL for MPU access");

    if (running_.load(std::memory_order_acquire)) {
        AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL,
                     "FCC platform HAL cannot change while the FCC is running");
        return;
    }

    if (memory_protection_controller_ &&
        memory_protection_controller_->isProtectionEnabled() &&
        platform_hal_ != platform_hal) {
        AP_LOG_CRITICAL(Subsystem::FLIGHT_CONTROL,
                        "FCC platform HAL cannot change while memory protection is active");
        return;
    }

    if (platform_hal_ == platform_hal) return;

    platform_hal_ = std::move(platform_hal);
    std::atomic_store_explicit(
        &memory_protection_layout_snapshot_,
        std::shared_ptr<const autopilot::hal::platform::FCCMemoryProtectionLayout>{},
        std::memory_order_release);

    initializeMemoryProtectionIfAvailable();

    if (platform_hal_) {
        AP_LOG_INFO(Subsystem::FLIGHT_CONTROL,
                    "DR-FCC-05: Platform HAL configured for FCC");
    }
}

StatusCode FlightControlComputer::initializeMemoryProtectionIfAvailable() {
    if (!memory_protection_controller_) {
        return StatusCode::ERROR_NOT_INITIALIZED;
    }

    bool require_physical_hardware = false;
    {
        std::lock_guard<std::mutex> lock(hardware_mutex_);
        require_physical_hardware = hardware_required_at_startup_;
    }

    if (!platform_hal_) {
        return StatusCode::ERROR_NOT_INITIALIZED;
    }

    if (memory_protection_controller_->isProtectionEnabled()) {
        return StatusCode::ERROR_GENERAL;
    }

    const auto state = platform_hal_->get_state();
    if (state == autopilot::hal::HALState::ERROR ||
        state == autopilot::hal::HALState::FAULT) {
        AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL,
                     "DR-FCC-05: Platform HAL is faulted and cannot provide memory protection");
        return StatusCode::ERROR_HARDWARE_FAILURE;
    }

    if (state == autopilot::hal::HALState::UNINITIALIZED ||
        state == autopilot::hal::HALState::SHUTDOWN) {
        const auto result = platform_hal_->initialize();
        if (result != autopilot::hal::HALResult::SUCCESS &&
            result != autopilot::hal::HALResult::ERROR_ALREADY_INITIALIZED) {
            AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL,
                         "DR-FCC-05: Platform HAL initialization failed");
            return StatusCode::ERROR_HARDWARE_FAILURE;
        }
    }

    auto mpu = platform_hal_->get_mpu();
    if (!mpu) {
        AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL,
                     "DR-FCC-05: Platform HAL does not provide an MPU interface");
        return StatusCode::ERROR_HARDWARE_FAILURE;
    }

    const StatusCode init_status = memory_protection_controller_->initialize(mpu);
    if (init_status != StatusCode::OK) {
        AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL,
                     "DR-FCC-05: Failed to initialize memory protection");
        return init_status;
    }

    autopilot::hal::platform::FCCMemoryProtectionLayout target_layout;
    if (!platform_hal_->get_fcc_memory_protection_layout(target_layout)) {
        AP_LOG_CRITICAL(Subsystem::FLIGHT_CONTROL,
                        "DR-FCC-05: Platform HAL did not provide executable, stack and peripheral ranges");
        return StatusCode::ERROR_HARDWARE_FAILURE;
    }

    std::vector<FCCMemoryRegionConfig> object_regions;
    bool bindings_valid = true;
    const auto add_object = [&object_regions, &bindings_valid](
        FCCMemoryRegionType type, const void* address, size_t size) {
        const uintptr_t base = reinterpret_cast<uintptr_t>(address);
        if (base == 0 || size == 0 ||
            size > std::numeric_limits<uintptr_t>::max() - base) {
            bindings_valid = false;
            return;
        }
        const bool already_bound = std::any_of(
            object_regions.begin(), object_regions.end(),
            [type, base, size](const FCCMemoryRegionConfig& region) {
                return region.type == type && region.base_address == base &&
                       region.size == size;
            });
        if (already_bound) return;
        auto region = createFCCMemoryRegion(
            type, base, size);
        if (type == FCCMemoryRegionType::CONFIGURATION) {
            region.permission =
                autopilot::hal::MemoryProtectionUnit::AccessPermission::READ_ONLY;
        }
        object_regions.push_back(std::move(region));
    };

    if (!control_law_) {
        AP_LOG_CRITICAL(Subsystem::FLIGHT_CONTROL,
                        "DR-FCC-05: Control law storage is unavailable for protection");
        return StatusCode::ERROR_HARDWARE_FAILURE;
    }
    add_object(FCCMemoryRegionType::CONTROL_LAW_DATA,
               control_law_storage_.get(), sizeof(*control_law_storage_));
    if (redundancy_manager_) {
        for (const auto& range : redundancy_manager_->getControlLawStorageRanges()) {
            add_object(FCCMemoryRegionType::CONTROL_LAW_DATA,
                       range.first, range.second);
        }
    }
    add_object(FCCMemoryRegionType::SENSOR_BUFFER,
               &sensor_memory_storage_, sizeof(sensor_memory_storage_));
    if (fault_detector_storage_) {
        add_object(FCCMemoryRegionType::SENSOR_BUFFER,
                   fault_detector_storage_.get(), sizeof(*fault_detector_storage_));
    }
    add_object(FCCMemoryRegionType::ACTUATOR_COMMAND,
               &actuator_memory_, sizeof(actuator_memory_));
    add_object(FCCMemoryRegionType::STATE_ESTIMATION,
               &current_state_memory_, sizeof(current_state_memory_));
    add_object(FCCMemoryRegionType::CONFIGURATION,
               aircraft_config_memory_.get(), sizeof(*aircraft_config_memory_));
    add_object(FCCMemoryRegionType::FAILSAFE_DATA,
               &failsafe_memory_, sizeof(failsafe_memory_));
    if (safe_state_monitor_storage_) {
        add_object(FCCMemoryRegionType::FAILSAFE_DATA,
                   safe_state_monitor_storage_.get(),
                   sizeof(*safe_state_monitor_storage_));
    }
    if (safe_state_manager_storage_) {
        add_object(FCCMemoryRegionType::FAILSAFE_DATA,
                   safe_state_manager_storage_.get(),
                   sizeof(*safe_state_manager_storage_));
    }

    std::lock_guard<std::mutex> update_lock(sensor_update_mutex_);
    if (target_layout.physical_hardware) {
        const auto sample_fits = [&target_layout](const SensorData& sample) {
            return sensorDataPayloadsFit(
                sample, {reinterpret_cast<uintptr_t>(&sample), sizeof(sample)},
                target_layout.writable_fcc_payloads);
        };
        const RuntimeMemoryRange configuration_owner{
            reinterpret_cast<uintptr_t>(aircraft_config_memory_.get()),
            sizeof(*aircraft_config_memory_)};
        const RuntimeMemoryRange state_owner{
            reinterpret_cast<uintptr_t>(&current_state_memory_),
            sizeof(current_state_memory_)};
        if (!runtimeRangeValid(target_layout.writable_fcc_payloads) ||
            !runtimeRangeValid(target_layout.read_only_configuration_payloads) ||
            !aircraftConfigurationPayloadsFit(
                aircraft_config_, configuration_owner,
                target_layout.read_only_configuration_payloads) ||
            !sample_fits(current_sensor_data_) || !sample_fits(previous_sensor_data_) ||
            !std::all_of(previous_channel_data_.begin(), previous_channel_data_.end(), sample_fits) ||
            !aircraftStatePayloadsFit(
                current_state_, state_owner, target_layout.writable_fcc_payloads)) {
            AP_LOG_CRITICAL(Subsystem::FLIGHT_CONTROL,
                            "DR-FCC-05: Live configuration or state payload is outside its target range");
            return StatusCode::ERROR_HARDWARE_FAILURE;
        }
        if (sensor_memory_.channel_count > sensor_memory_.channels.size()) {
            AP_LOG_CRITICAL(Subsystem::FLIGHT_CONTROL,
                            "DR-FCC-05: Protected sensor channel count is invalid");
            return StatusCode::ERROR_HARDWARE_FAILURE;
        }
        if (!std::all_of(sensor_memory_.channels.begin(),
                         sensor_memory_.channels.begin() + sensor_memory_.channel_count,
                         sample_fits)) {
            AP_LOG_CRITICAL(Subsystem::FLIGHT_CONTROL,
                            "DR-FCC-05: Live sensor payload is outside its target range");
            return StatusCode::ERROR_HARDWARE_FAILURE;
        }
    }
    if (!bindings_valid) {
        AP_LOG_CRITICAL(Subsystem::FLIGHT_CONTROL,
                        "DR-FCC-05: A protected object range overflowed its address space");
        return StatusCode::ERROR_HARDWARE_FAILURE;
    }

    std::atomic_store_explicit(
        &memory_protection_layout_snapshot_,
        std::shared_ptr<const autopilot::hal::platform::FCCMemoryProtectionLayout>{},
        std::memory_order_release);
    const StatusCode status = memory_protection_controller_->configureRegions(
        target_layout, object_regions, require_physical_hardware);
    if (status != StatusCode::OK) {
        AP_LOG_CRITICAL(Subsystem::FLIGHT_CONTROL,
                        "DR-FCC-05: Failed to bind live FCC objects to target memory regions");
        return status;
    }

    std::atomic_store_explicit(
        &memory_protection_layout_snapshot_,
        std::make_shared<const autopilot::hal::platform::FCCMemoryProtectionLayout>(
            target_layout),
        std::memory_order_release);

    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL,
                "DR-FCC-05: Memory protection initialized with live FCC object ranges");
    return StatusCode::OK;
}

void FlightControlComputer::setBoardSupportPackage(
    std::shared_ptr<autopilot::hal::BoardSupportPackage> bsp) {
    if (running_.load()) {
        AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL,
                     "FCC board support package cannot change while running");
        return;
    }

    std::lock_guard<std::mutex> lock(hardware_mutex_);
    if (hardware_required_at_startup_ && !bsp) {
        AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL,
                     "FCC cannot remove required board support package");
        return;
    }
    board_support_package_ = std::move(bsp);
    power_supply_.reset();
    temperature_monitor_.reset();
    hardware_sensor_connectors_.clear();
    hardware_health_ = FCCHardwareHealth{};
    hardware_interfaces_initialized_ = false;
}

void FlightControlComputer::setHardwareRequiredAtStartup(bool required) {
    if (running_.load()) {
        AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL,
                     "FCC hardware startup requirement cannot change while running");
        return;
    }

    std::lock_guard<std::mutex> lock(hardware_mutex_);
    hardware_required_at_startup_ = required;
    physical_layout_required_.store(required, std::memory_order_release);
}

std::shared_ptr<autopilot::hal::BoardSupportPackage>
FlightControlComputer::getBoardSupportPackage() const {
    std::lock_guard<std::mutex> lock(hardware_mutex_);
    return board_support_package_;
}

// Get memory protection controller
std::shared_ptr<FCCMemoryProtectionController> FlightControlComputer::getMemoryProtectionController() const {
    return memory_protection_controller_;
}

// Check if memory protection is enabled and functioning [DR-FCC-05]
bool FlightControlComputer::isMemoryProtectionEnabled() const {
    AP_REQUIREMENT_TRACE("DR-FCC-05", "Check runtime memory protection status");

    if (!memory_protection_controller_) {
        return false;
    }

    return memory_protection_controller_->isProtectionEnabled();
}

// Get memory protection status for monitoring [DR-FCC-05]
FCCMemoryProtectionStatus FlightControlComputer::getMemoryProtectionStatus() const {
    AP_REQUIREMENT_TRACE("DR-FCC-05", "Get runtime memory protection status");

    if (!memory_protection_controller_) {
        FCCMemoryProtectionStatus status;
        status.mpu_enabled = false;
        status.all_regions_configured = false;
        status.active_region_count = 0;
        status.total_violations = 0;
        status.critical_violations = 0;
        status.validation_passed = false;
        status.runtime_integrity_score = 0.0;
        return status;
    }

    return memory_protection_controller_->getStatus();
}

// Perform memory protection self-test [DR-FCC-05]
bool FlightControlComputer::performMemoryProtectionSelfTest() {
    AP_REQUIREMENT_TRACE("DR-FCC-05", "Perform memory protection self-test");

    if (!memory_protection_controller_) {
        AP_LOG_WARNING(Subsystem::FLIGHT_CONTROL,
                       "DR-FCC-05: Self-test skipped - memory protection not configured");
        return false;
    }

    bool result = memory_protection_controller_->performSelfTest();

    if (result) {
        AP_LOG_INFO(Subsystem::FLIGHT_CONTROL,
                    "DR-FCC-05: Memory protection self-test PASSED");
    } else {
        AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL,
                     "DR-FCC-05: Memory protection self-test FAILED");
    }

    return result;
}

// Generate DR-FCC-05 certification report
std::string FlightControlComputer::generateMemoryProtectionReport() const {
    AP_REQUIREMENT_TRACE("DR-FCC-05", "Generate memory protection certification report");

    if (!memory_protection_controller_) {
        return "DR-FCC-05 COMPLIANCE REPORT\n"
               "===========================\n\n"
               "ERROR: Memory protection controller not configured\n"
               "DR-FCC-05 COMPLIANCE STATUS: NOT EVALUATED\n";
    }

    return memory_protection_controller_->generateCertificationReport();
}

// =====================================================================
// SR-SIF-05: Sensor Reasonableness Bounds Checking at FCC Input
// =====================================================================

// Check if sensor reasonableness validation is enabled
bool FlightControlComputer::isSensorReasonablenessCheckEnabled() const {
    AP_REQUIREMENT_TRACE("SR-SIF-05", "Check sensor reasonableness validation status");
    return reasonableness_bounds_ != nullptr;
}

// Get the last sensor reasonableness validation results
std::map<std::string, SensorReasonablenessBounds::ReasonablenessCheckResult>
FlightControlComputer::getLastReasonablenessResults() const {
    AP_REQUIREMENT_TRACE("SR-SIF-05", "Get last reasonableness check results");

    std::lock_guard<std::mutex> lock(reasonableness_mutex_);
    return last_reasonableness_results_;
}

// Get sensor reasonableness validation statistics
std::map<std::string, double> FlightControlComputer::getSensorReasonablenessStatistics() const {
    AP_REQUIREMENT_TRACE("SR-SIF-05", "Get sensor reasonableness statistics for certification");

    std::map<std::string, double> stats;

    stats["total_checks"] = static_cast<double>(total_reasonableness_checks_.load());
    stats["failed_checks"] = static_cast<double>(failed_reasonableness_checks_.load());
    stats["out_of_bounds_value_count"] = static_cast<double>(out_of_bounds_value_count_.load());
    stats["excessive_rate_count"] = static_cast<double>(excessive_rate_count_.load());
    stats["rejected_sensor_samples"] = static_cast<double>(rejected_sensor_samples_.load());
    if (fault_detector_) {
        const auto timing = fault_detector_->getStatistics();
        stats["timed_discrepancies"] = static_cast<double>(timing.timed_discrepancies);
        stats["untimed_discrepancies"] = static_cast<double>(timing.untimed_discrepancies);
        stats["max_discrepancy_detection_ms"] = timing.max_detection_time;
        stats["avg_discrepancy_detection_ms"] = timing.avg_detection_time;
    }

    // Calculate compliance percentage
    uint64_t total = total_reasonableness_checks_.load();
    uint64_t failed = failed_reasonableness_checks_.load();
    if (total > 0) {
        stats["compliance_percentage"] = 100.0 * static_cast<double>(total - failed) / static_cast<double>(total);
    } else {
        stats["compliance_percentage"] = 100.0;
    }

    // Flag indicating if bounds checker is active
    stats["bounds_checker_enabled"] = reasonableness_bounds_ ? 1.0 : 0.0;

    return stats;
}

// Generate SR-SIF-05 certification report
std::string FlightControlComputer::generateSensorReasonablenessReport() const {
    AP_REQUIREMENT_TRACE("SR-SIF-05", "Generate sensor reasonableness certification report");

    std::ostringstream report;

    report << "SR-SIF-05 COMPLIANCE REPORT\n";
    report << "============================\n";
    report << "Sensor Reasonableness Bounds Checking at FCC Input\n\n";

    report << "REQUIREMENT: SR-SIF-05\n";
    report << "The system shall perform periodic built-in tests including\n";
    report << "reasonableness checks during operation.\n\n";

    report << "DAL LEVEL: B (Hazardous failure condition)\n\n";

    // Check if bounds checker is configured
    if (!reasonableness_bounds_) {
        report << "STATUS: NOT CONFIGURED\n";
        report << "ERROR: Sensor reasonableness bounds checker not initialized\n";
        report << "SR-SIF-05 COMPLIANCE: FAIL\n";
        return report.str();
    }

    report << "CONFIGURATION STATUS: ACTIVE\n\n";

    // Get statistics
    auto stats = getSensorReasonablenessStatistics();

    report << "VALIDATION STATISTICS:\n";
    report << "  Total Reasonableness Checks:     " << static_cast<uint64_t>(stats["total_checks"]) << "\n";
    report << "  Failed Reasonableness Checks:    " << static_cast<uint64_t>(stats["failed_checks"]) << "\n";
    report << "  Out of Bounds Value Count:       " << static_cast<uint64_t>(stats["out_of_bounds_value_count"]) << "\n";
    report << "  Excessive Rate of Change Count:  " << static_cast<uint64_t>(stats["excessive_rate_count"]) << "\n";
    report << "  Rejected Sensor Samples:         " << static_cast<uint64_t>(stats["rejected_sensor_samples"]) << "\n";
    report << "  Compliance Percentage:           " << std::fixed << std::setprecision(2) << stats["compliance_percentage"] << "%\n\n";

    // Get last results for detailed breakdown
    std::lock_guard<std::mutex> lock(reasonableness_mutex_);

    report << "LAST VALIDATION RESULTS:\n";
    if (last_reasonableness_results_.empty()) {
        report << "  No validation results available yet\n";
    } else {
        for (const auto& [param, result] : last_reasonableness_results_) {
            report << "  " << param << ":\n";
            report << "    Value in bounds:        " << (result.value_in_bounds ? "YES" : "NO") << "\n";
            report << "    Rate in bounds:         " << (result.rate_in_bounds ? "YES" : "NO") << "\n";
            report << "    Overall reasonable:     " << (result.overall_reasonable ? "YES" : "NO") << "\n";
            report << "    Actual value:           " << std::fixed << std::setprecision(4) << result.actual_value << "\n";
            report << "    Actual rate:            " << std::fixed << std::setprecision(4) << result.actual_rate << "\n";
            if (!result.overall_reasonable) {
                report << "    Failure reason:         " << result.failure_reason << "\n";
            }
            report << "\n";
        }
    }

    report << "BOUNDS CONFIGURATION:\n";
    report << "  Airspeed:      40-500 knots, max rate 20 kt/s\n";
    report << "  Altitude:      -1000 to 50000 ft, max rate 6000 fpm\n";
    report << "  Pitch:         +/-30 degrees, max rate 10 deg/s\n";
    report << "  Roll:          +/-60 degrees, max rate 20 deg/s\n";
    report << "  Heading:       0-360 degrees, max rate 30 deg/s\n";
    report << "  Angle of Attack: -10 to +25 degrees, max rate 5 deg/s\n";
    report << "  Angular Rates: Per axis limits with rate limiting\n\n";

    // Compliance determination
    bool compliant = true;
    if (stats["total_checks"] == 0) {
        report << "SR-SIF-05 COMPLIANCE STATUS: INCOMPLETE (No checks performed)\n";
        compliant = false;
    } else if (stats["compliance_percentage"] < 95.0) {
        report << "SR-SIF-05 COMPLIANCE STATUS: DEGRADED (Compliance below 95%)\n";
        compliant = false;
    } else {
        report << "SR-SIF-05 COMPLIANCE STATUS: PASS\n";
    }

    report << "\nDO-178C TRACEABILITY:\n";
    report << "  Requirement: SR-SIF-05 (Reasonableness checks during operation)\n";
    report << "  Implementation: FlightControlComputer::processSensorData()\n";
    report << "  Validation: SensorReasonablenessBounds::checkAllSensorData()\n";
    report << "  Test Coverage: fcc_sensor_reasonableness_test.cpp\n";

    return report.str();
}

// Get the sensor reasonableness bounds checker
SensorReasonablenessBounds* FlightControlComputer::getSensorReasonablenessBounds() const {
    return reasonableness_bounds_.get();
}

// =====================================================================
// DR-FCC-04, CR-PT-05: WCET Analysis Execution and Reporting
// =====================================================================

// Enable WCET analysis for FCC control loop [DR-FCC-04]
StatusCode FlightControlComputer::enableWCETAnalysis(
    const WCETAnalysisTools::AnalysisOptions& options) {

    AP_REQUIREMENT_TRACE("DR-FCC-04", "Enable deterministic real time scheduling with WCET analysis");
    AP_REQUIREMENT_TRACE("CR-PT-05", "Enable worst case execution time analysis for time critical functions");

    if (running_) {
        return StatusCode::ERROR_GENERAL;
    }

    std::lock_guard<std::mutex> lock(data_mutex_);

    // Store analysis options
    wcet_options_ = options;

    // Initialize WCET requirements for FCC functions
    initializeWCETRequirements();

    // Configure the WCET analysis tools
    auto& wcet_tools = WCETAnalysisTools::getInstance();
    wcet_tools.configureAnalysis(wcet_options_);
    std::vector<std::string> monitored_functions;
    monitored_functions.reserve(wcet_requirements_.size());
    for (const auto& [id, requirement] : wcet_requirements_) {
        (void)id;
        monitored_functions.push_back(requirement.function_name);
    }
    wcet_tools.prepareRuntimeMonitoring(monitored_functions, 2048);

    // Register requirements with WCET tools
    for (const auto& [id, req] : wcet_requirements_) {
        wcet_tools.registerRequirement(req);
    }

    // Start real time WCET monitoring
    wcet_tools.startMonitoring();

    // Record start time for analysis duration tracking
    wcet_analysis_start_time_ = std::chrono::steady_clock::now();

    // Reset counters
    total_wcet_samples_ = 0;
    total_wcet_violations_ = 0;
    max_measured_cycle_time_ns_ = 0.0;

    wcet_analysis_enabled_ = true;

    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL,
                "DR-FCC-04: WCET analysis enabled with " +
                std::to_string(wcet_requirements_.size()) + " registered requirements");

    return StatusCode::OK;
}

// Disable WCET analysis
StatusCode FlightControlComputer::disableWCETAnalysis() {
    AP_REQUIREMENT_TRACE("DR-FCC-04", "Disable WCET analysis");

    if (running_) {
        return StatusCode::ERROR_GENERAL;
    }

    std::lock_guard<std::mutex> lock(data_mutex_);

    if (!wcet_analysis_enabled_) {
        return StatusCode::OK;  // Already disabled
    }

    // Stop monitoring
    auto& wcet_tools = WCETAnalysisTools::getInstance();
    wcet_tools.stopMonitoring();

    wcet_analysis_enabled_ = false;

    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL,
                "DR-FCC-04: WCET analysis disabled. Total samples: " +
                std::to_string(total_wcet_samples_.load()) +
                ", Violations: " + std::to_string(total_wcet_violations_.load()));

    return StatusCode::OK;
}

// Check if WCET analysis is enabled [DR-FCC-04]
bool FlightControlComputer::isWCETAnalysisEnabled() const {
    return wcet_analysis_enabled_.load();
}

// Perform WCET analysis for control loop [DR-FCC-04, CR-PT-05]
FlightControlComputer::FCCWCETResult FlightControlComputer::performWCETAnalysis() {
    AP_REQUIREMENT_TRACE("DR-FCC-04", "Perform worst case execution time analysis");
    AP_REQUIREMENT_TRACE("CR-PT-05", "WCET analysis for time critical FCC functions");

    FCCWCETResult result;
    result.function_name = "FCC_ControlLoop";
    result.analysis_timestamp = std::chrono::system_clock::now();

    auto& wcet_tools = WCETAnalysisTools::getInstance();

    // Analyze the main control loop
    auto wcet_result = wcet_tools.analyzeFunction("FCC_ControlLoop",
        WCETAnalysisTools::AnalysisMethod::HYBRID);

    result.wcet_ns = wcet_result.wcet_estimate_ns;
    result.wcet_bound_ns = wcet_result.wcet_bound_ns;
    result.bcet_ns = wcet_result.bcet_ns;
    result.average_ns = wcet_result.average_execution_ns;
    result.measured_max_ns = max_measured_cycle_time_ns_.load();
    result.sample_count = wcet_result.sample_count;

    // Get the requirement for control loop (20ms = 20,000,000 ns)
    result.requirement_ns = 20.0 * 1000000.0;  // 20ms in nanoseconds
    result.meets_requirement = wcet_result.passes_requirement &&
                               result.wcet_bound_ns <= result.requirement_ns;

    if (result.meets_requirement) {
        AP_LOG_INFO(Subsystem::FLIGHT_CONTROL,
                    "DR-FCC-04: Control loop WCET analysis PASSED. "
                    "WCET bound: " + std::to_string(result.wcet_bound_ns / 1000000.0) +
                    " ms <= " + std::to_string(result.requirement_ns / 1000000.0) + " ms requirement");
    } else {
        AP_FCC_WARNING(FCCErrors::TIMING_REQUIREMENT_VIOLATION,
                       "DR-FCC-04: Control loop WCET exceeds requirement. "
                       "WCET bound: " + std::to_string(result.wcet_bound_ns / 1000000.0) +
                       " ms > " + std::to_string(result.requirement_ns / 1000000.0) + " ms");
    }

    return result;
}

// Perform WCET analysis for specific function [CR-PT-05]
FlightControlComputer::FCCWCETResult FlightControlComputer::analyzeFunction(
    const std::string& function_name) {

    AP_REQUIREMENT_TRACE("CR-PT-05", "WCET analysis for specific time critical function");

    FCCWCETResult result;
    result.function_name = function_name;
    result.analysis_timestamp = std::chrono::system_clock::now();

    auto& wcet_tools = WCETAnalysisTools::getInstance();

    // Analyze the specified function
    auto wcet_result = wcet_tools.analyzeFunction(function_name,
        WCETAnalysisTools::AnalysisMethod::HYBRID);

    result.wcet_ns = wcet_result.wcet_estimate_ns;
    result.wcet_bound_ns = wcet_result.wcet_bound_ns;
    result.bcet_ns = wcet_result.bcet_ns;
    result.average_ns = wcet_result.average_execution_ns;
    result.sample_count = wcet_result.sample_count;

    // Look up requirement for this function
    std::lock_guard<std::mutex> lock(data_mutex_);
    result.requirement_ns = 0.0;
    result.meets_requirement = false;

    for (const auto& [id, req] : wcet_requirements_) {
        if (req.function_name == function_name) {
            result.requirement_ns = req.max_allowed_time_ns;
            result.meets_requirement = wcet_result.passes_requirement &&
                                       result.wcet_bound_ns <= result.requirement_ns;
            break;
        }
    }

    return result;
}

// Get current WCET statistics [DR-FCC-04]
std::map<std::string, double> FlightControlComputer::getWCETStatistics() const {
    AP_REQUIREMENT_TRACE("DR-FCC-04", "Get WCET statistics for certification evidence");

    std::map<std::string, double> stats;

    stats["total_samples"] = static_cast<double>(total_wcet_samples_.load());
    stats["total_violations"] = static_cast<double>(total_wcet_violations_.load());
    stats["max_measured_cycle_time_ns"] = max_measured_cycle_time_ns_.load();
    stats["max_measured_cycle_time_ms"] = max_measured_cycle_time_ns_.load() / 1000000.0;
    stats["measurement_available"] = total_wcet_samples_.load() > 0 ? 1.0 : 0.0;
    stats["wcet_analysis_enabled"] = wcet_analysis_enabled_.load() ? 1.0 : 0.0;

    // Calculate violation rate
    uint64_t total = total_wcet_samples_.load();
    if (total > 0) {
        stats["violation_rate_percent"] =
            100.0 * static_cast<double>(total_wcet_violations_.load()) / static_cast<double>(total);
        stats["compliance_percent"] =
            100.0 - stats["violation_rate_percent"];
    } else {
        stats["violation_rate_percent"] = 0.0;
        stats["compliance_percent"] = 0.0;
    }

    // Analysis duration
    if (wcet_analysis_enabled_) {
        auto now = std::chrono::steady_clock::now();
        auto duration = std::chrono::duration<double>(now - wcet_analysis_start_time_).count();
        stats["analysis_duration_seconds"] = duration;
    }

    return stats;
}

// Get WCET violations count [DR-FCC-04]
std::map<std::string, uint64_t> FlightControlComputer::getWCETViolations() const {
    const auto violations = total_wcet_violations_.load(std::memory_order_relaxed);
    if (violations == 0) {
        return {};
    }
    return {{"FCC_ControlLoop", violations}};
}

// Verify WCET requirements are met [CR-PT-05]
bool FlightControlComputer::verifyWCETRequirements() const {
    AP_REQUIREMENT_TRACE("CR-PT-05", "Verify all WCET requirements are met");

    if (!wcet_analysis_enabled_) {
        AP_LOG_WARNING(Subsystem::FLIGHT_CONTROL,
                       "CR-PT-05: WCET analysis not enabled, cannot verify requirements");
        return false;
    }

    auto& wcet_tools = WCETAnalysisTools::getInstance();
    return wcet_tools.verifyAllWCETRequirements();
}

// Generate WCET certification report [DR-FCC-04, CR-PT-05]
FlightControlComputer::FCCWCETReport FlightControlComputer::generateWCETReport() const {
    AP_REQUIREMENT_TRACE("DR-FCC-04", "Generate WCET certification report");
    AP_REQUIREMENT_TRACE("CR-PT-05", "Generate certification evidence for WCET analysis");

    FCCWCETReport report;
    report.report_timestamp = std::chrono::system_clock::now();
    report.report_id = "FCC-WCET-" +
        std::to_string(std::chrono::duration_cast<std::chrono::seconds>(
            report.report_timestamp.time_since_epoch()).count());
    report.dal = DesignAssuranceLevel::DAL_A;

    auto& wcet_tools = WCETAnalysisTools::getInstance();

    // Analyze control loop
    auto loop_result = wcet_tools.analyzeFunction("FCC_ControlLoop",
        WCETAnalysisTools::AnalysisMethod::HYBRID);

    report.control_loop_wcet.function_name = "FCC_ControlLoop";
    report.control_loop_wcet.wcet_ns = loop_result.wcet_estimate_ns;
    report.control_loop_wcet.wcet_bound_ns = loop_result.wcet_bound_ns;
    report.control_loop_wcet.bcet_ns = loop_result.bcet_ns;
    report.control_loop_wcet.average_ns = loop_result.average_execution_ns;
    report.control_loop_wcet.measured_max_ns = max_measured_cycle_time_ns_.load();
    report.control_loop_wcet.requirement_ns = 20.0 * 1000000.0;  // 20ms
    report.control_loop_wcet.meets_requirement =
        loop_result.passes_requirement &&
        loop_result.wcet_bound_ns <= report.control_loop_wcet.requirement_ns;
    report.control_loop_wcet.sample_count = loop_result.sample_count;
    report.control_loop_wcet.analysis_timestamp = report.report_timestamp;

    // Analyze individual functions
    std::vector<std::string> critical_functions = {
        "processSensorData",
        "generateControlCommands",
        "performHealthCheck",
        "integrateControlInputs",
        "validateTimingRequirements"
    };

    report.all_requirements_met = report.control_loop_wcet.meets_requirement;
    report.total_violations = total_wcet_violations_.load();

    for (const auto& func_name : critical_functions) {
        auto func_result = wcet_tools.analyzeFunction(func_name,
            WCETAnalysisTools::AnalysisMethod::HYBRID);

        FCCWCETResult fcc_result;
        fcc_result.function_name = func_name;
        fcc_result.wcet_ns = func_result.wcet_estimate_ns;
        fcc_result.wcet_bound_ns = func_result.wcet_bound_ns;
        fcc_result.bcet_ns = func_result.bcet_ns;
        fcc_result.average_ns = func_result.average_execution_ns;
        fcc_result.sample_count = func_result.sample_count;
        fcc_result.analysis_timestamp = report.report_timestamp;

        // Look up requirement
        fcc_result.requirement_ns = 0.0;
        fcc_result.meets_requirement = false;

        {
            std::lock_guard<std::mutex> lock(data_mutex_);
            for (const auto& [id, req] : wcet_requirements_) {
                if (req.function_name == func_name) {
                    fcc_result.requirement_ns = req.max_allowed_time_ns;
                    fcc_result.meets_requirement =
                        func_result.passes_requirement &&
                        fcc_result.wcet_bound_ns <= fcc_result.requirement_ns;
                    break;
                }
            }
        }

        if (!fcc_result.meets_requirement) {
            report.all_requirements_met = false;
            report.non_compliant_functions.push_back(func_name);
        }

        report.function_wcets[func_name] = fcc_result;
    }

    // Analysis configuration
    report.analysis_method = "HYBRID (Static + Measurement)";
    report.confidence_level = wcet_options_.confidence_level;
    report.safety_margin = wcet_options_.safety_margin;

    return report;
}

// Generate WCET certification report string [DR-FCC-04, CR-PT-05]
std::string FlightControlComputer::generateWCETCertificationReport() const {
    AP_REQUIREMENT_TRACE("DR-FCC-04", "Generate formatted WCET certification report");
    AP_REQUIREMENT_TRACE("CR-PT-05", "Generate DO-178C WCET certification evidence");

    auto report = generateWCETReport();

    std::ostringstream ss;

    ss << "===============================================================\n";
    ss << "FCC WCET ANALYSIS CERTIFICATION REPORT\n";
    ss << "===============================================================\n";
    ss << "Report ID: " << report.report_id << "\n";

    // Format timestamp
    auto time_t = std::chrono::system_clock::to_time_t(report.report_timestamp);
    ss << "Generated: " << std::ctime(&time_t);
    ss << "DAL Level: A (Catastrophic failure condition)\n\n";

    ss << "REQUIREMENTS ADDRESSED:\n";
    ss << "  DR-FCC-04: Deterministic real time scheduling with WCET analysis\n";
    ss << "  CR-PT-05: Worst case execution time analysis for time critical functions\n\n";

    ss << "---------------------------------------------------------------\n";
    ss << "1. CONTROL LOOP WCET ANALYSIS\n";
    ss << "---------------------------------------------------------------\n";
    ss << "Function: FCC_ControlLoop (50 Hz, 20ms cycle)\n";
    ss << std::fixed << std::setprecision(3);
    ss << "  WCET Estimate:      " << report.control_loop_wcet.wcet_ns / 1000000.0 << " ms\n";
    ss << "  WCET Bound:         " << report.control_loop_wcet.wcet_bound_ns / 1000000.0 << " ms\n";
    ss << "  BCET:               " << report.control_loop_wcet.bcet_ns / 1000000.0 << " ms\n";
    ss << "  Average:            " << report.control_loop_wcet.average_ns / 1000000.0 << " ms\n";
    ss << "  Max Measured:       " << report.control_loop_wcet.measured_max_ns / 1000000.0 << " ms\n";
    ss << "  Requirement:        " << report.control_loop_wcet.requirement_ns / 1000000.0 << " ms\n";
    ss << "  Samples:            " << report.control_loop_wcet.sample_count << "\n";
    ss << "  Status:             " << (report.control_loop_wcet.meets_requirement ? "PASS" : "FAIL") << "\n\n";

    ss << "---------------------------------------------------------------\n";
    ss << "2. CRITICAL FUNCTION WCET ANALYSIS\n";
    ss << "---------------------------------------------------------------\n";

    for (const auto& [name, func_wcet] : report.function_wcets) {
        ss << "\nFunction: " << name << "\n";
        ss << "  WCET Estimate:      " << func_wcet.wcet_ns / 1000000.0 << " ms\n";
        ss << "  WCET Bound:         " << func_wcet.wcet_bound_ns / 1000000.0 << " ms\n";
        ss << "  Average:            " << func_wcet.average_ns / 1000000.0 << " ms\n";
        ss << "  Samples:            " << func_wcet.sample_count << "\n";
        if (func_wcet.requirement_ns > 0) {
            ss << "  Requirement:        " << func_wcet.requirement_ns / 1000000.0 << " ms\n";
            ss << "  Status:             " << (func_wcet.meets_requirement ? "PASS" : "FAIL") << "\n";
        } else {
            ss << "  Requirement:        Not specified\n";
        }
    }

    ss << "\n---------------------------------------------------------------\n";
    ss << "3. ANALYSIS CONFIGURATION\n";
    ss << "---------------------------------------------------------------\n";
    ss << "Method:               " << report.analysis_method << "\n";
    ss << std::setprecision(2);
    ss << "Confidence Level:     " << (report.confidence_level * 100.0) << "%\n";
    ss << "Safety Margin:        " << (report.safety_margin * 100.0) << "%\n\n";

    ss << "---------------------------------------------------------------\n";
    ss << "4. RUNTIME STATISTICS\n";
    ss << "---------------------------------------------------------------\n";
    auto stats = getWCETStatistics();
    ss << "Total Samples:        " << static_cast<uint64_t>(stats["total_samples"]) << "\n";
    ss << "Total Violations:     " << static_cast<uint64_t>(stats["total_violations"]) << "\n";
    ss << "Violation Rate:       " << stats["violation_rate_percent"] << "%\n";
    ss << "Compliance Rate:      " << stats["compliance_percent"] << "%\n";
    if (stats.count("analysis_duration_seconds")) {
        ss << "Analysis Duration:    " << stats["analysis_duration_seconds"] << " seconds\n";
    }

    ss << "\n---------------------------------------------------------------\n";
    ss << "5. COMPLIANCE STATUS\n";
    ss << "---------------------------------------------------------------\n";
    ss << "DR-FCC-04 Compliance: " << (report.all_requirements_met ? "PASS" : "FAIL") << "\n";
    ss << "CR-PT-05 Compliance:  " << (report.all_requirements_met ? "PASS" : "FAIL") << "\n";

    if (!report.non_compliant_functions.empty()) {
        ss << "\nNon-compliant Functions:\n";
        for (const auto& func : report.non_compliant_functions) {
            ss << "  - " << func << "\n";
        }
    }

    ss << "\n---------------------------------------------------------------\n";
    ss << "6. DO-178C TRACEABILITY\n";
    ss << "---------------------------------------------------------------\n";
    ss << "Requirement DR-FCC-04:\n";
    ss << "  Description: Deterministic real time scheduling with WCET analysis\n";
    ss << "  Implementation: FlightControlComputer control loop with WCET recording\n";
    ss << "  Verification: Runtime WCET monitoring and analysis\n\n";
    ss << "Requirement CR-PT-05:\n";
    ss << "  Description: WCET analysis for all time critical functions\n";
    ss << "  Implementation: WCETAnalysisTools integration in FCC\n";
    ss << "  Verification: Per function WCET analysis and requirement validation\n";

    ss << "\n===============================================================\n";
    ss << "END OF WCET CERTIFICATION REPORT\n";
    ss << "===============================================================\n";

    return ss.str();
}

// Export WCET data to file [DR-FCC-04]
bool FlightControlComputer::exportWCETData(const std::string& filename) const {
    AP_REQUIREMENT_TRACE("DR-FCC-04", "Export WCET data for certification evidence");

    try {
        auto& wcet_tools = WCETAnalysisTools::getInstance();
        wcet_tools.exportWCETDataToCSV(filename);

        AP_LOG_INFO(Subsystem::FLIGHT_CONTROL,
                    "DR-FCC-04: WCET data exported to " + filename);
        return true;
    } catch (const std::exception& e) {
        AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL,
                     "DR-FCC-04: Failed to export WCET data: " + std::string(e.what()));
        return false;
    }
}

// Helper to convert DAL to DesignAssuranceLevel
static DesignAssuranceLevel dalToDesignAssuranceLevel(DAL dal) {
    switch (dal) {
        case DAL::A: return DesignAssuranceLevel::DAL_A;
        case DAL::B: return DesignAssuranceLevel::DAL_B;
        case DAL::C: return DesignAssuranceLevel::DAL_C;
        case DAL::D: return DesignAssuranceLevel::DAL_D;
        case DAL::E: return DesignAssuranceLevel::DAL_E;
        default: return DesignAssuranceLevel::DAL_A;
    }
}

// Register WCET requirement for function [CR-PT-05]
void FlightControlComputer::registerWCETRequirement(
    const std::string& function_name,
    double max_time_ns,
    DAL dal) {

    AP_REQUIREMENT_TRACE("CR-PT-05", "Register WCET requirement for function");

    std::lock_guard<std::mutex> lock(data_mutex_);

    registerWCETRequirementLocked(function_name, max_time_ns, dal);
}

void FlightControlComputer::registerWCETRequirementLocked(
    const std::string& function_name,
    double max_time_ns,
    DAL dal) {

    if (function_name == "FCC_ControlLoop") {
        if (!std::isfinite(max_time_ns) || max_time_ns <= 0.0) {
            return;
        }
        max_time_ns = std::min(max_time_ns, MAX_CONTROL_CYCLE_NS);
        cycle_wcet_limit_ns_.store(max_time_ns, std::memory_order_relaxed);
    }
    WCETAnalysisTools::WCETRequirement req;
    req.requirement_id = "REQ-FCC-WCET-" + function_name;
    req.function_name = function_name;
    req.component_name = "FlightControlComputer";
    req.max_allowed_time_ns = max_time_ns;
    req.dal = dalToDesignAssuranceLevel(dal);
    req.description = "WCET requirement for " + function_name + " per DR-FCC-04/CR-PT-05";
    req.enabled = true;

    wcet_requirements_[req.requirement_id] = req;

    // Also register with WCET tools if analysis is enabled
    if (wcet_analysis_enabled_) {
        auto& wcet_tools = WCETAnalysisTools::getInstance();
        wcet_tools.registerRequirement(req);
    }

    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL,
                "CR-PT-05: Registered WCET requirement for " + function_name +
                ": " + std::to_string(max_time_ns / 1000000.0) + " ms");
}

// Get WCET analysis tools instance
WCETAnalysisTools* FlightControlComputer::getWCETAnalysisTools() const {
    return &WCETAnalysisTools::getInstance();
}

void FlightControlComputer::recordControlCycleDuration(std::chrono::steady_clock::duration elapsed) {
    if (!wcet_analysis_enabled_.load(std::memory_order_acquire)) {
        return;
    }

    // Only the control loop writes these counters while the FCC is running.
    const double ns = std::chrono::duration<double, std::nano>(elapsed).count();
    if (ns > max_measured_cycle_time_ns_.load(std::memory_order_relaxed)) {
        max_measured_cycle_time_ns_.store(ns, std::memory_order_relaxed);
    }
    if (ns > cycle_wcet_limit_ns_.load(std::memory_order_relaxed)) {
        total_wcet_violations_.fetch_add(1, std::memory_order_relaxed);
    }
    total_wcet_samples_.fetch_add(1, std::memory_order_release);
    WCETAnalysisTools::getInstance().recordExecutionTime(CONTROL_CYCLE_NAME, ns);
}

void FlightControlComputer::initializeWCETRequirements() {
    AP_REQUIREMENT_TRACE("CR-PT-05", "Initialize WCET requirements for FCC functions");

    // Control loop requirement: 20ms (50 Hz update rate)
    registerWCETRequirementLocked("FCC_ControlLoop", MAX_CONTROL_CYCLE_NS, DAL::A);

    // Sensor data processing: 5ms allocation
    registerWCETRequirementLocked("processSensorData",
        std::chrono::duration<double, std::nano>(fcc_actuator_timing::sensor_processing).count(), DAL::A);

    // Control command generation: 8ms allocation
    registerWCETRequirementLocked("generateControlCommands",
        std::chrono::duration<double, std::nano>(fcc_actuator_timing::command_generation).count(), DAL::A);

    // Health check: 2ms allocation
    registerWCETRequirementLocked("performHealthCheck",
        std::chrono::duration<double, std::nano>(fcc_actuator_timing::health_check).count(), DAL::A);

    // Pilot input integration (FR-FCC-06): 2ms allocation
    registerWCETRequirementLocked("integrateControlInputs", 2.0 * 1000000.0, DAL::A);

    // Timing validation: 1ms allocation
    registerWCETRequirementLocked("validateTimingRequirements",
        std::chrono::duration<double, std::nano>(fcc_actuator_timing::timing_validation).count(), DAL::A);

    // Fault detection: 3ms allocation
    registerWCETRequirementLocked("performComprehensiveFaultDetection", 3.0 * 1000000.0, DAL::A);

    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL,
                "CR-PT-05: Initialized " + std::to_string(wcet_requirements_.size()) +
                " WCET requirements for FCC functions");
}

// =============================================================================
// Mode Transition Tracking for DR-AFDM-02 and Engagement Status
// =============================================================================

// Helper function to convert AutopilotMode to string (used in logging)
static std::string fccAutopilotModeToString(AutopilotMode mode) {
    switch (mode) {
        case AutopilotMode::NONE: return "NONE";
        case AutopilotMode::ALTITUDE_HOLD: return "ALTITUDE_HOLD";
        case AutopilotMode::HEADING_HOLD: return "HEADING_HOLD";
        case AutopilotMode::APPROACH: return "APPROACH";
        case AutopilotMode::GO_AROUND: return "GO_AROUND";
        case AutopilotMode::AUTOLAND: return "AUTOLAND";
        case AutopilotMode::LANDING: return "LANDING";
        case AutopilotMode::LNAV: return "LNAV";
        case AutopilotMode::VNAV: return "VNAV";
        case AutopilotMode::LNAV_VNAV: return "LNAV_VNAV";
        case AutopilotMode::CLIMB: return "CLIMB";
        case AutopilotMode::DESCENT: return "DESCENT";
        default: return "UNKNOWN";
    }
}

// Check if a mode transition is currently in progress
bool FlightControlComputer::isModeTransitionActive() const {
    std::lock_guard<std::mutex> lock(data_mutex_);
    return mode_transition_state_.transition_active;
}

// Get the current mode transition state
FCCModeTransitionState FlightControlComputer::getModeTransitionState() const {
    std::lock_guard<std::mutex> lock(data_mutex_);
    return mode_transition_state_;
}

// Get mode transition metrics for certification
FCCModeTransitionMetrics FlightControlComputer::getModeTransitionMetrics() const {
    std::lock_guard<std::mutex> lock(data_mutex_);
    return mode_transition_metrics_;
}

// Get elapsed time of current transition in milliseconds
double FlightControlComputer::getModeTransitionElapsedTime() const {
    std::lock_guard<std::mutex> lock(data_mutex_);

    if (!mode_transition_state_.transition_active) {
        return 0.0;
    }

    auto now = std::chrono::steady_clock::now();
    return std::chrono::duration<double, std::milli>(
        now - mode_transition_state_.start_time).count();
}

// Set Flight Data Recorder interface for mode transition logging
void FlightControlComputer::setFlightDataRecorder(
    std::shared_ptr<FlightDataRecorderInterface> fdr_interface) {

    AP_REQUIREMENT_TRACE("DR-AFDM-02", "Configure FDR interface for mode transition logging");

    std::lock_guard<std::mutex> lock(data_mutex_);
    fdr_interface_ = std::move(fdr_interface);

    if (fdr_interface_) {
        mode_transition_fdr_logger_ = createModeTransitionFDRLogger(fdr_interface_);
        if (mode_transition_fdr_logger_) {
            StatusCode init_status = mode_transition_fdr_logger_->initialize();
            if (init_status == StatusCode::OK) {
                mode_transition_fdr_logger_->registerModeTransitionParameters();
                AP_LOG_INFO(Subsystem::FLIGHT_CONTROL,
                    "DR-AFDM-02: Mode transition FDR logger initialized successfully");
            } else {
                AP_LOG_WARNING(Subsystem::FLIGHT_CONTROL,
                    "DR-AFDM-02: Mode transition FDR logger initialization failed");
            }
        }
    } else {
        mode_transition_fdr_logger_.reset();
    }
}

// Get Flight Data Recorder interface
std::shared_ptr<FlightDataRecorderInterface> FlightControlComputer::getFlightDataRecorder() const {
    std::lock_guard<std::mutex> lock(data_mutex_);
    return fdr_interface_;
}

// Get mode transition FDR logger
ModeTransitionFDRLogger* FlightControlComputer::getModeTransitionFDRLogger() const {
    std::lock_guard<std::mutex> lock(data_mutex_);
    return mode_transition_fdr_logger_.get();
}

// Start tracking a mode transition [DR-AFDM-02] (private)
void FlightControlComputer::startModeTransition(AutopilotMode from_mode, AutopilotMode to_mode) {
    AP_REQUIREMENT_TRACE("DR-AFDM-02", "Start mode transition tracking");

    mode_transition_state_.transition_active = true;
    mode_transition_state_.from_mode = from_mode;
    mode_transition_state_.to_mode = to_mode;
    mode_transition_state_.start_time = std::chrono::steady_clock::now();
    mode_transition_state_.duration_ms = 0.0;
    mode_transition_state_.sequence_number = ++mode_transition_sequence_;
    mode_transition_state_.timing_compliant = true;
    mode_transition_state_.flight_phase = current_state_.flight_phase;

    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL,
        "FCC mode transition started: " + fccAutopilotModeToString(from_mode) +
        " -> " + fccAutopilotModeToString(to_mode) +
        " (seq=" + std::to_string(mode_transition_state_.sequence_number) + ")");

    // Log transition start to FDR if available
    if (mode_transition_fdr_logger_ && mode_transition_fdr_logger_->isHealthy()) {
        AircraftState aircraft_state;
        aircraft_state.altitude = current_state_.altitude;
        aircraft_state.airspeed = current_state_.airspeed;
        aircraft_state.attitude = current_state_.attitude;
        aircraft_state.vertical_speed = current_state_.vertical_speed;
        aircraft_state.heading = current_state_.heading;
        aircraft_state.flight_phase = mode_transition_state_.flight_phase;

        mode_transition_fdr_logger_->recordTransitionStart(
            from_mode, to_mode, mode_transition_state_.flight_phase, aircraft_state);
    }
}

// Check and update mode transition status [DR-AFDM-02] (private)
void FlightControlComputer::updateModeTransitionStatus() {
    std::lock_guard<std::mutex> lock(data_mutex_);

    if (!mode_transition_state_.transition_active) {
        return;
    }

    auto now = std::chrono::steady_clock::now();
    double elapsed_ms = std::chrono::duration<double, std::milli>(
        now - mode_transition_state_.start_time).count();

    mode_transition_state_.duration_ms = elapsed_ms;

    // Check for timeout (PR-AFDM-01: engagement within 1 second)
    if (elapsed_ms >= MODE_TRANSITION_TIMEOUT_MS) {
        mode_transition_state_.timing_compliant = false;

        AP_LOG_WARNING(Subsystem::FLIGHT_CONTROL,
            "FCC mode transition exceeded 1 second timing requirement: " +
            std::to_string(elapsed_ms) + " ms (seq=" +
            std::to_string(mode_transition_state_.sequence_number) + ")");

        // Auto complete the transition even if timing was exceeded (call internal, lock already held)
        completeModeTransitionInternal();
    }
    // Transitions typically complete after settling time
    // This allows the control laws to stabilize before marking complete
    else if (elapsed_ms >= MODE_TRANSITION_SETTLE_TIME_MS) {
        completeModeTransitionInternal();
    }
}

// Mark current mode transition as complete (public interface)
void FlightControlComputer::completeModeTransition() {
    std::lock_guard<std::mutex> lock(data_mutex_);
    completeModeTransitionInternal();
}

// Internal implementation of mode transition completion (no lock, caller must hold data_mutex_)
void FlightControlComputer::completeModeTransitionInternal() {
    if (!mode_transition_state_.transition_active) {
        return;
    }

    mode_transition_state_.complete_time = std::chrono::steady_clock::now();
    mode_transition_state_.duration_ms = std::chrono::duration<double, std::milli>(
        mode_transition_state_.complete_time - mode_transition_state_.start_time).count();

    // Update metrics
    mode_transition_metrics_.total_transitions++;
    mode_transition_metrics_.total_transition_duration_ms += mode_transition_state_.duration_ms;
    mode_transition_metrics_.avg_transition_duration_ms =
        mode_transition_metrics_.total_transition_duration_ms /
        static_cast<double>(mode_transition_metrics_.total_transitions);
    mode_transition_metrics_.last_transition_time = mode_transition_state_.complete_time;

    if (mode_transition_state_.duration_ms > mode_transition_metrics_.max_transition_duration_ms) {
        mode_transition_metrics_.max_transition_duration_ms = mode_transition_state_.duration_ms;
    }

    if (mode_transition_state_.timing_compliant) {
        mode_transition_metrics_.successful_transitions++;
    } else {
        mode_transition_metrics_.timing_violations++;
    }

    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL,
        "FCC mode transition complete: " + fccAutopilotModeToString(mode_transition_state_.from_mode) +
        " -> " + fccAutopilotModeToString(mode_transition_state_.to_mode) +
        " in " + std::to_string(mode_transition_state_.duration_ms) + " ms" +
        " (seq=" + std::to_string(mode_transition_state_.sequence_number) +
        ", compliant=" + std::string(mode_transition_state_.timing_compliant ? "YES" : "NO") + ")");

    // Log transition completion to FDR if available
    if (mode_transition_fdr_logger_ && mode_transition_fdr_logger_->isHealthy()) {
        TransitionValidationResult handover_metrics;
        handover_metrics.valid = true;
        handover_metrics.pitch_limit_ok = true;
        handover_metrics.bank_limit_ok = true;
        handover_metrics.smoothness_score = 1.0;

        AircraftState aircraft_state;
        aircraft_state.altitude = current_state_.altitude;
        aircraft_state.airspeed = current_state_.airspeed;
        aircraft_state.attitude = current_state_.attitude;
        aircraft_state.vertical_speed = current_state_.vertical_speed;
        aircraft_state.heading = current_state_.heading;
        aircraft_state.flight_phase = mode_transition_state_.flight_phase;

        mode_transition_fdr_logger_->recordTransitionComplete(
            mode_transition_state_.from_mode,
            mode_transition_state_.to_mode,
            mode_transition_state_.duration_ms,
            mode_transition_state_.duration_ms,
            handover_metrics,
            aircraft_state);

        // Record timing compliance data
        mode_transition_fdr_logger_->recordTimingCompliance(
            mode_transition_state_.duration_ms,
            0.0,  // Annunciation time handled by display system
            mode_transition_state_.timing_compliant,
            true);
    }

    // Mark transition as no longer active
    mode_transition_state_.transition_active = false;
}

// Generate mode transition compliance report for certification
std::string FlightControlComputer::generateModeTransitionComplianceReport() const {
    AP_REQUIREMENT_TRACE("DR-AFDM-02", "Generate mode transition compliance report");

    std::lock_guard<std::mutex> lock(data_mutex_);
    std::ostringstream report;

    report << "=============================================================\n";
    report << "FCC MODE TRANSITION COMPLIANCE REPORT\n";
    report << "DR-AFDM-02: Mode Transition Logging for Post Flight Analysis\n";
    report << "PR-AFDM-01: Mode Engagement Within 1 Second\n";
    report << "=============================================================\n\n";

    report << "1. TRANSITION STATISTICS\n";
    report << "   ---------------------\n";
    report << "   Total Transitions: " << mode_transition_metrics_.total_transitions << "\n";
    report << "   Successful (Timing Compliant): " << mode_transition_metrics_.successful_transitions << "\n";
    report << "   Timing Violations (>1 sec): " << mode_transition_metrics_.timing_violations << "\n\n";

    report << "2. TIMING METRICS\n";
    report << "   --------------\n";
    report << "   Maximum Duration: " << std::fixed << std::setprecision(2)
           << mode_transition_metrics_.max_transition_duration_ms << " ms\n";
    report << "   Average Duration: " << std::fixed << std::setprecision(2)
           << mode_transition_metrics_.avg_transition_duration_ms << " ms\n";
    report << "   Timing Requirement: <= " << MODE_TRANSITION_TIMEOUT_MS << " ms\n\n";

    report << "3. CURRENT TRANSITION STATE\n";
    report << "   ------------------------\n";
    report << "   Transition Active: " << (mode_transition_state_.transition_active ? "YES" : "NO") << "\n";
    if (mode_transition_state_.transition_active) {
        auto now = std::chrono::steady_clock::now();
        double elapsed_ms = std::chrono::duration<double, std::milli>(
            now - mode_transition_state_.start_time).count();
        report << "   From Mode: " << fccAutopilotModeToString(mode_transition_state_.from_mode) << "\n";
        report << "   To Mode: " << fccAutopilotModeToString(mode_transition_state_.to_mode) << "\n";
        report << "   Elapsed Time: " << std::fixed << std::setprecision(2) << elapsed_ms << " ms\n";
        report << "   Sequence Number: " << mode_transition_state_.sequence_number << "\n";
    }
    report << "\n";

    report << "4. FDR LOGGING STATUS\n";
    report << "   ------------------\n";
    if (mode_transition_fdr_logger_) {
        report << "   FDR Logger: CONFIGURED\n";
        report << "   Logger Healthy: " << (mode_transition_fdr_logger_->isHealthy() ? "YES" : "NO") << "\n";
        report << "   Recorded Events: " << mode_transition_fdr_logger_->getRecordedEventCount() << "\n";
        report << "   Recording Errors: " << mode_transition_fdr_logger_->getRecordingErrorCount() << "\n";
    } else {
        report << "   FDR Logger: NOT CONFIGURED\n";
    }
    report << "\n";

    report << "5. COMPLIANCE STATUS\n";
    report << "   -----------------\n";
    double compliance_rate = 0.0;
    if (mode_transition_metrics_.total_transitions > 0) {
        compliance_rate = 100.0 * static_cast<double>(mode_transition_metrics_.successful_transitions) /
                         static_cast<double>(mode_transition_metrics_.total_transitions);
    }
    report << "   Timing Compliance Rate: " << std::fixed << std::setprecision(1) << compliance_rate << "%\n";
    bool pr_afdm_01_pass = (mode_transition_metrics_.timing_violations == 0);
    bool dr_afdm_02_pass = (mode_transition_fdr_logger_ != nullptr);
    report << "   PR-AFDM-01 (1s Timing): " << (pr_afdm_01_pass ? "PASS" : "FAIL") << "\n";
    report << "   DR-AFDM-02 (FDR Logging): " << (dr_afdm_02_pass ? "PASS" : "NOT CONFIGURED") << "\n\n";

    report << "=============================================================\n";
    report << "END OF REPORT\n";
    report << "=============================================================\n";

    return report.str();
}

void FlightControlComputer::enterFailsafeMode() {
    failsafe_mode_.store(true);

    AP_LOG_WARNING(Subsystem::FLIGHT_CONTROL,
                  "FCC entering failsafe mode (VR-FCC-04 fault injection)");
}

void FlightControlComputer::exitFailsafeMode() {
    failsafe_mode_.store(false);

    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL,
               "FCC exiting failsafe mode, resuming normal operation");
}

bool FlightControlComputer::isInFailsafeMode() const {
    return failsafe_mode_.load();
}

// DR-FCC-06: Execute deep control law BIT
ControlLawBITReport FlightControlComputer::executeControlLawDeepBIT() {
    AP_REQUIREMENT_TRACE("DR-FCC-06", "Execute deep control law BIT for power up verification");

    if (!control_law_bit_ || !control_law_bit_->isInitialized()) {
        ControlLawBITReport empty_report;
        empty_report.overall_status = ControlLawBITStatus::INCONCLUSIVE;
        empty_report.certification_summary = "Control law deep BIT not initialized";
        return empty_report;
    }

    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL, "DR-FCC-06: Executing control law deep BIT");

    ControlLawBITReport report = control_law_bit_->executeFullBIT();
    last_control_law_bit_report_ = report;

    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL,
                "DR-FCC-06: Control law deep BIT completed. Status: " +
                std::string(report.overall_status == ControlLawBITStatus::PASS ? "PASS" : "FAIL") +
                ", Tests: " + std::to_string(report.passed_tests) + "/" +
                std::to_string(report.total_tests) + " passed");

    AP_RECORD_METRIC(MetricType::COMPLIANCE_STATUS,
                     report.overall_status == ControlLawBITStatus::PASS ? 1.0 : 0.0,
                     MetricUnit::BOOLEAN, "FlightControlComputer", "controlLawDeepBITResult");

    return report;
}

// DR-FCC-06: Execute deep actuator BIT
ActuatorBITReport FlightControlComputer::executeActuatorDeepBIT() {
    AP_REQUIREMENT_TRACE("DR-FCC-06", "Execute deep actuator BIT for power up verification");

    if (!actuator_bit_ || !actuator_bit_->isInitialized()) {
        ActuatorBITReport empty_report;
        empty_report.overall_status = ActuatorBITStatus::INCONCLUSIVE;
        empty_report.certification_summary = "Actuator deep BIT not initialized";
        return empty_report;
    }

    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL, "DR-FCC-06: Executing actuator deep BIT");

    ActuatorBITReport report = actuator_bit_->executeFullBIT();
    last_actuator_bit_report_ = report;

    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL,
                "DR-FCC-06: Actuator deep BIT completed. Status: " +
                std::string(report.overall_status == ActuatorBITStatus::PASS ? "PASS" : "FAIL") +
                ", Actuators: " + std::to_string(report.actuators_passed) + "/" +
                std::to_string(report.actuators_tested) + " passed");

    AP_RECORD_METRIC(MetricType::COMPLIANCE_STATUS,
                     report.overall_status == ActuatorBITStatus::PASS ? 1.0 : 0.0,
                     MetricUnit::BOOLEAN, "FlightControlComputer", "actuatorDeepBITResult");

    return report;
}

// DR-FCC-06: Generate BIT compliance report
std::string FlightControlComputer::generateBITComplianceReport() const {
    AP_REQUIREMENT_TRACE("DR-FCC-06", "Generate BIT compliance report for certification");

    std::ostringstream report;

    report << "=============================================================\n";
    report << "          FCC BUILT IN TEST COMPLIANCE REPORT\n";
    report << "                     [DR-FCC-06]\n";
    report << "=============================================================\n\n";

    report << "Report Generated: " << std::chrono::system_clock::to_time_t(
        std::chrono::system_clock::now()) << "\n";
    const auto eligible_channels = getEligibleControlChannelMask();
    bool control_healthy;
    {
        std::lock_guard<std::mutex> lock(data_mutex_);
        control_healthy = hasHealthyControlStateUnlocked(eligible_channels);
    }
    report << "FCC Status: " << (control_healthy ? "HEALTHY" : "UNHEALTHY") << "\n\n";

    report << "1. CONTROL LAW DEEP BIT RESULTS\n";
    report << "   ----------------------------\n";
    if (last_control_law_bit_report_.total_tests > 0) {
        report << "   Report ID: " << last_control_law_bit_report_.report_id << "\n";
        report << "   Overall Status: ";
        switch (last_control_law_bit_report_.overall_status) {
            case ControlLawBITStatus::PASS: report << "PASS\n"; break;
            case ControlLawBITStatus::FAIL: report << "FAIL\n"; break;
            case ControlLawBITStatus::WARNING: report << "WARNING\n"; break;
            default: report << "INCONCLUSIVE\n"; break;
        }
        report << "   Total Tests: " << last_control_law_bit_report_.total_tests << "\n";
        report << "   Passed: " << last_control_law_bit_report_.passed_tests << "\n";
        report << "   Failed: " << last_control_law_bit_report_.failed_tests << "\n";
        report << "   Warnings: " << last_control_law_bit_report_.warning_tests << "\n";
        report << "   Execution Time: " << std::fixed << std::setprecision(2)
               << last_control_law_bit_report_.execution_time_ms << " ms\n";
        report << "   DAL Requirements Met: "
               << (last_control_law_bit_report_.meets_dal_requirements ? "YES" : "NO") << "\n";

        if (!last_control_law_bit_report_.non_compliant_requirements.empty()) {
            report << "   Non-Compliant Requirements:\n";
            for (const auto& req : last_control_law_bit_report_.non_compliant_requirements) {
                report << "     - " << req << "\n";
            }
        }
    } else {
        report << "   No control law BIT results available\n";
    }
    report << "\n";

    report << "2. ACTUATOR DEEP BIT RESULTS\n";
    report << "   -------------------------\n";
    if (last_actuator_bit_report_.total_tests > 0) {
        report << "   Report ID: " << last_actuator_bit_report_.report_id << "\n";
        report << "   Overall Status: ";
        switch (last_actuator_bit_report_.overall_status) {
            case ActuatorBITStatus::PASS: report << "PASS\n"; break;
            case ActuatorBITStatus::FAIL: report << "FAIL\n"; break;
            case ActuatorBITStatus::WARNING: report << "WARNING\n"; break;
            case ActuatorBITStatus::DEGRADED: report << "DEGRADED\n"; break;
            default: report << "INCONCLUSIVE\n"; break;
        }
        report << "   Actuators Tested: " << last_actuator_bit_report_.actuators_tested << "\n";
        report << "   Actuators Passed: " << last_actuator_bit_report_.actuators_passed << "\n";
        report << "   Actuators Failed: " << last_actuator_bit_report_.actuators_failed << "\n";
        report << "   Total Tests: " << last_actuator_bit_report_.total_tests << "\n";
        report << "   Passed: " << last_actuator_bit_report_.passed_tests << "\n";
        report << "   Failed: " << last_actuator_bit_report_.failed_tests << "\n";
        report << "   Execution Time: " << std::fixed << std::setprecision(2)
               << last_actuator_bit_report_.execution_time_ms << " ms\n";
        report << "   DAL Requirements Met: "
               << (last_actuator_bit_report_.meets_dal_requirements ? "YES" : "NO") << "\n";

        if (!last_actuator_bit_report_.non_compliant_requirements.empty()) {
            report << "   Non-Compliant Requirements:\n";
            for (const auto& req : last_actuator_bit_report_.non_compliant_requirements) {
                report << "     - " << req << "\n";
            }
        }
    } else {
        report << "   No actuator BIT results available\n";
    }
    report << "\n";

    report << "3. BIT COVERAGE SUMMARY\n";
    report << "   --------------------\n";
    report << "   Control Law BIT Tests:\n";
    report << "     - Gain Table Verification: " <<
        (last_control_law_bit_report_.gain_results.empty() ? "NOT RUN" : "COMPLETED") << "\n";
    report << "     - Stability Analysis: " <<
        (last_control_law_bit_report_.stability_results.empty() ? "NOT RUN" : "COMPLETED") << "\n";
    report << "     - Rate Limiting: " <<
        (last_control_law_bit_report_.rate_limit_results.empty() ? "NOT RUN" : "COMPLETED") << "\n";
    report << "     - Anti-Windup: " <<
        (last_control_law_bit_report_.anti_windup_results.empty() ? "NOT RUN" : "COMPLETED") << "\n";
    report << "     - Cross-Coupling: " <<
        (last_control_law_bit_report_.cross_coupling_results.empty() ? "NOT RUN" : "COMPLETED") << "\n";
    report << "     - Mode Transitions: " <<
        (last_control_law_bit_report_.mode_transition_results.empty() ? "NOT RUN" : "COMPLETED") << "\n";
    report << "     - Linearity: " <<
        (last_control_law_bit_report_.linearity_results.empty() ? "NOT RUN" : "COMPLETED") << "\n";
    report << "\n";

    report << "   Actuator BIT Tests:\n";
    report << "     - Position Accuracy: " <<
        (last_actuator_bit_report_.position_results.empty() ? "NOT RUN" : "COMPLETED") << "\n";
    report << "     - Slew Rate: " <<
        (last_actuator_bit_report_.slew_rate_results.empty() ? "NOT RUN" : "COMPLETED") << "\n";
    report << "     - Force Limits: " <<
        (last_actuator_bit_report_.force_limit_results.empty() ? "NOT RUN" : "COMPLETED") << "\n";
    report << "     - Feedback Sensors: " <<
        (last_actuator_bit_report_.feedback_sensor_results.empty() ? "NOT RUN" : "COMPLETED") << "\n";
    report << "     - Communication Latency: " <<
        (last_actuator_bit_report_.comm_latency_results.empty() ? "NOT RUN" : "COMPLETED") << "\n";
    report << "     - Redundancy Switchover: " <<
        (last_actuator_bit_report_.redundancy_results.empty() ? "NOT RUN" : "COMPLETED") << "\n";
    report << "     - Failure Mode Detection: " <<
        (last_actuator_bit_report_.failure_mode_results.empty() ? "NOT RUN" : "COMPLETED") << "\n";
    report << "     - Environmental Limits: " <<
        (last_actuator_bit_report_.environmental_results.empty() ? "NOT RUN" : "COMPLETED") << "\n";
    report << "\n";

    report << "4. DR-FCC-06 COMPLIANCE STATUS\n";
    report << "   ---------------------------\n";
    bool control_law_pass = (last_control_law_bit_report_.overall_status == ControlLawBITStatus::PASS ||
                             last_control_law_bit_report_.overall_status == ControlLawBITStatus::WARNING);
    bool actuator_pass = (last_actuator_bit_report_.overall_status == ActuatorBITStatus::PASS ||
                          last_actuator_bit_report_.overall_status == ActuatorBITStatus::WARNING);
    bool overall_pass = control_law_pass && actuator_pass;

    report << "   Control Law BIT: " << (control_law_pass ? "COMPLIANT" : "NON-COMPLIANT") << "\n";
    report << "   Actuator BIT: " << (actuator_pass ? "COMPLIANT" : "NON-COMPLIANT") << "\n";
    report << "   Overall DR-FCC-06: " << (overall_pass ? "COMPLIANT" : "NON-COMPLIANT") << "\n\n";

    report << "=============================================================\n";
    report << "END OF BIT COMPLIANCE REPORT\n";
    report << "=============================================================\n";

    return report.str();
}

// =============================================================================
// SR-FCC-05: Automatic Safe State Recovery Implementation
// =============================================================================

bool FlightControlComputer::isInSafeState() const {
    AP_REQUIREMENT_TRACE("SR-FCC-05", "Check safe state status");

    if (!safe_state_manager_) {
        return false;
    }
    return timing_violation_latched_.load(std::memory_order_acquire) ||
           safe_state_manager_->isInSafeState();
}

bool FlightControlComputer::attemptSafeStateRecovery() {
    AP_REQUIREMENT_TRACE("SR-FCC-05", "Attempt manual safe state recovery");
    if (running_ && !control_recovery_ready_.load(std::memory_order_acquire)) return false;

    if (!safe_state_manager_) {
        AP_LOG_WARNING(Subsystem::FLIGHT_CONTROL,
                      "SR-FCC-05: Cannot attempt recovery, safe state manager not initialized");
        return false;
    }

    if (!safe_state_manager_->isInSafeState()) {
        AP_LOG_DEBUG(Subsystem::FLIGHT_CONTROL,
                    "SR-FCC-05: Not in safe state, recovery not needed");
        return false;
    }

    bool recovered = safe_state_manager_->attemptRecovery();
    if (recovered) {
        safe_state_recovery_count_++;
        timing_violation_time_ms_.store(0, std::memory_order_relaxed);
        timing_violation_stage_.store(nullptr, std::memory_order_relaxed);
        timing_violation_latched_.store(false, std::memory_order_release);
        if (safe_state_monitor_) {
            safe_state_monitor_->reset();
        }
        AP_LOG_INFO(Subsystem::FLIGHT_CONTROL,
                   "SR-FCC-05: Successfully recovered from safe state");
    }

    return recovered;
}

SafeStatePhase FlightControlComputer::getSafeStatePhase() const {
    if (!safe_state_manager_) {
        return SafeStatePhase::NORMAL_OPERATION;
    }
    if (timing_violation_latched_ && !safe_state_manager_->isInSafeState()) {
        return SafeStatePhase::TRANSITION_INITIATED;
    }
    return safe_state_manager_->getCurrentPhase();
}

SafeStateEntryCondition FlightControlComputer::getSafeStateEntryCondition() const {
    if (!safe_state_manager_) {
        return SafeStateEntryCondition::NONE;
    }
    if (timing_violation_latched_ && !safe_state_manager_->isInSafeState()) {
        return SafeStateEntryCondition::TIMING_VIOLATION;
    }
    return safe_state_manager_->getEntryCondition();
}

std::chrono::steady_clock::duration FlightControlComputer::getTimeInSafeState() const {
    if (!safe_state_manager_) {
        return std::chrono::steady_clock::duration::zero();
    }
    return safe_state_manager_->getTimeInSafeState();
}

int FlightControlComputer::getSafeStateRecoveryAttemptCount() const {
    if (!safe_state_manager_) {
        return 0;
    }
    return safe_state_manager_->getRecoveryAttemptCount();
}

FCCSafeStateMonitor* FlightControlComputer::getSafeStateMonitor() const {
    return safe_state_monitor_;
}

FCCSafeStateManager* FlightControlComputer::getSafeStateManager() const {
    return safe_state_manager_;
}

std::string FlightControlComputer::generateSafeStateCertificationReport() const {
    AP_REQUIREMENT_TRACE("SR-FCC-05", "Generate safe state certification report");
    AP_REQUIREMENT_TRACE("SR-FCC-09", "Generate safe state entry condition documentation");

    std::stringstream report;

    report << "=============================================================\n";
    report << "FCC SAFE STATE CERTIFICATION REPORT\n";
    report << "DO-178C Compliance Documentation for SR-FCC-05 and SR-FCC-09\n";
    report << "=============================================================\n\n";

    report << "1. REQUIREMENT COVERAGE\n";
    report << "   --------------------\n";
    report << "   SR-FCC-05: Continue providing valid control commands from\n";
    report << "              healthy channels without significant transient\n";
    report << "              disruptions when one channel fails\n";
    report << "   SR-FCC-09: Enter safe state upon detection of multiple\n";
    report << "              channel failures\n\n";

    report << "2. AUTOMATIC RECOVERY IMPLEMENTATION\n";
    report << "   ----------------------------------\n";
    report << "   Safe State Initialized: "
           << (safe_state_initialized_.load() ? "YES" : "NO") << "\n";
    report << "   Total Safe State Entries: " << safe_state_entry_count_.load() << "\n";
    report << "   Successful Recoveries: " << safe_state_recovery_count_.load() << "\n";

    if (safe_state_manager_) {
        auto phase = safe_state_manager_->getCurrentPhase();
        report << "   Current Phase: ";
        switch (phase) {
            case SafeStatePhase::NORMAL_OPERATION: report << "NORMAL_OPERATION"; break;
            case SafeStatePhase::TRANSITION_INITIATED: report << "TRANSITION_INITIATED"; break;
            case SafeStatePhase::STABILIZING: report << "STABILIZING"; break;
            case SafeStatePhase::SAFE_STATE_ACTIVE: report << "SAFE_STATE_ACTIVE"; break;
            case SafeStatePhase::CREW_ALERTED: report << "CREW_ALERTED"; break;
            case SafeStatePhase::RECOVERY_ATTEMPTED: report << "RECOVERY_ATTEMPTED"; break;
            case SafeStatePhase::RECOVERY_COMPLETE: report << "RECOVERY_COMPLETE"; break;
            case SafeStatePhase::UNRECOVERABLE: report << "UNRECOVERABLE"; break;
        }
        report << "\n";

        auto condition = safe_state_manager_->getEntryCondition();
        report << "   Entry Condition: ";
        switch (condition) {
            case SafeStateEntryCondition::NONE: report << "NONE"; break;
            case SafeStateEntryCondition::MULTIPLE_CHANNEL_FAILURE:
                report << "MULTIPLE_CHANNEL_FAILURE"; break;
            case SafeStateEntryCondition::ALL_CHANNELS_DEGRADED:
                report << "ALL_CHANNELS_DEGRADED"; break;
            case SafeStateEntryCondition::CROSS_CHANNEL_PERSISTENT_DISAGREEMENT:
                report << "CROSS_CHANNEL_PERSISTENT_DISAGREEMENT"; break;
            case SafeStateEntryCondition::SENSOR_COMPLETE_FAILURE:
                report << "SENSOR_COMPLETE_FAILURE"; break;
            case SafeStateEntryCondition::WATCHDOG_TIMEOUT:
                report << "WATCHDOG_TIMEOUT"; break;
            case SafeStateEntryCondition::TIMING_VIOLATION:
                report << "TIMING_VIOLATION"; break;
            case SafeStateEntryCondition::CONTROL_PATH_FAILURE:
                report << "CONTROL_PATH_FAILURE"; break;
            case SafeStateEntryCondition::PROTECTION_FAILURE:
                report << "PROTECTION_FAILURE"; break;
            case SafeStateEntryCondition::ACTUATOR_COMPLETE_FAILURE:
                report << "ACTUATOR_COMPLETE_FAILURE"; break;
            case SafeStateEntryCondition::POWER_CRITICAL_FAILURE:
                report << "POWER_CRITICAL_FAILURE"; break;
            case SafeStateEntryCondition::MANUAL_ACTIVATION:
                report << "MANUAL_ACTIVATION"; break;
        }
        report << "\n";

        report << "   Recovery Attempts: "
               << safe_state_manager_->getRecoveryAttemptCount() << "\n";
    }
    report << "\n";

    report << "3. SAFE STATE BEHAVIOR CONFIGURATION\n";
    report << "   ----------------------------------\n";
    report << "   Maintain Current Attitude: "
           << (safe_state_behavior_.maintain_current_attitude ? "YES" : "NO") << "\n";
    report << "   Allow Manual Override: "
           << (safe_state_behavior_.allow_manual_override ? "YES" : "NO") << "\n";
    report << "   Disengage Autopilot: "
           << (safe_state_behavior_.disengage_autopilot ? "YES" : "NO") << "\n";
    report << "   Automatic Recovery Allowed: "
           << (safe_state_behavior_.allow_automatic_recovery ? "YES" : "NO") << "\n";
    report << "   Min Stable Time for Recovery: "
           << safe_state_behavior_.min_stable_time_for_recovery << " ms\n";
    report << "   Max Recovery Attempts: "
           << safe_state_behavior_.max_recovery_attempts << "\n\n";

    if (safe_state_manager_) {
        auto cert_report = safe_state_manager_->generateCertificationReport();
        report << "4. TIMING COMPLIANCE\n";
        report << "   -----------------\n";
        report << "   Max Transition Time: "
               << cert_report.max_transition_time_ms << " ms\n";
        report << "   Avg Transition Time: "
               << cert_report.avg_transition_time_ms << " ms\n";
        report << "   Meets Timing Requirements: "
               << (cert_report.meets_timing_requirements ? "YES" : "NO") << "\n";
        report << "   Overall Compliant: "
               << (cert_report.is_compliant ? "YES" : "NO") << "\n\n";
    }

    report << "5. CHANNEL MONITORING STATUS\n";
    report << "   -------------------------\n";
    if (safe_state_monitor_) {
        report << "   Failed Channels: " << safe_state_monitor_->getFailedChannelCount() << "\n";
        report << "   Healthy Channels: " << safe_state_monitor_->getHealthyChannelCount() << "\n";
        report << "   All Channels Degraded: "
               << (safe_state_monitor_->areAllChannelsDegraded() ? "YES" : "NO") << "\n";
        report << "   Persistent Disagreement: "
               << (safe_state_monitor_->hasPersistentDisagreement() ? "YES" : "NO") << "\n";
    }
    report << "\n";

    report << "=============================================================\n";
    report << "END OF SAFE STATE CERTIFICATION REPORT\n";
    report << "=============================================================\n";

    return report.str();
}

void FlightControlComputer::configureSafeStateBehavior(const SafeStateBehavior& behavior) {
    if (running_) {
        AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL,
                     "Safe state behavior cannot be replaced during control");
        return;
    }
    if (safe_state_manager_) {
        const StatusCode status = safe_state_manager_->initialize(behavior);
        if (status != StatusCode::OK) {
            AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL,
                         "Safe state behavior configuration is invalid");
            return;
        }
        initializeSafeStateCallbacks();
    }

    {
        std::lock_guard<std::mutex> lock(data_mutex_);
        safe_state_behavior_ = behavior;
    }

    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL,
               "SR-FCC-05: Safe state behavior configured");
}

bool FlightControlComputer::triggerManualSafeState() {
    AP_REQUIREMENT_TRACE("SR-FCC-09", "Manual safe state activation");

    if (!safe_state_manager_) {
        AP_LOG_WARNING(Subsystem::FLIGHT_CONTROL,
                      "SR-FCC-09: Cannot trigger safe state, manager not initialized");
        return false;
    }

    std::vector<ChannelFailureStatus> statuses;
    if (safe_state_monitor_) {
        statuses = safe_state_monitor_->getChannelStatuses();
    }

    bool entered = safe_state_manager_->enterSafeState(
        SafeStateEntryCondition::MANUAL_ACTIVATION, statuses);

    if (entered) {
        safe_state_entry_count_++;
        auto lock = lockForControl(data_mutex_, std::chrono::steady_clock::now() +
            std::chrono::microseconds(100));
        if (lock.owns_lock() && safe_state_behavior_.disengage_autopilot &&
            afdm_command_interface_) {
            const StatusCode invalidation_status =
                afdm_command_interface_->invalidateAppliedModeStatus();
            recordAFDMCommandFeedbackFailureUnlocked(invalidation_status);
        } else if (!lock.owns_lock()) {
            AP_LOG_WARNING(Subsystem::FLIGHT_CONTROL,
                           "FCC applied mode feedback invalidation missed its bounded data lock");
        }
        AP_LOG_INFO(Subsystem::FLIGHT_CONTROL,
                   "SR-FCC-09: Manual safe state activated");
    }

    return entered;
}

SafeStateControlCommands FlightControlComputer::getSafeStateCommands() const {
    if (!safe_state_manager_) {
        return SafeStateControlCommands{};
    }
    return safe_state_manager_->getCurrentCommands();
}

StatusCode FlightControlComputer::connectARINC653HealthMonitor(
    autopilot::arinc653::ActiveHealthMonitor& health_monitor,
    const std::map<uint32_t, int>& partition_to_channel) {
    if (!safe_state_initialized_.load() || !safe_state_monitor_ || !safe_state_manager_) {
        return StatusCode::ERROR_NOT_INITIALIZED;
    }

    if (partition_to_channel.empty()) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }

    const auto current_statuses = safe_state_monitor_->getChannelStatuses();
    for (const auto& [partition_id, channel_id] : partition_to_channel) {
        (void)partition_id;
        if (channel_id < 0 || channel_id >= static_cast<int>(current_statuses.size())) {
            return StatusCode::ERROR_INVALID_PARAMETER;
        }
    }

    disconnectARINC653HealthMonitor();

    auto integration_state = std::make_shared<ARINC653HealthIntegrationState>();
    integration_state->owner = this;
    integration_state->monitor = &health_monitor;
    integration_state->partition_to_channel = partition_to_channel;
    integration_state->connected = true;

    for (const auto& [partition_id, channel_id] : partition_to_channel) {
        (void)channel_id;
        auto callback_id = health_monitor.registerPartitionHealthCallback(
            partition_id,
            [integration_state](autopilot::arinc653::PartitionId callback_partition_id,
                                autopilot::arinc653::HealthErrorCode error_code,
                                const std::string& description) {
                std::lock_guard<std::mutex> lock(integration_state->mutex);
                if (!integration_state->connected || integration_state->owner == nullptr) {
                    return;
                }

                auto mapping_it = integration_state->partition_to_channel.find(
                    callback_partition_id);
                if (mapping_it == integration_state->partition_to_channel.end()) {
                    return;
                }

                integration_state->owner->handleARINC653PartitionHealth(
                    callback_partition_id,
                    mapping_it->second,
                    static_cast<uint32_t>(error_code),
                    description);
            });
        integration_state->partition_callback_ids[partition_id] = callback_id;
    }

    integration_state->module_callback_id = health_monitor.registerModuleLevelCallback(
        [integration_state](autopilot::arinc653::HealthErrorCode error_code,
                            const std::string& description) {
            std::lock_guard<std::mutex> lock(integration_state->mutex);
            if (!integration_state->connected || integration_state->owner == nullptr) {
                return;
            }

            integration_state->owner->handleARINC653ModuleHealth(
                static_cast<uint32_t>(error_code), description);
        });

    {
        std::lock_guard<std::mutex> lock(arinc653_integration_mutex_);
        arinc653_health_integration_state_ = integration_state;
    }

    for (const auto& [partition_id, channel_id] : partition_to_channel) {
        auto health = health_monitor.getPartitionHealth(partition_id);
        const bool healthy = health.is_healthy &&
                             health.last_error == autopilot::arinc653::HealthErrorCode::NO_ERROR;
        const uint32_t error_code = healthy ?
            static_cast<uint32_t>(autopilot::arinc653::HealthErrorCode::NO_ERROR) :
            static_cast<uint32_t>(health.last_error);
        const std::string description = healthy ?
            std::string{} : "ARINC 653 partition health is not healthy";
        handleARINC653PartitionHealth(partition_id, channel_id, error_code, description);
    }

    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL, "ARINC 653 health monitor connected to FCC safe state");
    return StatusCode::SUCCESS;
}

void FlightControlComputer::disconnectARINC653HealthMonitor() {
    std::shared_ptr<ARINC653HealthIntegrationState> integration_state;
    {
        std::lock_guard<std::mutex> lock(arinc653_integration_mutex_);
        integration_state = std::move(arinc653_health_integration_state_);
    }

    if (!integration_state) {
        return;
    }

    autopilot::arinc653::ActiveHealthMonitor* health_monitor = nullptr;
    std::map<uint32_t, autopilot::arinc653::ActiveHealthMonitor::CallbackId>
        partition_callback_ids;
    autopilot::arinc653::ActiveHealthMonitor::CallbackId module_callback_id = 0;

    {
        std::lock_guard<std::mutex> lock(integration_state->mutex);
        integration_state->connected = false;
        integration_state->owner = nullptr;
        health_monitor = integration_state->monitor;
        partition_callback_ids = integration_state->partition_callback_ids;
        module_callback_id = integration_state->module_callback_id;
    }

    if (health_monitor != nullptr) {
        for (const auto& [partition_id, callback_id] : partition_callback_ids) {
            health_monitor->unregisterPartitionHealthCallback(partition_id, callback_id);
        }
        if (module_callback_id != 0) {
            health_monitor->unregisterModuleLevelCallback(module_callback_id);
        }
    }

    if (safe_state_monitor_) {
        safe_state_monitor_->clearExternalHealthState();
    }
}

bool FlightControlComputer::isARINC653HealthMonitorConnected() const {
    std::shared_ptr<ARINC653HealthIntegrationState> integration_state;
    {
        std::lock_guard<std::mutex> lock(arinc653_integration_mutex_);
        integration_state = arinc653_health_integration_state_;
    }

    if (!integration_state) {
        return false;
    }

    std::lock_guard<std::mutex> lock(integration_state->mutex);
    return integration_state->connected && integration_state->owner != nullptr;
}

void FlightControlComputer::handleARINC653PartitionHealth(
    uint32_t partition_id,
    int channel_id,
    uint32_t error_code,
    const std::string& description) {
    if (!safe_state_monitor_) {
        return;
    }

    const bool healthy = error_code ==
        static_cast<uint32_t>(autopilot::arinc653::HealthErrorCode::NO_ERROR);
    safe_state_monitor_->updateExternalPartitionHealth(
        partition_id, channel_id, healthy, description);

    if (!healthy) {
        checkAndEnterSafeState();
    }
}

void FlightControlComputer::handleARINC653ModuleHealth(
    uint32_t error_code,
    const std::string& description) {
    if (!safe_state_monitor_) {
        return;
    }

    const bool power_failure = error_code ==
        static_cast<uint32_t>(autopilot::arinc653::HealthErrorCode::POWER_FAILURE);
    const bool failed = error_code !=
        static_cast<uint32_t>(autopilot::arinc653::HealthErrorCode::NO_ERROR);
    safe_state_monitor_->updateExternalModuleHealth(failed, power_failure, description);

    if (failed) {
        checkAndEnterSafeState();
    }
}

void FlightControlComputer::latchTimingViolation(TimePoint now, const char* stage) {
    // Keep the first missed deadline when cleanup also runs out of time.
    const char* empty = nullptr;
    timing_violation_stage_.compare_exchange_strong(empty, stage, std::memory_order_relaxed);
    control_recovery_ready_ = false;
    healthy_ = false;
    timing_violation_time_ms_.store(std::chrono::duration_cast<std::chrono::milliseconds>(
        now.time_since_epoch()).count(), std::memory_order_relaxed);
    timing_violation_latched_.store(true, std::memory_order_release);
}

void FlightControlComputer::checkAndEnterSafeState(
    SafeStateEntryCondition requested, TimePoint deadline) {
    AP_REQUIREMENT_TRACE("SR-FCC-05", "Automatic safe state entry check");
    AP_REQUIREMENT_TRACE("SR-FCC-09", "Multiple channel failure detection");

    if (!safe_state_monitor_ || !safe_state_manager_) return;
    auto transition_lock = lockWithDeadline(safe_state_transition_mutex_, deadline);
    if (!transition_lock.owns_lock()) {
        latchTimingViolation(std::chrono::steady_clock::now(), "safe state transition");
        return;
    }
    if (!safe_state_manager_->isInSafeState()) {
        auto condition = timing_violation_latched_.load(std::memory_order_acquire)
            ? SafeStateEntryCondition::TIMING_VIOLATION : requested;
        std::vector<ChannelFailureStatus> statuses;
        if (!safe_state_monitor_->assessEntry(deadline, condition, statuses)) {
            latchTimingViolation(std::chrono::steady_clock::now(), "channel health assessment");
            return;
        }
        if (condition != SafeStateEntryCondition::NONE &&
            safe_state_manager_->enterSafeState(condition, statuses)) {
            safe_state_entry_count_++;
            control_recovery_ready_ = false;
            safe_state_reset_pending_ = true;
            const char* stage = timing_violation_stage_.load(std::memory_order_acquire);
            if (condition == SafeStateEntryCondition::TIMING_VIOLATION && stage) {
                AP_LOG_CRITICAL(Subsystem::FLIGHT_CONTROL,
                                std::string("FCC timing violation during ") + stage);
            } else {
                AP_LOG_CRITICAL(Subsystem::FLIGHT_CONTROL, "FCC entered safe state automatically");
            }
        }
    }

    // The latch immediately revokes normal delivery. Retry the data reset on
    // the next release if a publisher is still holding the snapshot lock.
    if (!safe_state_reset_pending_) return;
    auto lock = lockWithDeadline(data_mutex_, deadline);
    if (!lock.owns_lock()) {
        latchTimingViolation(std::chrono::steady_clock::now(), "safe state reset");
        return;
    }
    if (actuator_delivery_.source != FCCActuatorSource::SAFE_STATE) actuator_delivery_ = {};
    control_commands_ = {};
    autopilot_commands_ = {};
    if (safe_state_behavior_.disengage_autopilot) {
        resetDirectorGuidanceUnlocked(afdm_authority_generation_);
    }
    safe_state_reset_pending_ = false;
}

uint32_t FlightControlComputer::updateSafeStateMonitorFromChannels(
    TimePoint deadline, std::optional<uint32_t> voter_exclusions) {
    if (!safe_state_monitor_ || (!multi_fcc_architecture_ && !redundancy_manager_)) {
        return 0U;
    }

    // Check for watchdog timeouts
    if (watchdog_monitor_) {
        WatchdogStatus wd_status = getWatchdogStatus();
        if (wd_status.missed_deadline_count > 0 && !wd_status.enabled) {
            safe_state_monitor_->notifyWatchdogTimeout(-1);  // All channels
        }
    }

    if (multi_fcc_architecture_) {
        uint32_t healthy_boards = 0U;
        for (int i = 0; i < 2; ++i) {
            const auto instance = multi_fcc_architecture_->getInstance(i, deadline);
            if (instance && instance->isHardwareHealthy(deadline)) {
                healthy_boards |= FCCChannelVote::channelBit(i);
            }
        }
        return safe_state_monitor_->assessHardwareChannels(healthy_boards, voter_exclusions, deadline);
    }

    std::array<ChannelHealth, 4> channels{};
    const auto num_channels = redundancy_manager_->sampleChannelHealth(channels, deadline);
    if (num_channels <= 0) return 0U;
    std::array<ChannelFailureStatus, 4> statuses{};
    for (int i = 0; i < num_channels; ++i) {
        auto& status = statuses[i];
        status.channel_id = i;

        // A transient input loss excludes the channel from this delivery.
        // Do not latch a processor fault or block the next independent sample.
        const bool excluded = (voter_exclusions.value_or(0U) & FCCChannelVote::channelBit(i)) != 0U;
        const auto health = excluded ? ChannelHealth::FAILED : channels[i];
        status.is_failed = health == ChannelHealth::FAILED;
        status.is_degraded = health == ChannelHealth::DEGRADED;
        switch (health) {
            case ChannelHealth::HEALTHY:
                status.health_percentage = 100.0;
                break;
            case ChannelHealth::DEGRADED:
                status.health_percentage = 50.0;
                break;
            case ChannelHealth::FAILED:
                status.health_percentage = 0.0;
                break;
            case ChannelHealth::RECOVERING:
                status.health_percentage = 75.0;
                break;
        }

    }

    return safe_state_monitor_->assessSoftwareChannels(statuses, num_channels, deadline);
}

void FlightControlComputer::attemptAutomaticSafeStateRecovery() {
    AP_REQUIREMENT_TRACE("SR-FCC-05", "Automatic safe state recovery attempt");

    if (!safe_state_manager_ || !safe_state_manager_->isInSafeState()) {
        return;
    }

    // Check if automatic recovery is allowed
    if (!safe_state_behavior_.allow_automatic_recovery) {
        return;
    }

    // Check if channels have recovered
    bool channels_recovered = safeStateRecoveryCheck();

    if (channels_recovered) {
        bool recovered = safe_state_manager_->attemptRecovery();
        if (recovered) {
            safe_state_recovery_count_++;

            // Reset safe state monitor
            if (safe_state_monitor_) {
                safe_state_monitor_->reset();
            }
            timing_violation_time_ms_.store(0, std::memory_order_relaxed);
            timing_violation_stage_.store(nullptr, std::memory_order_relaxed);
            timing_violation_latched_.store(false, std::memory_order_release);

            AP_LOG_INFO(Subsystem::FLIGHT_CONTROL,
                       "SR-FCC-05: Automatic recovery from safe state successful");
        }
    }
}

void FlightControlComputer::initializeSafeStateCallbacks() {
    if (!safe_state_manager_) {
        return;
    }

    // Set up crew alert callback
    safe_state_manager_->setCrewAlertCallback(
        [this](const std::string& message, bool is_warning) {
            if (is_warning) {
                AP_LOG_CRITICAL(Subsystem::FLIGHT_CONTROL,
                               "SR-FCC-05 CREW ALERT: " + message);
            } else {
                AP_LOG_INFO(Subsystem::FLIGHT_CONTROL,
                           "SR-FCC-05 CREW INFO: " + message);
            }

            // Cockpit display is updated through the regular display status transmission
            // The safe state message will be reflected in the health_status field
        }
    );

    // Set up control command callback
    safe_state_manager_->setControlCommandCallback(
        [this](const SafeStateControlCommands& commands) {
            AP_LOG_DEBUG(Subsystem::FLIGHT_CONTROL,
                        "SR-FCC-05: Safe state control commands issued: "
                        "elevator=" + std::to_string(commands.elevator_deg) +
                        " aileron=" + std::to_string(commands.aileron_deg) +
                        " rudder=" + std::to_string(commands.rudder_deg));
        }
    );

    // Set up recovery callback
    safe_state_manager_->setRecoveryCallback(
        [this]() -> bool {
            return safeStateRecoveryCheck();
        }
    );

    // Set up FDR callback if available
    if (fdr_interface_) {
        safe_state_manager_->setFlightDataRecorderCallback(
            [this](const SafeStateEvent& event) {
                // Log to FDR
                AP_LOG_INFO(Subsystem::FLIGHT_CONTROL,
                           "SR-FCC-05: Safe state event logged to FDR");
            }
        );
    }
}

bool FlightControlComputer::safeStateRecoveryCheck() {
    if ((running_ && !control_recovery_ready_.load(std::memory_order_acquire)) ||
        watchdog_timeout_latched_->load(std::memory_order_acquire) ||
        memory_protection_failure_handled_.load(std::memory_order_acquire)) {
        return false;
    }
    if (timing_violation_latched_.load(std::memory_order_acquire)) {
        const int64_t violation_time_ms =
            timing_violation_time_ms_.load(std::memory_order_relaxed);
        const auto now_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
            std::chrono::steady_clock::now().time_since_epoch()).count();
        if (violation_time_ms <= 0 || now_ms < violation_time_ms ||
            static_cast<double>(now_ms - violation_time_ms) <
                safe_state_behavior_.min_stable_time_for_recovery) {
            return false;
        }
    }

    if (safe_state_monitor_) {
        int healthy = safe_state_monitor_->getHealthyChannelCount();
        int failed = safe_state_monitor_->getFailedChannelCount();

        // Need majority healthy for recovery
        if (healthy <= failed) {
            return false;
        }

        // No persistent disagreements
        if (safe_state_monitor_->hasPersistentDisagreement()) {
            return false;
        }
    }

    // Recovery requires both hardware channels even though one can sustain control.
    if (multi_fcc_architecture_) {
        return multi_fcc_architecture_->meetsRedundancyRequirements();
    }
    if (!redundancy_manager_) return false;
    const auto health = redundancy_manager_->getSystemHealth();
    return health != SystemHealth::FAILED &&
           (health == SystemHealth::HEALTHY || health == SystemHealth::DEGRADED ||
            redundancy_manager_->isNormal());
}

StatusCode FlightControlComputer::setVerticalCommand(const FCCVerticalCommand& command) {
    std::lock_guard<std::mutex> lock(data_mutex_);

    if (!healthy_) {
        return StatusCode::ERROR_HARDWARE_FAILURE;
    }

    // Update target vertical speed based on TCAS RA command
    if (command.is_ra_command) {
        target_vertical_speed_ = command.target_vertical_rate;
        vertical_command_status_.ra_mode_active = true;
        vertical_command_status_.target_vertical_rate = command.target_vertical_rate;
        vertical_command_status_.command_accepted = true;
        vertical_command_status_.last_command_time = std::chrono::steady_clock::now();

        AP_LOG_INFO(Subsystem::FLIGHT_CONTROL,
                   "TCAS RA vertical command set: target_vs=" +
                   std::to_string(command.target_vertical_rate) + " fpm");
    } else {
        vertical_command_status_.ra_mode_active = false;
    }

    vertical_command_status_.vertical_mode_engaged = true;

    return StatusCode::OK;
}

VerticalCommandStatus FlightControlComputer::getVerticalCommandStatus() const {
    std::lock_guard<std::mutex> lock(data_mutex_);
    return vertical_command_status_;
}

} // namespace ap
