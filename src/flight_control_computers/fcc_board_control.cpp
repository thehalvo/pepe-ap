#include "fcc_board_control.h"

#include "multi_fcc_hardware_architecture.h"
#include "protection_command_arbiter.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <utility>

namespace ap {
namespace {

constexpr Hertz kBoardControlRateHz = 50.0;
constexpr auto kControlProcessingLimit = std::chrono::milliseconds(20);

using autopilot::hal::HALState;
using autopilot::hal::HardwarePlatform;
using autopilot::hal::MemoryProtectionUnit;
using autopilot::hal::platform::FCCMemoryProtectionLayout;
using autopilot::hal::platform::PlatformHAL;

bool validOperation(FCCBoardOperation operation) noexcept {
    switch (operation) {
        case FCCBoardOperation::INITIALIZE:
        case FCCBoardOperation::SELF_TEST:
        case FCCBoardOperation::START:
        case FCCBoardOperation::COMPUTE:
        case FCCBoardOperation::SHUTDOWN:
            return true;
    }
    return false;
}

bool validModeValue(AutopilotMode mode) noexcept {
    const auto value = static_cast<int>(mode);
    return value >= static_cast<int>(AutopilotMode::NONE) &&
           value < static_cast<int>(AutopilotMode::NUM_MODES);
}

bool finiteGuidance(const FMSGuidanceTargets& guidance) noexcept {
    return std::isfinite(guidance.target_heading_deg) &&
           std::isfinite(guidance.desired_track_deg) &&
           std::isfinite(guidance.cross_track_error_nm) &&
           std::isfinite(guidance.track_angle_error_deg) &&
           std::isfinite(guidance.roll_steering_command_deg) &&
           std::isfinite(guidance.target_altitude_ft) &&
           std::isfinite(guidance.target_vertical_speed_fpm) &&
           std::isfinite(guidance.vertical_deviation_ft) &&
           std::isfinite(guidance.flight_path_angle_deg) &&
           std::isfinite(guidance.pitch_steering_command_deg) &&
           std::isfinite(guidance.target_airspeed_kts) &&
           std::isfinite(guidance.emergency_descent_bank_deg) &&
           std::isfinite(guidance.go_around_pitch_deg);
}

bool validAircraftConfiguration(const AircraftConfiguration& aircraft) {
    return !aircraft.name.empty() && !aircraft.aircraft_id.empty() &&
           std::isfinite(aircraft.mass_kg) && aircraft.mass_kg > 0.0 &&
           std::isfinite(aircraft.wing_area_m2) && aircraft.wing_area_m2 > 0.0 &&
           std::isfinite(aircraft.wing_span_m) && aircraft.wing_span_m > 0.0 &&
           std::isfinite(aircraft.mean_aerodynamic_chord_m) &&
           aircraft.mean_aerodynamic_chord_m > 0.0 &&
           std::isfinite(aircraft.max_altitude) && aircraft.max_altitude > 0.0 &&
           std::isfinite(aircraft.max_climb_rate) && aircraft.max_climb_rate > 0.0 &&
           std::isfinite(aircraft.max_descent_rate) && aircraft.max_descent_rate > 0.0 &&
           std::isfinite(aircraft.max_bank_angle) && aircraft.max_bank_angle > 0.0 &&
           std::isfinite(aircraft.max_pitch_angle) && aircraft.max_pitch_angle > 0.0 &&
           validateEnvelopeLimits(aircraft.envelope_limits) &&
           validateStallProtectionParameters(aircraft.stall_params) &&
           validateApproachEnvelopeMargins(
               aircraft.approach_envelope_margins,
               aircraft.envelope_limits,
               aircraft.control_law_params.max_roll_rate_deg_s) &&
           validateFlightEnvelopeParameters(aircraft.flight_envelope_params) &&
           validateControlSurfaces(aircraft);
}

bool validTargets(const FCCBoardTargets& targets,
                  const AircraftConfiguration& aircraft) noexcept {
    if (!std::isfinite(targets.altitude_ft) ||
        !std::isfinite(targets.heading_deg) ||
        !std::isfinite(targets.vertical_speed_fpm) ||
        targets.altitude_ft < -1000.0 ||
        targets.altitude_ft > std::min(aircraft.max_altitude, 50000.0) ||
        targets.heading_deg < 0.0 || targets.heading_deg > 360.0) {
        return false;
    }
    if (targets.vertical_speed_fpm >= 0.0) {
        return targets.vertical_speed_fpm <= aircraft.max_climb_rate;
    }
    return -targets.vertical_speed_fpm <= aircraft.max_descent_rate;
}

bool validGuidanceForMode(const FMSGuidanceTargets& guidance,
                          AutopilotMode mode,
                          const AircraftConfiguration& aircraft,
                          bool has_targets,
                          bool has_stored_targets) noexcept {
    if (!validModeValue(mode) || mode == AutopilotMode::NONE ||
        !finiteGuidance(guidance) ||
        !validModeValue(guidance.vertical_mode) ||
        !validModeValue(guidance.lateral_mode)) {
        return false;
    }

    const auto primary_axes = getAutopilotModeAxes(mode);
    const auto vertical = guidance.vertical_mode == AutopilotMode::NONE && primary_axes.vertical
        ? mode : guidance.vertical_mode;
    const auto lateral = guidance.lateral_mode == AutopilotMode::NONE && primary_axes.lateral
        ? mode : guidance.lateral_mode;
    if (!areAutopilotModeAxesValid(vertical, lateral, AutopilotMode::NONE,
                                   AutopilotMode::NONE, mode)) {
        return false;
    }
    const bool active_vertical = vertical != AutopilotMode::NONE;
    const bool active_lateral = lateral != AutopilotMode::NONE;
    if ((guidance.vertical_valid && !active_vertical) ||
        (guidance.lateral_valid && !active_lateral)) {
        return false;
    }

    if (guidance.vertical_valid &&
        (guidance.target_altitude_ft < -1000.0 ||
         guidance.target_altitude_ft > std::min(aircraft.max_altitude, 50000.0) ||
         (guidance.target_vertical_speed_fpm >= 0.0 &&
          guidance.target_vertical_speed_fpm > aircraft.max_climb_rate) ||
         (guidance.target_vertical_speed_fpm < 0.0 &&
          -guidance.target_vertical_speed_fpm > aircraft.max_descent_rate))) {
        return false;
    }
    if (guidance.lateral_valid &&
        (guidance.target_heading_deg < 0.0 || guidance.target_heading_deg > 360.0 ||
         guidance.desired_track_deg < 0.0 || guidance.desired_track_deg > 360.0 ||
         std::abs(guidance.track_angle_error_deg) > 180.0 ||
         std::abs(guidance.roll_steering_command_deg) > aircraft.max_bank_angle)) {
        return false;
    }
    if (guidance.target_airspeed_kts > 0.0 &&
        (guidance.target_airspeed_kts < aircraft.min_speed ||
         guidance.target_airspeed_kts > aircraft.max_speed)) {
        return false;
    }
    if (std::abs(guidance.flight_path_angle_deg) > 90.0 ||
        std::abs(guidance.pitch_steering_command_deg) > 90.0 ||
        std::abs(guidance.emergency_descent_bank_deg) > aircraft.max_bank_angle ||
        std::abs(guidance.go_around_pitch_deg) > aircraft.max_pitch_angle) {
        return false;
    }

    bool needs_lateral_guidance = false;
    bool needs_vertical_guidance = false;
    const auto require_fms_axes = [&needs_lateral_guidance, &needs_vertical_guidance](
        AutopilotMode candidate) {
        switch (candidate) {
            case AutopilotMode::LNAV:
                needs_lateral_guidance = true;
                break;
            case AutopilotMode::VNAV:
                needs_vertical_guidance = true;
                break;
            case AutopilotMode::LNAV_VNAV:
            case AutopilotMode::APPROACH:
            case AutopilotMode::APPROACH_LNAV:
            case AutopilotMode::APPROACH_VNAV:
            case AutopilotMode::AUTOLAND:
                needs_lateral_guidance = true;
                needs_vertical_guidance = true;
                break;
            default:
                break;
        }
    };
    require_fms_axes(mode);
    require_fms_axes(guidance.vertical_mode);
    require_fms_axes(guidance.lateral_mode);
    if ((mode == AutopilotMode::APPROACH && !guidance.hasValidApproachReference(aircraft)) ||
        (needs_lateral_guidance && !guidance.lateral_valid) ||
        (needs_vertical_guidance && !guidance.vertical_valid)) {
        return false;
    }

    const bool has_lateral_reference = has_targets || has_stored_targets ||
                                       guidance.lateral_valid;
    const bool has_vertical_reference = has_targets || has_stored_targets ||
                                        guidance.vertical_valid;
    return (!active_lateral || has_lateral_reference) &&
           (!active_vertical || has_vertical_reference);
}

bool validSensorSample(const FCCBoardSensorSample& sample,
                       const std::string& expected_source_id,
                       TimePoint now) noexcept {
    return sample.sequence != 0 && !expected_source_id.empty() &&
           sample.source_id == expected_source_id &&
           isCurrentFCCChannelInput(sample.data, expected_source_id, now);
}

bool requestedSampleMatches(const SensorData& requested,
                            const SensorData& local) noexcept {
    const auto& requested_state = requested.state;
    const auto& local_state = local.state;
    const auto& requested_metadata = requested.fusion_metadata;
    const auto& local_metadata = local.fusion_metadata;
    return requested.timestamp == local.timestamp &&
           requested.state.timestamp == local.state.timestamp &&
           requested.origin == local.origin &&
           requested.state.origin == local.state.origin &&
           requested.airspeed_valid == local.airspeed_valid &&
           requested.altitude_valid == local.altitude_valid &&
           requested.attitude_valid == local.attitude_valid &&
           requested.aoa_valid == local.aoa_valid &&
           requested.rates_valid == local.rates_valid &&
           requested.airspeed_knots == local.airspeed_knots &&
           requested.altitude_ft == local.altitude_ft &&
           requested.aoa_deg == local.aoa_deg &&
           requested.attitude.pitch == local.attitude.pitch &&
           requested.attitude.roll == local.attitude.roll &&
           requested.attitude.yaw == local.attitude.yaw &&
           requested_state.airspeed == local_state.airspeed &&
           requested_state.altitude == local_state.altitude &&
           requested_state.angle_of_attack == local_state.angle_of_attack &&
           requested_state.attitude.pitch == local_state.attitude.pitch &&
           requested_state.attitude.roll == local_state.attitude.roll &&
           requested_state.attitude.yaw == local_state.attitude.yaw &&
           requested_state.pitch_rate == local_state.pitch_rate &&
           requested_state.roll_rate == local_state.roll_rate &&
           requested_state.yaw_rate == local_state.yaw_rate &&
           requested_state.vertical_speed == local_state.vertical_speed &&
           requested_state.heading == local_state.heading &&
           requested_state.track == local_state.track &&
           requested_state.ground_speed == local_state.ground_speed &&
           requested_state.radar_altitude == local_state.radar_altitude &&
           requested_state.on_ground == local_state.on_ground &&
           requested_state.gear_down == local_state.gear_down &&
           requested_state.flaps_configured == local_state.flaps_configured &&
           requested_metadata.source_id == local_metadata.source_id &&
           requested_metadata.origin == local_metadata.origin &&
           requested_metadata.contributing_sources == local_metadata.contributing_sources &&
           requested_metadata.rejected_sources == local_metadata.rejected_sources &&
           requested_metadata.quality_factor == local_metadata.quality_factor &&
           requested_metadata.confidence == local_metadata.confidence &&
           requested_metadata.uncertainty == local_metadata.uncertainty &&
           requested_metadata.valid == local_metadata.valid &&
           requested_metadata.degraded == local_metadata.degraded &&
           requested_metadata.unresolved_disagreement ==
               local_metadata.unresolved_disagreement &&
           requested_metadata.fusion_time == local_metadata.fusion_time &&
           requested.signalQuality == local.signalQuality;
}

bool timeRemains(TimePoint deadline) noexcept {
    const auto now = std::chrono::steady_clock::now();
    return deadline != TimePoint{} && deadline != TimePoint::max() && now < deadline;
}

bool rangeFits(uintptr_t base, size_t size, uintptr_t outer_base,
               size_t outer_size) noexcept {
    if (base == 0 || size == 0 || outer_base == 0 || outer_size == 0 ||
        size > std::numeric_limits<uintptr_t>::max() - base ||
        outer_size > std::numeric_limits<uintptr_t>::max() - outer_base) {
        return false;
    }
    return base >= outer_base && base + size <= outer_base + outer_size;
}

bool regionAllowsRange(const MemoryProtectionUnit::RegionConfig& region,
                       uintptr_t base, size_t size) noexcept {
    if (!region.enable || region.base_address == 0 || region.size == 0 ||
        region.size > std::numeric_limits<uintptr_t>::max() - region.base_address ||
        !rangeFits(base, size, region.base_address, region.size) ||
        (region.permission != MemoryProtectionUnit::AccessPermission::READ_WRITE &&
         region.permission != MemoryProtectionUnit::AccessPermission::FULL_ACCESS)) {
        return false;
    }

    if (region.size >= 256U && region.size % 8U == 0U) {
        const uintptr_t subregion_size = static_cast<uintptr_t>(region.size / 8U);
        const uintptr_t end = base + size;
        for (size_t index = 0; index < 8U; ++index) {
            if (!region.subregion_disable[index]) continue;
            const uintptr_t subregion_begin =
                region.base_address + static_cast<uintptr_t>(index) * subregion_size;
            const uintptr_t subregion_end = subregion_begin + subregion_size;
            if (base < subregion_end && subregion_begin < end) return false;
        }
    }
    return true;
}

}

FCCBoardControl::FCCBoardControl(
    int assigned_channel_id,
    std::shared_ptr<PlatformHAL> platform_hal,
    std::shared_ptr<FCCBoardSensorSource> sensor_source,
    std::string assigned_sensor_source_id)
    : assigned_channel_id_(assigned_channel_id),
      platform_hal_(std::move(platform_hal)),
      sensor_source_(std::move(sensor_source)),
      assigned_sensor_source_id_(std::move(assigned_sensor_source_id)) {}

FCCBoardReply FCCBoardControl::handle(const FCCBoardRequest& request) noexcept {
    FCCBoardReply reply;
    reply.operation = request.operation;
    reply.channel_id = assigned_channel_id_;
    reply.transaction = request.transaction;
    reply.status = StatusCode::ERROR_HARDWARE_FAILURE;

    if (invocation_active_.test_and_set(std::memory_order_acquire)) {
        reply.status = StatusCode::ERROR_TOO_FREQUENT;
        reply.result = FCCControlProcessorResponse{};
        return reply;
    }
    struct InvocationGuard {
        std::atomic_flag& active;
        ~InvocationGuard() { active.clear(std::memory_order_release); }
    } guard{invocation_active_};

    const TimePoint invocation_started = std::chrono::steady_clock::now();
    try {
        uint32_t live_device_id = 0;
        const bool target_ready = liveTargetReady(live_device_id);
        reply.device_id = live_device_id != 0 ? live_device_id : bound_device_id_;

        if (request.channel_id != assigned_channel_id_ ||
            assigned_channel_id_ < 0 || assigned_channel_id_ > 1) {
            reply.status = StatusCode::ERROR_INVALID_PARAMETER;
            return reply;
        }

        const bool shutdown_request = request.operation == FCCBoardOperation::SHUTDOWN;
        const uint32_t identity_device_id = live_device_id != 0
            ? live_device_id : bound_device_id_;
        if (request.device_id == 0 || identity_device_id == 0 ||
            request.device_id != identity_device_id ||
            (bound_device_id_ != 0 && request.device_id != bound_device_id_)) {
            reply.status = StatusCode::ERROR_HARDWARE_FAILURE;
            return reply;
        }

        if (request.transaction == 0 || request.transaction <= last_transaction_) {
            reply.status = StatusCode::ERROR_INVALID_PARAMETER;
            return reply;
        }
        last_transaction_ = request.transaction;
        if (bound_device_id_ == 0) bound_device_id_ = identity_device_id;

        if (!shutdown_request && !target_ready) {
            reply.status = StatusCode::ERROR_HARDWARE_FAILURE;
            return reply;
        }
        if (!validOperation(request.operation)) {
            reply.status = StatusCode::ERROR_INVALID_PARAMETER;
            return reply;
        }
        if (!shutdown_request && !timeRemains(request.deadline)) {
            reply.status = StatusCode::ERROR_TIMEOUT;
            return reply;
        }

        switch (request.operation) {
            case FCCBoardOperation::INITIALIZE:
                reply.status = initialize(request);
                break;
            case FCCBoardOperation::SELF_TEST:
                reply.status = selfTest();
                break;
            case FCCBoardOperation::START:
                reply.status = start();
                break;
            case FCCBoardOperation::COMPUTE:
                reply.status = compute(request, reply, invocation_started);
                break;
            case FCCBoardOperation::SHUTDOWN:
                reply.status = shutdown(request.deadline);
                break;
        }

        if (reply.status == StatusCode::SUCCESS &&
            request.operation != FCCBoardOperation::SHUTDOWN) {
            uint32_t confirmed_device_id = 0;
            if (!liveTargetReady(confirmed_device_id) ||
                confirmed_device_id != reply.device_id) {
                reply.status = StatusCode::ERROR_HARDWARE_FAILURE;
            } else if (!timeRemains(request.deadline)) {
                reply.status = StatusCode::ERROR_TIMEOUT;
            }
            if (reply.status != StatusCode::SUCCESS) {
                if (request.operation == FCCBoardOperation::INITIALIZE) {
                    channel_.reset();
                    aircraft_profile_.reset();
                    update_rate_hz_ = 0.0;
                } else if (request.operation == FCCBoardOperation::SELF_TEST) {
                    self_test_passed_ = false;
                } else if (request.operation == FCCBoardOperation::START ||
                           request.operation == FCCBoardOperation::COMPUTE) {
                    started_ = false;
                }
            }
        }
    } catch (...) {
        reply.status = StatusCode::ERROR_HARDWARE_FAILURE;
    }

    if (reply.status != StatusCode::SUCCESS) {
        reply.result = FCCControlProcessorResponse{};
    }
    return reply;
}

std::pair<const void*, size_t> FCCBoardControl::controlLawStorageRange() const noexcept {
    if (!channel_) return {nullptr, 0};
    try {
        return channel_->getControlLawStorageRange();
    } catch (...) {
        return {nullptr, 0};
    }
}

bool FCCBoardControl::liveTargetReady(uint32_t& live_device_id) const noexcept {
    live_device_id = 0;
    if (!platform_hal_) return false;
    try {
        live_device_id = platform_hal_->get_unique_device_id();
        if (live_device_id == 0 ||
            platform_hal_->get_platform() == HardwarePlatform::SIMULATION ||
            platform_hal_->get_board_type() == autopilot::hal::BoardType::SIMULATION_BOARD) {
            return false;
        }
        const HALState state = platform_hal_->get_state();
        return state == HALState::READY || state == HALState::ACTIVE;
    } catch (...) {
        live_device_id = 0;
        return false;
    }
}

bool FCCBoardControl::targetMemoryProtectionCoversControlLaw() const noexcept {
    if (!platform_hal_ || !channel_) return false;
    try {
        if (platform_hal_->get_platform() == HardwarePlatform::SIMULATION ||
            platform_hal_->get_board_type() == autopilot::hal::BoardType::SIMULATION_BOARD) {
            return false;
        }

        FCCMemoryProtectionLayout layout;
        if (!platform_hal_->get_fcc_memory_protection_layout(layout) ||
            !layout.physical_hardware) {
            return false;
        }

        const auto storage = channel_->getControlLawStorageRange();
        if (storage.first == nullptr || storage.second == 0) return false;
        const uintptr_t runtime_base = reinterpret_cast<uintptr_t>(storage.first);
        if (runtime_base == 0 ||
            storage.second > std::numeric_limits<uintptr_t>::max() - runtime_base) {
            return false;
        }

        uintptr_t protected_base = runtime_base;
        if (layout.writable_fcc_payloads.to_mpu_address) {
            protected_base = layout.writable_fcc_payloads.to_mpu_address(
                runtime_base, storage.second);
        }
        if (!rangeFits(protected_base, storage.second,
                       layout.writable_fcc_payloads.base_address,
                       layout.writable_fcc_payloads.size)) {
            return false;
        }

        const auto mpu = platform_hal_->get_mpu();
        if (!mpu || !mpu->is_mpu_enabled()) return false;
        const uintptr_t protected_end = protected_base + storage.second;
        if (!mpu->is_address_valid(protected_base,
                                   MemoryProtectionUnit::AccessPermission::READ_WRITE) ||
            !mpu->is_address_valid(protected_end - 1U,
                                   MemoryProtectionUnit::AccessPermission::READ_WRITE)) {
            return false;
        }

        const uint32_t first_region = mpu->get_region_for_address(protected_base);
        const uint32_t last_region = mpu->get_region_for_address(protected_end - 1U);
        if (first_region != last_region || first_region >= mpu->get_number_of_regions() ||
            !mpu->is_region_enabled(first_region)) {
            return false;
        }
        const auto region = mpu->get_region_config(first_region);
        return regionAllowsRange(region, protected_base, storage.second);
    } catch (...) {
        return false;
    }
}

StatusCode FCCBoardControl::initialize(const FCCBoardRequest& request) {
    if (channel_) return StatusCode::ERROR_ALREADY_EXISTS;
    if (!request.aircraft || request.update_rate_hz != kBoardControlRateHz ||
        !sensor_source_ ||
        assigned_sensor_source_id_.empty()) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }

    try {
        auto aircraft_profile =
            std::make_shared<const AircraftConfiguration>(*request.aircraft);
        if (!validAircraftConfiguration(*aircraft_profile)) {
            return StatusCode::ERROR_INVALID_PARAMETER;
        }
        if (sensor_source_->sourceIdentity() != assigned_sensor_source_id_) {
            return StatusCode::ERROR_SENSOR_FAILURE;
        }
        auto channel = std::make_unique<FCCChannel>(
            assigned_channel_id_, aircraft_profile);
        const StatusCode status = channel->initialize();
        if (status != StatusCode::SUCCESS) return status;
        if (!timeRemains(request.deadline)) {
            return std::chrono::steady_clock::now() >= request.deadline
                ? StatusCode::ERROR_TIMEOUT : StatusCode::ERROR_TIMING_VIOLATION;
        }
        aircraft_profile_ = std::move(aircraft_profile);
        channel_ = std::move(channel);
        stored_targets_.reset();
        update_rate_hz_ = request.update_rate_hz;
        last_sensor_sequence_ = 0;
        last_input_sequence_ = 0;
        self_test_passed_ = false;
        started_ = false;
        return StatusCode::SUCCESS;
    } catch (...) {
        return StatusCode::ERROR_HARDWARE_FAILURE;
    }
}

StatusCode FCCBoardControl::selfTest() {
    if (!channel_ || started_) return StatusCode::ERROR_NOT_INITIALIZED;
    self_test_passed_ = false;
    if (!platform_hal_ ||
        platform_hal_->perform_self_test() != autopilot::hal::HALResult::SUCCESS) {
        return StatusCode::ERROR_SELF_TEST_FAILURE;
    }
    self_test_passed_ = true;
    return StatusCode::SUCCESS;
}

StatusCode FCCBoardControl::start() {
    if (!channel_ || update_rate_hz_ != kBoardControlRateHz) {
        return StatusCode::ERROR_NOT_INITIALIZED;
    }
    if (started_) return StatusCode::ALREADY_EXISTS;
    if (!self_test_passed_) return StatusCode::ERROR_SELF_TEST_FAILURE;
    if (!targetMemoryProtectionCoversControlLaw()) {
        return StatusCode::ERROR_HARDWARE_FAILURE;
    }
    started_ = true;
    return StatusCode::SUCCESS;
}

StatusCode FCCBoardControl::compute(
    const FCCBoardRequest& request, FCCBoardReply& reply, TimePoint started_at) {
    if (!channel_ || !aircraft_profile_ || !started_) {
        return StatusCode::ERROR_NOT_INITIALIZED;
    }
    if (update_rate_hz_ != kBoardControlRateHz || request.input == nullptr ||
        request.input_sequence == 0 || request.input->timestamp == TimePoint{}) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }
    if (!targetMemoryProtectionCoversControlLaw()) {
        started_ = false;
        return StatusCode::ERROR_HARDWARE_FAILURE;
    }
    if (!validGuidanceForMode(request.guidance, request.mode,
                              *aircraft_profile_,
                              request.targets.has_value(), stored_targets_.has_value())) {
        return validModeValue(request.mode) && request.mode != AutopilotMode::NONE
            ? StatusCode::ERROR_INVALID_PARAMETER : StatusCode::INVALID_MODE;
    }

    if (request.targets &&
        !validTargets(*request.targets, *aircraft_profile_)) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }

    if (!timeRemains(request.deadline)) return StatusCode::ERROR_TIMEOUT;
    FCCBoardSensorSample sample;
    if (!sensor_source_ || assigned_sensor_source_id_.empty() ||
        sensor_source_->sourceIdentity() != assigned_sensor_source_id_) {
        return StatusCode::ERROR_SENSOR_FAILURE;
    }
    if (!timeRemains(request.deadline)) return StatusCode::ERROR_TIMEOUT;
    const StatusCode source_status = sensor_source_->read(
        sample, request.input->timestamp, request.deadline);
    if (source_status == StatusCode::ERROR_TIMEOUT) return source_status;
    if (source_status != StatusCode::SUCCESS) return StatusCode::ERROR_SENSOR_FAILURE;
    if (!timeRemains(request.deadline)) return StatusCode::ERROR_TIMEOUT;
    const TimePoint now = std::chrono::steady_clock::now();
    if (sample.sequence <= last_sensor_sequence_ ||
        request.input_sequence <= last_input_sequence_ ||
        !validSensorSample(sample, assigned_sensor_source_id_, now) ||
        !requestedSampleMatches(*request.input, sample.data)) {
        return StatusCode::ERROR_SENSOR_FAILURE;
    }

    FCCBoardTargets targets = stored_targets_.value_or(FCCBoardTargets{});
    if (request.targets) targets = *request.targets;
    if (request.guidance.lateral_valid) {
        targets.heading_deg = request.guidance.target_heading_deg;
    }
    if (request.guidance.vertical_valid) {
        targets.altitude_ft = request.guidance.target_altitude_ft;
        targets.vertical_speed_fpm = request.guidance.target_vertical_speed_fpm;
    }
    if (!validTargets(targets, *aircraft_profile_)) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }

    if (!timeRemains(request.deadline)) return StatusCode::ERROR_TIMEOUT;
    channel_->setTargets(targets.altitude_ft, targets.heading_deg,
                         targets.vertical_speed_fpm);
    if (!timeRemains(request.deadline)) {
        started_ = false;
        return StatusCode::ERROR_TIMEOUT;
    }
    last_sensor_sequence_ = sample.sequence;
    last_input_sequence_ = request.input_sequence;
    const ControlCommands commands = channel_->process(
        sample.data, request.mode, request.guidance, request.input_sequence);
    const auto completed_at = std::chrono::steady_clock::now();
    if (completed_at >= request.deadline) {
        started_ = false;
        return StatusCode::ERROR_TIMEOUT;
    }
    if (completed_at - started_at >= kControlProcessingLimit) {
        return StatusCode::ERROR_TIMING_VIOLATION;
    }
    if (!ProtectionCommandArbiter::validChannelCommand(commands)) {
        return StatusCode::ERROR_HARDWARE_FAILURE;
    }

    stored_targets_ = targets;
    reply.result.commands = commands;
    reply.result.channel_id = assigned_channel_id_;
    reply.result.input_sequence = request.input_sequence;
    reply.result.sample_time = sample.data.timestamp;
    return StatusCode::SUCCESS;
}

StatusCode FCCBoardControl::shutdown(TimePoint deadline) noexcept {
    channel_.reset();
    aircraft_profile_.reset();
    stored_targets_.reset();
    update_rate_hz_ = 0.0;
    self_test_passed_ = false;
    started_ = false;
    last_sensor_sequence_ = 0;
    last_input_sequence_ = 0;
    if (deadline == TimePoint{} || deadline == TimePoint::max() ||
        std::chrono::steady_clock::now() >= deadline) {
        return StatusCode::ERROR_TIMEOUT;
    }
    return StatusCode::SUCCESS;
}

}
