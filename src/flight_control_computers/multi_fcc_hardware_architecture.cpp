#include "multi_fcc_hardware_architecture.h"
#include "aircraft_state_publisher.h"
#include "control_path_lock.h"
#include "fcc_actuator_timing.h"
#include "fcc_processor_execution.h"
#include "fcc_processor_worker.h"
#include "fcc_memory_protection_controller.h"
#include "physical_channel_separation.h"
#include "timing_certification_evidence.h"
#include "sensor_redundancy.h"
#include "sensor_fusion_metadata.h"
#include "control_surface_actuator_manager.h"
#include "hal/platform/platform_hal.h"
#include "logger.h"
#include "watchdog_monitor.h"
#include <iostream>
#include <sstream>
#include <algorithm>
#include <numeric>
#include <cmath>
#include <cstring>
#include <exception>
#include <limits>
#include <set>

namespace ap {

bool FCCControlProcessorResponse::matches(
    int channel, uint64_t sequence, TimePoint sample) const {
    return channel >= 0 && channel_id == channel &&
           sequence != 0 && input_sequence == sequence &&
           sample != TimePoint{} && sample_time == sample &&
           ProtectionCommandArbiter::validChannelCommand(commands);
}

bool isCurrentFCCChannelInput(const SensorData& channel_input,
                              const std::string& expected_source_id,
                              TimePoint now) {
    const AircraftState& state = channel_input.state;
    const bool timestamp_valid =
        channel_input.timestamp != TimePoint{} && now >= channel_input.timestamp &&
        channel_input.timestamp >= now - std::chrono::milliseconds(100);
    const bool state_valid =
        std::isfinite(state.airspeed) && state.airspeed >= 20.0 &&
        state.airspeed <= 600.0 &&
        std::isfinite(state.altitude) && state.altitude >= -1000.0 &&
        state.altitude <= 50000.0 &&
        std::isfinite(state.angle_of_attack) &&
        std::isfinite(state.attitude.pitch) && std::abs(state.attitude.pitch) <= 90.0 &&
        std::isfinite(state.attitude.roll) && std::abs(state.attitude.roll) <= 180.0 &&
        std::isfinite(state.attitude.yaw) && std::abs(state.attitude.yaw) <= 360.0 &&
        std::isfinite(state.pitch_rate) && std::abs(state.pitch_rate) <= 100.0 &&
        std::isfinite(state.roll_rate) && std::abs(state.roll_rate) <= 100.0 &&
        std::isfinite(state.yaw_rate) && std::abs(state.yaw_rate) <= 100.0;
    return channel_input.fusion_metadata.source_id == expected_source_id &&
           !expected_source_id.empty() && channel_input.fusion_metadata.valid &&
           !channel_input.fusion_metadata.unresolved_disagreement &&
           channel_input.fusion_metadata.quality_factor > 0.0 &&
           channel_input.fusion_metadata.quality_factor <= 1.0 &&
           channel_input.fusion_metadata.confidence > 0.0 &&
           channel_input.fusion_metadata.confidence <= 1.0 &&
           std::isfinite(channel_input.fusion_metadata.uncertainty) &&
           channel_input.fusion_metadata.uncertainty >= 0.0 &&
           std::isfinite(channel_input.signalQuality) &&
           channel_input.signalQuality > 0.0 && channel_input.signalQuality <= 1.0 &&
           !sensorDataIsFusedEstimate(channel_input) &&
           channel_input.fusion_metadata.origin ==
               SensorDataOrigin::VALIDATED_SENSOR_SELECTION &&
           channel_input.origin == SensorDataOrigin::VALIDATED_SENSOR_SELECTION &&
           state.origin == SensorDataOrigin::VALIDATED_SENSOR_SELECTION &&
           channel_input.timestamp == state.timestamp &&
           channel_input.timestamp == channel_input.fusion_metadata.fusion_time &&
           channel_input.airspeed_knots == state.airspeed &&
           channel_input.altitude_ft == state.altitude &&
           channel_input.aoa_deg == state.angle_of_attack &&
           channel_input.attitude.pitch == state.attitude.pitch &&
           channel_input.attitude.roll == state.attitude.roll &&
           channel_input.attitude.yaw == state.attitude.yaw &&
           channel_input.fusion_metadata.contributing_sources.size() == 1 &&
           channel_input.fusion_metadata.contributing_sources.front() == expected_source_id &&
           std::find(channel_input.fusion_metadata.rejected_sources.begin(),
                     channel_input.fusion_metadata.rejected_sources.end(), expected_source_id) ==
               channel_input.fusion_metadata.rejected_sources.end() &&
           timestamp_valid && state_valid && channel_input.airspeed_valid &&
           channel_input.altitude_valid && channel_input.attitude_valid &&
           channel_input.aoa_valid && channel_input.rates_valid;
}

namespace {

constexpr double CONTROL_COMMAND_AGREEMENT_TOLERANCE = 0.1;

bool controlCommandsAgree(const ControlCommands& first,
                         const ControlCommands& second) {
    return std::abs(first.elevator - second.elevator) <=
               CONTROL_COMMAND_AGREEMENT_TOLERANCE &&
           std::abs(first.aileron - second.aileron) <=
               CONTROL_COMMAND_AGREEMENT_TOLERANCE &&
           std::abs(first.rudder - second.rudder) <=
               CONTROL_COMMAND_AGREEMENT_TOLERANCE &&
           std::abs(first.throttle - second.throttle) <=
               CONTROL_COMMAND_AGREEMENT_TOLERANCE;
}

bool isCurrentControlPublication(const SensorData* publication, TimePoint now) {
    if (!publication || publication->origin != SensorDataOrigin::FUSED_STATE_ESTIMATE ||
        !publication->airspeed_valid || !publication->altitude_valid ||
        !publication->attitude_valid || !publication->aoa_valid ||
        !publication->rates_valid ||
        publication->state.origin != SensorDataOrigin::FUSED_STATE_ESTIMATE ||
        publication->fusion_metadata.origin != SensorDataOrigin::FUSED_STATE_ESTIMATE ||
        publication->fusion_metadata.contributing_sources.empty() ||
        publication->fusion_metadata.contributing_sources.size() > 2 ||
        publication->fusion_metadata.source_id.empty() ||
        publication->fusion_metadata.quality_factor <= 0.0 ||
        publication->fusion_metadata.confidence <= 0.0 ||
        publication->fusion_metadata.fusion_time != publication->state.timestamp ||
        publication->timestamp != publication->state.oldest_contributing_sample ||
        publication->airspeed_knots != publication->state.airspeed ||
        publication->altitude_ft != publication->state.altitude ||
        publication->aoa_deg != publication->state.angle_of_attack ||
        publication->attitude.pitch != publication->state.attitude.pitch ||
        publication->attitude.roll != publication->state.attitude.roll ||
        publication->attitude.yaw != publication->state.attitude.yaw ||
        !std::isfinite(publication->signalQuality) ||
        publication->signalQuality <= 0.0 || publication->signalQuality > 1.0 ||
        !AircraftStatePublisher::isFreshForControl(publication->state, now) ||
        !AircraftStatePublisher::isValidPublication(
            publication->state, publication->fusion_metadata) ||
        !AircraftStatePublisher::hasValidCriticalSensors(publication->state)) {
        return false;
    }

    const auto& metadata = publication->fusion_metadata;
    const auto& contributors = metadata.contributing_sources;
    if (contributors.size() == 2U && contributors.front() == contributors.back()) return false;
    for (const auto& source_id : metadata.contributing_sources) {
        if (source_id.empty() ||
            std::find(metadata.rejected_sources.begin(), metadata.rejected_sources.end(),
                      source_id) != metadata.rejected_sources.end()) {
            return false;
        }
        const auto quality = std::find_if(
            metadata.source_quality.begin(), metadata.source_quality.end(),
            [&source_id](const SensorSourceQuality& source) {
                return source.source_id == source_id && source.valid &&
                       source.quality_factor > 0.0;
            });
        if (quality == metadata.source_quality.end()) return false;
    }
    return std::find(contributors.begin(), contributors.end(), metadata.source_id) !=
           contributors.end();
}

bool isCurrentReferencePublication(const SensorData* publication, TimePoint now) {
    return isCurrentControlPublication(publication, now) &&
           publication->fusion_metadata.contributing_sources.size() == 2;
}

bool referenceDataMatchesRequest(const CrossChannelData& data,
                                 AutopilotMode mode,
                                 const FMSGuidanceTargets& guidance,
                                 uint64_t input_sequence) {
    const auto& mode_data = data.mode_commands;
    const bool check_airspeed = std::isfinite(guidance.target_airspeed_kts) &&
                                guidance.target_airspeed_kts > 0.0;
    return data.valid && data.commands.valid &&
           data.input_sequence == input_sequence &&
           mode_data.mode_data_valid && mode_data.active_mode == mode &&
           mode_data.mode_command_sequence == static_cast<uint32_t>(input_sequence) &&
           mode_data.target_heading_deg == guidance.target_heading_deg &&
           mode_data.target_altitude_ft == guidance.target_altitude_ft &&
           mode_data.target_vertical_speed_fpm == guidance.target_vertical_speed_fpm &&
           (!check_airspeed || mode_data.target_airspeed_kts == guidance.target_airspeed_kts);
}

uint32_t usableChannelBit(const FCCHardwareInstance& instance, uint32_t eligible_mask) {
    const auto bit = FCCChannelVote::channelBit(instance.getInstanceId());
    return (eligible_mask & bit) != 0U && instance.isHardwareHealthy() ? bit : 0U;
}

unsigned channelCount(uint32_t channel_mask) {
    unsigned count = 0;
    while (channel_mask != 0U) {
        channel_mask &= channel_mask - 1U;
        ++count;
    }
    return count;
}

FCCPhysicalChannelConfiguration makePhysicalChannelConfiguration(
    const FCCHardwareConfig& hardware_config) {
    return hardware_config.physical_resources;
}

bool crossChannelPayloadMatches(const CrossChannelData& expected,
                                const CrossChannelData& received) {
    const auto& first = expected.commands;
    const auto& second = received.commands;
    const bool commands_match =
        first.elevator == second.elevator && first.aileron == second.aileron &&
        first.rudder == second.rudder && first.throttle == second.throttle &&
        first.pitch == second.pitch && first.roll == second.roll &&
        first.yaw == second.yaw && first.pitch_trim == second.pitch_trim &&
        first.yaw_trim == second.yaw_trim &&
        first.elevator_trim == second.elevator_trim &&
        first.aileron_trim == second.aileron_trim &&
        first.rudder_trim == second.rudder_trim && first.flaps == second.flaps &&
        first.gear == second.gear && first.speedbrake == second.speedbrake &&
        first.spoilers == second.spoilers &&
        first.pitch_rate_command == second.pitch_rate_command &&
        first.roll_rate_command == second.roll_rate_command &&
        first.yaw_rate_command == second.yaw_rate_command &&
        first.speed_change_command == second.speed_change_command &&
        first.pitch_angle_command == second.pitch_angle_command &&
        first.bank_angle_command == second.bank_angle_command &&
        first.valid == second.valid;
    const auto& first_mode = expected.mode_commands;
    const auto& second_mode = received.mode_commands;
    return commands_match && expected.input_sequence == received.input_sequence &&
        expected.pitch_error == received.pitch_error &&
        expected.roll_error == received.roll_error &&
        expected.yaw_error == received.yaw_error &&
        expected.altitude_error == received.altitude_error &&
        expected.airspeed_error == received.airspeed_error &&
        expected.integrator_pitch == received.integrator_pitch &&
        expected.integrator_roll == received.integrator_roll &&
        expected.integrator_altitude == received.integrator_altitude &&
        first_mode.active_mode == second_mode.active_mode &&
        first_mode.target_heading_deg == second_mode.target_heading_deg &&
        first_mode.target_track_deg == second_mode.target_track_deg &&
        first_mode.target_bank_angle_deg == second_mode.target_bank_angle_deg &&
        first_mode.target_altitude_ft == second_mode.target_altitude_ft &&
        first_mode.target_vertical_speed_fpm == second_mode.target_vertical_speed_fpm &&
        first_mode.target_flight_path_angle_deg ==
            second_mode.target_flight_path_angle_deg &&
        first_mode.target_airspeed_kts == second_mode.target_airspeed_kts &&
        first_mode.target_mach_number == second_mode.target_mach_number &&
        first_mode.altitude_capture_armed == second_mode.altitude_capture_armed &&
        first_mode.approach_armed == second_mode.approach_armed &&
        first_mode.glideslope_armed == second_mode.glideslope_armed &&
        first_mode.localizer_armed == second_mode.localizer_armed &&
        first_mode.vnav_armed == second_mode.vnav_armed &&
        first_mode.lnav_armed == second_mode.lnav_armed &&
        first_mode.mode_transition_in_progress ==
            second_mode.mode_transition_in_progress &&
        first_mode.previous_mode == second_mode.previous_mode &&
        first_mode.mode_command_sequence == second_mode.mode_command_sequence &&
        first_mode.mode_data_valid == second_mode.mode_data_valid &&
        expected.computation_time == received.computation_time &&
        expected.cpu_load == received.cpu_load && expected.valid == received.valid;
}

}

void ByzantineFaultTolerantVoter::initialize() {
}

VotingResult ByzantineFaultTolerantVoter::vote(
    const std::vector<VotingData>& voting_data,
    VotingAlgorithm algorithm) {

    switch (algorithm) {
        case VotingAlgorithm::MAJORITY_VOTE:
            return performMajorityVoting(voting_data);
        case VotingAlgorithm::WEIGHTED_AVERAGE:
            return performWeightedAverage(voting_data);
        case VotingAlgorithm::MEDIAN_SELECT:
            return performMedianVoting(voting_data);
        case VotingAlgorithm::SIMPLE_AVERAGE:
            return performWeightedAverage(voting_data);
        case VotingAlgorithm::ANALYTICAL_REDUNDANCY:
            return performPBFT(voting_data);
    }
    return performMajorityVoting(voting_data);
}

VotingResult ByzantineFaultTolerantVoter::performMajorityVoting(
    const std::vector<VotingData>& voting_data) {

    VotingResult result;
    std::vector<size_t> valid_indices;
    valid_indices.reserve(voting_data.size());

    for (size_t index = 0; index < voting_data.size(); ++index) {
        const auto& commands = voting_data[index].control_commands;
        if (voting_data[index].is_valid &&
            std::isfinite(commands.elevator) &&
            std::isfinite(commands.aileron) &&
            std::isfinite(commands.rudder) &&
            std::isfinite(commands.throttle)) {
            valid_indices.push_back(index);
        }
    }

    if (valid_indices.empty()) {
        return result;
    }

    std::vector<size_t> best_group;

    for (size_t candidate : valid_indices) {
        std::vector<size_t> group;
        for (size_t other : valid_indices) {
            const auto& candidate_commands = voting_data[candidate].control_commands;
            const auto& other_commands = voting_data[other].control_commands;
            if (controlCommandsAgree(candidate_commands, other_commands)) {
                group.push_back(other);
            }
        }

        if (group.size() > best_group.size()) {
            best_group = std::move(group);
        }
    }

    if (best_group.size() >= (valid_indices.size() / 2U) + 1U) {
        for (size_t index : best_group) {
            const auto& commands = voting_data[index].control_commands;
            result.voted_commands.elevator += commands.elevator;
            result.voted_commands.aileron += commands.aileron;
            result.voted_commands.rudder += commands.rudder;
            result.voted_commands.throttle += commands.throttle;
            result.agreeing_channels.push_back(voting_data[index].channel_id);
        }

        const double divisor = static_cast<double>(best_group.size());
        result.voted_commands.elevator /= divisor;
        result.voted_commands.aileron /= divisor;
        result.voted_commands.rudder /= divisor;
        result.voted_commands.throttle /= divisor;
        result.voted_commands.valid = true;
        result.consensus_reached = true;
        result.confidence = divisor / static_cast<double>(valid_indices.size());
    }

    for (size_t index : valid_indices) {
        if (std::find(best_group.begin(), best_group.end(), index) == best_group.end()) {
            result.disagreeing_channels.push_back(voting_data[index].channel_id);
        }
    }

    return result;
}

VotingResult ByzantineFaultTolerantVoter::performWeightedAverage(
    const std::vector<VotingData>& voting_data) {

    VotingResult result;
    if (voting_data.empty()) {
        return result;
    }

    double total_confidence = 0.0;
    ControlCommands weighted_sum;

    for (const auto& data : voting_data) {
        if (!data.is_valid) continue;

        weighted_sum.elevator += data.control_commands.elevator * data.confidence;
        weighted_sum.aileron += data.control_commands.aileron * data.confidence;
        weighted_sum.rudder += data.control_commands.rudder * data.confidence;
        weighted_sum.throttle += data.control_commands.throttle * data.confidence;
        total_confidence += data.confidence;
        result.agreeing_channels.push_back(data.channel_id);
    }

    if (total_confidence > 0.0) {
        result.voted_commands.elevator = weighted_sum.elevator / total_confidence;
        result.voted_commands.aileron = weighted_sum.aileron / total_confidence;
        result.voted_commands.rudder = weighted_sum.rudder / total_confidence;
        result.voted_commands.throttle = weighted_sum.throttle / total_confidence;
        result.voted_commands.valid = true;
        result.consensus_reached = true;
        result.confidence = total_confidence / voting_data.size();
    }

    return result;
}

VotingResult ByzantineFaultTolerantVoter::performMedianVoting(
    const std::vector<VotingData>& voting_data) {

    VotingResult result;
    if (voting_data.empty()) {
        return result;
    }

    std::vector<double> elevators, ailerons, rudders, throttles;

    for (const auto& data : voting_data) {
        if (!data.is_valid) continue;

        elevators.push_back(data.control_commands.elevator);
        ailerons.push_back(data.control_commands.aileron);
        rudders.push_back(data.control_commands.rudder);
        throttles.push_back(data.control_commands.throttle);
        result.agreeing_channels.push_back(data.channel_id);
    }

    if (!elevators.empty()) {
        std::sort(elevators.begin(), elevators.end());
        std::sort(ailerons.begin(), ailerons.end());
        std::sort(rudders.begin(), rudders.end());
        std::sort(throttles.begin(), throttles.end());

        size_t mid = elevators.size() / 2;
        result.voted_commands.elevator = elevators[mid];
        result.voted_commands.aileron = ailerons[mid];
        result.voted_commands.rudder = rudders[mid];
        result.voted_commands.throttle = throttles[mid];
        result.voted_commands.valid = true;
        result.consensus_reached = true;
        result.confidence = 1.0;
    }

    return result;
}

VotingResult ByzantineFaultTolerantVoter::performPBFT(
    const std::vector<VotingData>& voting_data) {

    const size_t count = voting_data.size();
    if (count < 2) return {};
    for (size_t i = 0; i < count; ++i) {
        const auto& ballot = voting_data[i];
        if (!ballot.is_valid || !ballot.control_commands.valid) return {};
        for (size_t j = 0; j < i; ++j) {
            if (voting_data[j].channel_id == ballot.channel_id) return {};
        }
    }

    // Require agreement from the full set less the tolerated faulty peers.
    // A reduced set of finite inputs must not lower the required quorum.
    const size_t tolerated = (count - 1) / 3;
    auto decision = performMajorityVoting(voting_data);
    if (decision.agreeing_channels.size() < count - tolerated) return {};
    return decision;
}

// Diagnostics must not wait on a control call or leave the monitor blocked
// on a processor lock during shutdown. All callback inputs outlive the caller.
class FCCProcessorSupervisor {
public:
    enum class Operation { INITIALIZE, TEST, START, PROBE, VERIFY, SHUTDOWN };

    struct Request {
        Operation operation;
        TimePoint deadline;
    };

    struct Result {
        StatusCode status = StatusCode::ERROR_HARDWARE_FAILURE;
        double utilization = std::numeric_limits<double>::quiet_NaN();
    };

    explicit FCCProcessorSupervisor(const FCCHardwareConfig& config)
        : worker_([processor = config.control_processor,
                   aircraft = config.aircraft_configuration,
                   rate = config.update_rate_hz,
                   identity = config.physical_resources.processor.processor_id](
                      const Request& request) -> Result {
              const auto expired = [&] {
                  return std::chrono::steady_clock::now() >= request.deadline;
              };
              try {
                  switch (request.operation) {
                      case Operation::INITIALIZE:
                          return {processor->initializeForAircraft(aircraft, rate)};
                      case Operation::TEST:
                          return {processor->performBuiltInTest()};
                      case Operation::START:
                          return {processor->start()};
                      case Operation::SHUTDOWN:
                          return {processor->shutdown()};
                      case Operation::VERIFY:
                          if (!processor->isPhysicalProcessor() || expired() ||
                              processor->getProcessorIdentity() != identity) return {};
                          break;
                      case Operation::PROBE:
                          break;
                  }
                  if (expired() || !processor->supportsVerifiedResponses() ||
                      expired() || !processor->isHealthy() || expired()) return {};
                  return {StatusCode::OK, processor->getUtilizationPercent()};
              } catch (...) {
                  // A completed diagnostic failure still permits an orderly shutdown.
                  return {};
              }
          }) {}

    Result run(Operation operation) {
        const auto budget = operation == Operation::PROBE || operation == Operation::VERIFY
            ? std::chrono::milliseconds(FCC_WATCHDOG_TIMEOUT_MS)
            : std::chrono::milliseconds(100);
        const auto deadline = std::chrono::steady_clock::now() + budget;
        std::unique_lock<std::timed_mutex> lock(mutex_, std::defer_lock);
        Result result;
        if (!lock.try_lock_until(deadline) || !worker_.submit({operation, deadline}, deadline) ||
            !worker_.collect(result)) {
            return {StatusCode::ERROR_TIMEOUT};
        }
        return result;
    }

private:
    std::timed_mutex mutex_;
    FCCProcessorWorker<Request, Result> worker_;
};

using ProcessorOperation = FCCProcessorSupervisor::Operation;

FCCHardwareInstance::FCCHardwareInstance(
    const FCCHardwareConfig& config,
    Hertz update_rate,
    bool require_physical_hardware)
    : config_(config)
    , fcc_(std::make_shared<FlightControlComputer>(
          config.aircraft_configuration, update_rate))
    , control_channel_(require_physical_hardware
          ? nullptr
          : std::make_unique<FCCChannel>(
                config.instance_id,
                config.aircraft_configuration,
                makePhysicalChannelConfiguration(config)))
    , hardware_status_(HardwareStatus::NORMAL)
    , power_status_(PowerStatus::NORMAL)
    , processor_utilization_(0.0)
    , temperature_c_(25.0)
    , hardware_healthy_(true)
    , monitoring_(false)
    , initialized_(false)
    , started_(false)
    , require_physical_hardware_(require_physical_hardware) {

    CrossChannelLinkConfig link_config;
    link_config.link_type = "AFDX";
    link_config.bandwidth_mbps = 100.0;
    link_config.max_latency_ms = 10.0;
    link_config.target_ber = 1e-9;
    link_config.enable_encryption = false;
    link_config.enable_redundant_paths = true;
    link_config.retry_count = 0;
    link_config.timeout_ms = fcc_actuator_timing::channel_exchange.count();
    link_config.peer_health_timeout_ms = 100.0;
    link_config.transport = require_physical_hardware
        ? config.cross_channel_transport
        : CrossChannelTransport::SIMULATION_SOCKETPAIR;
    if (require_physical_hardware) {
        link_config.bind_address = config.cross_channel_bind_address;
        link_config.bind_port = config.cross_channel_bind_port;
        link_config.peer_endpoints = config.cross_channel_peer_endpoints;
    }
    cross_channel_link_ = std::make_shared<CrossChannelDataLink>(
        config.instance_id, link_config);

    if (config_.board_support_package) {
        fcc_->setBoardSupportPackage(config_.board_support_package);
    }
    if (config_.platform_hal) {
        fcc_->setPlatformHAL(config_.platform_hal);
        fcc_->setMemoryProtectionController(
            std::make_shared<FCCMemoryProtectionController>());
    }
    if (config_.actuator_manager) {
        actuator_manager_injection_status_ =
            fcc_->setControlSurfaceActuatorManager(config_.actuator_manager);
    }
}

FCCHardwareInstance::~FCCHardwareInstance() {
    stopInternal(true);
}

StatusCode FCCHardwareInstance::initialize() {
    std::lock_guard<std::mutex> lifecycle(lifecycle_mutex_);
    std::lock_guard<std::mutex> lock(mutex_);

    if (initialized_) {
        return StatusCode::ALREADY_INITIALIZED;
    }

    if (actuator_manager_injection_status_ != StatusCode::OK) {
        return actuator_manager_injection_status_;
    }

    if (require_physical_hardware_ &&
        (!config_.board_support_package || !config_.platform_hal ||
         !config_.actuator_manager || !config_.control_processor ||
         !config_.control_processor->supportsVerifiedResponses() ||
         config_.platform_hal->get_platform() ==
             autopilot::hal::HardwarePlatform::SIMULATION)) {
        return StatusCode::ERROR_HARDWARE_FAILURE;
    }
    
    StatusCode status = StatusCode::SUCCESS;
    if (control_channel_) {
        status = control_channel_->initialize();
        if (status != StatusCode::SUCCESS) {
            return status;
        }
    }

    // Initialize FCC software
    status = fcc_->initialize();
    if (status != StatusCode::SUCCESS) {
        return status;
    }

    if (require_physical_hardware_) {
        const auto board_configuration =
            config_.board_support_package->get_configuration();
        if (config_.platform_hal->get_unique_device_id() == 0 ||
            config_.platform_hal->get_unique_device_id() !=
                config_.expected_processor_device_id ||
            board_configuration.serial_number.empty() ||
            board_configuration.serial_number !=
                config_.expected_board_serial_number ||
            !hasIndependentPhysicalActuators()) {
            fcc_->stop();
            return StatusCode::ERROR_HARDWARE_FAILURE;
        }

        try {
            processor_execution_ = std::make_unique<FCCProcessorExecution>(
                config_.control_processor, config_.instance_id);
            processor_supervisor_ = std::make_unique<FCCProcessorSupervisor>(config_);
        } catch (const std::exception& exception) {
            AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL,
                         "FCC processor worker creation failed: " + std::string(exception.what()));
            processor_execution_.reset();
            fcc_->stop();
            return StatusCode::ERROR_MEMORY_ALLOCATION_FAILED;
        }
        status = processor_supervisor_->run(ProcessorOperation::INITIALIZE).status;
        if (status != StatusCode::SUCCESS &&
            status != StatusCode::ALREADY_INITIALIZED) {
            processor_supervisor_->run(ProcessorOperation::SHUTDOWN);
            fcc_->stop();
            return status;
        }
        if (processor_supervisor_->run(ProcessorOperation::TEST).status != StatusCode::OK ||
            processor_supervisor_->run(ProcessorOperation::VERIFY).status != StatusCode::OK) {
            processor_supervisor_->run(ProcessorOperation::SHUTDOWN);
            fcc_->stop();
            return StatusCode::ERROR_HARDWARE_FAILURE;
        }
    }
    
    // Initialize cross-channel communication
    status = cross_channel_link_->initialize();
    if (status != StatusCode::SUCCESS) {
        if (processor_supervisor_) processor_supervisor_->run(ProcessorOperation::SHUTDOWN);
        fcc_->stop();
        return status;
    }
    
    last_hardware_observation_.store(std::chrono::steady_clock::now(), std::memory_order_release);
    initialized_ = true;
    monitoring_ = true;
    try {
        monitor_thread_ = std::make_unique<std::thread>(
            &FCCHardwareInstance::monitorHardwareHealth, this);
    } catch (const std::exception& exception) {
        monitoring_ = false;
        initialized_ = false;
        if (processor_supervisor_) processor_supervisor_->run(ProcessorOperation::SHUTDOWN);
        fcc_->stop();
        std::cerr << "FCC hardware monitoring thread creation failed: "
                  << exception.what() << std::endl;
        AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL,
                     "FCC hardware monitoring thread creation failed: " +
                         std::string(exception.what()));
        return StatusCode::ERROR_MEMORY_ALLOCATION_FAILED;
    }
    
    return StatusCode::SUCCESS;
}

StatusCode FCCHardwareInstance::start() {
    std::lock_guard<std::mutex> lifecycle(lifecycle_mutex_);
    std::lock_guard<std::mutex> lock(mutex_);
    if (!initialized_) {
        return StatusCode::ERROR_NOT_INITIALIZED;
    }
    if (config_.externally_scheduled_control) {
        if (require_physical_hardware_) {
            // External scheduling bypasses FlightControlComputer::startImpl.
            // Bind the channel storage allocated during initialize before arming it.
            const auto protection = fcc_->getMemoryProtectionController();
            if (!protection ||
                fcc_->initializeMemoryProtectionIfAvailable() != StatusCode::OK) {
                return StatusCode::ERROR_HARDWARE_FAILURE;
            }
            const auto layout = std::atomic_load(&fcc_->memory_protection_layout_snapshot_);
            if (!layout || !layout->physical_hardware ||
                protection->enable() != StatusCode::OK ||
                !protection->validateControlLoopProtection()) {
                return StatusCode::ERROR_HARDWARE_FAILURE;
            }
            const auto processor_status = processor_supervisor_->run(ProcessorOperation::START).status;
            if (processor_status != StatusCode::SUCCESS) {
                return processor_status;
            }
        }
        started_ = true;
        return StatusCode::SUCCESS;
    }
    const StatusCode status = fcc_->start();
    if (status == StatusCode::SUCCESS) {
        started_ = true;
    }
    return status;
}

StatusCode FCCHardwareInstance::stop() {
    return stopInternal(false);
}

StatusCode FCCHardwareInstance::stopInternal(bool intentional_shutdown) {
    std::lock_guard<std::mutex> lifecycle(lifecycle_mutex_);
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!initialized_) return StatusCode::SUCCESS;
        if (!intentional_shutdown && (started_ || has_input_snapshot_)) reportHardwareFault();
        // Remove this instance from voting before waiting for its monitor.
        initialized_ = false;
        monitoring_ = false;
        started_ = false;
    }
    monitor_wakeup_.notify_all();
    if (monitor_thread_ && monitor_thread_->joinable()) {
        monitor_thread_->join();
    }

    StatusCode processor_status = StatusCode::SUCCESS;
    if (processor_supervisor_) {
        // Never reenter a driver while its outstanding request still owns it.
        processor_status = processor_execution_->active()
            ? StatusCode::ERROR_TIMEOUT
            : processor_supervisor_->run(ProcessorOperation::SHUTDOWN).status;
        processor_execution_.reset();
        processor_supervisor_.reset();
    }
    const StatusCode status = fcc_->stop();
    const StatusCode fcc_status =
        status == StatusCode::ERROR_NOT_INITIALIZED ? StatusCode::SUCCESS : status;
    return processor_status != StatusCode::SUCCESS ? processor_status : fcc_status;
}

bool FCCHardwareInstance::hardwareObservationExpired() const {
    if (!require_physical_hardware_) return false;
    const auto sample = last_hardware_observation_.load(std::memory_order_acquire);
    const auto now = std::chrono::steady_clock::now();
    return sample == TimePoint{} || now < sample || now - sample >= 2 * health_interval;
}

bool FCCHardwareInstance::isHardwareHealthy(TimePoint deadline) const {
    auto lock = lockWithDeadline(mutex_, deadline);
    if (!lock.owns_lock() || !initialized_ || hardwareObservationExpired() ||
        hardware_fault_time_.load(std::memory_order_acquire) != TimePoint{}) {
        return false;
    }
    // The parent reads a bounded observation. Only the channel monitor polls
    // the board when determining eligibility for the next vote.
    return hardware_healthy_ && hardware_status_ != HardwareStatus::CRITICAL_FAILURE &&
           power_status_ != PowerStatus::FAILURE &&
           (require_physical_hardware_ ||
            (control_channel_ && control_channel_->getStatus() != ChannelStatus::FAILED));
}

bool FCCHardwareInstance::hasIndependentPhysicalActuators() const {
    const auto* actuator_manager = fcc_
        ? fcc_->getControlSurfaceActuatorManager()
        : nullptr;
    return actuator_manager &&
           actuator_manager->hasIndependentPhysicalPaths();
}

HardwareStatus FCCHardwareInstance::getHardwareStatus() const {
    return hardware_status_.load();
}

PowerStatus FCCHardwareInstance::getPowerStatus() const {
    return power_status_.load();
}

double FCCHardwareInstance::getProcessorUtilization() const {
    return processor_utilization_.load();
}

double FCCHardwareInstance::getTemperature() const {
    return temperature_c_.load();
}

BITResult FCCHardwareInstance::executeHardwareBIT() {
    // The scheduler checks the parent FCC, which reads this board's health.
    // Serialize lifecycle changes without holding the health lock in that call.
    std::lock_guard<std::mutex> lifecycle(lifecycle_mutex_);
    if (!initialized_ || !fcc_) return BITResult::FAIL;
    try {
        AP_LOG_DEBUG(Subsystem::FLIGHT_CONTROL,
                     "Checking FCC software before hardware diagnostics");
        bool all_pass = fcc_->runBuiltInTest();

        bool channel_stopped = false;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            channel_stopped = !started_;
        }
        if (require_physical_hardware_) {
            const auto board = config_.board_support_package;
            if (!board ||
                board->perform_continuous_built_in_test() !=
                    autopilot::hal::HALResult::SUCCESS) {
                all_pass = false;
            }

            // The processor BIT is only run while its channel is stopped.
            if (channel_stopped &&
                processor_supervisor_->run(ProcessorOperation::TEST).status != StatusCode::OK) {
                all_pass = false;
            }
        }

        if (!checkProcessor()) all_pass = false;
        if (checkPowerSupply() == PowerStatus::FAILURE) all_pass = false;
        if (!checkIOInterfaces()) all_pass = false;

        if (!require_physical_hardware_ &&
            (!control_channel_ ||
             control_channel_->getStatus() == ChannelStatus::FAILED)) {
            all_pass = false;
        }

        for (int remote_id : cross_channel_link_->getConnectedChannels()) {
            if (!cross_channel_link_->isLinkHealthy(remote_id)) all_pass = false;
        }

        return all_pass ? BITResult::PASS : BITResult::FAIL;
    } catch (...) {
        AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL,
                     "FCC hardware diagnostics raised an exception");
        return BITResult::FAIL;
    }
}

StatusCode FCCHardwareInstance::sendCrossChannelData(const CrossChannelData& data) {
    // Broadcast to all connected channels
    StatusCode aggregate_status = StatusCode::SUCCESS;
    for (int remote_id : cross_channel_link_->getConnectedChannels()) {
        StatusCode status = cross_channel_link_->sendCrossChannelData(
            data, remote_id, MessagePriority::HIGH);
        if (status != StatusCode::SUCCESS) {
            aggregate_status = status;
        }
    }
    return aggregate_status;
}

StatusCode FCCHardwareInstance::receiveCrossChannelData(int source_instance, 
                                                       CrossChannelData& data) {
    return cross_channel_link_->receiveCrossChannelData(source_instance, data, 0.0);
}

StatusCode FCCHardwareInstance::synchronize(const ChannelSyncData& sync_data) {
    // Send synchronization data via cross-channel link
    CrossChannelMessage msg;
    msg.header.source_channel = config_.instance_id;
    msg.header.message_type = CrossChannelMessageType::SYNC_REQUEST;
    msg.header.priority = MessagePriority::CRITICAL;
    msg.header.timestamp = std::chrono::steady_clock::now();
    
    // Serialize sync data (simplified for this implementation)
    msg.payload.resize(sizeof(sync_data));
    std::memcpy(msg.payload.data(), &sync_data, sizeof(sync_data));
    
    return cross_channel_link_->broadcast(msg);
}

StatusCode FCCHardwareInstance::connectToInstance(int remote_instance_id) {
    return cross_channel_link_->connect(remote_instance_id);
}

StatusCode FCCHardwareInstance::connectToInstance(
    FCCHardwareInstance& remote_instance) {
    if (require_physical_hardware_ || remote_instance.require_physical_hardware_) {
        return cross_channel_link_->connect(remote_instance.getInstanceId());
    }
    return cross_channel_link_->connectSimulationPeer(
        *remote_instance.cross_channel_link_);
}

ControlCommands FCCHardwareInstance::processSensorData(
    const SensorData& sensor_data, AutopilotMode mode) {
    return processSensorData(sensor_data, mode, 0);
}

ControlCommands FCCHardwareInstance::processSensorData(
    const SensorData& sensor_data, AutopilotMode mode, uint64_t input_sequence) {
    return processSensorData(
        sensor_data, mode, FMSGuidanceTargets{}, input_sequence);
}

ControlCommands FCCHardwareInstance::processSensorData(
    const SensorData& sensor_data,
    AutopilotMode mode,
    const FMSGuidanceTargets& guidance,
    uint64_t input_sequence) {
    return processChannelInput(sensor_data, mode, guidance, input_sequence, nullptr);
}

FCCHardwareInstance::PendingRequest FCCHardwareInstance::beginPhysicalControl(
    const SensorData& input, AutopilotMode mode, const FMSGuidanceTargets& guidance,
    uint64_t sequence, const SensorData* publication, bool update_targets,
    TimePoint processor_deadline) {
    auto lock = lockForControl(mutex_, processor_deadline);
    if (!lock || !initialized_ || !started_ || !processor_execution_ ||
        hardware_fault_time_.load(std::memory_order_acquire) != TimePoint{}) return {};

    has_input_snapshot_ = false;
    last_cross_channel_data_.valid = false;
    const auto status = publication
        ? fcc_->updatePublishedChannelInput(*publication, input)
        : fcc_->updateSensorData(input);
    if (status != StatusCode::OK) return {};
    if (!processor_execution_->submitControl(
            input, mode, guidance, sequence, update_targets, processor_deadline)) {
        reportHardwareFault();
        return {};
    }
    return lock;
}

ControlCommands FCCHardwareInstance::finishPhysicalControl(
    PendingRequest pending, const SensorData& input, AutopilotMode mode,
    const FMSGuidanceTargets& guidance, uint64_t sequence) {
    if (!pending) return {};
    FCCControlProcessorResponse response;
    if (!processor_execution_->collect(response) ||
        !response.matches(config_.instance_id, sequence, input.timestamp) ||
        hardware_fault_time_.load(std::memory_order_acquire) != TimePoint{}) {
        reportHardwareFault();
        return {};
    }

    last_sensor_data_ = input;
    input_sequence_ = sequence;
    last_commands_ = response.commands;
    has_input_snapshot_ = true;
    last_cross_channel_data_ = CrossChannelData{};
    last_cross_channel_data_.commands = response.commands;
    last_cross_channel_data_.input_sequence = sequence;
    last_cross_channel_data_.timestamp = std::chrono::steady_clock::now();
    auto& targets = last_cross_channel_data_.mode_commands;
    targets.active_mode = mode;
    targets.target_altitude_ft = guidance.target_altitude_ft;
    targets.target_heading_deg = guidance.target_heading_deg;
    targets.target_vertical_speed_fpm = guidance.target_vertical_speed_fpm;
    targets.target_airspeed_kts = guidance.target_airspeed_kts;
    targets.mode_data_valid = true;
    last_cross_channel_data_.valid = true;
    return response.commands;
}

ControlCommands FCCHardwareInstance::processChannelInput(
    const SensorData& channel_data,
    AutopilotMode mode,
    const FMSGuidanceTargets& guidance,
    uint64_t input_sequence,
    const SensorData* publication,
    TimePoint deadline) {
    if (require_physical_hardware_) {
        const auto cutoff = fcc_actuator_timing::processorDeadline(
            deadline, std::chrono::steady_clock::now());
        auto pending = beginPhysicalControl(channel_data, mode, guidance, input_sequence,
                                            publication, false, cutoff);
        return finishPhysicalControl(std::move(pending), channel_data, mode, guidance,
                                     input_sequence);
    }
    auto lock = lockWithDeadline(mutex_, deadline);
    if (!lock || !initialized_ || !control_channel_) return {};
    const auto status = publication
        ? fcc_->updatePublishedChannelInput(*publication, channel_data)
        : fcc_->updateSensorData(channel_data);
    if (status != StatusCode::OK) return {};

    input_sequence_ = input_sequence;
    const auto commands = control_channel_->process(channel_data, mode, guidance, input_sequence);
    if (commands.valid) {
        last_sensor_data_ = channel_data;
        last_commands_ = commands;
        has_input_snapshot_ = true;
    }
    return commands;
}

FCCHardwareInstance::PendingRequest FCCHardwareInstance::beginPhysicalTargets(
    Feet altitude, Degrees heading, double vertical_speed, TimePoint processor_deadline) {
    auto lock = lockForControl(mutex_, processor_deadline);
    if (!lock || !initialized_ || !processor_execution_ ||
        hardware_fault_time_.load(std::memory_order_acquire) != TimePoint{}) return {};
    if (!processor_execution_->submitTargets(altitude, heading, vertical_speed, processor_deadline)) {
        reportHardwareFault();
        return {};
    }
    return lock;
}

bool FCCHardwareInstance::finishPhysicalTargets(PendingRequest pending) {
    if (!pending) return false;
    FCCControlProcessorResponse unused;
    if (processor_execution_->collect(unused)) return true;
    reportHardwareFault();
    return false;
}

void FCCHardwareInstance::setTargets(
    Feet altitude, Degrees heading, double vertical_speed) {
    applyTargets(altitude, heading, vertical_speed, TimePoint::max());
}

bool FCCHardwareInstance::applyTargets(
    Feet altitude, Degrees heading, double vertical_speed, TimePoint deadline) {
    if (require_physical_hardware_) {
        const auto cutoff = fcc_actuator_timing::processorDeadline(
            deadline, std::chrono::steady_clock::now());
        return finishPhysicalTargets(beginPhysicalTargets(altitude, heading, vertical_speed, cutoff));
    }
    auto lock = lockWithDeadline(mutex_, deadline);
    if (!lock) return false;
    if (!initialized_ || hardware_fault_time_.load(std::memory_order_acquire) != TimePoint{}) return true;
    if (control_channel_) control_channel_->setTargets(altitude, heading, vertical_speed);
    return std::chrono::steady_clock::now() < deadline;
}

bool FCCHardwareInstance::getLastSensorData(
    SensorData& sensor_data, uint64_t& input_sequence) const {
    std::lock_guard<std::mutex> lock(mutex_);
    if (require_physical_hardware_ && started_ && has_input_snapshot_ &&
        hardware_fault_time_.load(std::memory_order_acquire) == TimePoint{}) {
        sensor_data = last_sensor_data_;
        input_sequence = input_sequence_;
        return true;
    }
    return control_channel_ &&
           control_channel_->getLastSensorData(sensor_data, input_sequence);
}

CrossChannelData FCCHardwareInstance::getCrossChannelData(TimePoint deadline) const {
    auto lock = lockWithDeadline(mutex_, deadline);
    if (lock) {
        if (control_channel_) return control_channel_->getCrossChannelData();
        if (started_ && has_input_snapshot_ &&
            hardware_fault_time_.load(std::memory_order_acquire) == TimePoint{}) {
            return last_cross_channel_data_;
        }
    }
    CrossChannelData unavailable{};
    unavailable.valid = false;
    unavailable.mode_commands.mode_data_valid = false;
    return unavailable;
}

void FCCHardwareInstance::reportHardwareFault() {
    TimePoint no_failure{};
    hardware_fault_time_.compare_exchange_strong(
        no_failure, std::chrono::steady_clock::now(),
        std::memory_order_release, std::memory_order_relaxed);
    hardware_status_ = HardwareStatus::CRITICAL_FAILURE;
    hardware_healthy_ = false;
    if (control_channel_) {
        control_channel_->setStatus(ChannelStatus::FAILED);
    }
}

void FCCHardwareInstance::checkForConfirmedHardwareFault() {
    if (!initialized_ || hardware_fault_time_.load(std::memory_order_acquire) != TimePoint{}) return;
    const bool processor_failed = require_physical_hardware_
        ? hardwareObservationExpired()
        : control_channel_ && control_channel_->getStatus() == ChannelStatus::FAILED;
    if (processor_failed || hardware_status_ == HardwareStatus::CRITICAL_FAILURE ||
        power_status_ == PowerStatus::FAILURE) {
        reportHardwareFault();
    }
}

void FCCHardwareInstance::monitorHardwareHealth() {
    while (monitoring_.load()) {
        try {
            const auto sample_start = std::chrono::steady_clock::now();
            const auto hardware_health = fcc_ ? fcc_->getHardwareHealth()
                                              : FCCHardwareHealth{};
            const bool has_board_support = fcc_ &&
                fcc_->getBoardSupportPackage() != nullptr;
            if (require_physical_hardware_ && started_) {
                const auto protection = fcc_->getMemoryProtectionController();
                if (!protection || !protection->validateControlLoopProtection() ||
                    fcc_->memory_protection_failure_handled_.load(std::memory_order_acquire)) {
                    reportHardwareFault();
                }
            }
            if (require_physical_hardware_ &&
                hardware_fault_time_.load(std::memory_order_acquire) != TimePoint{}) return;
            const auto sample = require_physical_hardware_
                ? processor_supervisor_->run(ProcessorOperation::PROBE)
                : FCCProcessorSupervisor::Result{StatusCode::OK, fcc_->getCpuUtilization()};
            const double utilization = sample.utilization;
            const bool processor_available = sample.status == StatusCode::OK;
            if (!processor_available) reportHardwareFault();
            const bool processor_healthy = processor_available && std::isfinite(utilization) &&
                utilization >= 0.0 && utilization <= 70.0;
            const PowerStatus power_status = checkPowerSupply();
            const bool io_healthy = checkIOInterfaces();

            processor_utilization_ = utilization;
            power_status_ = power_status;
            if (hardware_health.temperature_measurement_valid) {
                temperature_c_ = hardware_health.cpu_temperature_c;
            } else if (has_board_support) {
                temperature_c_ = std::numeric_limits<double>::quiet_NaN();
            }

            HardwareStatus status = hardware_health.hardware_status;
            if (hardware_fault_time_.load(std::memory_order_acquire) != TimePoint{}) {
                status = HardwareStatus::CRITICAL_FAILURE;
            }
            if (status == HardwareStatus::NORMAL && !processor_healthy) {
                status = HardwareStatus::DEGRADED;
            }
            if (status == HardwareStatus::NORMAL && power_status != PowerStatus::NORMAL) {
                status = power_status == PowerStatus::FAILURE
                    ? HardwareStatus::CRITICAL_FAILURE
                    : HardwareStatus::POWER_ISSUE;
            }
            if (status == HardwareStatus::NORMAL && !io_healthy) {
                status = HardwareStatus::COMMUNICATION_FAULT;
            }
            hardware_status_ = status;

            const bool temperature_healthy = !has_board_support ||
                (hardware_health.temperature_measurement_valid &&
                 std::isfinite(hardware_health.cpu_temperature_c) &&
                 hardware_health.cpu_temperature_c <= config_.operating_temperature_c);
            const bool channel_healthy = require_physical_hardware_ ||
                (control_channel_ &&
                 control_channel_->getStatus() != ChannelStatus::FAILED);
            hardware_healthy_ = status != HardwareStatus::CRITICAL_FAILURE &&
                              power_status != PowerStatus::FAILURE &&
                              processor_healthy && io_healthy &&
                              temperature_healthy && channel_healthy;
            last_hardware_observation_.store(sample_start, std::memory_order_release);
            checkForConfirmedHardwareFault();
        } catch (...) {
            reportHardwareFault();
            AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL, "FCC hardware monitor failed for channel " +
                         std::to_string(config_.instance_id));
            return;
        }

        std::unique_lock<std::mutex> lock(mutex_);
        monitor_wakeup_.wait_for(lock, health_interval,
                                 [this] { return !monitoring_.load(); });
    }
}

PowerStatus FCCHardwareInstance::checkPowerSupply() {
    if (!fcc_) {
        return PowerStatus::FAILURE;
    }

    const auto health = fcc_->getHardwareHealth();
    if (fcc_->getBoardSupportPackage() == nullptr) {
        return PowerStatus::NORMAL;
    }
    return health.power_measurement_valid
        ? health.power_status
        : PowerStatus::FAILURE;
}

bool FCCHardwareInstance::checkProcessor() {
    try {
        if (require_physical_hardware_) {
            const auto& platform = config_.platform_hal;
            if (!processor_supervisor_ || !platform ||
                hardware_fault_time_.load(std::memory_order_acquire) != TimePoint{} ||
                config_.expected_processor_device_id == 0 ||
                platform->get_platform() ==
                    autopilot::hal::HardwarePlatform::SIMULATION ||
                !platform->is_initialized() || platform->is_error() ||
                platform->get_unique_device_id() !=
                    config_.expected_processor_device_id) {
                return false;
            }

            const auto sample = processor_supervisor_->run(ProcessorOperation::VERIFY);
            return sample.status == StatusCode::OK && std::isfinite(sample.utilization) &&
                   sample.utilization >= 0.0 && sample.utilization <= 70.0;
        }
        if (!fcc_) return false;
        const double utilization = fcc_->getCpuUtilization();
        return std::isfinite(utilization) && utilization >= 0.0 &&
               utilization <= 70.0;
    } catch (...) {
        return false;
    }
}

bool FCCHardwareInstance::checkIOInterfaces() {
    try {
        if (!fcc_ ||
            (!require_physical_hardware_ &&
             (!control_channel_ ||
              control_channel_->getStatus() == ChannelStatus::FAILED))) {
            return false;
        }

        const auto* actuator_manager = fcc_->getControlSurfaceActuatorManager();
        if (!actuator_manager ||
            !actuator_manager->hasOperationalPathToEachSurface() ||
            (require_physical_hardware_ &&
             !actuator_manager->hasIndependentPhysicalPaths())) {
            return false;
        }

        if (require_physical_hardware_) {
            const auto& board = config_.board_support_package;
            if (!board || config_.expected_board_serial_number.empty() ||
                config_.physical_resources.io_board.board_id.empty() ||
                config_.physical_resources.io_board.board_id != config_.io_board_id) {
                return false;
            }

            const auto board_configuration = board->get_configuration();
            if (board_configuration.board_type ==
                    autopilot::hal::BoardType::SIMULATION_BOARD ||
                board_configuration.serial_number !=
                    config_.expected_board_serial_number ||
                board_configuration.sensor_connectors.empty()) {
                return false;
            }

            std::set<uint32_t> channel_ids;
            for (const auto& connector_configuration :
                 board_configuration.sensor_connectors) {
                if (connector_configuration.name.empty() ||
                    !channel_ids.insert(connector_configuration.channel_id).second) {
                    return false;
                }
                const auto connector =
                    board->get_sensor_connector(connector_configuration.channel_id);
                if (!connector ||
                    connector->get_type() != connector_configuration.type ||
                    !connector->is_connected()) {
                    return false;
                }
                const auto integrity = connector->get_signal_integrity();
                if (!integrity.connection_stable ||
                    !std::isfinite(integrity.signal_quality) ||
                    !std::isfinite(integrity.bit_error_rate) ||
                    integrity.signal_quality < 0.8 ||
                    integrity.signal_quality > 1.0 ||
                    integrity.bit_error_rate < 0.0 ||
                    integrity.bit_error_rate > 1.0e-6 ||
                    integrity.level ==
                        autopilot::hal::SensorConnector::SignalIntegrityLevel::POOR ||
                    integrity.level ==
                        autopilot::hal::SensorConnector::SignalIntegrityLevel::FAILED) {
                    return false;
                }
            }
        }

        if (fcc_->getBoardSupportPackage() != nullptr) {
            const auto health = fcc_->getHardwareHealth();
            return health.communication_measurement_valid &&
                   health.hardware_status != HardwareStatus::COMMUNICATION_FAULT;
        }
        return !require_physical_hardware_;
    } catch (...) {
        return false;
    }
}

void FCCHardwareInstance::monitorThermalConditions() {
    if (!fcc_) {
        temperature_c_ = std::numeric_limits<double>::quiet_NaN();
        hardware_status_ = HardwareStatus::CRITICAL_FAILURE;
        return;
    }

    const auto health = fcc_->getHardwareHealth();
    if (health.temperature_measurement_valid) {
        temperature_c_ = health.cpu_temperature_c;
        if (health.cpu_temperature_c > config_.operating_temperature_c ||
            health.hardware_status == HardwareStatus::OVERHEATING) {
            hardware_status_ = HardwareStatus::OVERHEATING;
        }
    }
}

// MultiFCCHardwareArchitecture implementation
MultiFCCHardwareArchitecture::MultiFCCHardwareArchitecture(
    int num_instances,
    FCCHardwareExecutionMode execution_mode)
    : num_instances_(num_instances)
    , execution_mode_(execution_mode)
    , system_healthy_(false) {
    
    channel_separation_ = std::make_shared<PhysicalChannelSeparation>(
        num_instances,
        ChannelSeparationRequirements{
            .min_physical_separation_m = 1.0,
            .independent_power_required = true,
            .diverse_processors_required = true,
            .separate_cooling_zones = true,
            .independent_io_boards = true,
            .max_common_mode_failure_prob = 1e-9
        }
    );
    
    channel_sync_ = std::make_shared<ChannelSynchronization>(
        num_instances,
        TimeSyncConfig{
            .sync_method = SyncMethod::DISTRIBUTED_ALGO,
            .sync_period_ms = 10.0,
            .max_allowed_skew_us = 100.0,
            .sync_timeout_ms = 50.0,
            .enable_drift_compensation = true,
            .enable_outlier_rejection = true,
            .min_channels_for_sync = 2
        }
    );
    
    voter_ = std::make_unique<ByzantineFaultTolerantVoter>();
    
    cert_evidence_ = std::make_shared<TimingCertificationEvidence>(
        CertificationLevel::DAL_A);
}

MultiFCCHardwareArchitecture::~MultiFCCHardwareArchitecture() {
    stopAll();
}

StatusCode MultiFCCHardwareArchitecture::validateChannelConfigurations(
    const std::vector<FCCHardwareConfig>& configs, FCCHardwareExecutionMode mode) {
    if (configs.size() < 2 || configs.size() > std::numeric_limits<uint32_t>::digits) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }
    std::set<int> instance_ids;
    std::set<std::string> processor_ids;
    std::set<std::string> power_ids;
    std::set<std::string> location_ids;
    std::set<std::string> network_ids;
    std::set<std::string> io_ids;
    std::set<std::string> sensor_source_ids;
    std::set<std::string> cross_channel_bindings;
    std::set<int> cross_channel_descriptor_ids;
    std::set<const FCCControlProcessorHandle*> execution_processor_handles;
    std::set<const ControlSurfaceActuatorManager*> actuator_manager_ids;
    const bool require_physical_hardware =
        mode == FCCHardwareExecutionMode::PHYSICAL;

    for (const auto& config : configs) {
        if (config.instance_id < 0 || static_cast<size_t>(config.instance_id) >= configs.size() ||
            !instance_ids.insert(config.instance_id).second ||
            !std::isfinite(config.update_rate_hz) ||
            config.update_rate_hz < 50.0 || config.update_rate_hz > 1000.0 ||
            config.processor_type.empty() || config.power_supply_id.empty() ||
            config.physical_location.empty() || config.network_interface_id.empty() ||
            config.io_board_id.empty() || config.sensor_source_id.empty() ||
            !std::isfinite(config.max_power_watts) || config.max_power_watts <= 0.0 ||
            !std::isfinite(config.operating_temperature_c) || config.operating_temperature_c <= 25.0 ||
            !config.independent_power_supply || !config.independent_cooling) {
            return StatusCode::ERROR_INVALID_PARAMETER;
        }

        if (!network_ids.insert(config.network_interface_id).second) {
            return StatusCode::ERROR_INVALID_PARAMETER;
        }
        if (!sensor_source_ids.insert(config.sensor_source_id).second) {
            return StatusCode::ERROR_INVALID_PARAMETER;
        }

        if (require_physical_hardware) {
            if (config.cross_channel_transport ==
                    CrossChannelTransport::SIMULATION_SOCKETPAIR ||
                config.cross_channel_peer_endpoints.size() !=
                    configs.size() - 1U) {
                return StatusCode::ERROR_INVALID_PARAMETER;
            }
            std::set<int> peer_ids;
            for (const auto& peer : config.cross_channel_peer_endpoints) {
                if (peer.channel_id < 0 || static_cast<size_t>(peer.channel_id) >= configs.size() ||
                    peer.channel_id == config.instance_id || !peer_ids.insert(peer.channel_id).second) {
                    return StatusCode::ERROR_INVALID_PARAMETER;
                }
            }
            if (config.cross_channel_transport ==
                    CrossChannelTransport::UDP_DATAGRAM) {
                if (config.cross_channel_bind_address.empty() ||
                    config.cross_channel_bind_port == 0 ||
                    !cross_channel_bindings.insert(
                        config.cross_channel_bind_address + ":" +
                        std::to_string(config.cross_channel_bind_port)).second) {
                    return StatusCode::ERROR_INVALID_PARAMETER;
                }
                for (const auto& endpoint : config.cross_channel_peer_endpoints) {
                    const auto peer_config = std::find_if(
                        configs.begin(), configs.end(),
                        [&endpoint](const FCCHardwareConfig& candidate) {
                            return candidate.instance_id == endpoint.channel_id;
                        });
                    if (peer_config == configs.end() ||
                        endpoint.address != peer_config->cross_channel_bind_address ||
                        endpoint.port != peer_config->cross_channel_bind_port ||
                        endpoint.connected_datagram_fd >= 0) {
                        return StatusCode::ERROR_INVALID_PARAMETER;
                    }
                }
            } else if (config.cross_channel_transport ==
                       CrossChannelTransport::CONNECTED_DATAGRAM) {
                for (const auto& endpoint : config.cross_channel_peer_endpoints) {
                    if (endpoint.connected_datagram_fd < 0 ||
                        !cross_channel_descriptor_ids.insert(
                            endpoint.connected_datagram_fd).second) {
                        return StatusCode::ERROR_INVALID_PARAMETER;
                    }
                }
            } else {
                return StatusCode::ERROR_INVALID_PARAMETER;
            }

            const auto& physical_config = config.physical_resources;
            if (physical_config.channel_id != config.instance_id ||
                physical_config.power_supply.supply_id != config.power_supply_id ||
                physical_config.processor.processor_type != config.processor_type ||
                physical_config.physical_location.location_id != config.physical_location ||
                physical_config.io_board.board_id != config.io_board_id ||
                config.expected_processor_device_id == 0 ||
                config.expected_board_serial_number.empty() ||
                !config.externally_scheduled_control ||
                !config.board_support_package || !config.platform_hal ||
                !config.actuator_manager ||
                !config.control_processor ||
                !config.control_processor->isPhysicalProcessor() ||
                !config.control_processor->supportsVerifiedResponses() ||
                config.control_processor->getProcessorIdentity() !=
                    physical_config.processor.processor_id ||
                !execution_processor_handles.insert(
                    config.control_processor.get()).second ||
                physical_config.processor.processor_id.empty() ||
                !actuator_manager_ids.insert(config.actuator_manager.get()).second ||
                config.platform_hal->get_platform() ==
                    autopilot::hal::HardwarePlatform::SIMULATION ||
                !processor_ids.insert(physical_config.processor.processor_id).second ||
                !power_ids.insert(physical_config.power_supply.supply_id).second ||
                !location_ids.insert(physical_config.physical_location.location_id).second ||
                !io_ids.insert(physical_config.io_board.board_id).second) {
                return StatusCode::ERROR_INVALID_PARAMETER;
            }
        }
    }
    return StatusCode::SUCCESS;
}

StatusCode MultiFCCHardwareArchitecture::initialize(
    const std::vector<FCCHardwareConfig>& configs) {

    std::lock_guard<std::mutex> lock(mutex_);

    if (num_instances_ < 2 ||
        configs.size() != static_cast<size_t>(num_instances_)) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }

    if (run_state_ != RunState::UNINITIALIZED || !fcc_instances_.empty()) {
        return StatusCode::ALREADY_INITIALIZED;
    }

    input_sequence_ = 0;
    usable_channel_mask_.store(0U, std::memory_order_release);

    const auto configuration_status = validateChannelConfigurations(configs, execution_mode_);
    if (configuration_status != StatusCode::SUCCESS) return configuration_status;

    workspace_.commands.reserve(configs.size());
    workspace_.healthy_ids.reserve(configs.size());
    workspace_.healthy_instances.reserve(configs.size());
    workspace_.exchanged_ids.reserve(configs.size());
    workspace_.exchanged_data.reserve(configs.size());
    workspace_.sent_data.reserve(configs.size());
    workspace_.vote_commands.reserve(configs.size());
    workspace_.vote_ids.reserve(configs.size());

    std::set<uint32_t> runtime_processor_ids;
    std::set<std::string> runtime_board_serials;
    std::vector<std::vector<ActuatorHardwareIdentity>> actuator_identities_by_fcc;
    const bool require_physical_hardware =
        execution_mode_ == FCCHardwareExecutionMode::PHYSICAL;
    for (const auto& config : configs) {
        if (require_physical_hardware) {
            const auto& physical_config = config.physical_resources;
            if (channel_separation_->configurePowerSupply(
                    config.instance_id, physical_config.power_supply) != StatusCode::SUCCESS ||
                channel_separation_->configureProcessor(
                    config.instance_id, physical_config.processor) != StatusCode::SUCCESS ||
                channel_separation_->configurePhysicalLocation(
                    config.instance_id, physical_config.physical_location) != StatusCode::SUCCESS ||
                channel_separation_->configureIOBoard(
                    config.instance_id, physical_config.io_board) != StatusCode::SUCCESS) {
                return StatusCode::ERROR_INVALID_PARAMETER;
            }
        }

        FCCHardwareConfig instance_config = config;
        if (execution_mode_ == FCCHardwareExecutionMode::SIMULATION &&
            !instance_config.platform_hal) {
            instance_config.platform_hal =
                std::make_shared<autopilot::hal::platform::SimulationHAL>();
        }

        auto instance = std::make_shared<FCCHardwareInstance>(
            instance_config, instance_config.update_rate_hz,
            require_physical_hardware);
        
        StatusCode status = instance->initialize();
        if (status != StatusCode::SUCCESS) {
            return status;
        }

        if (require_physical_hardware) {
            const uint32_t processor_id =
                config.platform_hal->get_unique_device_id();
            const auto board_configuration =
                config.board_support_package->get_configuration();
            if (processor_id != config.expected_processor_device_id ||
                !runtime_processor_ids.insert(processor_id).second ||
                board_configuration.serial_number !=
                    config.expected_board_serial_number ||
                !runtime_board_serials.insert(
                    board_configuration.serial_number).second ||
                !instance->hasIndependentPhysicalActuators()) {
                instance->stop();
                return StatusCode::ERROR_HARDWARE_FAILURE;
            }

            const auto current_actuator_identities =
                config.actuator_manager->getHardwareIdentities();
            const auto identity_is_complete = [](const ActuatorHardwareIdentity& identity) {
                return identity.verified && identity.enforces_command_deadline &&
                    !identity.actuator_serial_number.empty() &&
                    !identity.controller_serial_number.empty() &&
                    !identity.power_source_serial_number.empty() &&
                    !identity.io_board_serial_number.empty() &&
                    !identity.isolation_domain.empty();
            };
            if (current_actuator_identities.empty() ||
                !std::all_of(current_actuator_identities.begin(),
                             current_actuator_identities.end(),
                             identity_is_complete)) {
                instance->stop();
                return StatusCode::ERROR_HARDWARE_FAILURE;
            }

            for (const auto& previous_identities : actuator_identities_by_fcc) {
                for (const auto& current_identity : current_actuator_identities) {
                    for (const auto& previous_identity : previous_identities) {
                        if (current_identity.sharesResourcesWith(previous_identity)) {
                            instance->stop();
                            return StatusCode::ERROR_HARDWARE_FAILURE;
                        }
                    }
                }
            }
            actuator_identities_by_fcc.push_back(current_actuator_identities);
        }
        
        fcc_instances_.push_back(instance);
    }
    
    std::sort(fcc_instances_.begin(), fcc_instances_.end(),
              [](const auto& first, const auto& second) {
                  return first->getInstanceId() < second->getInstanceId();
              });

    // Validate hardware diversity
    if (require_physical_hardware && !validateHardwareDiversity()) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }

    command_reference_channel_.reset();
    command_reference_stream_trustworthy_ = false;
    disagreement_alert_latched_ = false;
    if (num_instances_ == 2) {
        auto reference = std::make_unique<FCCChannel>(
            fcc_instances_.front()->getInstanceId(),
            fcc_instances_.front()->getConfig().aircraft_configuration);
        const StatusCode reference_status = reference->initialize();
        if (reference_status != StatusCode::OK) {
            for (const auto& instance : fcc_instances_) instance->stop();
            fcc_instances_.clear();
            return reference_status;
        }
        command_reference_channel_ = std::move(reference);
        command_reference_stream_trustworthy_ = true;
    }
    
    // Initialize voter
    voter_->initialize();
    
    // Initialize channel synchronization
    if (channel_sync_->initialize() != StatusCode::SUCCESS) {
        return StatusCode::ERROR_GENERAL;
    }

    // Establish cross-channel connections
    for (size_t i = 0; i < fcc_instances_.size(); ++i) {
        for (size_t j = i + 1; j < fcc_instances_.size(); ++j) {
            const StatusCode first_status =
                fcc_instances_[i]->connectToInstance(*fcc_instances_[j]);
            const StatusCode second_status =
                execution_mode_ == FCCHardwareExecutionMode::SIMULATION
                    ? StatusCode::SUCCESS
                    : fcc_instances_[j]->connectToInstance(*fcc_instances_[i]);
            if (first_status != StatusCode::SUCCESS ||
                second_status != StatusCode::SUCCESS ||
                (require_physical_hardware &&
                 !fcc_instances_[i]->cross_channel_link_->runIntegrityTest(
                     *fcc_instances_[j]->cross_channel_link_))) {
                for (const auto& instance : fcc_instances_) instance->stop();
                fcc_instances_.clear();
                return StatusCode::ERROR_HARDWARE_FAILURE;
            }
        }
    }
    
    system_healthy_ = true;
    uint32_t initialized_channel_mask = 0U;
    for (const auto& instance : fcc_instances_) {
        initialized_channel_mask |=
            FCCChannelVote::channelBit(instance->getInstanceId());
    }
    usable_channel_mask_.store(initialized_channel_mask, std::memory_order_release);
    physical_redundancy_established_ = require_physical_hardware;
    run_state_ = RunState::READY;
    
    return StatusCode::SUCCESS;
}

StatusCode MultiFCCHardwareArchitecture::startAll() {
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (run_state_ == RunState::ACTIVE) return StatusCode::ALREADY_ACTIVE;
        if (run_state_ != RunState::READY) return StatusCode::ERROR_NOT_INITIALIZED;
        if (execution_mode_ == FCCHardwareExecutionMode::PHYSICAL &&
            !physical_redundancy_established_) {
            return StatusCode::ERROR_INSUFFICIENT_REDUNDANCY;
        }
        run_state_ = RunState::STARTING;
    }

    // Startup and shutdown may join workers or invoke a diagnostic handler.
    // The state transition keeps the instance list stable without holding its lock.
    StatusCode status = channel_sync_->startSync();
    if (status == StatusCode::SUCCESS) {
        for (const auto& instance : fcc_instances_) {
            status = instance->start();
            if (status != StatusCode::SUCCESS) break;
        }
    }
    if (status != StatusCode::SUCCESS || !channel_sync_->isActive()) {
        const auto cleanup = shutDownChannels();
        if (cleanup != StatusCode::SUCCESS) return cleanup;
        return status == StatusCode::SUCCESS ? StatusCode::NOT_ACTIVE : status;
    }
    std::lock_guard<std::mutex> lock(mutex_);
    run_state_ = RunState::ACTIVE;
    return StatusCode::SUCCESS;
}

StatusCode MultiFCCHardwareArchitecture::stopAll() {
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (run_state_ == RunState::STARTING || run_state_ == RunState::STOPPING) {
            return StatusCode::ERROR_INVALID_STATE;
        }
        if (run_state_ == RunState::UNINITIALIZED && fcc_instances_.empty()) {
            return StatusCode::SUCCESS;
        }
        run_state_ = RunState::STOPPING;
    }
    return shutDownChannels();
}

StatusCode MultiFCCHardwareArchitecture::shutDownChannels() {
    system_healthy_ = false;
    usable_channel_mask_.store(0U, std::memory_order_release);
    physical_redundancy_established_ = false;
    const auto stopped = channel_sync_->stopSync();
    auto status = stopped == StatusCode::NOT_ACTIVE ? StatusCode::SUCCESS : stopped;
    for (const auto& instance : fcc_instances_) {
        const auto result = instance->stopInternal(true);
        if (status == StatusCode::SUCCESS) status = result;
    }
    std::lock_guard<std::mutex> lock(mutex_);
    run_state_ = RunState::STOPPED;
    return status;
}

ControlCommands MultiFCCHardwareArchitecture::process(
    const SensorData& sensor_data, AutopilotMode mode) {

    if (num_instances_ != 1 ||
        execution_mode_ == FCCHardwareExecutionMode::PHYSICAL ||
        sensorDataIsFusedEstimate(sensor_data)) {
        std::lock_guard<std::mutex> lock(mutex_);
        command_reference_stream_trustworthy_ = false;
        system_healthy_ = false;
        usable_channel_mask_.store(0U, std::memory_order_release);
        AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL,
                     "Shared samples cannot establish independent control inputs");
        return ControlCommands{};
    }

    return process(std::vector<SensorData>{sensor_data}, mode);
}

ControlCommands MultiFCCHardwareArchitecture::process(
    const std::vector<SensorData>& channel_sensor_data,
    AutopilotMode mode) {
    return process(channel_sensor_data, mode, FMSGuidanceTargets{});
}

ControlCommands MultiFCCHardwareArchitecture::process(
    const std::vector<SensorData>& channel_sensor_data,
    AutopilotMode mode,
    const FMSGuidanceTargets& guidance) {
    return processChannelInputs(channel_sensor_data, mode, guidance, nullptr, UINT32_MAX).commands;
}

FCCChannelVote MultiFCCHardwareArchitecture::processChannelInputs(
    const std::vector<SensorData>& channel_sensor_data,
    AutopilotMode mode,
    const FMSGuidanceTargets& guidance,
    const SensorData* publication,
    uint32_t allowed_channels,
    TimePoint deadline) {

    const bool physical_execution = execution_mode_ == FCCHardwareExecutionMode::PHYSICAL;
    const bool update_targets = deadline != TimePoint::max();
    if (physical_execution) {
        deadline = fcc_actuator_timing::controlDeadline(deadline, std::chrono::steady_clock::now());
    }
    auto lock = lockWithDeadline(mutex_, deadline);
    if (!lock.owns_lock()) return {};
    // A disagreement cannot qualify its own reference. Clear authority up
    // front so every incomplete vote leaves the reference disqualified.
    const bool reference_authorized = command_reference_stream_trustworthy_;
    command_reference_stream_trustworthy_ = false;
    uint32_t configured_channels = 0U;
    for (const auto& instance : fcc_instances_) {
        configured_channels |= FCCChannelVote::channelBit(instance->getInstanceId());
    }
    const uint32_t eligible_channels = allowed_channels & configured_channels;
    const auto reject_vote = [this](uint32_t unavailable_channels) {
        system_healthy_ = false;
        usable_channel_mask_.store(0U, std::memory_order_release);
        FCCChannelVote rejected;
        rejected.unavailable_channels = unavailable_channels;
        return rejected;
    };

    // A simulation can be driven directly by a synchronous test scheduler.
    const bool externally_driven = run_state_ == RunState::READY &&
        execution_mode_ == FCCHardwareExecutionMode::SIMULATION;
    if (!externally_driven && run_state_ != RunState::ACTIVE) {
        return reject_vote(eligible_channels);
    }

    if (channel_sensor_data.size() != static_cast<size_t>(num_instances_) ||
        fcc_instances_.size() != static_cast<size_t>(num_instances_)) {
        AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL,
                     "FCC channel input count does not match configured hardware count");
        return reject_vote(eligible_channels);
    }

    for (size_t index = 0; index < channel_sensor_data.size(); ++index) {
        const SensorData& input = channel_sensor_data[index];
        const std::string& source_id = input.fusion_metadata.source_id;
        if (source_id.empty() || std::any_of(channel_sensor_data.begin(),
                channel_sensor_data.begin() + index, [&](const auto& prior) {
                    return prior.fusion_metadata.source_id == source_id;
                })) {
            AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL,
                         "FCC channel inputs do not come from independent sensor sources");
            return reject_vote(eligible_channels);
        }
    }

    const auto now = std::chrono::steady_clock::now();
    if (publication && !isCurrentControlPublication(publication, now)) {
        return reject_vote(eligible_channels);
    }
    std::array<bool, std::numeric_limits<uint32_t>::digits> valid_channel_inputs{};
    for (const auto& instance : fcc_instances_) {
        const size_t channel_id = static_cast<size_t>(instance->getInstanceId());
        const auto& expected_source_id = instance->getConfig().sensor_source_id;
        valid_channel_inputs[channel_id] = isCurrentFCCChannelInput(
            channel_sensor_data[channel_id], expected_source_id, now);
    }
    if (publication) {
        for (const auto& source_id : publication->fusion_metadata.contributing_sources) {
            bool matched_valid_channel = false;
            for (const auto& instance : fcc_instances_) {
                if (instance->getConfig().sensor_source_id != source_id) continue;
                const size_t channel_id = static_cast<size_t>(instance->getInstanceId());
                const auto& sample = channel_sensor_data[channel_id];
                matched_valid_channel = valid_channel_inputs[channel_id] &&
                    sample.timestamp >= publication->state.oldest_contributing_sample &&
                    sample.timestamp <= publication->state.timestamp &&
                    AircraftStatePublisher::criticalMeasurementsAgree(
                        publication->state, sample.state);
                break;
            }
            if (!matched_valid_channel) return reject_vote(eligible_channels);
        }
        for (size_t first = 0; first < channel_sensor_data.size(); ++first) {
            const auto& first_source =
                channel_sensor_data[first].fusion_metadata.source_id;
            if (!valid_channel_inputs[first] || std::find(
                    publication->fusion_metadata.contributing_sources.begin(),
                    publication->fusion_metadata.contributing_sources.end(), first_source) ==
                    publication->fusion_metadata.contributing_sources.end()) {
                continue;
            }
            for (size_t second = first + 1; second < channel_sensor_data.size(); ++second) {
                const auto& second_source =
                    channel_sensor_data[second].fusion_metadata.source_id;
                if (valid_channel_inputs[second] && std::find(
                        publication->fusion_metadata.contributing_sources.begin(),
                        publication->fusion_metadata.contributing_sources.end(), second_source) !=
                        publication->fusion_metadata.contributing_sources.end() &&
                    !AircraftStatePublisher::criticalMeasurementsAgree(
                        channel_sensor_data[first].state,
                        channel_sensor_data[second].state)) {
                    return reject_vote(eligible_channels);
                }
            }
        }
    } else {
        for (size_t first = 0; first < channel_sensor_data.size(); ++first) {
            if (!valid_channel_inputs[first]) continue;
            for (size_t second = first + 1; second < channel_sensor_data.size(); ++second) {
                if (valid_channel_inputs[second] &&
                    !AircraftStatePublisher::criticalMeasurementsAgree(
                        channel_sensor_data[first].state,
                        channel_sensor_data[second].state)) {
                    return reject_vote(eligible_channels);
                }
            }
        }
    }

    uint32_t input_eligible_channels = 0U;
    for (const auto& instance : fcc_instances_) {
        const auto bit = FCCChannelVote::channelBit(instance->getInstanceId());
        if ((eligible_channels & bit) == 0U) continue;
        const auto channel_id = static_cast<size_t>(instance->getInstanceId());
        if (!valid_channel_inputs[channel_id]) continue;
        const auto& source_id = channel_sensor_data[channel_id].fusion_metadata.source_id;
        if (publication && std::find(
                publication->fusion_metadata.contributing_sources.begin(),
                publication->fusion_metadata.contributing_sources.end(), source_id) ==
                publication->fusion_metadata.contributing_sources.end()) {
            continue;
        }
        input_eligible_channels |= bit;
    }
    
    // The FCC submits targets and inputs together. Standalone callers set
    // targets explicitly before submitting their sensor data.
    if (update_targets) {
        if (physical_execution) {
            if (command_reference_channel_) {
                command_reference_channel_->setTargets(
                    guidance.target_altitude_ft, guidance.target_heading_deg,
                    guidance.target_vertical_speed_fpm);
            }
        } else if (!setTargetsUnlocked(
                       guidance.target_altitude_ft, guidance.target_heading_deg,
                       guidance.target_vertical_speed_fpm, deadline)) {
            return reject_vote(0U);
        }
    }
    auto& commands = workspace_.commands;
    auto& healthy_ids = workspace_.healthy_ids;
    auto& healthy_instances = workspace_.healthy_instances;
    commands.clear();
    healthy_ids.clear();
    healthy_instances.clear();
    uint32_t board_healthy_channels = 0U;
    uint32_t command_healthy_channels = 0U;
    const uint64_t input_sequence = ++input_sequence_;
    
    constexpr size_t channel_slots = std::numeric_limits<uint32_t>::digits;
    std::array<FCCHardwareInstance::PendingRequest, channel_slots> pending{};
    const TimePoint processor_deadline = physical_execution
        ? fcc_actuator_timing::processorDeadline(deadline, std::chrono::steady_clock::now())
        : deadline;
    const auto append_if_healthy = [&](const std::shared_ptr<FCCHardwareInstance>& instance,
                                       const ControlCommands& channel_commands) {
        if (!ProtectionCommandArbiter::validChannelCommand(channel_commands) ||
            !instance->isHardwareHealthy(deadline)) {
            return;
        }
        const uint32_t channel_bit = FCCChannelVote::channelBit(instance->getInstanceId());
        commands.push_back(channel_commands);
        healthy_ids.push_back(instance->getInstanceId());
        healthy_instances.push_back(instance);
        command_healthy_channels |= channel_bit;
    };

    // Issue every eligible request before waiting on any board. Drain issued
    // requests even if the release expires partway through dispatch.
    for (const auto& instance : fcc_instances_) {
        if (std::chrono::steady_clock::now() >= processor_deadline) break;
        const size_t channel_id = static_cast<size_t>(instance->getInstanceId());
        const uint32_t channel_bit = FCCChannelVote::channelBit(instance->getInstanceId());
        if ((eligible_channels & channel_bit) == 0U) continue;
        instance->checkForConfirmedHardwareFault();
        if (!instance->isHardwareHealthy(deadline)) continue;
        board_healthy_channels |= channel_bit;
        if ((input_eligible_channels & channel_bit) == 0U) continue;

        const SensorData& channel_input = channel_sensor_data[channel_id];
        if (std::chrono::steady_clock::now() < channel_input.timestamp ||
            std::chrono::steady_clock::now() - channel_input.timestamp >
                std::chrono::milliseconds(100)) {
            continue;
        }

        if (physical_execution) {
            try {
                pending[channel_id] = instance->beginPhysicalControl(
                    channel_input, mode, guidance, input_sequence, publication,
                    update_targets, processor_deadline);
            } catch (...) {
                instance->reportHardwareFault();
            }
            continue;
        }

        ControlCommands channel_commands;
        try {
            channel_commands = instance->processChannelInput(
                channel_input, mode, guidance, input_sequence, publication, deadline);
        } catch (...) {
            instance->reportHardwareFault();
            continue;
        }
        append_if_healthy(instance, channel_commands);
    }

    if (physical_execution) {
        for (const auto& instance : fcc_instances_) {
            const size_t channel_id = static_cast<size_t>(instance->getInstanceId());
            if (!pending[channel_id]) continue;
            try {
                const auto channel_commands = instance->finishPhysicalControl(
                    std::move(pending[channel_id]), channel_sensor_data[channel_id],
                    mode, guidance, input_sequence);
                append_if_healthy(instance, channel_commands);
            } catch (...) {
                instance->reportHardwareFault();
            }
        }
    }

    if (std::chrono::steady_clock::now() >= deadline) return reject_vote(0U);
    // Keep the independent control law current even while it lacks authority.
    // Never seed its controller state from either board's response.
    ControlCommands reference_commands;
    const bool reference_input_valid = command_reference_channel_ &&
        isCurrentReferencePublication(publication, std::chrono::steady_clock::now());
    if (reference_input_valid) {
        auto& reference = *command_reference_channel_;
        const auto status = reference.getStatus();
        if (status == ChannelStatus::ACTIVE || status == ChannelStatus::DEGRADED ||
            reference.initialize() == StatusCode::OK) {
            reference_commands = reference.process(*publication, mode, guidance, input_sequence);
        }
    }
    const auto follows_go_around_request = [&](const ControlCommands& command) {
        return mode != AutopilotMode::GO_AROUND ||
            (GoAroundReference{guidance.go_around_pitch_deg}.valid() &&
             command.pitch == guidance.go_around_pitch_deg &&
             command.pitch_angle_command == guidance.go_around_pitch_deg);
    };
    const bool reference_valid = reference_input_valid &&
        ProtectionCommandArbiter::validChannelCommand(reference_commands) &&
        follows_go_around_request(reference_commands) &&
        command_reference_channel_->getStatus() == ChannelStatus::ACTIVE &&
        referenceDataMatchesRequest(command_reference_channel_->getCrossChannelData(),
                                    mode, guidance, input_sequence);

    // Perform cross-channel data exchange
    auto& exchanged_channel_ids = workspace_.exchanged_ids;
    auto& exchanged_channel_data = workspace_.exchanged_data;
    const StatusCode exchange_status =
        performCrossChannelDataExchangeUnlocked(
            healthy_instances, &exchanged_channel_ids, &exchanged_channel_data, deadline);
    if (std::chrono::steady_clock::now() >= deadline) return reject_vote(0U);

    // Synchronize instances
    const StatusCode synchronization_status =
        synchronizeAllInstancesUnlocked(healthy_instances, deadline);
    if (std::chrono::steady_clock::now() >= deadline) return reject_vote(0U);

    // A monitor can revoke a reply while another board is computing or the
    // pair is synchronizing. Keep the current independent reply from its peer.
    if (physical_execution) {
        for (size_t i = healthy_instances.size(); i > 0; --i) {
            const size_t index = i - 1;
            const auto& instance = healthy_instances[index];
            if (instance->hardware_fault_time_.load(std::memory_order_acquire) == TimePoint{}) {
                continue;
            }
            commands.erase(commands.begin() + index);
            healthy_ids.erase(healthy_ids.begin() + index);
            healthy_instances.erase(healthy_instances.begin() + index);
        }
    }

    detectAndIsolateFaults(commands, healthy_ids);

    // The exchange accepts each verified source once and checks each full payload.
    const bool dual_commands = num_instances_ == 2 && commands.size() == 2U;
    const bool verified_pair = dual_commands &&
        exchange_status == StatusCode::SUCCESS &&
        synchronization_status == StatusCode::SUCCESS &&
        exchanged_channel_data.size() == 2U &&
        exchanged_channel_data[0].input_sequence == input_sequence &&
        exchanged_channel_data[1].input_sequence == input_sequence;
    const auto corroborated = [&](size_t index) {
        return verified_pair && reference_valid &&
               follows_go_around_request(commands[index]) &&
               controlCommandsAgree(reference_commands, commands[index]);
    };
    const bool first_matches = corroborated(0);
    const bool second_matches = corroborated(1);

    if (dual_commands && !controlCommandsAgree(commands[0], commands[1])) {
        AP_REQUIREMENT_TRACE("SR-FCC-02", "Cross check divergent commands against the current control law");
        if (!reference_authorized || first_matches == second_matches ||
            !publication || !AircraftStatePublisher::isFreshForControl(publication->state)) {
            if (!disagreement_alert_latched_) {
                AP_LOG_WARNING(Subsystem::FLIGHT_CONTROL,
                               "FCC command disagreement could not be attributed to one channel");
                disagreement_alert_latched_ = true;
            }
            return reject_vote(0U);
        }

        const size_t isolated = first_matches ? 1U : 0U;
        healthy_instances[isolated]->reportHardwareFault();
        AP_LOG_WARNING(Subsystem::FLIGHT_CONTROL,
                       "FCC command disagreement isolated channel " +
                           std::to_string(healthy_ids[isolated]));
        commands.erase(commands.begin() + isolated);
        healthy_ids.erase(healthy_ids.begin() + isolated);
    }
    disagreement_alert_latched_ = false;

    uint32_t final_eligible_channels = 0U;
    for (const int channel_id : healthy_ids) {
        const uint32_t channel_bit = FCCChannelVote::channelBit(channel_id);
        if ((eligible_channels & channel_bit) != 0U &&
            (input_eligible_channels & channel_bit) != 0U &&
            (board_healthy_channels & channel_bit) != 0U &&
            (command_healthy_channels & channel_bit) != 0U) {
            final_eligible_channels |= channel_bit;
        }
    }

    // Perform voting
    if (commands.empty() || synchronization_status == StatusCode::NOT_ACTIVE ||
        (healthy_ids.size() >= 2 && synchronization_status != StatusCode::SUCCESS)) {
        return reject_vote(eligible_channels);
    }

    uint32_t locally_agreeing_channels = 0;
    const ControlCommands local_consensus =
        performVoting(commands, healthy_ids, locally_agreeing_channels);
    if (!local_consensus.valid) {
        return reject_vote(healthy_ids.size() >= 2U ? 0U : eligible_channels);
    }

    auto& vote_commands = workspace_.vote_commands;
    auto& vote_channel_ids = workspace_.vote_ids;
    vote_commands.clear();
    vote_channel_ids.clear();
    if (healthy_ids.size() == 1U) {
        vote_commands = commands;
        vote_channel_ids = healthy_ids;
    } else if (!exchanged_channel_ids.empty()) {
        for (size_t frame_index = 0; frame_index < exchanged_channel_ids.size();
             ++frame_index) {
            const int channel_id = exchanged_channel_ids[frame_index];
            if ((locally_agreeing_channels &
                 FCCChannelVote::channelBit(channel_id)) == 0U) {
                continue;
            }
            if (frame_index >= exchanged_channel_data.size() ||
                !exchanged_channel_data[frame_index].commands.valid ||
                !exchanged_channel_data[frame_index].valid) {
                return reject_vote(eligible_channels);
            }
            vote_commands.push_back(exchanged_channel_data[frame_index].commands);
            vote_channel_ids.push_back(channel_id);
        }
    }
    if (vote_commands.empty()) {
        int selected_channel = -1;
        for (const int channel_id : healthy_ids) {
            if ((locally_agreeing_channels & FCCChannelVote::channelBit(channel_id)) != 0U) {
                selected_channel = channel_id;
                break;
            }
        }
        const auto selected = std::find(healthy_ids.begin(), healthy_ids.end(), selected_channel);
        if (selected == healthy_ids.end()) {
            return reject_vote(healthy_ids.size() >= 2U ? 0U : eligible_channels);
        }
        const size_t selected_index = static_cast<size_t>(
            std::distance(healthy_ids.begin(), selected));
        vote_commands.push_back(commands[selected_index]);
        vote_channel_ids.push_back(selected_channel);
    }

    FCCChannelVote vote;
    vote.input_sequence = input_sequence;
    vote.commands = performVoting(vote_commands, vote_channel_ids, vote.contributors);
    if (!vote.commands.valid || vote.contributors == 0U) {
        return reject_vote(vote_commands.size() >= 2U ? 0U : eligible_channels);
    }
    if ((vote.contributors & ~final_eligible_channels) != 0U) {
        return reject_vote(eligible_channels);
    }
    if (mode == AutopilotMode::GO_AROUND &&
        !vote.retainGoAroundReference(vote_commands, vote_channel_ids)) {
        return reject_vote(eligible_channels);
    }
    if (mode == AutopilotMode::APPROACH && guidance.approach &&
        !vote.retainApproachReference(*guidance.approach, vote_commands, vote_channel_ids)) {
        return reject_vote(eligible_channels);
    }
    // Both boards must match the reference in one complete vote before it can
    // identify a faulty board on the next cycle.
    const bool restore_reference_authority = first_matches && second_matches &&
        vote.contributors == configured_channels &&
        publication && AircraftStatePublisher::isFreshForControl(publication->state);
    if (std::chrono::steady_clock::now() >= deadline) return reject_vote(0U);
    command_reference_stream_trustworthy_ = restore_reference_authority;
    system_healthy_ = channelCount(vote.contributors) >= 2U &&
                      exchange_status == StatusCode::SUCCESS &&
                      exchanged_channel_ids.size() == healthy_ids.size() &&
                      synchronization_status == StatusCode::SUCCESS;
    vote.unavailable_channels = eligible_channels & ~vote.contributors;
    usable_channel_mask_.store(vote.contributors, std::memory_order_release);
    return vote;
}

void MultiFCCHardwareArchitecture::setTargets(
    Feet altitude, Degrees heading, double vertical_speed) {
    const auto deadline = execution_mode_ == FCCHardwareExecutionMode::PHYSICAL
        ? std::chrono::steady_clock::now() + fcc_actuator_timing::command_generation
        : TimePoint::max();
    auto lock = lockWithDeadline(mutex_, deadline);
    if (lock) setTargetsUnlocked(altitude, heading, vertical_speed, deadline);
}

bool MultiFCCHardwareArchitecture::setTargetsUnlocked(
    Feet altitude, Degrees heading, double vertical_speed, TimePoint deadline) {
    if (execution_mode_ == FCCHardwareExecutionMode::PHYSICAL) {
        constexpr size_t channel_slots = std::numeric_limits<uint32_t>::digits;
        std::array<FCCHardwareInstance::PendingRequest, channel_slots> pending{};
        const auto processor_start = std::chrono::steady_clock::now();
        const TimePoint processor_deadline =
            fcc_actuator_timing::processorDeadline(deadline, processor_start);

        for (const auto& instance : fcc_instances_) {
            const size_t channel_id = static_cast<size_t>(instance->getInstanceId());
            try {
                pending[channel_id] = instance->beginPhysicalTargets(
                    altitude, heading, vertical_speed, processor_deadline);
            } catch (...) {
                instance->reportHardwareFault();
            }
        }

        for (const auto& instance : fcc_instances_) {
            const size_t channel_id = static_cast<size_t>(instance->getInstanceId());
            if (!pending[channel_id]) continue;
            try {
                instance->finishPhysicalTargets(std::move(pending[channel_id]));
            } catch (...) {
                instance->reportHardwareFault();
            }
        }
    } else {
        for (const auto& instance : fcc_instances_) {
            if (!instance->applyTargets(altitude, heading, vertical_speed, deadline)) return false;
        }
    }
    if (command_reference_channel_) {
        command_reference_channel_->setTargets(altitude, heading, vertical_speed);
    }
    return std::chrono::steady_clock::now() < deadline;
}

std::shared_ptr<FCCHardwareInstance> MultiFCCHardwareArchitecture::getInstance(
    int instance_id, TimePoint deadline) {
    auto lock = lockWithDeadline(mutex_, deadline);
    if (!lock.owns_lock()) return {};
    
    for (auto& instance : fcc_instances_) {
        if (instance->getInstanceId() == instance_id) {
            return instance;
        }
    }
    
    return nullptr;
}

std::vector<std::shared_ptr<FCCHardwareInstance>> 
MultiFCCHardwareArchitecture::getHealthyInstances() {
    
    std::lock_guard<std::mutex> lock(mutex_);
    
    const auto mask = usable_channel_mask_.load(std::memory_order_acquire);
    std::vector<std::shared_ptr<FCCHardwareInstance>> healthy;
    for (const auto& instance : fcc_instances_) {
        if (usableChannelBit(*instance, mask) != 0U) {
            healthy.push_back(instance);
        }
    }
    
    return healthy;
}

int MultiFCCHardwareArchitecture::getHealthyInstanceCount() const {
    uint32_t channel_mask = getHealthyChannelMask();
    int count = 0;
    while (channel_mask != 0U) {
        channel_mask &= channel_mask - 1U;
        ++count;
    }
    return count;
}

uint32_t MultiFCCHardwareArchitecture::getHealthyChannelMask() const {
    std::lock_guard<std::mutex> lock(mutex_);
    const auto mask = usable_channel_mask_.load(std::memory_order_acquire);
    uint32_t current_mask = 0U;
    for (const auto& instance : fcc_instances_) {
        current_mask |= usableChannelBit(*instance, mask);
    }
    return current_mask;
}

std::array<TimePoint, 2> MultiFCCHardwareArchitecture::getDuplexFailureTimes(TimePoint deadline) {
    auto lock = lockWithDeadline(mutex_, deadline);
    if (!lock.owns_lock()) return {};
    std::array<TimePoint, 2> failures{};
    for (const auto& instance : fcc_instances_) {
        const auto id = static_cast<size_t>(instance->getInstanceId());
        if (id >= failures.size()) continue;
        instance->checkForConfirmedHardwareFault();
        failures[id] = instance->hardware_fault_time_.load(std::memory_order_acquire);
    }
    return failures;
}

bool MultiFCCHardwareArchitecture::meetsRedundancyRequirements() const {
    return system_healthy_ && getHealthyInstanceCount() >= 2 &&
        (execution_mode_ == FCCHardwareExecutionMode::SIMULATION ||
         isPhysicalRedundancyEstablished());
}

StatusCode MultiFCCHardwareArchitecture::performCrossChannelDataExchange() {
    std::lock_guard<std::mutex> lock(mutex_);
    std::vector<std::shared_ptr<FCCHardwareInstance>> healthy;
    for (auto& instance : fcc_instances_) {
        if (instance->isHardwareHealthy()) {
            healthy.push_back(instance);
        }
    }
    return performCrossChannelDataExchangeUnlocked(healthy);
}

StatusCode MultiFCCHardwareArchitecture::synchronizeAllInstances() {
    std::lock_guard<std::mutex> lock(mutex_);
    std::vector<std::shared_ptr<FCCHardwareInstance>> healthy;
    for (auto& instance : fcc_instances_) {
        if (instance->isHardwareHealthy()) {
            healthy.push_back(instance);
        }
    }
    return synchronizeAllInstancesUnlocked(healthy);
}

StatusCode MultiFCCHardwareArchitecture::performCrossChannelDataExchangeUnlocked(
    const std::vector<std::shared_ptr<FCCHardwareInstance>>& healthy_instances,
    std::vector<int>* verified_channel_ids,
    std::vector<CrossChannelData>* verified_channel_data,
    TimePoint deadline) {
    if (verified_channel_ids) verified_channel_ids->clear();
    if (verified_channel_data) verified_channel_data->clear();
    if (healthy_instances.size() < 2) {
        return StatusCode::ERROR_INSUFFICIENT_REDUNDANCY;
    }

    const auto exchange_deadline = fcc_actuator_timing::exchangeDeadline(
        deadline, std::chrono::steady_clock::now());
    auto& sent_data = workspace_.sent_data;
    sent_data.clear();
    std::array<uint32_t, std::numeric_limits<uint32_t>::digits> sent_to_destination{};
    StatusCode aggregate_status = StatusCode::SUCCESS;
    for (size_t source_index = 0; source_index < healthy_instances.size();
         ++source_index) {
        const auto& source = healthy_instances[source_index];
        const CrossChannelData data = source->getCrossChannelData(exchange_deadline);
        if (!data.valid) return StatusCode::ERROR_INVALID_STATE;
        sent_data.push_back(data);
        for (size_t destination_index = 0;
             destination_index < healthy_instances.size(); ++destination_index) {
            if (destination_index == source_index) continue;
            const int destination_id =
                healthy_instances[destination_index]->getInstanceId();
            if (std::chrono::steady_clock::now() >= exchange_deadline) return StatusCode::ERROR_TIMEOUT;
            const StatusCode send_status = source->cross_channel_link_->sendCrossChannelData(
                data, destination_id, MessagePriority::HIGH, exchange_deadline);
            if (send_status == StatusCode::SUCCESS) {
                sent_to_destination[source_index] |= FCCChannelVote::channelBit(destination_id);
            } else {
                aggregate_status = send_status;
            }
        }
    }

    for (size_t destination_index = 0;
         destination_index < healthy_instances.size(); ++destination_index) {
        const auto& destination = healthy_instances[destination_index];
        for (size_t source_index = 0; source_index < healthy_instances.size(); ++source_index) {
            const auto& source = healthy_instances[source_index];
            if (source->getInstanceId() == destination->getInstanceId() ||
                !(sent_to_destination[source_index] &
                  FCCChannelVote::channelBit(destination->getInstanceId()))) {
                continue;
            }
            CrossChannelData received;
            const StatusCode receive_status = destination->cross_channel_link_->receiveForVote(
                source->getInstanceId(), sent_data[source_index].input_sequence,
                exchange_deadline, received);
            if (receive_status != StatusCode::SUCCESS) {
                aggregate_status = receive_status;
                continue;
            }
            if (received.input_sequence != sent_data[source_index].input_sequence ||
                !crossChannelPayloadMatches(sent_data[source_index], received) ||
                !received.valid || !received.commands.valid) {
                aggregate_status = StatusCode::ERROR_INVALID_STATE;
                continue;
            }
            if (verified_channel_ids && verified_channel_data &&
                std::find(verified_channel_ids->begin(), verified_channel_ids->end(),
                          source->getInstanceId()) == verified_channel_ids->end()) {
                verified_channel_ids->push_back(source->getInstanceId());
                verified_channel_data->push_back(received);
            }
        }
    }

    return aggregate_status;
}

StatusCode MultiFCCHardwareArchitecture::synchronizeAllInstancesUnlocked(
    const std::vector<std::shared_ptr<FCCHardwareInstance>>& healthy,
    TimePoint deadline) {
    if (run_state_ == RunState::ACTIVE && !channel_sync_->isActive()) {
        return StatusCode::NOT_ACTIVE;
    }
    if (healthy.size() < 2) {
        return StatusCode::ERROR_INSUFFICIENT_REDUNDANCY;
    }
    
    // Update synchronization data for each instance
    for (auto& instance : healthy) {
        ChannelSyncData sync_data{};
        sync_data.channel_id = instance->getInstanceId();
        const auto frame = instance->getCrossChannelData(deadline);
        if (!frame.valid && deadline != TimePoint::max()) return StatusCode::ERROR_TIMEOUT;
        sync_data.local_time = frame.valid ? frame.timestamp : std::chrono::steady_clock::now();
        sync_data.frame_counter = frame.input_sequence;
        sync_data.cycle_counter = static_cast<uint32_t>(frame.input_sequence);
        sync_data.sync_state = SyncState::SYNCHRONIZED;
        const auto status = channel_sync_->updateChannelSync(sync_data, deadline);
        if (status != StatusCode::SUCCESS) return status;
    }
    
    return StatusCode::SUCCESS;
}

std::shared_ptr<TimingCertificationEvidence> 
MultiFCCHardwareArchitecture::generateCertificationEvidence() {
    
    // Register timing constraints
    cert_evidence_->registerConstraint(TimingConstraint{
        .constraint_id = "FCC-WCET-001",
        .description = "FCC control loop WCET",
        .type = TimingRequirementType::WCET,
        .limit_value = 20.0,
        .rationale = "Must complete within 20ms for 50Hz operation",
        .traced_requirement = "FCC-1.2.1",
        .dal_level = CertificationLevel::DAL_A
    });
    
    cert_evidence_->registerConstraint(TimingConstraint{
        .constraint_id = "FCC-LATENCY-001",
        .description = "Input to output latency",
        .type = TimingRequirementType::LATENCY,
        .limit_value = 40.0,
        .rationale = "Total loop delay shall not exceed 40ms",
        .traced_requirement = "FCC-1.2.2",
        .dal_level = CertificationLevel::DAL_A
    });
    
    cert_evidence_->registerConstraint(TimingConstraint{
        .constraint_id = "FCC-FAILOVER-001",
        .description = "Channel failover time",
        .type = TimingRequirementType::FAILOVER_TIME,
        .limit_value = 100.0,
        .rationale = "Failover must complete within 100ms",
        .traced_requirement = "FCC-1.3.3",
        .dal_level = CertificationLevel::DAL_A
    });
    
    // Collect timing measurements from all instances
    for (auto& instance : fcc_instances_) {
        auto fcc = instance->getFCC();
        
        cert_evidence_->recordMeasurement(TimingMeasurement{
            .task_name = "FCC_" + std::to_string(instance->getInstanceId()),
            .requirement_type = TimingRequirementType::WCET,
            .measured_value = fcc->getLastCycleTime(),
            .required_value = 20.0,
            .margin = 20.0 - fcc->getLastCycleTime(),
            .requirement_met = fcc->getLastCycleTime() <= 20.0,
            .timestamp = std::chrono::steady_clock::now(),
            .test_conditions = "Normal operation",
            .confidence_level = 0.99
        });
    }
    
    return cert_evidence_;
}

bool MultiFCCHardwareArchitecture::runSystemTest() {
    std::unique_lock<std::mutex> lock(mutex_);
    if (fcc_instances_.size() < 2 ||
        (run_state_ != RunState::READY && run_state_ != RunState::ACTIVE)) return false;
    bool all_pass = true;

    // Do not hold the voting lock while waiting on diagnostics or a peer.
    const auto instances = fcc_instances_;
    const auto state = run_state_;
    const auto separation = channel_separation_;
    const auto sync = channel_sync_;
    lock.unlock();
    for (size_t first = 0; first < instances.size(); ++first) {
        for (size_t second = first + 1; second < instances.size(); ++second) {
            if (!instances[first]->cross_channel_link_->runIntegrityTest(
                    *instances[second]->cross_channel_link_)) {
                all_pass = false;
            }
        }
    }
    
    for (const auto& instance : instances) {
        if (instance->executeHardwareBIT() != BITResult::PASS) {
            all_pass = false;
        }
    }
    if (!separation->runValidationTests()) {
        all_pass = false;
    }
    
    if (!sync->runSyncTest()) {
        all_pass = false;
    }
    
    lock.lock();
    return all_pass && run_state_ == state && fcc_instances_ == instances;
}

ControlCommands MultiFCCHardwareArchitecture::performVoting(
    const std::vector<ControlCommands>& commands,
    const std::vector<int>& channel_ids,
    uint32_t& contributors) {
    
    if (commands.size() == 1) {
        contributors = FCCChannelVote::channelBit(channel_ids.front());
        return commands[0];
    }
    if (commands.size() == 2) {
        const auto& a = commands[0];
        const auto& b = commands[1];
        if (!controlCommandsAgree(a, b)) return {};
        contributors = FCCChannelVote::channelBit(channel_ids[0]) |
                       FCCChannelVote::channelBit(channel_ids[1]);
        ControlCommands agreed;
        agreed.elevator = (a.elevator + b.elevator) / 2.0;
        agreed.aileron = (a.aileron + b.aileron) / 2.0;
        agreed.rudder = (a.rudder + b.rudder) / 2.0;
        agreed.throttle = (a.throttle + b.throttle) / 2.0;
        agreed.valid = true;
        return agreed;
    }
    
    // Use Byzantine fault-tolerant voting
    std::vector<VotingData> voting_data;
    for (size_t i = 0; i < commands.size(); ++i) {
        VotingData data;
        data.channel_id = static_cast<size_t>(channel_ids[i]);
        data.control_commands = commands[i];
        data.confidence = 1.0;
        voting_data.push_back(data);
    }
    
    const VotingAlgorithm algorithm = commands.size() >= 3
        ? VotingAlgorithm::MEDIAN_SELECT
        : VotingAlgorithm::MAJORITY_VOTE;
    auto result = voter_->vote(voting_data, algorithm);
    if (!result.consensus_reached) {
        system_healthy_ = false;
        return ControlCommands{};
    }
    for (const auto channel : result.agreeing_channels) {
        contributors |= FCCChannelVote::channelBit(static_cast<int>(channel));
    }
    return result.voted_commands;
}

void MultiFCCHardwareArchitecture::detectAndIsolateFaults(
    const std::vector<ControlCommands>& commands,
    const std::vector<int>& channel_ids) {
    
    // Check for Byzantine failures
    if (!detectByzantineFailure(commands) || commands.size() < 3) {
        return;
    }

    const double threshold = 0.1;
    for (size_t index = 0; index < commands.size(); ++index) {
        int deviations = 0;
        for (size_t other = 0; other < commands.size(); ++other) {
            if (index == other) {
                continue;
            }
            const bool differs =
                std::abs(commands[index].elevator - commands[other].elevator) > threshold ||
                std::abs(commands[index].aileron - commands[other].aileron) > threshold ||
                std::abs(commands[index].rudder - commands[other].rudder) > threshold ||
                std::abs(commands[index].throttle - commands[other].throttle) > threshold;
            if (differs) {
                ++deviations;
            }
        }

        if (deviations == static_cast<int>(commands.size() - 1)) {
            for (const auto& instance : fcc_instances_) {
                if (instance->getInstanceId() == channel_ids[index]) {
                    instance->reportHardwareFault();
                    break;
                }
            }
            break;
        }
    }
}

bool MultiFCCHardwareArchitecture::detectByzantineFailure(
    const std::vector<ControlCommands>& commands) {
    
    if (commands.size() < 3) {
        return false;
    }
    
    // Simple Byzantine detection: check if one channel significantly
    // deviates from the others
    const double threshold = 0.1; // 10% deviation threshold
    
    for (size_t i = 0; i < commands.size(); ++i) {
        int deviations = 0;
        
        for (size_t j = 0; j < commands.size(); ++j) {
            if (i != j) {
                double elevator_diff = std::abs(commands[i].elevator - 
                                              commands[j].elevator);
                double aileron_diff = std::abs(commands[i].aileron - 
                                             commands[j].aileron);
                double rudder_diff = std::abs(commands[i].rudder - 
                                            commands[j].rudder);
                
                if (elevator_diff > threshold || 
                    aileron_diff > threshold || 
                    rudder_diff > threshold) {
                    deviations++;
                }
            }
        }
        
        // If this channel deviates from all others, it's Byzantine
        if (deviations == static_cast<int>(commands.size() - 1)) {
            return true;
        }
    }
    
    return false;
}

bool MultiFCCHardwareArchitecture::validateHardwareDiversity() {
    return channel_separation_->validateSeparation();
}

} // namespace ap
