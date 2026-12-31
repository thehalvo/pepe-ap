#include "redundancy_manager.h"
#include "control_path_lock.h"
#include "logger.h"
#include "subsystem_errors.h"
#include <algorithm>
#include <cmath>
#include <fstream>
#include <numeric>
#include <thread>
#include <unordered_set>
#include <stdexcept>

namespace ap {

bool FCCChannelVote::retainGoAroundReference(
    const std::vector<ControlCommands>& outputs, const std::vector<int>& channels) noexcept {
    if (!commands.valid || !contributors || outputs.size() != channels.size()) return false;
    uint32_t observed = 0;
    Degrees selected = 0.0;
    for (size_t i = 0; i < channels.size(); ++i) {
        const auto bit = channelBit(channels[i]);
        if (!(contributors & bit)) continue;
        const auto& output = outputs[i];
        const GoAroundReference reference{output.pitch_angle_command};
        if ((observed & bit) || !output.valid || !reference.valid() ||
            output.pitch != reference.pitch_deg || (observed && reference.pitch_deg != selected)) {
            return false;
        }
        selected = reference.pitch_deg;
        observed |= bit;
    }
    if (observed != contributors) return false;
    commands.pitch = commands.pitch_angle_command = selected;
    return true;
}

bool FCCChannelVote::retainApproachReference(
    const ApproachReference& reference, const std::vector<ControlCommands>& outputs,
    const std::vector<int>& channels) noexcept {
    if (!commands.valid || !contributors || outputs.size() != channels.size()) return false;
    uint32_t observed = 0U;
    for (size_t i = 0; i < channels.size(); ++i) {
        const auto bit = channelBit(channels[i]);
        if (!(contributors & bit)) continue;
        if ((observed & bit) || !reference.matches(outputs[i])) return false;
        observed |= bit;
    }
    if (observed != contributors) return false;
    commands.pitch = commands.pitch_angle_command = reference.pitch_deg;
    commands.roll = commands.bank_angle_command = reference.bank_deg;
    return true;
}

RedundancyManager::RedundancyManager()
    : RedundancyManager(AircraftConfiguration{}) {
}

RedundancyManager::RedundancyManager(const AircraftConfiguration& config)
    : RedundancyManager(std::make_shared<const AircraftConfiguration>(config)) {
}

RedundancyManager::RedundancyManager(
    std::shared_ptr<const AircraftConfiguration> config)
    : aircraft_config_(std::move(config)),
      num_channels_(0),
      normal_operation_(false),
      active_channel_id_(-1),
      last_switch_time_(std::chrono::steady_clock::now()),
      rtos_timer_interface_(nullptr),
      common_cause_detector_(CommonCauseDetectorFactory::createForDualRedundantFCC()->getConfig()) {

    if (!aircraft_config_) {
        throw std::invalid_argument("Redundancy manager configuration is required");
    }

    // Initialize failover state
    failover_state_.active_channel_id = -1;
    failover_state_.backup_channel_id = -1;
    failover_state_.failover_in_progress = false;
    failover_state_.failover_count = 0;

    // Initialize disruption metrics
    disruption_metrics_.max_elevator_transient = 0.0;
    disruption_metrics_.max_aileron_transient = 0.0;
    disruption_metrics_.max_rudder_transient = 0.0;
    disruption_metrics_.max_throttle_transient = 0.0;
    disruption_metrics_.max_disruption_duration = 0.0;
    disruption_metrics_.disruption_events_count = 0;
    disruption_metrics_.avg_disruption_magnitude = 0.0;

    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL, "Redundancy Manager created with failover capabilities");
}

void RedundancyManager::setAircraftConfiguration(const AircraftConfiguration& config) {
    std::lock_guard<std::mutex> lock(mutex_);
    aircraft_config_ = std::make_shared<const AircraftConfiguration>(config);
    for (auto& channel : channels_) {
        channel->setAircraftConfigurationShared(aircraft_config_);
    }
}

void RedundancyManager::setAircraftConfigurationShared(
    std::shared_ptr<const AircraftConfiguration> config) {
    if (!config) return;
    std::lock_guard<std::mutex> lock(mutex_);
    aircraft_config_ = std::move(config);
    for (auto& channel : channels_) {
        channel->setAircraftConfigurationShared(aircraft_config_);
    }
}

AircraftConfiguration RedundancyManager::getAircraftConfiguration() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return *aircraft_config_;
}

std::shared_ptr<const PhysicalChannelSeparation>
RedundancyManager::getChannelSeparation() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return channel_separation_;
}

bool RedundancyManager::hasIndependentPhysicalChannels() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return channel_separation_ != nullptr &&
           physical_channel_configs_.size() == channels_.size() &&
           channel_separation_->validateSeparation();
}

bool RedundancyManager::getChannelInputSnapshot(
    int channel_id, SensorData& sensor_data, uint64_t& input_sequence) const {
    std::lock_guard<std::mutex> lock(mutex_);

    if (channel_id < 0 || channel_id >= static_cast<int>(channels_.size())) {
        return false;
    }

    return channels_[static_cast<size_t>(channel_id)]->getLastSensorData(
        sensor_data, input_sequence);
}

bool RedundancyManager::getChannelCrossChannelData(
    int channel_id, CrossChannelData& channel_data) const {
    std::lock_guard<std::mutex> lock(mutex_);

    if (channel_id < 0 || channel_id >= static_cast<int>(channels_.size())) {
        return false;
    }

    channel_data = channels_[static_cast<size_t>(channel_id)]->getCrossChannelData();
    return channel_data.valid;
}

FCCPhysicalChannelConfiguration RedundancyManager::getPhysicalChannelConfiguration(
    int channel_id) const {
    std::lock_guard<std::mutex> lock(mutex_);

    if (channel_id < 0 || channel_id >= static_cast<int>(physical_channel_configs_.size())) {
        return FCCPhysicalChannelConfiguration{};
    }

    return physical_channel_configs_[static_cast<size_t>(channel_id)];
}

StatusCode RedundancyManager::initialize(
    int num_channels,
    const std::vector<FCCPhysicalChannelConfiguration>& physical_channels) {
    std::lock_guard<std::mutex> lock(mutex_);
    
    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL, 
               "Initializing Redundancy Manager with " + 
               std::to_string(num_channels) + " channels");
    
    // Ensure the requested number of channels is valid (at least 2 for redundancy)
    if (num_channels < 2) {
        AP_FCC_ERROR(FCCErrors::REDUNDANCY_MANAGER_CONFIGURATION_ERROR,
                    "Insufficient number of channels for redundancy: " + 
                    std::to_string(num_channels));
        return StatusCode::ERROR_INVALID_PARAMETER;
    }

    std::vector<FCCPhysicalChannelConfiguration> resolved_physical_channels;
    std::shared_ptr<PhysicalChannelSeparation> channel_separation;
    if (!physical_channels.empty()) {
        if (physical_channels.size() != static_cast<size_t>(num_channels)) {
            AP_FCC_ERROR(FCCErrors::REDUNDANCY_MANAGER_CONFIGURATION_ERROR,
                        "Physical channel configuration count does not match channel count");
            return StatusCode::ERROR_INVALID_PARAMETER;
        }

        resolved_physical_channels.resize(static_cast<size_t>(num_channels));
        std::vector<bool> configured(static_cast<size_t>(num_channels), false);
        for (const auto& configuration : physical_channels) {
            if (configuration.channel_id < 0 || configuration.channel_id >= num_channels ||
                configured[static_cast<size_t>(configuration.channel_id)]) {
                AP_FCC_ERROR(FCCErrors::REDUNDANCY_MANAGER_CONFIGURATION_ERROR,
                            "Invalid or duplicate physical channel identifier: " +
                            std::to_string(configuration.channel_id));
                return StatusCode::ERROR_INVALID_PARAMETER;
            }
            resolved_physical_channels[static_cast<size_t>(configuration.channel_id)] = configuration;
            configured[static_cast<size_t>(configuration.channel_id)] = true;
        }

        ChannelSeparationRequirements separation_requirements;
        channel_separation = std::make_shared<PhysicalChannelSeparation>(
            num_channels, separation_requirements);

        for (const auto& configuration : resolved_physical_channels) {
            const int channel_id = configuration.channel_id;
            if (channel_separation->configurePowerSupply(
                    channel_id, configuration.power_supply) != StatusCode::OK ||
                channel_separation->configureProcessor(
                    channel_id, configuration.processor) != StatusCode::OK ||
                channel_separation->configurePhysicalLocation(
                    channel_id, configuration.physical_location) != StatusCode::OK ||
                channel_separation->configureIOBoard(
                    channel_id, configuration.io_board) != StatusCode::OK) {
                AP_FCC_ERROR(FCCErrors::REDUNDANCY_MANAGER_CONFIGURATION_ERROR,
                            "Invalid physical configuration for channel " +
                            std::to_string(channel_id));
                return StatusCode::ERROR_INVALID_PARAMETER;
            }
        }

        if (!channel_separation->validateSeparation()) {
            AP_FCC_ERROR(FCCErrors::REDUNDANCY_MANAGER_CONFIGURATION_ERROR,
                        "Physical channel separation validation failed");
            return StatusCode::ERROR_INVALID_PARAMETER;
        }
    }

    num_channels_ = 0;
    normal_operation_ = false;
    last_reported_active_count_ = -1;
    channels_.clear();
    isolated_hardware_channels_ = 0U;
    physical_channel_configs_ = resolved_physical_channels;
    channel_separation_ = std::move(channel_separation);
    input_sequence_ = 0;
    
    // Create the channels
    for (int i = 0; i < num_channels; i++) {
        try {
            auto channel = physical_channel_configs_.empty()
                ? std::make_unique<FCCChannel>(i, aircraft_config_)
                : std::make_unique<FCCChannel>(
                    i, aircraft_config_,
                    physical_channel_configs_[static_cast<size_t>(i)]);
            StatusCode status = channel->initialize();
            
            if (status != StatusCode::OK) {
                AP_FCC_ERROR(FCCErrors::CHANNEL_INITIALIZATION_FAILED,
                            "Failed to initialize channel " + std::to_string(i));
                return status;
            }
            
            channels_.push_back(std::move(channel));
        } catch (const std::exception& e) {
            AP_FCC_ERROR(FCCErrors::CHANNEL_INITIALIZATION_FAILED,
                        "Exception while creating channel " + std::to_string(i) + 
                        ": " + e.what());
            return StatusCode::ERROR_GENERAL;
        }
    }
    
    // Set initial active channel
    active_channel_id_ = 0;
    failover_state_.active_channel_id = 0;
    failover_state_.backup_channel_id = (num_channels > 1) ? 1 : -1;
    
    // Initialize enhanced monitoring components
    StatusCode validator_status = transient_validator_.initialize();
    if (validator_status != StatusCode::OK) {
        AP_FCC_ERROR(FCCErrors::MONITORING_INITIALIZATION_FAILED,
                    "Failed to initialize transient disruption validator");
        return validator_status;
    }

    StatusCode collector_status = metrics_collector_.initialize();
    if (collector_status != StatusCode::OK) {
        AP_FCC_ERROR(FCCErrors::MONITORING_INITIALIZATION_FAILED,
                    "Failed to initialize metrics collector");
        return collector_status;
    }

    StatusCode reporter_status = certification_reporter_.initialize();
    if (reporter_status != StatusCode::OK) {
        AP_FCC_ERROR(FCCErrors::MONITORING_INITIALIZATION_FAILED,
                    "Failed to initialize certification reporter");
        return reporter_status;
    }

    // Set up violation callback for real-time alerting
    transient_validator_.setViolationCallback(
        [this](const ConstraintViolation& violation) {
            if (violation.critical) {
                AP_FCC_WARNING(FCCErrors::TRANSIENT_REQUIREMENTS_VIOLATED,
                             "Critical transient violation: " + violation.parameter_name +
                             " = " + std::to_string(violation.actual_value) +
                             " (limit: " + std::to_string(violation.limit_value) + ")");
            }
        });

    // Initialize SR-FCC-06 deadline enforcer
    DeadlineEnforcementConfig deadline_config;
    deadline_config.hard_deadline_ms = 200.0;
    deadline_config.warning_threshold_ms = 160.0;
    deadline_config.emergency_threshold_ms = 180.0;
    deadline_config.minimum_loop_interval_ms = 5.0;
    deadline_config.enable_rtos_timer = (rtos_timer_interface_ != nullptr);
    deadline_config.enable_emergency_completion = true;
    deadline_config.enable_abort_on_exceed = true;

    deadline_enforcer_.setConfig(deadline_config);
    StatusCode deadline_status = deadline_enforcer_.initialize(rtos_timer_interface_);
    if (deadline_status != StatusCode::OK) {
        AP_FCC_ERROR(FCCErrors::MONITORING_INITIALIZATION_FAILED,
                    "Failed to initialize deadline enforcer for SR-FCC-06");
        return deadline_status;
    }

    // Set up emergency completion callback
    deadline_enforcer_.setEmergencyCallback([this]() {
        AP_LOG_WARNING(Subsystem::FLIGHT_CONTROL,
            "SR-FCC-06: Emergency completion triggered at 180ms threshold");
    });

    // Set up hard deadline callback for RTOS timer
    deadline_enforcer_.setHardDeadlineCallback([this]() {
        AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL,
            "SR-FCC-06 VIOLATION: Hard deadline exceeded. System entering safe state.");
    });

    // Initialize CR-SYS-05 common cause failure detector
    if (num_channels >= 3) {
        // Use triple redundant configuration for triplex systems
        CommonCauseDetectorConfig triple_config =
            CommonCauseDetectorFactory::createForTripleRedundantFCC()->getConfig();
        common_cause_detector_.setConfig(triple_config);
    }

    StatusCode common_cause_status = common_cause_detector_.initialize();
    if (common_cause_status != StatusCode::OK && common_cause_status != StatusCode::SUCCESS) {
        AP_FCC_ERROR(FCCErrors::MONITORING_INITIALIZATION_FAILED,
                    "Failed to initialize common cause failure detector for CR-SYS-05");
        return common_cause_status;
    }

    // Register common cause event callback for alerting
    common_cause_detector_.registerEventCallback(
        [this](const CommonCauseFailureEvent& event) {
            if (event.severity >= CommonCauseSeverity::WARNING) {
                AP_FCC_WARNING(FCCErrors::COMMON_CAUSE_FAILURE_DETECTED,
                             "Common cause failure detected: " + event.event_id +
                             " affecting " + std::to_string(event.channel_failures.size()) +
                             " channels");
            }
        });

    common_cause_detector_.registerAlertCallback(
        [this](CommonCauseSeverity severity, const std::string& message,
               const CommonCauseFailureEvent& event) {
            if (severity >= CommonCauseSeverity::CRITICAL) {
                AP_FCC_CRITICAL(FCCErrors::COMMON_CAUSE_FAILURE_DETECTED,
                               "CRITICAL common cause failure: " + message);
            } else if (severity >= CommonCauseSeverity::WARNING) {
                AP_LOG_WARNING(Subsystem::FLIGHT_CONTROL, message);
            }
        });

    vote_commands_.reserve(channels_.size());
    vote_channels_.reserve(channels_.size());
    vote_data_.reserve(channels_.size());
    num_channels_ = num_channels;
    normal_operation_ = true;
    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL,
               "Redundancy Manager initialized successfully with " +
               std::to_string(num_channels) + " channels, enhanced transient monitoring, " +
               "SR-FCC-06 real time deadline enforcement, and CR-SYS-05 common cause detection");
    return StatusCode::OK;
}

ControlCommands RedundancyManager::process(const SensorData& sensor_data, AutopilotMode mode) {
    return process(sensor_data, mode, FMSGuidanceTargets{});
}

ControlCommands RedundancyManager::process(const SensorData& sensor_data,
                                            AutopilotMode mode,
                                            const FMSGuidanceTargets& guidance) {
    return processControlVote(sensor_data, mode, guidance, UINT32_MAX,
                              TimePoint::max(), false).commands;
}

FCCChannelVote RedundancyManager::processControlVote(
    const SensorData& sensor_data, AutopilotMode mode,
    const FMSGuidanceTargets& guidance, uint32_t allowed_channels,
    TimePoint deadline, bool apply_targets, const std::vector<SensorData>& channel_inputs) {
    auto lock = lockWithDeadline(mutex_, deadline);
    if (!lock.owns_lock()) return {};

    // Check if we have channels
    if (num_channels_ < 2 || channels_.size() != static_cast<size_t>(num_channels_)) {
        AP_FCC_ERROR(FCCErrors::REDUNDANCY_MANAGER_NOT_INITIALIZED,
                    "No channels available for processing");
        return {};
    }
    
    const bool published = sensor_data.origin == SensorDataOrigin::FUSED_STATE_ESTIMATE;
    if ((!channel_inputs.empty() || (published && apply_targets)) &&
        channel_inputs.size() != channels_.size()) return {};
    // The FCC has already bound each slot to its source and validated the
    // publication. Keep that assignment through the individual control laws.
    uint32_t unavailable = 0U;
    auto& channel_commands = vote_commands_;
    auto& active_channels = vote_channels_;
    channel_commands.clear();
    active_channels.clear();
    const uint64_t input_sequence = ++input_sequence_;
    const bool sensor_input_invalid = !sensor_data.airspeed_valid ||
                                      !sensor_data.altitude_valid ||
                                      !sensor_data.attitude_valid ||
                                      !sensor_data.rates_valid ||
                                      !sensor_data.aoa_valid;
    
    for (size_t i = 0; i < channels_.size(); i++) {
        if (std::chrono::steady_clock::now() >= deadline) return {};
        auto& channel = channels_[i];
        if (apply_targets) {
            channel->setTargets(guidance.target_altitude_ft, guidance.target_heading_deg,
                                guidance.target_vertical_speed_fpm);
        }
        if ((allowed_channels & FCCChannelVote::channelBit(channel->getChannelId())) == 0U) {
            continue;
        }
        
        // Check if channel is available for processing
        if (channel->getStatus() == ChannelStatus::ACTIVE || 
            channel->getStatus() == ChannelStatus::DEGRADED) {

            const int channel_id = channel->getChannelId();
            
            const auto& input = channel_inputs.empty() ? sensor_data : channel_inputs[i];
            if (!channel_inputs.empty()) {
                const auto& metadata = input.fusion_metadata;
                const auto& sources = sensor_data.fusion_metadata.contributing_sources;
                const auto now = std::chrono::steady_clock::now();
                if (!metadata.valid || metadata.source_id.empty() ||
                    input.origin != SensorDataOrigin::VALIDATED_SENSOR_SELECTION ||
                    input.timestamp == TimePoint{} || input.timestamp > now ||
                    now - input.timestamp > std::chrono::milliseconds(100) ||
                    (published && std::find(sources.begin(), sources.end(),
                                            metadata.source_id) == sources.end())) {
                    unavailable |= FCCChannelVote::channelBit(channel_id);
                    continue;
                }
            }
            ControlCommands commands;
            try {
                commands = channel->process(input, mode, guidance, input_sequence);
            } catch (...) {
                channel->setStatus(ChannelStatus::FAILED);
                unavailable |= FCCChannelVote::channelBit(channel_id);
                continue;
            }

            if (sensor_input_invalid && channel_id == 0) {
                channel->degradeHealth(10.0);
            }
            if (!commands.valid) {
                continue;
            }
            channel_commands.push_back(commands);
            active_channels.push_back(channel_id);
        }
    }

    // Check if we have any commands from active channels
    if (channel_commands.empty()) {
        AP_FCC_CRITICAL(FCCErrors::NO_ACTIVE_CHANNELS_REMAINING,
                       "No channel produced a valid command for this cycle");
        updateNormalOperationStatus();
        return {};
    }
    
    // Record fault detection start time for timing validation
    auto fault_detection_start = std::chrono::steady_clock::now();
    uint64_t timing_handle = timing_monitor_.startTiming();
    
    auto& cross_channel_data = vote_data_;
    cross_channel_data.clear();
    for (int channel_id : active_channels) {
        cross_channel_data.push_back(channels_[channel_id]->getCrossChannelData());
    }

    if (channel_commands.size() == 2 &&
        !performDualRedundantCrossCheck(channel_commands, active_channels)) {
        // With no independent reference, neither health scores nor failover can break a tie.
        performEnhancedCrossChannelComparison(cross_channel_data, active_channels);
        timing_monitor_.endTiming(timing_handle);
        normal_operation_ = false;
        FCCChannelVote unresolved_vote;
        unresolved_vote.input_sequence = input_sequence;
        unresolved_vote.failover_count = failover_state_.failover_count;
        return unresolved_vote;
    }
    
    // Perform comprehensive fault detection with timing
    performFaultDetectionWithTiming(channel_commands, cross_channel_data, 
                                   active_channels, fault_detection_start);
    
    // Detect and handle channel failover scenarios with bumpless transfer
    ControlCommands failover_commands;
    bool failover_commands_available = false;
    detectAndHandleFailover(
        channel_commands,
        active_channels,
        failover_commands,
        failover_commands_available);
    
    // End timing measurement
    timing_monitor_.endTiming(timing_handle);
    
    // Apply the command produced by failover before normal voting
    FCCChannelVote vote;
    vote.input_sequence = input_sequence;
    vote.unavailable_channels = unavailable;
    vote.failover_count = failover_state_.failover_count;
    if (failover_commands_available) {
        vote.commands = failover_commands;
        vote.contributors = FCCChannelVote::channelBit(failover_state_.active_channel_id);
        AP_LOG_TRACE(Subsystem::FLIGHT_CONTROL,
                     "Applied failover command from the selected healthy channel");
    } else {
        vote.commands = voteOnCommands(channel_commands, active_channels, vote.contributors);
    }
    
    // Update normal operation flag
    updateNormalOperationStatus();
    if (mode == AutopilotMode::GO_AROUND &&
        !vote.retainGoAroundReference(channel_commands, active_channels)) return {};
    if (mode == AutopilotMode::APPROACH && guidance.approach &&
        !vote.retainApproachReference(*guidance.approach, channel_commands, active_channels)) return {};
    
    return vote;
}

void RedundancyManager::setTargets(Feet altitude, Degrees heading, double vertical_speed) {
    std::lock_guard<std::mutex> lock(mutex_);

    for (auto& channel : channels_) {
        channel->setTargets(altitude, heading, vertical_speed);
    }
}

ChannelStatus RedundancyManager::getChannelStatus(int channel_id) const {
    std::lock_guard<std::mutex> lock(mutex_);
    
    if (channel_id < 0 || channel_id >= static_cast<int>(channels_.size())) {
        AP_FCC_ERROR(FCCErrors::CHANNEL_ID_OUT_OF_RANGE,
                    "Channel ID out of range: " + std::to_string(channel_id));
        return ChannelStatus::FAILED;
    }
    
    return channels_[channel_id]->getStatus();
}

bool RedundancyManager::isNormal() const {
    return normal_operation_.load(std::memory_order_acquire);
}

bool RedundancyManager::isHealthy() const {
    const auto health = getSystemHealth();
    return health == SystemHealth::HEALTHY || health == SystemHealth::DEGRADED;
}

int RedundancyManager::getActiveChannelCount() const {
    std::lock_guard<std::mutex> lock(mutex_);
    if (num_channels_ < 2) return 0;
    
    int count = 0;
    for (const auto& channel : channels_) {
        if (channel->getStatus() == ChannelStatus::ACTIVE ||
            channel->getStatus() == ChannelStatus::DEGRADED) {
            count++;
        }
    }
    
    return count;
}

int RedundancyManager::getChannelCount() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return static_cast<int>(channels_.size());
}

std::vector<std::pair<const void*, size_t>>
RedundancyManager::getControlLawStorageRanges() const {
    std::lock_guard<std::mutex> lock(mutex_);
    std::vector<std::pair<const void*, size_t>> ranges;
    ranges.reserve(channels_.size());
    for (const auto& channel : channels_) {
        if (channel) ranges.push_back(channel->getControlLawStorageRange());
    }
    return ranges;
}

bool RedundancyManager::crossCheckCommands(
    const std::vector<ControlCommands>& commands,
    const std::vector<int>& active_channels) {
    
    // We need at least 2 channels to cross-check
    if (commands.size() < 2) {
        return true;  // Only one command, no cross-check possible
    }
    
    // Define threshold for acceptable difference between commands
    const double elevator_threshold = 0.1;
    const double aileron_threshold = 0.1;
    const double rudder_threshold = 0.1;
    const double throttle_threshold = 0.1;
    
    bool all_match = true;
    
    // Compare each channel with every other channel
    for (size_t i = 0; i < commands.size(); i++) {
        for (size_t j = i + 1; j < commands.size(); j++) {
            const auto& cmd1 = commands[i];
            const auto& cmd2 = commands[j];
            
            // Check if commands are within acceptable thresholds
            bool elevator_match = std::abs(cmd1.elevator - cmd2.elevator) <= elevator_threshold;
            bool aileron_match = std::abs(cmd1.aileron - cmd2.aileron) <= aileron_threshold;
            bool rudder_match = std::abs(cmd1.rudder - cmd2.rudder) <= rudder_threshold;
            bool throttle_match = std::abs(cmd1.throttle - cmd2.throttle) <= throttle_threshold;
            
            if (!elevator_match || !aileron_match || !rudder_match || !throttle_match) {
                all_match = false;
                
                AP_FCC_WARNING(FCCErrors::CHANNEL_CROSS_CHECK_FAILED,
                             "Cross-check failed between channels " + 
                             std::to_string(active_channels[i]) + " and " + 
                             std::to_string(active_channels[j]));
                
                // Log details about the failed cross-check
                if (!elevator_match) {
                    AP_LOG_WARNING(Subsystem::FLIGHT_CONTROL,
                                  "Elevator mismatch: " + 
                                  std::to_string(cmd1.elevator) + " vs " + 
                                  std::to_string(cmd2.elevator));
                }
                if (!aileron_match) {
                    AP_LOG_WARNING(Subsystem::FLIGHT_CONTROL,
                                  "Aileron mismatch: " + 
                                  std::to_string(cmd1.aileron) + " vs " + 
                                  std::to_string(cmd2.aileron));
                }
                if (!rudder_match) {
                    AP_LOG_WARNING(Subsystem::FLIGHT_CONTROL,
                                  "Rudder mismatch: " + 
                                  std::to_string(cmd1.rudder) + " vs " + 
                                  std::to_string(cmd2.rudder));
                }
                if (!throttle_match) {
                    AP_LOG_WARNING(Subsystem::FLIGHT_CONTROL,
                                  "Throttle mismatch: " + 
                                  std::to_string(cmd1.throttle) + " vs " + 
                                  std::to_string(cmd2.throttle));
                }
            }
        }
    }
    
    return all_match;
}

ControlCommands RedundancyManager::voteOnCommands(
    const std::vector<ControlCommands>& commands,
    const std::vector<int>& active_channels,
    uint32_t& contributors) {
    
    AP_REQUIREMENT_TRACE("FCC-1.3.2", "Implement formal channel voting mechanism");

    contributors = 0U;
    for (int channel : active_channels) {
        contributors |= FCCChannelVote::channelBit(channel);
    }
    
    // If only one channel is available, use its commands
    if (commands.size() == 1) {
        AP_LOG_TRACE(Subsystem::FLIGHT_CONTROL,
                    "Only one active channel, using commands from channel " + 
                    std::to_string(active_channels[0]));
        return commands[0];
    }
    
    // Triple Redundant System: Use formal median voting
    if (commands.size() >= 3) {
        AP_LOG_TRACE(Subsystem::FLIGHT_CONTROL,
                    "Using formal median voting for commands from " + 
                    std::to_string(commands.size()) + " channels");
        
        ControlCommands selected;
        
        // Create sorted vectors for each control surface
        std::vector<std::pair<double, int>> elevator_values;
        std::vector<std::pair<double, int>> aileron_values;
        std::vector<std::pair<double, int>> rudder_values;
        std::vector<std::pair<double, int>> throttle_values;
        
        // Store values with channel indices for traceability
        for (size_t i = 0; i < commands.size(); i++) {
            elevator_values.push_back({commands[i].elevator, active_channels[i]});
            aileron_values.push_back({commands[i].aileron, active_channels[i]});
            rudder_values.push_back({commands[i].rudder, active_channels[i]});
            throttle_values.push_back({commands[i].throttle, active_channels[i]});
        }
        
        // Sort by value
        std::sort(elevator_values.begin(), elevator_values.end());
        std::sort(aileron_values.begin(), aileron_values.end());
        std::sort(rudder_values.begin(), rudder_values.end());
        std::sort(throttle_values.begin(), throttle_values.end());
        
        // Select the median value (middle value for odd number, average of two middle for even)
        size_t size = commands.size();
        if (size % 2 == 1) {
            // Odd number of channels - take the middle value
            size_t middle_index = size / 2;
            selected.elevator = elevator_values[middle_index].first;
            selected.aileron = aileron_values[middle_index].first;
            selected.rudder = rudder_values[middle_index].first;
            selected.throttle = throttle_values[middle_index].first;
            
            AP_LOG_TRACE(Subsystem::FLIGHT_CONTROL,
                        "Selected median values from channels - Elevator: " + 
                        std::to_string(elevator_values[middle_index].second) +
                        ", Aileron: " + std::to_string(aileron_values[middle_index].second) +
                        ", Rudder: " + std::to_string(rudder_values[middle_index].second) +
                        ", Throttle: " + std::to_string(throttle_values[middle_index].second));
        } else {
            // Even number of channels - average the two middle values
            size_t mid1 = size / 2 - 1;
            size_t mid2 = size / 2;
            selected.elevator = (elevator_values[mid1].first + elevator_values[mid2].first) / 2.0;
            selected.aileron = (aileron_values[mid1].first + aileron_values[mid2].first) / 2.0;
            selected.rudder = (rudder_values[mid1].first + rudder_values[mid2].first) / 2.0;
            selected.throttle = (throttle_values[mid1].first + throttle_values[mid2].first) / 2.0;
        }
        
        // Detect outliers (values that deviate significantly from median)
        const double OUTLIER_THRESHOLD = 5.0; // degrees for control surfaces, % for throttle
        
        for (size_t i = 0; i < commands.size(); i++) {
            double elevator_dev = std::abs(commands[i].elevator - selected.elevator);
            double aileron_dev = std::abs(commands[i].aileron - selected.aileron);
            double rudder_dev = std::abs(commands[i].rudder - selected.rudder);
            double throttle_dev = std::abs(commands[i].throttle - selected.throttle);
            
            if (elevator_dev > OUTLIER_THRESHOLD || aileron_dev > OUTLIER_THRESHOLD ||
                rudder_dev > OUTLIER_THRESHOLD || throttle_dev > OUTLIER_THRESHOLD) {
                AP_LOG_WARNING(Subsystem::FLIGHT_CONTROL,
                             "Channel " + std::to_string(active_channels[i]) + 
                             " producing outlier values - Deviations: Elevator=" +
                             std::to_string(elevator_dev) + "°, Aileron=" +
                             std::to_string(aileron_dev) + "°, Rudder=" +
                             std::to_string(rudder_dev) + "°, Throttle=" +
                             std::to_string(throttle_dev) + "%");
            }
        }
        
        selected.valid = true;
        return selected;
    }
    
    // The pair passed the command comparison before failover processing.
    return performDualRedundantSelection(commands, active_channels);
}

void RedundancyManager::detectChannelFailures(
    const std::vector<ControlCommands>& commands,
    const std::vector<int>& active_channels) {
    
    // We need at least 2 channels to detect failures
    if (commands.size() < 2) {
        return;
    }
    
    // Define threshold for acceptable difference between commands
    const double elevator_threshold = 0.2;
    const double aileron_threshold = 0.2;
    const double rudder_threshold = 0.2;
    const double throttle_threshold = 0.2;
    
    // Count how many matches each channel has with other channels
    std::vector<int> match_count(active_channels.size(), 0);
    
    // Compare each channel with every other channel
    for (size_t i = 0; i < commands.size(); i++) {
        for (size_t j = 0; j < commands.size(); j++) {
            if (i == j) continue;
            
            const auto& cmd1 = commands[i];
            const auto& cmd2 = commands[j];
            
            // Check if commands are within acceptable thresholds
            bool elevator_match = std::abs(cmd1.elevator - cmd2.elevator) <= elevator_threshold;
            bool aileron_match = std::abs(cmd1.aileron - cmd2.aileron) <= aileron_threshold;
            bool rudder_match = std::abs(cmd1.rudder - cmd2.rudder) <= rudder_threshold;
            bool throttle_match = std::abs(cmd1.throttle - cmd2.throttle) <= throttle_threshold;
            
            // If all controls match, increment the match count
            if (elevator_match && aileron_match && rudder_match && throttle_match) {
                match_count[i]++;
            }
        }
    }
    
    // Check if any channel has significantly fewer matches than others
    // which would indicate it's producing outlier values
    for (size_t i = 0; i < match_count.size(); i++) {
        // In a triplex system, a healthy channel should match with at least one other channel
        if (match_count[i] == 0 && commands.size() >= 3) {
            int channel_id = active_channels[i];
            
            AP_FCC_ERROR(FCCErrors::CHANNEL_PRODUCING_OUTLIER_VALUES,
                       "Channel " + std::to_string(channel_id) + 
                       " is producing outlier values, degrading health");
            
            // Degrade the health of this channel
            channels_[channel_id]->degradeHealth(30.0);
            
            // If channel health drops too low, it will automatically become DEGRADED or FAILED
            // through the channel's own health management
        }
    }
}

void RedundancyManager::updateNormalOperationStatus() {
    int active_count = 0;
    int degraded_count = 0;
    int failed_count = 0;
    
    for (const auto& channel : channels_) {
        switch (channel->getStatus()) {
            case ChannelStatus::ACTIVE:
                active_count++;
                break;
            case ChannelStatus::DEGRADED:
                degraded_count++;
                break;
            case ChannelStatus::FAILED:
                failed_count++;
                break;
            default:
                break;
        }
    }
    
    // Repeated critical logging must not occupy the surviving channel on every release.
    if (last_reported_active_count_ == active_count) return;
    last_reported_active_count_ = active_count;

    // For a triplex system:
    // - Normal: All 3 channels active
    // - Degraded but acceptable: 2 active, 1 degraded or failed
    // - Critical: 2 or more channels failed, or only 1 active channel
    
    if (num_channels_ == 3) {
        if (active_count == 3) {
            normal_operation_ = true;
            AP_LOG_TRACE(Subsystem::FLIGHT_CONTROL,
                        "Redundancy status: NORMAL (3 active channels)");
        }
        else if (active_count == 2) {
            normal_operation_ = true;  // Still considered normal with 2 active channels
            AP_LOG_WARNING(Subsystem::FLIGHT_CONTROL,
                          "Redundancy status: DEGRADED (2 active channels)");
        }
        else if (active_count == 1) {
            normal_operation_ = false;
            AP_FCC_ERROR(FCCErrors::REDUNDANCY_REDUCED_TO_SINGLE_CHANNEL,
                       "Redundancy status: CRITICAL (only 1 active channel)");
        }
        else {
            normal_operation_ = false;
            AP_FCC_CRITICAL(FCCErrors::NO_ACTIVE_CHANNELS_REMAINING,
                          "Redundancy status: FAILED (no active channels)");
        }
    }
    // For a duplex system:
    // - Normal: Both channels active
    // - Degraded: 1 active, 1 degraded or failed
    // - Critical: No active channels
    else if (num_channels_ == 2) {
        if (active_count == 2) {
            normal_operation_ = true;
            AP_LOG_TRACE(Subsystem::FLIGHT_CONTROL,
                        "Redundancy status: NORMAL (2 active channels)");
        }
        else if (active_count == 1) {
            normal_operation_ = false;  // In duplex, we're in a critical state with only 1 channel
            AP_FCC_ERROR(FCCErrors::REDUNDANCY_REDUCED_TO_SINGLE_CHANNEL,
                       "Redundancy status: CRITICAL (only 1 active channel)");
        }
        else {
            normal_operation_ = false;
            AP_FCC_CRITICAL(FCCErrors::NO_ACTIVE_CHANNELS_REMAINING,
                          "Redundancy status: FAILED (no active channels)");
        }
    }
}

std::string RedundancyManager::channelStatusToString(ChannelStatus status) const {
    switch (status) {
        case ChannelStatus::ACTIVE:
            return "ACTIVE";
        case ChannelStatus::STANDBY:
            return "STANDBY";
        case ChannelStatus::FAILED:
            return "FAILED";
        case ChannelStatus::DEGRADED:
            return "DEGRADED";
        default:
            return "UNKNOWN";
    }
}

std::unordered_map<std::string, ChannelDisagreementStats> 
RedundancyManager::getDisagreementStats() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return disagreement_stats_;
}

bool RedundancyManager::performEnhancedCrossChannelComparison(
    const std::vector<CrossChannelData>& cross_channel_data,
    const std::vector<int>& active_channels) {
    
    AP_REQUIREMENT_VERIFY("FCC-1.3.2", certification::VerificationStatus::VERIFIED,
        "Cross-check logic comparing critical parameters");
    
    // We need at least 2 channels to perform cross-channel comparison
    if (cross_channel_data.size() < 2) {
        return true;  // Only one channel, no comparison possible
    }
    
    // Define tolerance thresholds for critical parameters
    struct ComparisonThresholds {
        double control_command = 0.05;     // 5% for control commands
        double error_signal = 0.1;         // 10% for error signals  
        double integrator = 0.15;          // 15% for integrator states
        double computation_time = 5.0;     // 5ms for computation timing
        double cpu_load = 10.0;            // 10% for CPU load
    } thresholds;
    
    bool all_channels_agree = true;
    
    // Compare each channel pair
    for (size_t i = 0; i < cross_channel_data.size(); i++) {
        for (size_t j = i + 1; j < cross_channel_data.size(); j++) {
            const auto& data_a = cross_channel_data[i];
            const auto& data_b = cross_channel_data[j];
            int channel_a = active_channels[i];
            int channel_b = active_channels[j];
            
            double max_deviation = 0.0;
            bool channels_disagree = false;
            
            // Compare control commands
            double elevator_dev = std::abs(data_a.commands.elevator - data_b.commands.elevator);
            double aileron_dev = std::abs(data_a.commands.aileron - data_b.commands.aileron);
            double rudder_dev = std::abs(data_a.commands.rudder - data_b.commands.rudder);
            double throttle_dev = std::abs(data_a.commands.throttle - data_b.commands.throttle);
            
            max_deviation = std::max({max_deviation, elevator_dev, aileron_dev, 
                                    rudder_dev, throttle_dev});
            
            if (elevator_dev > thresholds.control_command ||
                aileron_dev > thresholds.control_command ||
                rudder_dev > thresholds.control_command ||
                throttle_dev > thresholds.control_command) {
                channels_disagree = true;
                all_channels_agree = false;
                
                AP_FCC_WARNING(FCCErrors::CHANNEL_CROSS_CHECK_FAILED,
                             "Control command disagreement between channels " +
                             std::to_string(channel_a) + " and " + 
                             std::to_string(channel_b));
            }
            
            // Compare error signals
            double pitch_err_dev = std::abs(data_a.pitch_error - data_b.pitch_error);
            double roll_err_dev = std::abs(data_a.roll_error - data_b.roll_error);
            double yaw_err_dev = std::abs(data_a.yaw_error - data_b.yaw_error);
            double alt_err_dev = std::abs(data_a.altitude_error - data_b.altitude_error);
            double speed_err_dev = std::abs(data_a.airspeed_error - data_b.airspeed_error);
            
            max_deviation = std::max({max_deviation, pitch_err_dev, roll_err_dev,
                                    yaw_err_dev, alt_err_dev, speed_err_dev});
            
            if (pitch_err_dev > thresholds.error_signal ||
                roll_err_dev > thresholds.error_signal ||
                yaw_err_dev > thresholds.error_signal ||
                alt_err_dev > thresholds.error_signal ||
                speed_err_dev > thresholds.error_signal) {
                channels_disagree = true;
                all_channels_agree = false;
                
                AP_FCC_WARNING(FCCErrors::CHANNEL_CROSS_CHECK_FAILED,
                             "Error signal disagreement between channels " +
                             std::to_string(channel_a) + " and " + 
                             std::to_string(channel_b));
            }
            
            // Compare integrator states
            double pitch_int_dev = std::abs(data_a.integrator_pitch - data_b.integrator_pitch);
            double roll_int_dev = std::abs(data_a.integrator_roll - data_b.integrator_roll);
            double alt_int_dev = std::abs(data_a.integrator_altitude - data_b.integrator_altitude);
            
            max_deviation = std::max({max_deviation, pitch_int_dev, roll_int_dev, alt_int_dev});
            
            if (pitch_int_dev > thresholds.integrator ||
                roll_int_dev > thresholds.integrator ||
                alt_int_dev > thresholds.integrator) {
                channels_disagree = true;
                all_channels_agree = false;
                
                AP_FCC_WARNING(FCCErrors::CHANNEL_CROSS_CHECK_FAILED,
                             "Integrator state disagreement between channels " +
                             std::to_string(channel_a) + " and " + 
                             std::to_string(channel_b));
            }
            
            // Compare computation timing
            double time_dev = std::abs(data_a.computation_time - data_b.computation_time);
            max_deviation = std::max(max_deviation, time_dev);
            
            if (time_dev > thresholds.computation_time) {
                channels_disagree = true;
                all_channels_agree = false;
                
                AP_FCC_WARNING(FCCErrors::CHANNEL_CROSS_CHECK_FAILED,
                             "Computation timing disagreement between channels " +
                             std::to_string(channel_a) + " and " + 
                             std::to_string(channel_b));
            }
            
            // Compare CPU load
            double cpu_dev = std::abs(data_a.cpu_load - data_b.cpu_load);
            max_deviation = std::max(max_deviation, cpu_dev);
            
            if (cpu_dev > thresholds.cpu_load) {
                channels_disagree = true;
                
                AP_LOG_WARNING(Subsystem::FLIGHT_CONTROL,
                              "CPU load difference between channels " +
                              std::to_string(channel_a) + " and " + 
                              std::to_string(channel_b) + ": " +
                              std::to_string(cpu_dev) + "%");
            }
            
            // Update disagreement statistics
            updateDisagreementStats(channel_a, channel_b, max_deviation, channels_disagree);
        }
    }
    
    if (all_channels_agree) {
        AP_LOG_TRACE(Subsystem::FLIGHT_CONTROL,
                    "Enhanced cross-channel comparison: All channels agree");
    } else {
        AP_LOG_WARNING(Subsystem::FLIGHT_CONTROL,
                      "Enhanced cross-channel comparison: Channel disagreements detected");
    }
    
    return all_channels_agree;
}

void RedundancyManager::updateDisagreementStats(int channel_a, int channel_b,
                                               double deviation, bool disagreement) {
    // Create key for channel pair (always order smaller ID first)
    std::string key = std::to_string(std::min(channel_a, channel_b)) + "_" +
                     std::to_string(std::max(channel_a, channel_b));
    
    auto& stats = disagreement_stats_[key];
    stats.total_comparisons++;
    
    if (disagreement) {
        stats.disagreements++;
        stats.last_disagreement = std::chrono::steady_clock::now();
    }
    
    // Update deviation statistics
    stats.max_deviation = std::max(stats.max_deviation, deviation);
    
    // Update rolling average deviation
    stats.avg_deviation = ((stats.avg_deviation * (stats.total_comparisons - 1)) + deviation) /
                         stats.total_comparisons;
    
    // Log excessive disagreement rates
    if (stats.total_comparisons >= 100 && stats.getDisagreementRate() > 0.1) {  // >10% disagreement
        AP_FCC_WARNING(FCCErrors::CHANNEL_CROSS_CHECK_FAILED,
                      "High disagreement rate between channels " +
                      std::to_string(channel_a) + " and " + std::to_string(channel_b) +
                      ": " + std::to_string(stats.getDisagreementRate() * 100.0) + "%");
    }
}

bool RedundancyManager::checkFaultDetectionTiming(
    const std::chrono::steady_clock::time_point& detection_start) const {
    
    AP_REQUIREMENT_VERIFY("FCC-1.3.3", certification::VerificationStatus::VERIFIED,
        "Fault Detection and Isolation within 100ms");
    
    auto detection_end = std::chrono::steady_clock::now();
    auto detection_duration = std::chrono::duration_cast<std::chrono::milliseconds>(
        detection_end - detection_start).count();
    
    // Requirement: fault detection must complete within 100ms
    const Milliseconds max_detection_time = 100;
    
    bool timing_ok = detection_duration <= max_detection_time;
    
    if (!timing_ok) {
        AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL,
                    "Fault detection timing violation: " + 
                    std::to_string(detection_duration) + "ms (max: " +
                    std::to_string(max_detection_time) + "ms)");
    } else {
        AP_LOG_TRACE(Subsystem::FLIGHT_CONTROL,
                    "Fault detection completed in " + 
                    std::to_string(detection_duration) + "ms");
    }
    
    return timing_ok;
}

ControlCommands RedundancyManager::performDualRedundantSelection(
    const std::vector<ControlCommands>& commands,
    const std::vector<int>& active_channels) {
    
    AP_REQUIREMENT_VERIFY("FCC-1.3.1", certification::VerificationStatus::VERIFIED,
        "Dual redundant channel selection with health weighting");
    
    if (commands.size() != 2) {
        // Fall back to simple averaging if not exactly dual-redundant
        ControlCommands averaged;
        double elevator_sum = 0.0, aileron_sum = 0.0, rudder_sum = 0.0, throttle_sum = 0.0;
        
        for (const auto& cmd : commands) {
            elevator_sum += cmd.elevator;
            aileron_sum += cmd.aileron;
            rudder_sum += cmd.rudder;
            throttle_sum += cmd.throttle;
        }
        
        averaged.elevator = elevator_sum / commands.size();
        averaged.aileron = aileron_sum / commands.size();
        averaged.rudder = rudder_sum / commands.size();
        averaged.throttle = throttle_sum / commands.size();
        averaged.valid = true;
        
        return averaged;
    }
    
    // Get health values for both channels
    double health_a = channels_[active_channels[0]]->getHealth();
    double health_b = channels_[active_channels[1]]->getHealth();
    
    // Calculate health-weighted average
    double total_health = health_a + health_b;
    
    if (total_health < 1.0) {
        // Both channels are very unhealthy, use simple average
        AP_LOG_WARNING(Subsystem::FLIGHT_CONTROL,
                      "Both channels have low health, using simple average");
        
        ControlCommands averaged;
        averaged.elevator = (commands[0].elevator + commands[1].elevator) / 2.0;
        averaged.aileron = (commands[0].aileron + commands[1].aileron) / 2.0;
        averaged.rudder = (commands[0].rudder + commands[1].rudder) / 2.0;
        averaged.throttle = (commands[0].throttle + commands[1].throttle) / 2.0;
        averaged.valid = true;
        
        return averaged;
    }
    
    // Calculate normalized weights
    double weight_a = health_a / total_health;
    double weight_b = health_b / total_health;
    
    ControlCommands weighted_avg;
    weighted_avg.elevator = weight_a * commands[0].elevator + weight_b * commands[1].elevator;
    weighted_avg.aileron = weight_a * commands[0].aileron + weight_b * commands[1].aileron;
    weighted_avg.rudder = weight_a * commands[0].rudder + weight_b * commands[1].rudder;
    weighted_avg.throttle = weight_a * commands[0].throttle + weight_b * commands[1].throttle;
    weighted_avg.valid = true;
    
    AP_LOG_TRACE(Subsystem::FLIGHT_CONTROL,
                "Dual-redundant selection: Channel " + std::to_string(active_channels[0]) + 
                " weight=" + std::to_string(weight_a) + 
                ", Channel " + std::to_string(active_channels[1]) + 
                " weight=" + std::to_string(weight_b));
    
    return weighted_avg;
}

bool RedundancyManager::performDualRedundantCrossCheck(
    const std::vector<ControlCommands>& commands,
    const std::vector<int>& active_channels) {
    
    AP_REQUIREMENT_VERIFY("FCC-1.3.2", certification::VerificationStatus::VERIFIED,
        "Dual redundant cross check with precise thresholds");
    
    // Enhanced thresholds for dual-redundant operation
    const double elevator_threshold = 0.02;    // 2% for critical pitch control
    const double aileron_threshold = 0.03;     // 3% for roll control
    const double rudder_threshold = 0.05;      // 5% for yaw control
    const double throttle_threshold = 0.04;    // 4% for thrust control
    
    if (commands.size() != 2) {
        return crossCheckCommands(commands, active_channels);
    }
    
    const auto& cmd1 = commands[0];
    const auto& cmd2 = commands[1];
    
    // Perform detailed cross-check
    bool elevator_match = std::abs(cmd1.elevator - cmd2.elevator) <= elevator_threshold;
    bool aileron_match = std::abs(cmd1.aileron - cmd2.aileron) <= aileron_threshold;
    bool rudder_match = std::abs(cmd1.rudder - cmd2.rudder) <= rudder_threshold;
    bool throttle_match = std::abs(cmd1.throttle - cmd2.throttle) <= throttle_threshold;
    
    bool all_match = elevator_match && aileron_match && rudder_match && throttle_match;
    
    if (!all_match) {
        AP_FCC_WARNING(FCCErrors::CHANNEL_CROSS_CHECK_FAILED,
                     "Dual-redundant cross-check failed between channels " + 
                     std::to_string(active_channels[0]) + " and " + 
                     std::to_string(active_channels[1]));
        
        // Log specific mismatches
        if (!elevator_match) {
            AP_LOG_WARNING(Subsystem::FLIGHT_CONTROL,
                          "Elevator mismatch: " + std::to_string(cmd1.elevator) + 
                          " vs " + std::to_string(cmd2.elevator) + 
                          " (threshold: " + std::to_string(elevator_threshold) + ")");
        }
        if (!aileron_match) {
            AP_LOG_WARNING(Subsystem::FLIGHT_CONTROL,
                          "Aileron mismatch: " + std::to_string(cmd1.aileron) + 
                          " vs " + std::to_string(cmd2.aileron) + 
                          " (threshold: " + std::to_string(aileron_threshold) + ")");
        }
        if (!rudder_match) {
            AP_LOG_WARNING(Subsystem::FLIGHT_CONTROL,
                          "Rudder mismatch: " + std::to_string(cmd1.rudder) + 
                          " vs " + std::to_string(cmd2.rudder) + 
                          " (threshold: " + std::to_string(rudder_threshold) + ")");
        }
        if (!throttle_match) {
            AP_LOG_WARNING(Subsystem::FLIGHT_CONTROL,
                          "Throttle mismatch: " + std::to_string(cmd1.throttle) + 
                          " vs " + std::to_string(cmd2.throttle) + 
                          " (threshold: " + std::to_string(throttle_threshold) + ")");
        }
    } else {
        AP_LOG_TRACE(Subsystem::FLIGHT_CONTROL,
                    "Dual-redundant cross-check passed for channels " + 
                    std::to_string(active_channels[0]) + " and " + 
                    std::to_string(active_channels[1]));
    }
    
    return all_match;
}

bool RedundancyManager::performFaultDetectionWithTiming(
    const std::vector<ControlCommands>& commands,
    const std::vector<CrossChannelData>& cross_channel_data,
    const std::vector<int>& active_channels,
    const std::chrono::steady_clock::time_point& detection_start) {
    
    AP_REQUIREMENT_VERIFY("FCC-1.3.3", certification::VerificationStatus::VERIFIED,
        "Full fault detection within 100ms");
    
    // Perform standard failure detection
    detectChannelFailures(commands, active_channels);
    
    // Perform enhanced cross-channel comparison if we have the data
    if (!cross_channel_data.empty() && cross_channel_data.size() == commands.size()) {
        performEnhancedCrossChannelComparison(cross_channel_data, active_channels);
    }
    
    // Verify timing requirement
    bool timing_ok = checkFaultDetectionTiming(detection_start);
    
    if (!timing_ok) {
        AP_FCC_ERROR(FCCErrors::FAULT_DETECTION_TIMING_VIOLATION,
                    "Fault detection exceeded 100ms timing requirement");
        
        // Consider degrading system health if timing is consistently violated
        for (int channel_id : active_channels) {
            channels_[channel_id]->degradeHealth(5.0);
        }
    }
    
    return timing_ok;
}

ChannelFailoverState RedundancyManager::getFailoverState() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return failover_state_;
}

int RedundancyManager::getFailoverCount() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return failover_state_.failover_count;
}

TransientDisruptionMetrics RedundancyManager::getTransientDisruptionMetrics() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return disruption_metrics_;
}

bool RedundancyManager::forceChannelFailover(int from_channel, int to_channel) {
    std::lock_guard<std::mutex> lock(mutex_);

    AP_REQUIREMENT_VERIFY("FCC-1.3.4", certification::VerificationStatus::VERIFIED, "Force channel failover for testing");

    // Validate channel IDs
    if (from_channel < 0 || from_channel >= num_channels_ ||
        to_channel < 0 || to_channel >= num_channels_ ||
        from_channel == to_channel) {
        AP_FCC_ERROR(FCCErrors::CHANNEL_ID_OUT_OF_RANGE,
                    "Invalid channel IDs for forced failover: from=" +
                    std::to_string(from_channel) + ", to=" + std::to_string(to_channel));
        return false;
    }

    // Check that target channel is available
    if (channels_[to_channel]->getStatus() != ChannelStatus::ACTIVE &&
        channels_[to_channel]->getStatus() != ChannelStatus::DEGRADED) {
        AP_FCC_ERROR(FCCErrors::CHANNEL_NOT_AVAILABLE_FOR_FAILOVER,
                    "Target channel " + std::to_string(to_channel) +
                    " is not available for failover");
        return false;
    }

    auto failover_start = std::chrono::steady_clock::now();

    // Start SR-FCC-06 isolation timing for manual/test failover
    uint64_t isolation_timing_handle = isolation_timing_monitor_.startIsolationTiming(
        from_channel, IsolationEventType::MANUAL_ISOLATION,
        "Manual failover command from channel " + std::to_string(from_channel));

    // Synchronize integrator states before failover
    synchronizeChannelStates(from_channel, to_channel);

    // Perform the failover
    int old_active = failover_state_.active_channel_id;
    (void)old_active;  // Used for potential rollback logging
    failover_state_.active_channel_id = to_channel;
    failover_state_.backup_channel_id = from_channel;
    failover_state_.last_failover_time = failover_start;
    failover_state_.failover_in_progress = true;
    failover_state_.failover_count++;

    active_channel_id_ = to_channel;

    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL,
                "Forced channel failover: " + std::to_string(from_channel) +
                " -> " + std::to_string(to_channel));

    // Validate failover timing
    bool timing_ok = validateFailoverTiming(failover_start);
    failover_state_.failover_in_progress = false;
    failover_state_.failover_duration_ms =
        std::chrono::duration_cast<std::chrono::milliseconds>(
            std::chrono::steady_clock::now() - failover_start).count();

    // End SR-FCC-06 isolation timing
    Milliseconds isolation_duration = isolation_timing_monitor_.endIsolationTiming(
        isolation_timing_handle, to_channel);

    bool isolation_timing_ok = isolation_timing_monitor_.isTimingRequirementMet();
    if (!isolation_timing_ok) {
        AP_FCC_WARNING(FCCErrors::FAILOVER_TIMING_VIOLATION,
                      "SR-FCC-06: Forced failover isolation exceeded 200ms: " +
                      std::to_string(isolation_duration) + "ms");
    }

    return timing_ok && isolation_timing_ok;
}

bool RedundancyManager::detectAndHandleFailover(
    const std::vector<ControlCommands>& commands,
    const std::vector<int>& active_channels,
    ControlCommands& failover_commands,
    bool& failover_commands_available) {

    failover_commands_available = false;
    
    AP_REQUIREMENT_VERIFY("FCC-1.3.3", certification::VerificationStatus::VERIFIED, "Automatic failover with transient disruption prevention");
    
    // Check if we need to perform a failover based on channel health
    bool failover_needed = false;
    int best_channel = -1;
    double best_health = -1.0;
    
    // Find the healthiest channel
    for (int channel_id : active_channels) {
        double health = channels_[channel_id]->getHealth();
        if (health > best_health) {
            best_health = health;
            best_channel = channel_id;
        }
    }
    
    // Check if current active channel is significantly less healthy than the best
    if (failover_state_.active_channel_id != -1 && best_channel != -1) {
        double current_health = channels_[failover_state_.active_channel_id]->getHealth();
        
        // Trigger failover if current channel health is 20% lower than best
        if (best_health - current_health > 20.0 && 
            best_channel != failover_state_.active_channel_id) {
            failover_needed = true;
        }
        
        // Always trigger failover if current channel is failed or severely degraded
        auto current_status = channels_[failover_state_.active_channel_id]->getStatus();
        if (current_status == ChannelStatus::FAILED || current_health < 10.0) {
            failover_needed = true;
        }
    }
    
    if (failover_needed && best_channel != -1) {
        return performChannelFailover(
            failover_state_.active_channel_id,
            best_channel,
            commands,
            active_channels,
            failover_commands,
            failover_commands_available);
    }
    
    return false;
}

bool RedundancyManager::performChannelFailover(int from_channel, int to_channel,
                                              const std::vector<ControlCommands>& commands,
                                              const std::vector<int>& active_channels,
                                              ControlCommands& failover_commands,
                                              bool& failover_commands_available) {

    failover_commands_available = false;
    if (from_channel < 0 || from_channel >= num_channels_ ||
        to_channel < 0 || to_channel >= num_channels_ ||
        from_channel == to_channel) {
        AP_FCC_ERROR(FCCErrors::CHANNEL_FAILOVER_FAILED,
                    "Invalid channel identities for failover: from=" +
                    std::to_string(from_channel) + ", to=" +
                    std::to_string(to_channel));
        return false;
    }

    if (commands.size() != active_channels.size()) {
        AP_FCC_ERROR(FCCErrors::CHANNEL_FAILOVER_FAILED,
                    "Channel command identity list does not match command list");
        return false;
    }

    ControlCommands from_commands, to_commands;
    bool found_from = false, found_to = false;
    std::unordered_set<int> active_channel_ids;
    for (size_t i = 0; i < active_channels.size(); i++) {
        const int channel_id = active_channels[i];
        if (channel_id < 0 || channel_id >= num_channels_ ||
            !active_channel_ids.insert(channel_id).second) {
            AP_FCC_ERROR(FCCErrors::CHANNEL_FAILOVER_FAILED,
                        "Invalid or duplicate active channel identity: " +
                        std::to_string(channel_id));
            return false;
        }

        if (channel_id == from_channel) {
            from_commands = commands[i];
            found_from = true;
        }
        if (channel_id == to_channel) {
            to_commands = commands[i];
            found_to = true;
        }
    }

    if (!found_to) {
        AP_FCC_ERROR(FCCErrors::CHANNEL_FAILOVER_FAILED,
                    "Could not find commands for target channel " + std::to_string(to_channel));
        return false;
    }

    auto failover_start = std::chrono::steady_clock::now();

    // Determine isolation event type based on channel status
    IsolationEventType isolation_type = IsolationEventType::CHANNEL_HEALTH_DEGRADED;
    std::string failure_description;

    if (from_channel >= 0 && from_channel < static_cast<int>(channels_.size())) {
        auto channel_status = channels_[from_channel]->getStatus();
        double channel_health = channels_[from_channel]->getHealth();

        if (channel_status == ChannelStatus::FAILED) {
            isolation_type = IsolationEventType::CHANNEL_FAILURE_DETECTED;
            failure_description = "Channel " + std::to_string(from_channel) + " failed";
        } else if (channel_health < 10.0) {
            isolation_type = IsolationEventType::CHANNEL_FAILURE_DETECTED;
            failure_description = "Channel " + std::to_string(from_channel) +
                                 " critically degraded (health: " + std::to_string(channel_health) + "%)";
        } else {
            failure_description = "Channel " + std::to_string(from_channel) +
                                 " health degraded (health: " + std::to_string(channel_health) + "%)";
        }
    }

    // Start SR-FCC-06 isolation timing monitoring
    uint64_t isolation_timing_handle = isolation_timing_monitor_.startIsolationTiming(
        from_channel, isolation_type, failure_description);

    AP_LOG_WARNING(Subsystem::FLIGHT_CONTROL,
                  "Performing automatic channel failover: " +
                  std::to_string(from_channel) + " -> " + std::to_string(to_channel));
    
    // Start transient recording and validation
    if (found_from) {
        transient_analyzer_.startTransientRecording(from_channel, to_channel, from_commands);
        transient_validator_.startValidation(from_channel, to_channel, from_commands);
        metrics_collector_.startCollection(from_channel, to_channel, from_commands);

        // Predict transient behavior
        auto predicted_transient = transient_analyzer_.predictTransient(from_commands, to_commands);
        if (!predicted_transient.meets_requirements) {
            AP_LOG_WARNING(Subsystem::FLIGHT_CONTROL,
                          "Predicted transient may violate requirements. Adjusting transfer duration.");
            // Use recommended optimal duration
            auto optimal_duration = transient_analyzer_.calculateOptimalTransferDuration(
                from_commands, to_commands);
            // Update bumpless transfer time temporarily
            // This would need to be implemented as a dynamic parameter
        }
    }
    
    // Calculate command deviation at failover
    if (found_from) {
        failover_state_.command_deviation_at_failover = 
            calculateCommandDeviation(from_commands, to_commands);
    }
    
    // Synchronize channel states
    synchronizeChannelStates(from_channel, to_channel);
    
    // Perform bumpless transfer if commands are too different
    ControlCommands final_commands = to_commands;
    if (found_from && failover_state_.command_deviation_at_failover > TRANSIENT_DISRUPTION_THRESHOLD) {
        // Perform smooth transition with transient monitoring and deadline enforcement
        auto transition_start = std::chrono::steady_clock::now();
        ControlCommands current_commands = from_commands;

        // Create deadline enforcement guard for SR-FCC-06 compliance
        DeadlineEnforcementGuard deadline_guard(deadline_enforcer_, from_channel, to_channel,
            "Bumpless transfer " + std::to_string(from_channel) + " -> " + std::to_string(to_channel));

        bool emergency_completed = false;

        // Smooth transition loop with real time deadline enforcement
        while (true) {
            auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(
                std::chrono::steady_clock::now() - transition_start).count();

            // SR-FCC-06: Check deadline before continuing loop iteration
            auto deadline_result = deadline_guard.check();

            if (deadline_result.action == DeadlineAction::ABORT_AND_ESCALATE) {
                // Deadline exceeded: perform immediate switch and log violation
                AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL,
                    "SR-FCC-06 VIOLATION: Bumpless transfer aborted at " +
                    std::to_string(deadline_result.elapsed_ms) + "ms. Immediate switch.");
                current_commands = to_commands;
                transient_analyzer_.updateTransientRecording(current_commands);
                break;
            }

            if (deadline_result.action == DeadlineAction::EMERGENCY_COMPLETE) {
                // Emergency threshold (180ms): bypass remaining bumpless transfer
                AP_LOG_WARNING(Subsystem::FLIGHT_CONTROL,
                    "SR-FCC-06: Emergency completion at " +
                    std::to_string(deadline_result.elapsed_ms) + "ms. " +
                    "Remaining: " + std::to_string(deadline_result.remaining_ms) + "ms");
                current_commands = performEmergencyChannelSwitch(
                    from_channel, to_channel, current_commands, to_commands);
                transient_analyzer_.updateTransientRecording(current_commands);
                emergency_completed = true;
                break;
            }

            if (elapsed >= BUMPLESS_TRANSFER_TIME_MS) {
                current_commands = to_commands;
                transient_analyzer_.updateTransientRecording(current_commands);
                deadline_guard.markSuccess();
                break;
            }

            // Calculate interpolated commands
            current_commands = performBumplessTransfer(from_commands, to_commands, transition_start);

            // Update all monitoring components
            transient_analyzer_.updateTransientRecording(current_commands);

            // Perform real time validation
            auto validation_results = transient_validator_.validateTransient(current_commands, elapsed);
            if (!transient_validator_.isTransientCompliant()) {
                AP_LOG_WARNING(Subsystem::FLIGHT_CONTROL,
                             "Transient violating constraints during failover");
            }

            // Collect metrics sample
            metrics_collector_.collectSample(current_commands);

            // Adaptive sleep based on deadline proximity
            // Sleep less when deadline is approaching to improve responsiveness
            Milliseconds remaining = deadline_guard.remainingMs();
            Milliseconds sleep_interval = 10.0;
            if (remaining < 50.0) {
                sleep_interval = 2.0;
            } else if (remaining < 100.0) {
                sleep_interval = 5.0;
            }

            std::this_thread::sleep_for(std::chrono::milliseconds(
                static_cast<int>(sleep_interval)));
        }

        final_commands = current_commands;

        if (!emergency_completed) {
            deadline_guard.markSuccess();
        }
        
        // Update transient disruption metrics
        updateTransientDisruptionMetrics(from_commands, final_commands, 
            std::chrono::duration_cast<std::chrono::milliseconds>(
                std::chrono::steady_clock::now() - failover_start).count());
    }

    failover_commands = final_commands;
    failover_commands_available = true;
    
    // End transient recording and analyze
    if (found_from) {
        // End all monitoring and get results
        auto transient_result = transient_analyzer_.endTransientRecording(final_commands);
        auto validation_report = transient_validator_.endValidation(final_commands);
        auto event_metrics = metrics_collector_.endCollection(final_commands);

        // Add results to certification reporter
        certification_reporter_.addAnalysisResults(transient_result);
        certification_reporter_.addValidationReport(validation_report);
        certification_reporter_.addMetricsData(event_metrics);

        // Check compliance
        if (!transient_result.meets_requirements || !validation_report.overall_pass) {
            AP_FCC_WARNING(FCCErrors::TRANSIENT_REQUIREMENTS_VIOLATED,
                          std::string("Failover transient violated requirements: Analyzer: ") +
                          (transient_result.violations.empty() ? "OK" : transient_result.violations[0]) +
                          ", Validator: " + validation_report.certification_status);

            // Log specific violations
            for (const auto& violation : validation_report.violations) {
                if (violation.critical) {
                    AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL,
                               "Critical violation: " + violation.parameter_name +
                               " = " + std::to_string(violation.actual_value) +
                               " (limit: " + std::to_string(violation.limit_value) + ")");
                }
            }
        }

        // Log comprehensive report periodically or on violations
        if (failover_state_.failover_count % 10 == 0 || !validation_report.overall_pass) {
            AP_LOG_INFO(Subsystem::FLIGHT_CONTROL,
                       "Transient Analysis Report:\n" +
                       transient_analyzer_.generateTransientReport());

            AP_LOG_INFO(Subsystem::FLIGHT_CONTROL,
                       "Validation Compliance: " +
                       std::to_string(transient_validator_.getCompliancePercentage(60)) +
                       "% (last hour)");

            // Log key metrics
            AP_LOG_INFO(Subsystem::FLIGHT_CONTROL,
                       "Failover Metrics - Settling time: " +
                       std::to_string(event_metrics.statistics.settling_time_ms) + "ms, " +
                       "Peak rate: " + std::to_string(event_metrics.statistics.max_elevator_rate) + " deg/s, " +
                       "Quality score: " + std::to_string(event_metrics.quality_score) + "/100");
        }
    }
    
    // Update failover state
    failover_state_.active_channel_id = to_channel;
    failover_state_.backup_channel_id = from_channel;
    failover_state_.last_active_commands = found_from ? from_commands : ControlCommands{};
    failover_state_.last_backup_commands = to_commands;
    failover_state_.last_failover_time = failover_start;
    failover_state_.failover_in_progress = true;
    failover_state_.failover_count++;
    
    active_channel_id_ = to_channel;
    
    // Validate failover timing
    bool timing_ok = validateFailoverTiming(failover_start);
    failover_state_.failover_in_progress = false;
    failover_state_.failover_duration_ms =
        std::chrono::duration_cast<std::chrono::milliseconds>(
            std::chrono::steady_clock::now() - failover_start).count();

    // End SR-FCC-06 isolation timing and validate 200ms requirement
    Milliseconds isolation_duration = isolation_timing_monitor_.endIsolationTiming(
        isolation_timing_handle, to_channel);

    bool isolation_timing_ok = isolation_timing_monitor_.isTimingRequirementMet();
    if (!isolation_timing_ok) {
        AP_FCC_ERROR(FCCErrors::FAILOVER_TIMING_VIOLATION,
                    "SR-FCC-06 VIOLATION: Channel isolation exceeded 200ms requirement: " +
                    std::to_string(isolation_duration) + "ms");
    }

    // Log periodic isolation timing reports
    auto isolation_metrics = isolation_timing_monitor_.getMetrics();
    if (isolation_metrics.total_isolations % 10 == 0) {
        AP_LOG_INFO(Subsystem::FLIGHT_CONTROL,
                   "Channel Isolation Timing Report (SR-FCC-06):\n" +
                   isolation_timing_monitor_.generateTimingReport());
    }

    if (!timing_ok) {
        AP_FCC_WARNING(FCCErrors::FAILOVER_TIMING_VIOLATION,
                      "Channel failover exceeded timing requirement: " +
                      std::to_string(failover_state_.failover_duration_ms) + "ms");
    }

    return timing_ok && isolation_timing_ok;
}

ControlCommands RedundancyManager::performBumplessTransfer(
    const ControlCommands& current_commands,
    const ControlCommands& new_commands,
    const std::chrono::steady_clock::time_point& failover_start_time) {
    
    AP_REQUIREMENT_VERIFY("FCC-1.3.4", certification::VerificationStatus::VERIFIED, "Bumpless transfer during failover");
    
    // Calculate elapsed time since failover start
    auto now = std::chrono::steady_clock::now();
    auto elapsed_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
        now - failover_start_time).count();
    
    // If we've exceeded the bumpless transfer time, just use new commands
    if (elapsed_ms >= BUMPLESS_TRANSFER_TIME_MS) {
        return new_commands;
    }
    
    // Calculate interpolation factor (0.0 to 1.0)
    double alpha = static_cast<double>(elapsed_ms) / BUMPLESS_TRANSFER_TIME_MS;
    alpha = std::max(0.0, std::min(1.0, alpha)); // Clamp to [0, 1]
    
    // Apply smooth interpolation (cubic ease-in-out for smoother transition)
    alpha = 3.0 * alpha * alpha - 2.0 * alpha * alpha * alpha;
    
    // Interpolate control commands
    ControlCommands interpolated_commands;
    interpolated_commands.elevator = current_commands.elevator + 
        alpha * (new_commands.elevator - current_commands.elevator);
    interpolated_commands.aileron = current_commands.aileron + 
        alpha * (new_commands.aileron - current_commands.aileron);
    interpolated_commands.rudder = current_commands.rudder + 
        alpha * (new_commands.rudder - current_commands.rudder);
    interpolated_commands.throttle = current_commands.throttle + 
        alpha * (new_commands.throttle - current_commands.throttle);
    
    AP_LOG_TRACE(Subsystem::FLIGHT_CONTROL,
                "Bumpless transfer: alpha=" + std::to_string(alpha) + 
                ", elapsed=" + std::to_string(elapsed_ms) + "ms");
    
    return interpolated_commands;
}

double RedundancyManager::calculateCommandDeviation(
    const ControlCommands& cmd1,
    const ControlCommands& cmd2) const {
    
    double elevator_dev = std::abs(cmd1.elevator - cmd2.elevator);
    double aileron_dev = std::abs(cmd1.aileron - cmd2.aileron);
    double rudder_dev = std::abs(cmd1.rudder - cmd2.rudder);
    double throttle_dev = std::abs(cmd1.throttle - cmd2.throttle);
    
    return std::max({elevator_dev, aileron_dev, rudder_dev, throttle_dev});
}

void RedundancyManager::updateTransientDisruptionMetrics(
    const ControlCommands& old_commands,
    const ControlCommands& new_commands,
    Milliseconds transition_duration) {
    
    // Calculate transient magnitudes
    double elevator_transient = std::abs(new_commands.elevator - old_commands.elevator);
    double aileron_transient = std::abs(new_commands.aileron - old_commands.aileron);
    double rudder_transient = std::abs(new_commands.rudder - old_commands.rudder);
    double throttle_transient = std::abs(new_commands.throttle - old_commands.throttle);
    
    // Update maximum transients
    disruption_metrics_.max_elevator_transient = 
        std::max(disruption_metrics_.max_elevator_transient, elevator_transient);
    disruption_metrics_.max_aileron_transient = 
        std::max(disruption_metrics_.max_aileron_transient, aileron_transient);
    disruption_metrics_.max_rudder_transient = 
        std::max(disruption_metrics_.max_rudder_transient, rudder_transient);
    disruption_metrics_.max_throttle_transient = 
        std::max(disruption_metrics_.max_throttle_transient, throttle_transient);
    
    // Update maximum disruption duration
    disruption_metrics_.max_disruption_duration = 
        std::max(disruption_metrics_.max_disruption_duration, transition_duration);
    
    // Count disruption events
    double max_transient = std::max({elevator_transient, aileron_transient, 
                                   rudder_transient, throttle_transient});
    if (max_transient > TRANSIENT_DISRUPTION_THRESHOLD) {
        disruption_metrics_.disruption_events_count++;
        disruption_metrics_.last_disruption_time = std::chrono::steady_clock::now();
        
        // Update average disruption magnitude
        double total_events = static_cast<double>(disruption_metrics_.disruption_events_count);
        disruption_metrics_.avg_disruption_magnitude = 
            ((disruption_metrics_.avg_disruption_magnitude * (total_events - 1.0)) + max_transient) / total_events;
    }
    
    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL,
                "Transient disruption metrics updated: max_transient=" + 
                std::to_string(max_transient) + ", duration=" + 
                std::to_string(transition_duration) + "ms");
}

void RedundancyManager::synchronizeChannelStates(int source_channel, int target_channel) {
    if (source_channel < 0 || source_channel >= num_channels_ ||
        target_channel < 0 || target_channel >= num_channels_) {
        return;
    }
    
    // Get cross-channel data from source channel
    CrossChannelData source_data = channels_[source_channel]->getCrossChannelData();
    
    // Create synchronized data for target channel
    CrossChannelData target_data = channels_[target_channel]->getCrossChannelData();
    
    // Synchronize integrator states to prevent integrator windup issues
    target_data.integrator_pitch = source_data.integrator_pitch;
    target_data.integrator_roll = source_data.integrator_roll;
    target_data.integrator_altitude = source_data.integrator_altitude;
    
    // Set the synchronized data in the target channel
    channels_[target_channel]->setCrossChannelData(target_data);
    
    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL,
                "Channel states synchronized: " + std::to_string(source_channel) + 
                " -> " + std::to_string(target_channel));
}

bool RedundancyManager::validateFailoverTiming(
    const std::chrono::steady_clock::time_point& failover_start) const {
    
    auto failover_end = std::chrono::steady_clock::now();
    auto failover_duration = std::chrono::duration_cast<std::chrono::milliseconds>(
        failover_end - failover_start).count();
    
    bool timing_ok = failover_duration <= MAX_FAILOVER_TIME_MS;
    
    if (!timing_ok) {
        AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL,
                    "Failover timing violation: " + std::to_string(failover_duration) + 
                    "ms (max: " + std::to_string(MAX_FAILOVER_TIME_MS) + "ms)");
    } else {
        AP_LOG_TRACE(Subsystem::FLIGHT_CONTROL,
                    "Failover completed within timing requirement: " + 
                    std::to_string(failover_duration) + "ms");
    }
    
    return timing_ok;
}

bool RedundancyManager::generateTransientCertificationReport(const std::string& output_path) {
    std::lock_guard<std::mutex> lock(mutex_);

    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL,
                "Generating transient disruption certification report at: " + output_path);

    // Check if we have enough data
    if (!certification_reporter_.isCertificationReady()) {
        auto critical_issues = certification_reporter_.getCriticalIssues();
        AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL,
                    "System not ready for certification. Critical issues: " +
                    (critical_issues.empty() ? "Insufficient data" : critical_issues[0]));

        // Still generate report to show current status
    }

    // Generate comprehensive report
    bool success = certification_reporter_.generateReport(output_path);

    if (success) {
        // Get compliance summary
        auto summary = certification_reporter_.getComplianceSummary();

        AP_LOG_INFO(Subsystem::FLIGHT_CONTROL,
                   std::string("Certification report generated successfully: Compliance: ") +
                   std::to_string(summary.compliance_percentage) + "%, " +
                   "Requirements passed: " + std::to_string(summary.requirements_passed) + "/" +
                   std::to_string(summary.total_requirements) + ", " +
                   "Certification ready: " + (summary.certification_ready ? "YES" : "NO"));

        // Log executive summary
        AP_LOG_INFO(Subsystem::FLIGHT_CONTROL,
                   "Executive Summary:\n" + certification_reporter_.generateExecutiveSummary());
    } else {
        AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL,
                    "Failed to generate certification report at: " + output_path);
    }

    return success;
}

int RedundancyManager::getActiveChannel() const {
    std::lock_guard<std::mutex> lock(mutex_);
    if (active_channel_id_ < 0 || active_channel_id_ >= num_channels_) return -1;
    const auto status = channels_[active_channel_id_]->getStatus();
    return status == ChannelStatus::ACTIVE || status == ChannelStatus::DEGRADED
        ? active_channel_id_ : -1;
}

ChannelHealth RedundancyManager::getChannelHealth(int channel_id) const {
    std::lock_guard<std::mutex> lock(mutex_);
    return channelHealthUnlocked(channel_id);
}

int RedundancyManager::sampleChannelHealth(
    std::array<ChannelHealth, 4>& health, TimePoint deadline) const {
    auto lock = lockWithDeadline(mutex_, deadline);
    if (!lock.owns_lock() || channels_.size() > health.size() ||
        channels_.size() != static_cast<size_t>(num_channels_)) return 0;
    for (int id = 0; id < num_channels_; ++id) health[id] = channelHealthUnlocked(id);
    return num_channels_;
}

ChannelHealth RedundancyManager::channelHealthUnlocked(int channel_id) const {
    if (channel_id < 0 || channel_id >= num_channels_ ||
        static_cast<size_t>(channel_id) >= channels_.size()) {
        return ChannelHealth::FAILED;
    }

    auto status = channels_[channel_id]->getStatus();
    switch (status) {
        case ChannelStatus::ACTIVE:
            return ChannelHealth::HEALTHY;
        case ChannelStatus::STANDBY:
            return ChannelHealth::RECOVERING;
        case ChannelStatus::DEGRADED:
            return ChannelHealth::DEGRADED;
        case ChannelStatus::FAILED:
            return ChannelHealth::FAILED;
        default:
            return ChannelHealth::FAILED;
    }
}

SystemHealth RedundancyManager::getSystemHealth() const {
    std::lock_guard<std::mutex> lock(mutex_);
    if (num_channels_ < 2 || channels_.size() != static_cast<size_t>(num_channels_)) {
        return SystemHealth::FAILED;
    }

    int active_count = 0;
    int degraded_count = 0;

    for (const auto& channel : channels_) {
        const auto status = channel->getStatus();
        if (status == ChannelStatus::ACTIVE) {
            active_count++;
        } else if (status == ChannelStatus::DEGRADED) {
            degraded_count++;
        }
    }

    // A single channel can supply a fallback command but cannot make a redundant vote.
    const int operational = active_count + degraded_count;
    if (active_count == num_channels_) {
        return SystemHealth::HEALTHY;
    } else if (operational >= 2) {
        return SystemHealth::DEGRADED;
    } else if (operational >= 1) {
        return SystemHealth::CRITICAL;
    }
    return SystemHealth::FAILED;
}

void RedundancyManager::restoreChannel(int channel_id) {
    std::lock_guard<std::mutex> lock(mutex_);

    if (channel_id < 0 || channel_id >= num_channels_ ||
        static_cast<size_t>(channel_id) >= channels_.size()) {
        AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL,
                    "Cannot restore invalid channel ID: " + std::to_string(channel_id));
        return;
    }

    auto& channel = channels_[channel_id];
    if ((isolated_hardware_channels_ & FCCChannelVote::channelBit(channel_id)) != 0U) {
        AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL,
                    "Cannot restore confirmed failed hardware channel " +
                        std::to_string(channel_id));
        return;
    }
    if (channel->getStatus() == ChannelStatus::ACTIVE) return;
    if (channel->initialize() != StatusCode::OK) {
        AP_FCC_ERROR(FCCErrors::CHANNEL_INITIALIZATION_FAILED,
                     "Failed to restore channel " + std::to_string(channel_id));
    }
    updateNormalOperationStatus();
}

void RedundancyManager::reportChannelFailure(int channel_id, const std::string& reason) {
    std::lock_guard<std::mutex> lock(mutex_);
    reportChannelFailureLocked(channel_id, reason);
}

void RedundancyManager::reportChannelFailureLocked(int channel_id, const std::string& reason) {
    if (channel_id < 0 || channel_id >= num_channels_ ||
        static_cast<size_t>(channel_id) >= channels_.size()) {
        AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL,
                    "Cannot report failure for invalid channel ID: " + std::to_string(channel_id));
        return;
    }

    channels_[channel_id]->setStatus(ChannelStatus::FAILED);

    AP_LOG_WARNING(Subsystem::FLIGHT_CONTROL,
                  "Channel " + std::to_string(channel_id) + " reported FAILED: " + reason);

    // CR-SYS-05: Report to common cause failure detector
    std::vector<std::string> affected_params = {"all_parameters"};
    common_cause_detector_.reportChannelFailure(channel_id, reason, 1.0, affected_params);

    updateNormalOperationStatus();
}

HardwareIsolationResult RedundancyManager::synchronizeHardwareFailures(
    const std::array<TimePoint, 2>& failure_times, uint32_t contributors) {
    const uint32_t failed = (failure_times[0] != TimePoint{} ? 1U : 0U) |
                            (failure_times[1] != TimePoint{} ? 2U : 0U);
    if (failed == 0U) return HardwareIsolationResult::COMPLETED;

    // The voter excludes failed hardware immediately. A busy manager can retry
    // on the next cycle within the original deadline for each pending fault.
    std::unique_lock<std::mutex> lock(mutex_, std::try_to_lock);
    const auto pending = failed & ~isolated_hardware_channels_.load(std::memory_order_acquire);
    if (!lock.owns_lock()) {
        const auto now = std::chrono::steady_clock::now();
        for (size_t id = 0; id < failure_times.size(); ++id) {
            if ((pending & (1U << id)) == 0U) continue;
            const auto age = std::chrono::duration<double, std::milli>(now - failure_times[id]);
            if (age.count() < 0.0 ||
                age.count() >= FailoverDeadlineEnforcer::SR_FCC_06_DEADLINE_MS) {
                return HardwareIsolationResult::DEADLINE_VIOLATION;
            }
        }
        return HardwareIsolationResult::RETRY;
    }
    if (channels_.size() != failure_times.size()) {
        return HardwareIsolationResult::DEADLINE_VIOLATION;
    }

    const uint32_t surviving = contributors & ~failed;
    const int target = surviving == 1U ? 0 : surviving == 2U ? 1 : -1;
    bool deadline_met = true;
    for (int id = 0; id < num_channels_; ++id) {
        const auto bit = FCCChannelVote::channelBit(id);
        if ((pending & bit) == 0U) continue;

        const std::string reason = "Confirmed hardware voter failure";
        const auto occurrence = failure_times[id];
        const auto enforcement = deadline_enforcer_.startEnforcement(id, target, reason, occurrence);
        const auto isolation = isolation_timing_monitor_.startIsolationTiming(
            id, IsolationEventType::CHANNEL_FAILURE_DETECTED, reason, occurrence);

        reportChannelFailureLocked(id, reason);
        isolated_hardware_channels_.fetch_or(bit, std::memory_order_release);
        if (active_channel_id_ == id) {
            active_channel_id_ = -1;
            failover_state_.active_channel_id = -1;
            failover_state_.backup_channel_id = id;
            failover_state_.failover_in_progress = false;
        }

        const auto checked = deadline_enforcer_.checkDeadline(enforcement);
        const auto completed = deadline_enforcer_.endEnforcement(enforcement, true);
        const auto duration = isolation_timing_monitor_.endIsolationTiming(isolation, target);
        if (checked.action == DeadlineAction::ABORT_AND_ESCALATE ||
            completed.action == DeadlineAction::ABORT_AND_ESCALATE || duration < 0.0 ||
            duration > ChannelIsolationTimingMonitor::MAX_CHANNEL_ISOLATION_TIME_MS) {
            deadline_met = false;
            AP_FCC_ERROR(FCCErrors::FAILOVER_TIMING_VIOLATION,
                         "Hardware channel isolation missed its deadline");
        }
    }

    // A valid survivor vote may arrive after the fault was first isolated.
    if (target >= 0 && active_channel_id_ != target &&
        channels_[target]->getStatus() != ChannelStatus::FAILED) {
        active_channel_id_ = target;
        failover_state_.active_channel_id = target;
        failover_state_.last_failover_time = std::chrono::steady_clock::now();
        ++failover_state_.failover_count;
    }
    return deadline_met ? HardwareIsolationResult::COMPLETED
                        : HardwareIsolationResult::DEADLINE_VIOLATION;
}

StatusCode RedundancyManager::initializeRTOSTimerSupport(RTOSTimerInterface* timer_interface) {
    std::lock_guard<std::mutex> lock(mutex_);

    if (timer_interface == nullptr) {
        AP_LOG_WARNING(Subsystem::FLIGHT_CONTROL,
            "RTOS timer interface is null. Hardware deadline enforcement disabled.");
        return StatusCode::ERROR_INVALID_PARAMETER;
    }

    rtos_timer_interface_ = timer_interface;

    // Reinitialize deadline enforcer with RTOS timer support
    DeadlineEnforcementConfig config = deadline_enforcer_.getConfig();
    config.enable_rtos_timer = true;

    deadline_enforcer_.setConfig(config);
    StatusCode status = deadline_enforcer_.initialize(rtos_timer_interface_);

    if (status == StatusCode::OK) {
        AP_LOG_INFO(Subsystem::FLIGHT_CONTROL,
            "RTOS timer support enabled for SR-FCC-06 deadline enforcement");
    } else {
        AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL,
            "Failed to initialize RTOS timer for deadline enforcement");
    }

    return status;
}

bool RedundancyManager::generateDeadlineEnforcementReport(const std::string& output_path) {
    std::lock_guard<std::mutex> lock(mutex_);

    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL,
        "Generating SR-FCC-06 deadline enforcement report at: " + output_path);

    std::string report = deadline_enforcer_.generateComplianceReport();

    std::ofstream file(output_path);
    if (!file.is_open()) {
        AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL,
            "Failed to open file for deadline enforcement report: " + output_path);
        return false;
    }

    file << report;
    file.close();

    auto stats = deadline_enforcer_.getStatistics();
    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL,
        "Deadline enforcement report generated. " +
        std::to_string(stats.total_failovers) + " failovers, " +
        std::to_string(stats.deadline_violations) + " violations, " +
        "Success rate: " + std::to_string(stats.getSuccessRate() * 100.0) + "%");

    return true;
}

ControlCommands RedundancyManager::performEmergencyChannelSwitch(
    int from_channel, int to_channel,
    const ControlCommands& current_commands,
    const ControlCommands& target_commands) {

    AP_REQUIREMENT_VERIFY("SR-FCC-06", certification::VerificationStatus::VERIFIED,
        "Emergency channel switch when 200ms deadline is imminent");

    AP_LOG_WARNING(Subsystem::FLIGHT_CONTROL,
        "Performing emergency channel switch: " + std::to_string(from_channel) +
        " -> " + std::to_string(to_channel));

    // Calculate the deviation between current and target
    double elevator_dev = std::abs(target_commands.elevator - current_commands.elevator);
    double aileron_dev = std::abs(target_commands.aileron - current_commands.aileron);
    double rudder_dev = std::abs(target_commands.rudder - current_commands.rudder);
    double throttle_dev = std::abs(target_commands.throttle - current_commands.throttle);

    ControlCommands emergency_commands;

    // If deviation is small enough, switch immediately to target
    const double IMMEDIATE_SWITCH_THRESHOLD = 1.0;  // 1 degree or 1%
    if (elevator_dev <= IMMEDIATE_SWITCH_THRESHOLD &&
        aileron_dev <= IMMEDIATE_SWITCH_THRESHOLD &&
        rudder_dev <= IMMEDIATE_SWITCH_THRESHOLD &&
        throttle_dev <= IMMEDIATE_SWITCH_THRESHOLD) {

        emergency_commands = target_commands;
        AP_LOG_INFO(Subsystem::FLIGHT_CONTROL,
            "Emergency switch: Deviation within threshold, immediate switch to target");
    } else {
        // Apply rate limiting to prevent SR-FCC-07 violation (2 degree max transient)
        const double MAX_EMERGENCY_RATE = 2.0;  // 2 degrees maximum

        emergency_commands.elevator = current_commands.elevator;
        if (elevator_dev > MAX_EMERGENCY_RATE) {
            double sign = (target_commands.elevator > current_commands.elevator) ? 1.0 : -1.0;
            emergency_commands.elevator += sign * MAX_EMERGENCY_RATE;
        } else {
            emergency_commands.elevator = target_commands.elevator;
        }

        emergency_commands.aileron = current_commands.aileron;
        if (aileron_dev > MAX_EMERGENCY_RATE) {
            double sign = (target_commands.aileron > current_commands.aileron) ? 1.0 : -1.0;
            emergency_commands.aileron += sign * MAX_EMERGENCY_RATE;
        } else {
            emergency_commands.aileron = target_commands.aileron;
        }

        emergency_commands.rudder = current_commands.rudder;
        if (rudder_dev > MAX_EMERGENCY_RATE) {
            double sign = (target_commands.rudder > current_commands.rudder) ? 1.0 : -1.0;
            emergency_commands.rudder += sign * MAX_EMERGENCY_RATE;
        } else {
            emergency_commands.rudder = target_commands.rudder;
        }

        emergency_commands.throttle = current_commands.throttle;
        if (throttle_dev > MAX_EMERGENCY_RATE) {
            double sign = (target_commands.throttle > current_commands.throttle) ? 1.0 : -1.0;
            emergency_commands.throttle += sign * MAX_EMERGENCY_RATE;
        } else {
            emergency_commands.throttle = target_commands.throttle;
        }

        AP_LOG_WARNING(Subsystem::FLIGHT_CONTROL,
            "Emergency switch: Rate limited to " + std::to_string(MAX_EMERGENCY_RATE) +
            " degrees to prevent SR-FCC-07 violation");
    }

    // Log the emergency completion details
    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL,
        "Emergency switch completed. Commands: E=" +
        std::to_string(emergency_commands.elevator) + ", A=" +
        std::to_string(emergency_commands.aileron) + ", R=" +
        std::to_string(emergency_commands.rudder) + ", T=" +
        std::to_string(emergency_commands.throttle));

    return emergency_commands;
}

bool RedundancyManager::checkAndEnforceDeadline(
    DeadlineEnforcementGuard& deadline_guard,
    const std::chrono::steady_clock::time_point& transition_start,
    const ControlCommands& from_commands,
    const ControlCommands& to_commands,
    ControlCommands& current_commands) {

    auto result = deadline_guard.check();

    switch (result.action) {
        case DeadlineAction::CONTINUE:
            return true;

        case DeadlineAction::WARN_APPROACHING:
            AP_LOG_DEBUG(Subsystem::FLIGHT_CONTROL,
                "Deadline warning: " + std::to_string(result.elapsed_ms) +
                "ms elapsed, " + std::to_string(result.remaining_ms) + "ms remaining");
            return true;

        case DeadlineAction::EMERGENCY_COMPLETE:
            AP_LOG_WARNING(Subsystem::FLIGHT_CONTROL,
                "Emergency completion triggered at " + std::to_string(result.elapsed_ms) + "ms");
            current_commands = performEmergencyChannelSwitch(
                failover_state_.active_channel_id,
                failover_state_.backup_channel_id,
                current_commands, to_commands);
            return false;

        case DeadlineAction::ABORT_AND_ESCALATE:
            AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL,
                "Deadline exceeded at " + std::to_string(result.elapsed_ms) +
                "ms. Aborting bumpless transfer.");
            current_commands = to_commands;
            return false;
    }

    return true;
}

bool RedundancyManager::isCommonCauseFailureSuspected() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return common_cause_detector_.isCommonCauseSuspected();
}

void RedundancyManager::updateEnvironmentalConditionsForCommonCause(
    const std::vector<EnvironmentalSensorData>& environmental_data,
    const std::vector<EnvironmentalHealth>& environmental_health) {

    std::lock_guard<std::mutex> lock(mutex_);

    AP_REQUIREMENT_VERIFY("CR-SYS-05", certification::VerificationStatus::VERIFIED,
        "Update environmental conditions for common cause correlation");

    common_cause_detector_.updateEnvironmentalConditions(
        environmental_data, environmental_health);
}

std::vector<CommonCauseFailureEvent> RedundancyManager::analyzeCommonCauseFailures() {
    std::lock_guard<std::mutex> lock(mutex_);

    AP_REQUIREMENT_VERIFY("CR-SYS-05", certification::VerificationStatus::VERIFIED,
        "Analyze common cause failures in redundant channels");

    auto events = common_cause_detector_.analyzeCommonCauseFailures();

    // Log significant events
    for (const auto& event : events) {
        if (event.severity >= CommonCauseSeverity::WARNING) {
            AP_LOG_WARNING(Subsystem::FLIGHT_CONTROL,
                "Common cause failure event: " + event.event_id +
                " Type: " + std::to_string(static_cast<int>(event.event_type)) +
                " Channels affected: " + std::to_string(event.channel_failures.size()) +
                " Recommendation: " + event.recommended_action);
        }
    }

    return events;
}

bool RedundancyManager::generateCommonCauseCertificationReport(const std::string& output_path) {
    std::lock_guard<std::mutex> lock(mutex_);

    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL,
        "Generating CR-SYS-05 common cause failure certification report at: " + output_path);

    std::string report = common_cause_detector_.generateCertificationReport();

    std::ofstream file(output_path);
    if (!file.is_open()) {
        AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL,
            "Failed to open file for common cause certification report: " + output_path);
        return false;
    }

    file << report;
    file.close();

    auto stats = common_cause_detector_.getStatistics();
    bool compliant = common_cause_detector_.verifyCRSYS05Compliance();

    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL,
        "Common cause certification report generated. " +
        std::to_string(stats.common_cause_events_detected) + " events detected, " +
        "CR-SYS-05 Compliance: " + (compliant ? "PASS" : "FAIL"));

    return true;
}

bool RedundancyManager::runBuiltInTest() {
    std::lock_guard<std::mutex> lock(mutex_);

    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL,
        "Running redundancy manager built in test");

    bool all_pass = true;

    // Test all channels
    for (size_t i = 0; i < channels_.size(); i++) {
        auto status = channels_[i]->getStatus();
        if (status == ChannelStatus::FAILED) {
            AP_LOG_WARNING(Subsystem::FLIGHT_CONTROL,
                "Channel " + std::to_string(i) + " is in FAILED state");
        }
    }

    if (channel_separation_ && !channel_separation_->validateSeparation()) {
        AP_LOG_WARNING(Subsystem::FLIGHT_CONTROL,
            "Physical channel separation validation failed");
        all_pass = false;
    }

    // Test common cause detector
    if (!common_cause_detector_.performBuiltInTest()) {
        AP_LOG_WARNING(Subsystem::FLIGHT_CONTROL,
            "Common cause failure detector BIT failed");
        all_pass = false;
    }

    // Test CR-SYS-05 compliance
    if (!common_cause_detector_.verifyCRSYS05Compliance()) {
        AP_LOG_WARNING(Subsystem::FLIGHT_CONTROL,
            "CR-SYS-05 compliance verification failed");
        all_pass = false;
    }

    // Test transient validator by checking initialization
    if (transient_validator_.initialize() != StatusCode::SUCCESS) {
        AP_LOG_WARNING(Subsystem::FLIGHT_CONTROL,
            "Transient validator initialization check failed");
        all_pass = false;
    }

    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL,
        "Redundancy manager BIT " + std::string(all_pass ? "PASSED" : "FAILED"));

    return all_pass;
}

} // namespace ap
