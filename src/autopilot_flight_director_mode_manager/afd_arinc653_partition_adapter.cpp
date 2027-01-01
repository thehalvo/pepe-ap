#include "afd_arinc653_partition_adapter.h"
#include "certification.h"
#include <cstddef>
#include <iostream>
#include <sstream>
#include <iomanip>
#include <algorithm>
#include <numeric>
#include <optional>

namespace ap {
namespace {

thread_local const AFD_ARINC653_PartitionAdapter* active_partition_adapter = nullptr;
thread_local AFDPartitionType active_partition_type = AFDPartitionType::MODE_MANAGEMENT;

}

AFD_ARINC653_PartitionAdapter::AFD_ARINC653_PartitionAdapter(AutopilotFlightDirector& afd)
    : afd_(afd)
    , initialized_(false)
    , message_sequence_counter_(1) {

    // Initialize configuration with defaults
    config_.enable_arinc653_mode = false;
    config_.enable_temporal_partitioning = true;
    config_.enable_spatial_partitioning = true;
    config_.enable_health_monitoring = true;
    config_.major_frame_duration = std::chrono::milliseconds(100);
    config_.mode_management_budget = std::chrono::milliseconds(20);
    config_.flight_director_budget = std::chrono::milliseconds(20);
    config_.annunciation_budget = std::chrono::milliseconds(10);
    config_.max_consecutive_deadline_misses = 3;
    config_.message_validity_ms = 100;
}

AFD_ARINC653_PartitionAdapter::~AFD_ARINC653_PartitionAdapter() {
    if (initialized_) {
        shutdown();
    }
}

StatusCode AFD_ARINC653_PartitionAdapter::initialize(const Configuration& config) {
    AP_REQUIREMENT_TRACE("SR-AFDM-02", "ARINC 653 partition adapter initialization implements spatial and temporal partitioning per DO-178C to prevent unauthorized interference from lower criticality functions");

    std::lock_guard<std::mutex> lock(adapter_mutex_);

    if (initialized_) {
        return StatusCode::ERROR_ALREADY_EXISTS;
    }
    if (active_executions_ != 0U) {
        return StatusCode::ERROR_INVALID_STATE;
    }

    config_ = config;
    shutting_down_ = false;

    if (!config_.enable_arinc653_mode) {
        // ARINC 653 mode disabled, operate in standalone mode
        std::cout << "AFD ARINC 653 mode disabled, using standalone partitioning" << std::endl;
        initialized_ = true;
        return StatusCode::OK;
    }

    std::cout << "Initializing AFD ARINC 653 Partition Adapter..." << std::endl;

    partition_manager_ = std::make_unique<autopilot::arinc653::PartitionManager>();
    autopilot::arinc653::PartitionSchedule schedule;
    schedule.major_frame_duration = config_.major_frame_duration;
    schedule.schedule_windows = {
        {0U, std::chrono::microseconds::zero(), config_.mode_management_budget, true},
        {1U, config_.mode_management_budget, config_.flight_director_budget, true},
        {2U, config_.mode_management_budget + config_.flight_director_budget,
         config_.annunciation_budget, true},
        {3U, config_.mode_management_budget + config_.flight_director_budget +
                 config_.annunciation_budget,
         std::chrono::milliseconds(15), true},
        {4U, config_.mode_management_budget + config_.flight_director_budget +
                 config_.annunciation_budget + std::chrono::milliseconds(15),
         std::chrono::milliseconds(5), true}
    };
    if (partition_manager_->initialize(schedule) != autopilot::arinc653::ErrorCode::NO_ERROR) {
        partition_manager_.reset();
        std::cerr << "Failed to initialize the APEX partition manager" << std::endl;
        return StatusCode::NOT_INITIALIZED;
    }

    // Create AFD-specific partitions
    StatusCode result = createPartitions();
    if (result != StatusCode::OK) {
        std::cerr << "Failed to create AFD partitions" << std::endl;
        return result;
    }

    // Create communication ports
    result = createCommunicationPorts();
    if (result != StatusCode::OK) {
        std::cerr << "Failed to create communication ports" << std::endl;
        return result;
    }

    // Setup partition schedule
    result = setupPartitionSchedule();
    if (result != StatusCode::OK) {
        std::cerr << "Failed to setup partition schedule" << std::endl;
        return result;
    }

    // Start partitions
    result = startPartitions();
    if (result != StatusCode::OK) {
        std::cerr << "Failed to start partitions" << std::endl;
        return result;
    }

    // Initialize certification data
    certification_data_.arinc653_mode_enabled = true;
    certification_data_.initialization_time = std::chrono::steady_clock::now();
    logCertificationEvent("ARINC 653 partition adapter initialized successfully");

    initialized_ = true;
    arinc653_mode_enabled_.store(config_.enable_arinc653_mode, std::memory_order_release);
    std::cout << "AFD ARINC 653 Partition Adapter initialized successfully" << std::endl;

    return StatusCode::OK;
}

StatusCode AFD_ARINC653_PartitionAdapter::shutdown() {
    if (active_partition_adapter == this) {
        return StatusCode::ERROR_INVALID_STATE;
    }
    std::unique_lock<std::mutex> lock(adapter_mutex_);

    if (!initialized_) {
        return StatusCode::ERROR_NOT_INITIALIZED;
    }

    shutting_down_ = true;
    arinc653_mode_enabled_.store(false, std::memory_order_release);
    executions_finished_.wait(lock, [this] { return active_executions_ == 0U; });
    std::cout << "Shutting down AFD ARINC 653 Partition Adapter..." << std::endl;

    if (partition_manager_) {
        for (const auto& partition : partition_map_) {
            partition_manager_->stop_partition(partition.second);
        }
        partition_manager_.reset();
    }

    partition_map_.clear();
    port_handles_.clear();
    partition_health_.clear();
    active_contexts_.clear();

    logCertificationEvent("ARINC 653 partition adapter shutdown");

    initialized_ = false;
    return StatusCode::OK;
}

bool AFD_ARINC653_PartitionAdapter::isARINC653ModeEnabled() const {
    return arinc653_mode_enabled_.load(std::memory_order_acquire);
}

StatusCode AFD_ARINC653_PartitionAdapter::executePartitioned(
    AFDPartitionType partition_type,
    const std::function<StatusCode()>& callback) {
    AP_REQUIREMENT_TRACE(
        "DR-AFDM-03",
        "Scheduled director work executes only when its APEX partition is initialized and normal");

    if (!callback) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }

    if (active_partition_adapter == this && active_partition_type == partition_type) {
        return callback();
    }

    std::unique_lock<std::mutex> lock(adapter_mutex_);
    if (!initialized_ || shutting_down_) return StatusCode::ERROR_NOT_INITIALIZED;
    if (!config_.enable_arinc653_mode) {
        ++active_executions_;
        lock.unlock();
        const auto finish_execution = [this](void*) {
            std::lock_guard<std::mutex> finish_lock(adapter_mutex_);
            if (active_executions_ > 0U) --active_executions_;
            if (active_executions_ == 0U) executions_finished_.notify_all();
        };
        std::unique_ptr<void, decltype(finish_execution)>
            execution_guard(this, finish_execution);
        const auto* previous_adapter = active_partition_adapter;
        const auto previous_type = active_partition_type;
        active_partition_adapter = this;
        active_partition_type = partition_type;
        StatusCode result = StatusCode::ERROR_GENERAL;
        try {
            result = callback();
        } catch (...) {
            result = StatusCode::ERROR_GENERAL;
        }
        active_partition_adapter = previous_adapter;
        active_partition_type = previous_type;
        return result;
    }
    if (!partition_manager_) return StatusCode::ERROR_NOT_INITIALIZED;

    auto apex = getAPEXInterface(partition_type);
    const auto partition_id = mapAFDToARINCPartition(partition_type);
    if (!apex || partition_id == UINT32_MAX) {
        return StatusCode::ERROR_NOT_FOUND;
    }

    const auto index = static_cast<std::size_t>(
        static_cast<uint32_t>(partition_type) - 1U);
    if (index >= partition_execution_mutexes_.size()) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }

    const auto health = partition_health_.find(partition_type);
    if (health == partition_health_.end() || !health->second.is_healthy) {
        return StatusCode::ERROR_INVALID_STATE;
    }

    auto* execution_mutex = &partition_execution_mutexes_[index];
    ++active_executions_;
    lock.unlock();

    const auto finish_execution = [this](void*) {
        std::lock_guard<std::mutex> finish_lock(adapter_mutex_);
        if (active_executions_ > 0U) --active_executions_;
        if (active_executions_ == 0U) executions_finished_.notify_all();
    };
    std::unique_ptr<void, decltype(finish_execution)>
        execution_guard(this, finish_execution);

    std::unique_lock<std::mutex> partition_lock(*execution_mutex);
    const auto partition_available = [this, partition_type, apex](
        autopilot::arinc653::PartitionAttributes& status) {
        std::lock_guard<std::mutex> state_lock(adapter_mutex_);
        if (!initialized_ || shutting_down_ || !partition_manager_) return false;
        const auto it = partition_health_.find(partition_type);
        return it != partition_health_.end() && it->second.is_healthy &&
            apex->GET_PARTITION_STATUS(status) ==
                autopilot::arinc653::ErrorCode::NO_ERROR &&
            status.operating_mode ==
                autopilot::arinc653::PartitionOperatingMode::NORMAL;
    };

    autopilot::arinc653::PartitionAttributes partition_status;
    if (!partition_available(partition_status)) {
        return StatusCode::ERROR_INVALID_STATE;
    }

    const auto execution_started = std::chrono::steady_clock::now();
    const auto thread_id = std::this_thread::get_id();
    {
        std::lock_guard<std::mutex> context_lock(context_mutex_);
        ARINC653ExecutionContext context;
        context.partition_type = partition_type;
        context.arinc_partition_id = partition_id;
        context.process_id = 0U;
        context.budget_remaining = partition_status.duration;
        context.operating_mode = partition_status.operating_mode;
        context.is_active = true;
        context.activation_time = execution_started;
        active_contexts_[thread_id].push_back(context);
    }

    const auto* previous_adapter = active_partition_adapter;
    const auto previous_type = active_partition_type;
    active_partition_adapter = this;
    active_partition_type = partition_type;

    StatusCode result = StatusCode::ERROR_GENERAL;
    bool callback_failed = false;
    try {
        result = callback();
    } catch (...) {
        callback_failed = true;
        result = StatusCode::ERROR_GENERAL;
    }
    active_partition_adapter = previous_adapter;
    active_partition_type = previous_type;

    const auto execution_finished = std::chrono::steady_clock::now();
    const auto execution_time = std::chrono::duration_cast<autopilot::arinc653::SystemTime>(
        execution_finished - execution_started);

    if (apex->GET_PARTITION_STATUS(partition_status) !=
            autopilot::arinc653::ErrorCode::NO_ERROR ||
        partition_status.operating_mode !=
            autopilot::arinc653::PartitionOperatingMode::NORMAL) {
        callback_failed = true;
        result = StatusCode::ERROR_INVALID_STATE;
    }

    {
        std::lock_guard<std::mutex> context_lock(context_mutex_);
        const auto context = active_contexts_.find(thread_id);
        if (context != active_contexts_.end()) {
            if (!context->second.empty()) context->second.pop_back();
            if (context->second.empty()) active_contexts_.erase(context);
        }
    }

    std::optional<AFDPartitionHealthStatus> snapshot;
    std::function<void(AFDPartitionType, const AFDPartitionHealthStatus&)> observer;
    bool healthy = false;
    {
        std::lock_guard<std::mutex> state_lock(adapter_mutex_);
        updatePartitionHealth(partition_type, execution_time,
                              partition_status.duration, callback_failed);
        const auto status = partition_health_.find(partition_type);
        healthy = status != partition_health_.end() && status->second.is_healthy;
        observer = health_callback_;
        if (observer && status != partition_health_.end()) snapshot = status->second;
    }
    {
        std::lock_guard<std::mutex> certification_lock(certification_mutex_);
        certification_data_.total_partition_switches++;
    }

    if (execution_time > partition_status.duration && result == StatusCode::OK) {
        result = StatusCode::ERROR_TIMING_VIOLATION;
    }

    partition_lock.unlock();
    if (!healthy) {
        handlePartitionFault(partition_type, 0x100);
        result = StatusCode::ERROR_INVALID_STATE;
    }
    // Observers may query the adapter while handling the notification.
    if (observer) {
        try {
            observer(partition_type, *snapshot);
        } catch (...) {
            if (result == StatusCode::OK) result = StatusCode::ERROR_GENERAL;
        }
    }
    return result;
}

StatusCode AFD_ARINC653_PartitionAdapter::createPartitions() {
    AP_REQUIREMENT_TRACE("SR-AFDM-02", "Partition creation establishes DAL based isolation boundaries with defined memory sizes and timing budgets per DO-178C partitioning requirements");

    // Define AFD partition configurations
    struct PartitionDef {
        AFDPartitionType type;
        std::string name;
        autopilot::arinc653::SystemTime period;
        autopilot::arinc653::SystemTime duration;
        size_t memory_size;
    };

    std::vector<PartitionDef> partitions = {
        {AFDPartitionType::MODE_MANAGEMENT,
         "AFD_MODE_MGMT",
         std::chrono::milliseconds(50),
         config_.mode_management_budget,
         256 * 1024},

        {AFDPartitionType::FLIGHT_DIRECTOR_GUIDANCE,
         "AFD_FD_GUIDANCE",
         std::chrono::milliseconds(20),
         config_.flight_director_budget,
         256 * 1024},

        {AFDPartitionType::ANNUNCIATION,
         "AFD_ANNUNCIATION",
         std::chrono::milliseconds(100),
         config_.annunciation_budget,
         128 * 1024},

        {AFDPartitionType::FMS_INTERFACE,
         "AFD_FMS_IFACE",
         std::chrono::milliseconds(100),
         std::chrono::milliseconds(15),
         128 * 1024},

        {AFDPartitionType::PILOT_INPUT,
         "AFD_PILOT_INPUT",
         std::chrono::milliseconds(20),
         std::chrono::milliseconds(5),
         64 * 1024}
    };

    for (const auto& def : partitions) {
        // Create ARINC 653 partition attributes
        autopilot::arinc653::PartitionAttributes attrs;
        attrs.name = def.name;
        attrs.period = def.period;
        attrs.duration = def.duration;
        attrs.identifier = static_cast<uint32_t>(def.type);
        attrs.lock_level = false;
        attrs.operating_mode = autopilot::arinc653::PartitionOperatingMode::IDLE;
        attrs.start_condition = autopilot::arinc653::PartitionStartCondition::NORMAL_START;

        autopilot::arinc653::MemoryRequirements memory_requirements;
        memory_requirements.code_size = def.memory_size / 2;
        memory_requirements.data_size = def.memory_size / 4;
        memory_requirements.stack_size = def.memory_size / 8;
        memory_requirements.heap_size = def.memory_size / 8;
        memory_requirements.memory_protection_key = static_cast<uint32_t>(def.type) << 16;
        autopilot::arinc653::PartitionId arinc_id = 0U;
        if (!partition_manager_ ||
            partition_manager_->create_partition(attrs, memory_requirements, arinc_id) !=
                autopilot::arinc653::ErrorCode::NO_ERROR) {
            std::cerr << "Failed to create partition: " << def.name << std::endl;
            return StatusCode::NOT_INITIALIZED;
        }

        partition_map_[def.type] = arinc_id;

        // Initialize health status
        AFDPartitionHealthStatus health;
        health.partition_type = def.type;
        health.is_healthy = true;
        health.consecutive_deadline_misses = 0;
        health.consecutive_budget_overruns = 0;
        health.last_execution = std::chrono::steady_clock::now();
        health.status_message = "Initialized";
        partition_health_[def.type] = health;

        std::cout << "Created AFD partition: " << def.name << std::endl;
    }

    return StatusCode::OK;
}

StatusCode AFD_ARINC653_PartitionAdapter::createCommunicationPorts() {
    // Mode Management partition ports
    PortHandles mode_mgmt_ports;

    // Get APEX interface for mode management partition
    auto apex = getAPEXInterface(AFDPartitionType::MODE_MANAGEMENT);
    if (!apex) {
        std::cerr << "Failed to get APEX interface for MODE_MANAGEMENT partition" << std::endl;
        return StatusCode::ERROR_NOT_FOUND;
    }

    // Create queuing port for mode commands
    autopilot::arinc653::QueuingPortAttributes qport_attrs;
    qport_attrs.name = "MODE_CMD_PORT";
    qport_attrs.max_message_size = sizeof(ModeCommandMessage);
    qport_attrs.max_nb_messages = 10;
    qport_attrs.direction = autopilot::arinc653::PortDirection::DESTINATION;
    qport_attrs.discipline = autopilot::arinc653::QueuingDiscipline::FIFO;

    auto result = apex->CREATE_QUEUING_PORT(qport_attrs, mode_mgmt_ports.mode_command_port);
    if (result != autopilot::arinc653::ErrorCode::NO_ERROR) {
        std::cerr << "Failed to create mode command queuing port" << std::endl;
        return StatusCode::NOT_INITIALIZED;
    }

    // Create sampling port for mode status (broadcast)
    autopilot::arinc653::SamplingPortAttributes sport_attrs;
    sport_attrs.name = "MODE_STATUS_PORT";
    sport_attrs.max_message_size = sizeof(AFDModeStatusMessage);
    sport_attrs.direction = autopilot::arinc653::PortDirection::SOURCE;
    sport_attrs.refresh_period = std::chrono::milliseconds(50);
    sport_attrs.validity_duration = std::chrono::milliseconds(config_.message_validity_ms);

    result = apex->CREATE_SAMPLING_PORT(sport_attrs, mode_mgmt_ports.mode_status_port);
    if (result != autopilot::arinc653::ErrorCode::NO_ERROR) {
        std::cerr << "Failed to create mode status sampling port" << std::endl;
        return StatusCode::NOT_INITIALIZED;
    }

    port_handles_[AFDPartitionType::MODE_MANAGEMENT] = mode_mgmt_ports;

    // Flight Director partition ports
    PortHandles fd_ports;
    auto fd_apex = getAPEXInterface(AFDPartitionType::FLIGHT_DIRECTOR_GUIDANCE);
    if (fd_apex) {
        // Create sampling port for aircraft state input
        sport_attrs.name = "AIRCRAFT_STATE_PORT";
        sport_attrs.max_message_size = sizeof(AircraftStateMessage);
        sport_attrs.direction = autopilot::arinc653::PortDirection::DESTINATION;
        sport_attrs.refresh_period = std::chrono::milliseconds(20);
        sport_attrs.validity_duration = std::chrono::milliseconds(50);

        result = fd_apex->CREATE_SAMPLING_PORT(sport_attrs, fd_ports.aircraft_state_port);
        if (result != autopilot::arinc653::ErrorCode::NO_ERROR) {
            std::cerr << "Failed to create aircraft state sampling port" << std::endl;
            return StatusCode::NOT_INITIALIZED;
        }

        // Create sampling port for guidance commands output
        sport_attrs.name = "GUIDANCE_CMD_PORT";
        sport_attrs.max_message_size = sizeof(ControlCommands);
        sport_attrs.direction = autopilot::arinc653::PortDirection::SOURCE;
        sport_attrs.refresh_period = std::chrono::milliseconds(20);
        sport_attrs.validity_duration = std::chrono::milliseconds(40);

        result = fd_apex->CREATE_SAMPLING_PORT(sport_attrs, fd_ports.guidance_command_port);
        if (result != autopilot::arinc653::ErrorCode::NO_ERROR) {
            std::cerr << "Failed to create guidance command sampling port" << std::endl;
            return StatusCode::NOT_INITIALIZED;
        }

        port_handles_[AFDPartitionType::FLIGHT_DIRECTOR_GUIDANCE] = fd_ports;
    }

    std::cout << "Created ARINC 653 communication ports for AFD partitions" << std::endl;
    return StatusCode::OK;
}

StatusCode AFD_ARINC653_PartitionAdapter::setupPartitionSchedule() {
    if (!partition_manager_ || partition_map_.size() != 5U) {
        return StatusCode::ERROR_NOT_INITIALIZED;
    }

    std::cout << "AFD partition schedule configured with major frame: "
              << config_.major_frame_duration.count() << " us" << std::endl;

    return StatusCode::OK;
}

StatusCode AFD_ARINC653_PartitionAdapter::startPartitions() {
    // Start all AFD partitions
    for (const auto& [type, arinc_id] : partition_map_) {
        if (!partition_manager_ ||
            partition_manager_->start_partition(arinc_id) !=
                autopilot::arinc653::ErrorCode::NO_ERROR) {
            std::cerr << "Failed to start partition type: "
                      << static_cast<uint32_t>(type) << std::endl;
            return StatusCode::NOT_INITIALIZED;
        }

        auto apex = getAPEXInterface(type);
        autopilot::arinc653::PartitionAttributes status;
        if (!apex || apex->GET_PARTITION_STATUS(status) !=
                         autopilot::arinc653::ErrorCode::NO_ERROR ||
            status.operating_mode != autopilot::arinc653::PartitionOperatingMode::NORMAL) {
            std::cerr << "Partition did not enter normal mode: "
                      << static_cast<uint32_t>(type) << std::endl;
            return StatusCode::NOT_INITIALIZED;
        }
    }

    std::cout << "All AFD partitions started successfully" << std::endl;
    return StatusCode::OK;
}

// Partition-Aware Execution APIs

StatusCode AFD_ARINC653_PartitionAdapter::executeModeEngagementPartitioned(AutopilotMode mode) {
    AP_REQUIREMENT_TRACE("SR-AFDM-02", "Mode engagement uses the mode management partition");
    return executePartitioned(AFDPartitionType::MODE_MANAGEMENT,
                              [this, mode] { return afd_.engageMode(mode); });
}

StatusCode AFD_ARINC653_PartitionAdapter::executeModeTransitionPartitioned(
    AutopilotMode from_mode, AutopilotMode to_mode) {
    return executePartitioned(AFDPartitionType::MODE_MANAGEMENT, [this, to_mode] {
        const auto result = afd_.engageMode(to_mode);
        if (result != StatusCode::OK || !isARINC653ModeEnabled()) return result;
        return publishCockpitModeStatus(afd_.getCockpitState());
    });
}

StatusCode AFD_ARINC653_PartitionAdapter::publishCockpitModeStatus(const AutopilotState& state) {
    AFDModeStatusMessage status_msg{};
    status_msg.current_mode = state.current_mode;
    status_msg.active_lateral_mode = state.lateral_mode;
    status_msg.active_vertical_mode = state.vertical_mode;
    status_msg.armed_lateral_mode = state.armed_lateral_mode;
    status_msg.armed_vertical_mode = state.armed_vertical_mode;
    status_msg.armed_mode = state.armed_lateral_mode != AutopilotMode::NONE
        ? state.armed_lateral_mode
        : state.armed_vertical_mode;
    status_msg.current_phase = state.current_flight_phase;
    status_msg.autopilot_engaged = state.engaged;
    status_msg.flight_director_active = state.fd_active;
    status_msg.mode_transition_in_progress = state.mode_transition_in_progress;
    if (state.mode_status_valid) {
        status_msg.last_update = state.mode_status_timestamp != TimePoint{}
            ? state.mode_status_timestamp : std::chrono::steady_clock::now();
    }
    status_msg.sequence_number = message_sequence_counter_++;
    status_msg.checksum = calculateMessageChecksum(&status_msg, offsetof(AFDModeStatusMessage, checksum));
    return writeModeStatus(status_msg);
}

StatusCode AFD_ARINC653_PartitionAdapter::executePilotOverridePartitioned(
    const ControlCommands& pilot_input, const AircraftState& aircraft_state) {
    return executePartitioned(AFDPartitionType::PILOT_INPUT, [&] {
        return afd_.processAdvancedPilotOverride(pilot_input, aircraft_state);
    });
}

StatusCode AFD_ARINC653_PartitionAdapter::executeFlightDirectorGuidancePartitioned(
    const AircraftState& aircraft_state, ControlCommands& guidance_output) {
    guidance_output = {};
    return executePartitioned(AFDPartitionType::FLIGHT_DIRECTOR_GUIDANCE, [&] {
        guidance_output = afd_.generateControlCommands(aircraft_state, ControlCommands{});
        if (!isARINC653ModeEnabled()) return StatusCode::OK;
        auto* apex = getAPEXInterface(AFDPartitionType::FLIGHT_DIRECTOR_GUIDANCE);
        const auto ports = port_handles_.find(AFDPartitionType::FLIGHT_DIRECTOR_GUIDANCE);
        if (!apex || ports == port_handles_.end()) return StatusCode::ERROR_NOT_FOUND;
        const auto result = apex->WRITE_SAMPLING_MESSAGE(
            ports->second.guidance_command_port, &guidance_output, sizeof(ControlCommands));
        return result == autopilot::arinc653::ErrorCode::NO_ERROR
            ? StatusCode::OK : StatusCode::ERROR_GENERAL;
    });
}

StatusCode AFD_ARINC653_PartitionAdapter::executeAnnunciationPartitioned(
    AutopilotMode mode, bool active, bool armed) {
    return executePartitioned(AFDPartitionType::ANNUNCIATION, [&] {
        return afd_.getAnnunciationManager().requestModeAnnunciation(mode, active, armed);
    });
}

// Inter-Partition Communication APIs

StatusCode AFD_ARINC653_PartitionAdapter::sendModeCommand(
    const ModeCommandMessage& command, autopilot::arinc653::SystemTime timeout) {

    if (!isARINC653ModeEnabled()) {
        // Direct execution without partition communication
        return afd_.engageMode(command.requested_mode);
    }

    auto apex = getAPEXInterface(AFDPartitionType::MODE_MANAGEMENT);
    if (!apex) {
        return StatusCode::ERROR_NOT_FOUND;
    }

    auto it = port_handles_.find(AFDPartitionType::MODE_MANAGEMENT);
    if (it == port_handles_.end()) {
        return StatusCode::ERROR_NOT_FOUND;
    }

    // Add checksum to message
    ModeCommandMessage msg = command;
    msg.sequence_number = message_sequence_counter_++;
    msg.timestamp = std::chrono::steady_clock::now();
    msg.checksum = calculateMessageChecksum(&msg, sizeof(msg) - sizeof(uint32_t));

    auto result = apex->SEND_QUEUING_MESSAGE(
        it->second.mode_command_port,
        &msg,
        sizeof(ModeCommandMessage),
        timeout);

    if (result == autopilot::arinc653::ErrorCode::NO_ERROR) {
        std::lock_guard<std::mutex> cert_lock(certification_mutex_);
        certification_data_.inter_partition_messages_sent++;
        return StatusCode::OK;
    }

    return StatusCode::ERROR_GENERAL;
}

StatusCode AFD_ARINC653_PartitionAdapter::receiveModeCommand(
    ModeCommandMessage& command, autopilot::arinc653::SystemTime timeout) {

    if (!isARINC653ModeEnabled()) {
        return StatusCode::ERROR_TIMEOUT;
    }

    auto apex = getAPEXInterface(AFDPartitionType::MODE_MANAGEMENT);
    if (!apex) {
        return StatusCode::ERROR_NOT_FOUND;
    }

    auto it = port_handles_.find(AFDPartitionType::MODE_MANAGEMENT);
    if (it == port_handles_.end()) {
        return StatusCode::ERROR_NOT_FOUND;
    }

    size_t length = sizeof(ModeCommandMessage);
    auto result = apex->RECEIVE_QUEUING_MESSAGE(
        it->second.mode_command_port,
        &command,
        length,
        timeout);

    if (result == autopilot::arinc653::ErrorCode::NO_ERROR) {
        // Verify checksum
        uint32_t expected_checksum = command.checksum;
        uint32_t calculated_checksum = calculateMessageChecksum(&command, sizeof(command) - sizeof(uint32_t));

        if (calculated_checksum != expected_checksum) {
            std::lock_guard<std::mutex> cert_lock(certification_mutex_);
            certification_data_.message_integrity_failures++;
            return StatusCode::ERROR_CHECKSUM_MISMATCH;
        }

        std::lock_guard<std::mutex> cert_lock(certification_mutex_);
        certification_data_.inter_partition_messages_received++;
        return StatusCode::OK;
    }

    if (result == autopilot::arinc653::ErrorCode::TIMED_OUT) {
        return StatusCode::ERROR_TIMEOUT;
    }

    return StatusCode::ERROR_GENERAL;
}

StatusCode AFD_ARINC653_PartitionAdapter::writeModeStatus(const AFDModeStatusMessage& status) {
    if (!isARINC653ModeEnabled()) {
        return StatusCode::OK;
    }

    auto apex = getAPEXInterface(AFDPartitionType::MODE_MANAGEMENT);
    if (!apex) {
        return StatusCode::ERROR_NOT_FOUND;
    }

    auto it = port_handles_.find(AFDPartitionType::MODE_MANAGEMENT);
    if (it == port_handles_.end()) {
        return StatusCode::ERROR_NOT_FOUND;
    }

    auto result = apex->WRITE_SAMPLING_MESSAGE(
        it->second.mode_status_port,
        &status,
        sizeof(AFDModeStatusMessage));

    if (result == autopilot::arinc653::ErrorCode::NO_ERROR) {
        std::lock_guard<std::mutex> cert_lock(certification_mutex_);
        certification_data_.inter_partition_messages_sent++;
        return StatusCode::OK;
    }

    return StatusCode::ERROR_GENERAL;
}

StatusCode AFD_ARINC653_PartitionAdapter::readModeStatus(AFDModeStatusMessage& status, bool& validity) {
    status = {};
    validity = false;
    if (!isARINC653ModeEnabled()) {
        return StatusCode::ERROR_NOT_INITIALIZED;
    }

    auto apex = getAPEXInterface(AFDPartitionType::MODE_MANAGEMENT);
    if (!apex) {
        return StatusCode::ERROR_NOT_FOUND;
    }

    auto it = port_handles_.find(AFDPartitionType::MODE_MANAGEMENT);
    if (it == port_handles_.end()) {
        return StatusCode::ERROR_NOT_FOUND;
    }

    size_t length = sizeof(AFDModeStatusMessage);
    auto result = apex->READ_SAMPLING_MESSAGE(
        it->second.mode_status_port,
        &status,
        length,
        validity);

    const auto now = std::chrono::steady_clock::now();
    validity = result == autopilot::arinc653::ErrorCode::NO_ERROR && validity &&
        length == sizeof(status) && status.last_update != TimePoint{} && status.last_update <= now &&
        now - status.last_update <= std::chrono::milliseconds(config_.message_validity_ms) &&
        verifyMessageChecksum(&status, offsetof(AFDModeStatusMessage, checksum), status.checksum) &&
        areAutopilotModeAxesValid(status.active_vertical_mode, status.active_lateral_mode,
                                  status.armed_vertical_mode, status.armed_lateral_mode,
                                  status.current_mode);
    if (!validity) {
        status = {};
        return StatusCode::INVALID_DATA;
    }
    std::lock_guard<std::mutex> cert_lock(certification_mutex_);
    certification_data_.inter_partition_messages_received++;
    return StatusCode::OK;
}

StatusCode AFD_ARINC653_PartitionAdapter::writeAircraftState(const AircraftStateMessage& state) {
    if (!isARINC653ModeEnabled()) {
        return StatusCode::OK;
    }

    auto apex = getAPEXInterface(AFDPartitionType::FLIGHT_DIRECTOR_GUIDANCE);
    if (!apex) {
        return StatusCode::ERROR_NOT_FOUND;
    }

    auto it = port_handles_.find(AFDPartitionType::FLIGHT_DIRECTOR_GUIDANCE);
    if (it == port_handles_.end()) {
        return StatusCode::ERROR_NOT_FOUND;
    }

    auto result = apex->WRITE_SAMPLING_MESSAGE(
        it->second.aircraft_state_port,
        &state,
        sizeof(AircraftStateMessage));

    return (result == autopilot::arinc653::ErrorCode::NO_ERROR) ?
           StatusCode::OK : StatusCode::ERROR_GENERAL;
}

StatusCode AFD_ARINC653_PartitionAdapter::readAircraftState(AircraftStateMessage& state, bool& validity) {
    if (!isARINC653ModeEnabled()) {
        validity = false;
        return StatusCode::ERROR_NOT_INITIALIZED;
    }

    auto apex = getAPEXInterface(AFDPartitionType::FLIGHT_DIRECTOR_GUIDANCE);
    if (!apex) {
        validity = false;
        return StatusCode::ERROR_NOT_FOUND;
    }

    auto it = port_handles_.find(AFDPartitionType::FLIGHT_DIRECTOR_GUIDANCE);
    if (it == port_handles_.end()) {
        validity = false;
        return StatusCode::ERROR_NOT_FOUND;
    }

    size_t length = sizeof(AircraftStateMessage);
    auto result = apex->READ_SAMPLING_MESSAGE(
        it->second.aircraft_state_port,
        &state,
        length,
        validity);

    return (result == autopilot::arinc653::ErrorCode::NO_ERROR) ?
           StatusCode::OK : StatusCode::ERROR_GENERAL;
}

// ARINC 653 Timing APIs

StatusCode AFD_ARINC653_PartitionAdapter::periodicWait() {
    if (!isARINC653ModeEnabled()) {
        return StatusCode::OK;
    }

    AFDPartitionType partition_type;
    {
        std::lock_guard<std::mutex> ctx_lock(context_mutex_);
        const auto it = active_contexts_.find(std::this_thread::get_id());
        if (it == active_contexts_.end() || it->second.empty() ||
            !it->second.back().is_active) {
            return StatusCode::ERROR_INVALID_STATE;
        }
        partition_type = it->second.back().partition_type;
    }

    auto apex = getAPEXInterface(partition_type);
    if (!apex) {
        return StatusCode::ERROR_NOT_FOUND;
    }

    auto result = apex->PERIODIC_WAIT();
    return (result == autopilot::arinc653::ErrorCode::NO_ERROR) ?
           StatusCode::OK : StatusCode::ERROR_TIMEOUT;
}

StatusCode AFD_ARINC653_PartitionAdapter::timedWait(autopilot::arinc653::SystemTime delay_time) {
    if (!isARINC653ModeEnabled()) {
        std::this_thread::sleep_for(delay_time);
        return StatusCode::OK;
    }

    AFDPartitionType partition_type;
    {
        std::lock_guard<std::mutex> ctx_lock(context_mutex_);
        const auto it = active_contexts_.find(std::this_thread::get_id());
        if (it == active_contexts_.end() || it->second.empty() ||
            !it->second.back().is_active) {
            return StatusCode::ERROR_INVALID_STATE;
        }
        partition_type = it->second.back().partition_type;
    }

    auto apex = getAPEXInterface(partition_type);
    if (!apex) {
        return StatusCode::ERROR_NOT_FOUND;
    }

    auto result = apex->TIMED_WAIT(delay_time);
    return (result == autopilot::arinc653::ErrorCode::NO_ERROR) ?
           StatusCode::OK : StatusCode::ERROR_TIMEOUT;
}

autopilot::arinc653::SystemTime AFD_ARINC653_PartitionAdapter::getRemainingBudget() const {
    if (!isARINC653ModeEnabled()) {
        return autopilot::arinc653::SystemTime::max();
    }

    std::lock_guard<std::mutex> ctx_lock(context_mutex_);
    const auto it = active_contexts_.find(std::this_thread::get_id());
    return it == active_contexts_.end() || it->second.empty()
        ? autopilot::arinc653::SystemTime::zero()
        : std::max(
              autopilot::arinc653::SystemTime::zero(),
              it->second.back().budget_remaining -
                  std::chrono::duration_cast<autopilot::arinc653::SystemTime>(
                      std::chrono::steady_clock::now() -
                      it->second.back().activation_time));
}

StatusCode AFD_ARINC653_PartitionAdapter::replenishBudget(autopilot::arinc653::SystemTime budget_time) {
    if (!isARINC653ModeEnabled()) {
        return StatusCode::OK;
    }

    AFDPartitionType partition_type;
    {
        std::lock_guard<std::mutex> ctx_lock(context_mutex_);
        const auto it = active_contexts_.find(std::this_thread::get_id());
        if (it == active_contexts_.end() || it->second.empty() ||
            !it->second.back().is_active) {
            return StatusCode::ERROR_INVALID_STATE;
        }
        partition_type = it->second.back().partition_type;
    }

    auto apex = getAPEXInterface(partition_type);
    if (!apex) {
        return StatusCode::ERROR_NOT_FOUND;
    }

    auto result = apex->REPLENISH(budget_time);
    return (result == autopilot::arinc653::ErrorCode::NO_ERROR) ?
           StatusCode::OK : StatusCode::ERROR_INVALID_PARAMETER;
}

// Health Monitoring APIs

AFDPartitionHealthStatus AFD_ARINC653_PartitionAdapter::getPartitionHealth(
    AFDPartitionType partition_type) const {

    std::lock_guard<std::mutex> lock(adapter_mutex_);

    auto it = partition_health_.find(partition_type);
    if (it != partition_health_.end()) {
        return it->second;
    }

    AFDPartitionHealthStatus default_status;
    default_status.partition_type = partition_type;
    default_status.is_healthy = false;
    default_status.status_message = "Partition not found";
    return default_status;
}

std::map<AFDPartitionType, AFDPartitionHealthStatus>
AFD_ARINC653_PartitionAdapter::getAllPartitionHealth() const {
    std::lock_guard<std::mutex> lock(adapter_mutex_);
    return partition_health_;
}

void AFD_ARINC653_PartitionAdapter::registerHealthCallback(
    std::function<void(AFDPartitionType, const AFDPartitionHealthStatus&)> callback) {
    std::lock_guard<std::mutex> lock(adapter_mutex_);
    health_callback_ = callback;
}

StatusCode AFD_ARINC653_PartitionAdapter::reportApplicationError(
    uint32_t error_code, const std::string& message) {

    if (!isARINC653ModeEnabled()) {
        std::cerr << "AFD Application Error [" << error_code << "]: " << message << std::endl;
        return StatusCode::OK;
    }

    AFDPartitionType partition_type;
    {
        std::lock_guard<std::mutex> ctx_lock(context_mutex_);
        const auto it = active_contexts_.find(std::this_thread::get_id());
        if (it == active_contexts_.end() || it->second.empty() ||
            !it->second.back().is_active) {
            return StatusCode::ERROR_INVALID_STATE;
        }
        partition_type = it->second.back().partition_type;
    }

    auto apex = getAPEXInterface(partition_type);
    if (!apex) {
        return StatusCode::ERROR_NOT_FOUND;
    }

    auto result = apex->RAISE_APPLICATION_ERROR(
        error_code,
        message.c_str(),
        message.size());

    logCertificationEvent("Application error reported: " + message);

    return (result == autopilot::arinc653::ErrorCode::NO_ERROR) ?
           StatusCode::OK : StatusCode::ERROR_GENERAL;
}

// Partition Mode Control

StatusCode AFD_ARINC653_PartitionAdapter::setPartitionMode(
    AFDPartitionType partition_type,
    autopilot::arinc653::PartitionOperatingMode mode) {

    std::lock_guard<std::mutex> lock(adapter_mutex_);
    if (!isARINC653ModeEnabled()) {
        return StatusCode::OK;
    }

    auto apex = getAPEXInterface(partition_type);
    if (!apex) {
        return StatusCode::ERROR_NOT_FOUND;
    }

    auto result = apex->SET_PARTITION_MODE(mode);

    if (result == autopilot::arinc653::ErrorCode::NO_ERROR) {
        std::lock_guard<std::mutex> ctx_lock(context_mutex_);
        const auto it = active_contexts_.find(std::this_thread::get_id());
        if (it != active_contexts_.end() && !it->second.empty()) {
            it->second.back().operating_mode = mode;
        }
    }

    return (result == autopilot::arinc653::ErrorCode::NO_ERROR) ?
           StatusCode::OK : StatusCode::ERROR_INVALID_MODE;
}

ARINC653ExecutionContext AFD_ARINC653_PartitionAdapter::getCurrentContext() const {
    std::lock_guard<std::mutex> lock(context_mutex_);
    const auto it = active_contexts_.find(std::this_thread::get_id());
    return it == active_contexts_.end() || it->second.empty()
        ? ARINC653ExecutionContext{} : it->second.back();
}

// Certification Support

AFDPartitionCertificationData AFD_ARINC653_PartitionAdapter::getCertificationData() const {
    std::lock_guard<std::mutex> lock(certification_mutex_);
    return certification_data_;
}

std::string AFD_ARINC653_PartitionAdapter::generateComplianceReport() const {
    std::scoped_lock lock(adapter_mutex_, certification_mutex_);

    std::stringstream report;
    report << "================================================================\n";
    report << "      AFD ARINC 653 PARTITION INTEGRATION COMPLIANCE REPORT     \n";
    report << "               DR-AFDM-03 Verification Evidence                 \n";
    report << "================================================================\n\n";

    report << "1. CONFIGURATION STATUS\n";
    report << "------------------------\n";
    report << "ARINC 653 Mode Enabled: " << (certification_data_.arinc653_mode_enabled ? "YES" : "NO") << "\n";
    report << "Temporal Partitioning: " << (config_.enable_temporal_partitioning ? "ENABLED" : "DISABLED") << "\n";
    report << "Spatial Partitioning Requested: "
           << (config_.enable_spatial_partitioning ? "YES" : "NO") << "\n";
    report << "Host MPU Enforcement: NOT CONFIGURED\n";
    report << "Health Monitoring: " << (config_.enable_health_monitoring ? "ENABLED" : "DISABLED") << "\n";
    report << "Major Frame Duration: " << config_.major_frame_duration.count() << " us\n\n";

    report << "2. PARTITION STATISTICS\n";
    report << "-----------------------\n";
    report << "Total Partition Switches: " << certification_data_.total_partition_switches << "\n";
    report << "Total Budget Overruns: " << certification_data_.total_budget_overruns << "\n";
    report << "Total Deadline Misses: " << certification_data_.total_deadline_misses << "\n\n";

    report << "3. INTER-PARTITION COMMUNICATION\n";
    report << "--------------------------------\n";
    report << "Messages Sent: " << certification_data_.inter_partition_messages_sent << "\n";
    report << "Messages Received: " << certification_data_.inter_partition_messages_received << "\n";
    report << "Integrity Failures: " << certification_data_.message_integrity_failures << "\n\n";

    report << "4. PARTITION HEALTH STATUS\n";
    report << "--------------------------\n";
    for (const auto& [type, health] : partition_health_) {
        report << "Partition " << static_cast<uint32_t>(type) << ": ";
        report << (health.is_healthy ? "HEALTHY" : "DEGRADED");
        report << " - " << health.status_message << "\n";
    }
    report << "\n";

    report << "5. VERIFICATION LOG (Last 10 entries)\n";
    report << "-------------------------------------\n";
    size_t start = certification_data_.verification_logs.size() > 10 ?
                   certification_data_.verification_logs.size() - 10 : 0;
    for (size_t i = start; i < certification_data_.verification_logs.size(); ++i) {
        report << certification_data_.verification_logs[i] << "\n";
    }
    report << "\n";

    report << "6. ADAPTER VERIFICATION STATUS\n";
    report << "-------------------------------\n";
    report << "ARINC 653 mode: " <<
           (certification_data_.arinc653_mode_enabled ? "ACTIVE" : "STANDALONE") << "\n";
    report << "APEX partition status checks: " <<
           (certification_data_.arinc653_mode_enabled ? "AVAILABLE" : "NOT RUN") << "\n";
    report << "Temporal partition schedule configuration: " <<
           (config_.enable_temporal_partitioning ? "CONFIGURED" : "DISABLED") << "\n";
    report << "Callback execution budget monitoring: ENABLED\n\n";

    report << "================================================================\n";
    report << "                    END OF COMPLIANCE REPORT                    \n";
    report << "================================================================\n";

    return report.str();
}

bool AFD_ARINC653_PartitionAdapter::performCertificationTests() {
    if (!initialized_) {
        logCertificationEvent("Certification tests skipped - adapter not initialized");
        return false;
    }

    bool all_passed = true;
    logCertificationEvent("Starting APEX partition status verification");

    // Test 1: Partition creation and startup
    bool partitions_ok = true;
    for (const auto& [type, health] : partition_health_) {
        if (!health.is_healthy) {
            partitions_ok = false;
            break;
        }
    }

    if (partitions_ok) {
        logCertificationEvent("PASS: All partitions created and healthy");
    } else {
        logCertificationEvent("FAIL: One or more partitions unhealthy");
        all_passed = false;
    }

    // Test 2: Inter-partition communication
    if (isARINC653ModeEnabled()) {
        // A live sampling port must never broadcast a synthetic engagement.
        if (publishCockpitModeStatus(afd_.getCockpitState()) == StatusCode::OK) {
            logCertificationEvent("PASS: Mode status sampling port write successful");
        } else {
            logCertificationEvent("FAIL: Mode status sampling port write failed");
            all_passed = false;
        }
    }

    if (isARINC653ModeEnabled()) {
        bool apex_partitions_ok = partition_manager_ != nullptr;
        for (const auto& [type, partition_id] : partition_map_) {
            auto apex = getAPEXInterface(type);
            autopilot::arinc653::PartitionAttributes status;
            if (!apex || apex->GET_PARTITION_STATUS(status) !=
                             autopilot::arinc653::ErrorCode::NO_ERROR ||
                status.operating_mode !=
                    autopilot::arinc653::PartitionOperatingMode::NORMAL ||
                partition_id == UINT32_MAX) {
                apex_partitions_ok = false;
            }
        }
        if (apex_partitions_ok) {
            logCertificationEvent("PASS: APEX partition status checks passed");
        } else {
            logCertificationEvent("FAIL: APEX partition status checks failed");
            all_passed = false;
        }
    }

    certification_data_.last_certification_check = std::chrono::steady_clock::now();

    logCertificationEvent(all_passed ?
        "APEX partition status verification PASSED" :
        "APEX partition status verification FAILED");

    return all_passed;
}

// Private Methods

autopilot::arinc653::APEX_Interface* AFD_ARINC653_PartitionAdapter::getAPEXInterface(
    AFDPartitionType partition_type) {

    if (!partition_manager_) {
        return nullptr;
    }

    auto it = partition_map_.find(partition_type);
    if (it == partition_map_.end()) {
        return nullptr;
    }

    return partition_manager_->get_apex_interface(it->second);
}

uint32_t AFD_ARINC653_PartitionAdapter::calculateMessageChecksum(const void* data, size_t size) const {
    const uint8_t* bytes = static_cast<const uint8_t*>(data);
    uint32_t checksum = 0;

    for (size_t i = 0; i < size; ++i) {
        checksum ^= static_cast<uint32_t>(bytes[i]) << ((i % 4) * 8);
    }

    return checksum;
}

bool AFD_ARINC653_PartitionAdapter::verifyMessageChecksum(
    const void* data, size_t size, uint32_t expected_checksum) const {
    return calculateMessageChecksum(data, size) == expected_checksum;
}

void AFD_ARINC653_PartitionAdapter::updatePartitionHealth(
    AFDPartitionType partition_type,
    autopilot::arinc653::SystemTime execution_time,
    autopilot::arinc653::SystemTime execution_budget,
    bool callback_failed) {
    auto it = partition_health_.find(partition_type);
    if (it == partition_health_.end()) {
        return;
    }

    AFDPartitionHealthStatus& health = it->second;
    health.metrics.execution_time_used = static_cast<uint64_t>(execution_time.count());
    health.metrics.execution_time_allocated = static_cast<uint64_t>(execution_budget.count());
    ++health.metrics.context_switches;
    const bool budget_exceeded = execution_time > execution_budget;
    if (budget_exceeded) {
        ++health.metrics.deadline_misses;
        ++health.metrics.budget_overruns;
        health.consecutive_deadline_misses++;
        health.consecutive_budget_overruns++;
        std::lock_guard<std::mutex> cert_lock(certification_mutex_);
        certification_data_.total_deadline_misses++;
        certification_data_.total_budget_overruns++;
    } else if (!callback_failed) {
        health.consecutive_deadline_misses = 0;
        health.consecutive_budget_overruns = 0;
    }

    health.is_healthy = !callback_failed &&
        health.consecutive_deadline_misses < config_.max_consecutive_deadline_misses &&
        health.consecutive_budget_overruns < config_.max_consecutive_deadline_misses;

    health.last_execution = std::chrono::steady_clock::now();

    if (!health.is_healthy) {
        health.status_message = callback_failed
            ? "Isolated after execution fault"
            : "Isolated after repeated execution budget overruns";
    } else if (budget_exceeded) {
        health.status_message = "Execution budget exceeded";
    } else {
        health.status_message = "Healthy";
    }
}

void AFD_ARINC653_PartitionAdapter::handlePartitionFault(
    AFDPartitionType partition_type, uint32_t error_code) {

    std::stringstream ss;
    ss << "Partition fault detected: type=" << static_cast<uint32_t>(partition_type)
       << " error=0x" << std::hex << error_code;

    logCertificationEvent(ss.str());

    // Notify AFD of partition fault
    afd_.handlePartitionFault(logicalPartitionFor(partition_type), ss.str());
}

void AFD_ARINC653_PartitionAdapter::logCertificationEvent(const std::string& event) {
    std::lock_guard<std::mutex> lock(certification_mutex_);

    auto now = std::chrono::steady_clock::now();
    auto timestamp = std::chrono::duration_cast<std::chrono::milliseconds>(
        now.time_since_epoch()).count();

    std::stringstream entry;
    entry << "[" << timestamp << "] " << event;

    certification_data_.verification_logs.push_back(entry.str());

    // Keep log size manageable
    while (certification_data_.verification_logs.size() > 1000) {
        certification_data_.verification_logs.erase(
            certification_data_.verification_logs.begin());
    }
}

LogicalPartitionManager::PartitionId AFD_ARINC653_PartitionAdapter::logicalPartitionFor(
    AFDPartitionType type) {
    switch (type) {
        case AFDPartitionType::PILOT_INPUT:
        case AFDPartitionType::FLIGHT_DIRECTOR_GUIDANCE:
            return LogicalPartitionManager::FLIGHT_CRITICAL_CONTROL;
        case AFDPartitionType::ANNUNCIATION:
            return LogicalPartitionManager::ANNUNCIATION;
        case AFDPartitionType::MODE_MANAGEMENT:
        case AFDPartitionType::FMS_INTERFACE:
            return LogicalPartitionManager::MODE_MANAGEMENT;
    }
    return static_cast<LogicalPartitionManager::PartitionId>(0U);
}

autopilot::arinc653::PartitionId AFD_ARINC653_PartitionAdapter::mapAFDToARINCPartition(
    AFDPartitionType afd_type) const {

    auto it = partition_map_.find(afd_type);
    if (it != partition_map_.end()) {
        return it->second;
    }
    return UINT32_MAX;
}

} // namespace ap
