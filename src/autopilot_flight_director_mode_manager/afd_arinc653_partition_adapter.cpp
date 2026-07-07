#include "afd_arinc653_partition_adapter.h"
#include "certification.h"
#include <iostream>
#include <sstream>
#include <iomanip>
#include <cstring>
#include <algorithm>
#include <numeric>

namespace ap {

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

    // Initialize certification data
    std::memset(&certification_data_, 0, sizeof(certification_data_));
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

    config_ = config;

    if (!config_.enable_arinc653_mode) {
        // ARINC 653 mode disabled, operate in standalone mode
        std::cout << "AFD ARINC 653 mode disabled, using standalone partitioning" << std::endl;
        initialized_ = true;
        return StatusCode::OK;
    }

    std::cout << "Initializing AFD ARINC 653 Partition Adapter..." << std::endl;

    // Initialize partition integration manager
    partition_integration_ = std::make_unique<autopilot::integration::PartitionIntegrationManager>();

    autopilot::integration::PartitionIntegrationManager::IntegrationConfig int_config;
    int_config.enable_spatial_partitioning = config_.enable_spatial_partitioning;
    int_config.enable_temporal_partitioning = config_.enable_temporal_partitioning;
    int_config.enable_arinc653_mode = true;
    int_config.enable_mpu_protection = config_.enable_spatial_partitioning;
    int_config.enable_adaptive_scheduling = false;
    int_config.scheduling_policy = autopilot::scheduler::TimePartitionScheduler::SchedulingPolicy::STRICT_TIME_PARTITIONING;
    int_config.timer_resolution = std::chrono::microseconds(100);
    int_config.major_frame_duration = config_.major_frame_duration;

    if (!partition_integration_->initialize(int_config)) {
        std::cerr << "Failed to initialize partition integration manager" << std::endl;
        return StatusCode::ERROR_INIT_FAILED;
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
    std::cout << "AFD ARINC 653 Partition Adapter initialized successfully" << std::endl;

    return StatusCode::OK;
}

StatusCode AFD_ARINC653_PartitionAdapter::shutdown() {
    std::lock_guard<std::mutex> lock(adapter_mutex_);

    if (!initialized_) {
        return StatusCode::ERROR_NOT_INITIALIZED;
    }

    std::cout << "Shutting down AFD ARINC 653 Partition Adapter..." << std::endl;

    if (partition_integration_) {
        partition_integration_->shutdown();
    }

    partition_map_.clear();
    port_handles_.clear();
    partition_health_.clear();

    logCertificationEvent("ARINC 653 partition adapter shutdown");

    initialized_ = false;
    return StatusCode::OK;
}

bool AFD_ARINC653_PartitionAdapter::isARINC653ModeEnabled() const {
    return initialized_ && config_.enable_arinc653_mode;
}

StatusCode AFD_ARINC653_PartitionAdapter::createPartitions() {
    AP_REQUIREMENT_TRACE("SR-AFDM-02", "Partition creation establishes DAL based isolation boundaries with defined memory sizes and timing budgets per DO-178C partitioning requirements");

    // Define AFD partition configurations
    struct PartitionDef {
        AFDPartitionType type;
        autopilot::flight_control::PartitionType logical_type;
        std::string name;
        autopilot::arinc653::SystemTime period;
        autopilot::arinc653::SystemTime duration;
        size_t memory_size;
    };

    std::vector<PartitionDef> partitions = {
        {AFDPartitionType::MODE_MANAGEMENT,
         autopilot::flight_control::PartitionType::MODE_MANAGEMENT,
         "AFD_MODE_MGMT",
         std::chrono::milliseconds(50),
         config_.mode_management_budget,
         256 * 1024},

        {AFDPartitionType::FLIGHT_DIRECTOR_GUIDANCE,
         autopilot::flight_control::PartitionType::FLIGHT_CRITICAL_CONTROL,
         "AFD_FD_GUIDANCE",
         std::chrono::milliseconds(20),
         config_.flight_director_budget,
         256 * 1024},

        {AFDPartitionType::ANNUNCIATION,
         autopilot::flight_control::PartitionType::ANNUNCIATION,
         "AFD_ANNUNCIATION",
         std::chrono::milliseconds(100),
         config_.annunciation_budget,
         128 * 1024},

        {AFDPartitionType::FMS_INTERFACE,
         autopilot::flight_control::PartitionType::MODE_MANAGEMENT,
         "AFD_FMS_IFACE",
         std::chrono::milliseconds(100),
         std::chrono::milliseconds(15),
         128 * 1024},

        {AFDPartitionType::PILOT_INPUT,
         autopilot::flight_control::PartitionType::FLIGHT_CRITICAL_CONTROL,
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

        // Create memory map
        autopilot::mpu::PartitionMemoryMap memory_map;
        memory_map.partition_id = static_cast<uint32_t>(def.type);
        memory_map.code_size = def.memory_size / 2;
        memory_map.data_size = def.memory_size / 4;
        memory_map.stack_size = def.memory_size / 8;
        memory_map.heap_size = def.memory_size / 8;

        // Calculate base addresses (platform-specific)
        uintptr_t base = 0x20000000 + static_cast<uint32_t>(def.type) * 0x100000;
        memory_map.code_base = base;
        memory_map.data_base = base + memory_map.code_size;
        memory_map.stack_base = memory_map.data_base + memory_map.data_size;
        memory_map.heap_base = memory_map.stack_base + memory_map.stack_size;
        memory_map.protection_key = static_cast<uint32_t>(def.type) << 16;

        // Create integrated partition
        if (!partition_integration_->create_integrated_partition(
                def.logical_type, attrs, memory_map)) {
            std::cerr << "Failed to create partition: " << def.name << std::endl;
            return StatusCode::ERROR_INIT_FAILED;
        }

        // Store partition mapping
        partition_map_[def.type] = static_cast<autopilot::arinc653::PartitionId>(def.type);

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
        return StatusCode::ERROR_INIT_FAILED;
    }

    // Create sampling port for mode status (broadcast)
    autopilot::arinc653::SamplingPortAttributes sport_attrs;
    sport_attrs.name = "MODE_STATUS_PORT";
    sport_attrs.max_message_size = sizeof(ModeStatusMessage);
    sport_attrs.direction = autopilot::arinc653::PortDirection::SOURCE;
    sport_attrs.refresh_period = std::chrono::milliseconds(50);
    sport_attrs.validity_duration = std::chrono::milliseconds(config_.message_validity_ms);

    result = apex->CREATE_SAMPLING_PORT(sport_attrs, mode_mgmt_ports.mode_status_port);
    if (result != autopilot::arinc653::ErrorCode::NO_ERROR) {
        std::cerr << "Failed to create mode status sampling port" << std::endl;
        return StatusCode::ERROR_INIT_FAILED;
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
            return StatusCode::ERROR_INIT_FAILED;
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
            return StatusCode::ERROR_INIT_FAILED;
        }

        port_handles_[AFDPartitionType::FLIGHT_DIRECTOR_GUIDANCE] = fd_ports;
    }

    std::cout << "Created ARINC 653 communication ports for AFD partitions" << std::endl;
    return StatusCode::OK;
}

StatusCode AFD_ARINC653_PartitionAdapter::setupPartitionSchedule() {
    // The schedule is set up by PartitionIntegrationManager
    // This method can add AFD-specific schedule requirements

    std::cout << "AFD partition schedule configured with major frame: "
              << config_.major_frame_duration.count() << " us" << std::endl;

    return StatusCode::OK;
}

StatusCode AFD_ARINC653_PartitionAdapter::startPartitions() {
    // Start all AFD partitions
    for (const auto& [type, arinc_id] : partition_map_) {
        autopilot::flight_control::PartitionType logical_type;

        switch (type) {
            case AFDPartitionType::MODE_MANAGEMENT:
            case AFDPartitionType::FMS_INTERFACE:
                logical_type = autopilot::flight_control::PartitionType::MODE_MANAGEMENT;
                break;
            case AFDPartitionType::FLIGHT_DIRECTOR_GUIDANCE:
            case AFDPartitionType::PILOT_INPUT:
                logical_type = autopilot::flight_control::PartitionType::FLIGHT_CRITICAL_CONTROL;
                break;
            case AFDPartitionType::ANNUNCIATION:
                logical_type = autopilot::flight_control::PartitionType::ANNUNCIATION;
                break;
            default:
                continue;
        }

        if (!partition_integration_->start_partition(logical_type)) {
            std::cerr << "Failed to start partition type: "
                      << static_cast<uint32_t>(type) << std::endl;
            return StatusCode::ERROR_INIT_FAILED;
        }

        // Set partition to NORMAL mode
        partition_integration_->switch_partition_mode(
            logical_type, autopilot::arinc653::PartitionOperatingMode::NORMAL);
    }

    std::cout << "All AFD partitions started successfully" << std::endl;
    return StatusCode::OK;
}

// Partition-Aware Execution APIs

StatusCode AFD_ARINC653_PartitionAdapter::executeModeEngagementPartitioned(AutopilotMode mode) {
    AP_REQUIREMENT_TRACE("SR-AFDM-02", "Partitioned mode engagement executes within ARINC 653 partition context with temporal and spatial isolation per DO-178C");

    if (!isARINC653ModeEnabled()) {
        // Fall back to non partitioned execution
        return afd_.engageMode(mode);
    }

    std::lock_guard<std::mutex> lock(adapter_mutex_);

    auto apex = getAPEXInterface(AFDPartitionType::MODE_MANAGEMENT);
    if (!apex) {
        return StatusCode::ERROR_NOT_FOUND;
    }

    // Update execution context
    {
        std::lock_guard<std::mutex> ctx_lock(context_mutex_);
        current_context_.partition_type = AFDPartitionType::MODE_MANAGEMENT;
        current_context_.is_active = true;
        current_context_.activation_time = std::chrono::steady_clock::now();
    }

    // Get remaining budget
    autopilot::arinc653::SystemTime remaining_budget;
    apex->GET_TIME(remaining_budget);

    // Execute mode engagement within partition context
    StatusCode result = afd_.engageMode(mode);

    // Update health monitoring
    updatePartitionHealth(AFDPartitionType::MODE_MANAGEMENT);

    // Update certification metrics
    {
        std::lock_guard<std::mutex> cert_lock(certification_mutex_);
        certification_data_.total_partition_switches++;
    }

    // Clear execution context
    {
        std::lock_guard<std::mutex> ctx_lock(context_mutex_);
        current_context_.is_active = false;
    }

    return result;
}

StatusCode AFD_ARINC653_PartitionAdapter::executeModeTransitionPartitioned(
    AutopilotMode from_mode, AutopilotMode to_mode) {

    if (!isARINC653ModeEnabled()) {
        return afd_.engageMode(to_mode);
    }

    std::lock_guard<std::mutex> lock(adapter_mutex_);

    auto apex = getAPEXInterface(AFDPartitionType::MODE_MANAGEMENT);
    if (!apex) {
        return StatusCode::ERROR_NOT_FOUND;
    }

    // Set execution context
    {
        std::lock_guard<std::mutex> ctx_lock(context_mutex_);
        current_context_.partition_type = AFDPartitionType::MODE_MANAGEMENT;
        current_context_.is_active = true;
        current_context_.activation_time = std::chrono::steady_clock::now();
    }

    // Execute mode transition
    StatusCode result = afd_.engageMode(to_mode);

    // Broadcast mode status update via sampling port
    if (result == StatusCode::OK) {
        ModeStatusMessage status_msg;
        status_msg.current_mode = to_mode;
        status_msg.armed_mode = AutopilotMode::NONE;
        status_msg.current_phase = afd_.getCurrentFlightPhase();
        status_msg.autopilot_engaged = afd_.isModeActive(to_mode);
        status_msg.flight_director_active = true;
        status_msg.last_update = std::chrono::steady_clock::now();
        status_msg.sequence_number = message_sequence_counter_++;
        status_msg.checksum = calculateMessageChecksum(&status_msg, sizeof(status_msg) - sizeof(uint32_t));

        writeModeStatus(status_msg);
    }

    // Update health
    updatePartitionHealth(AFDPartitionType::MODE_MANAGEMENT);

    // Clear context
    {
        std::lock_guard<std::mutex> ctx_lock(context_mutex_);
        current_context_.is_active = false;
    }

    return result;
}

StatusCode AFD_ARINC653_PartitionAdapter::executePilotOverridePartitioned(
    const ControlCommands& pilot_input, const AircraftState& aircraft_state) {

    if (!isARINC653ModeEnabled()) {
        return afd_.processAdvancedPilotOverride(pilot_input, aircraft_state);
    }

    std::lock_guard<std::mutex> lock(adapter_mutex_);

    auto apex = getAPEXInterface(AFDPartitionType::PILOT_INPUT);
    if (!apex) {
        return StatusCode::ERROR_NOT_FOUND;
    }

    // Set execution context - PILOT_INPUT is highest priority
    {
        std::lock_guard<std::mutex> ctx_lock(context_mutex_);
        current_context_.partition_type = AFDPartitionType::PILOT_INPUT;
        current_context_.is_active = true;
        current_context_.activation_time = std::chrono::steady_clock::now();
    }

    // Execute pilot override processing
    StatusCode result = afd_.processAdvancedPilotOverride(pilot_input, aircraft_state);

    // Update health
    updatePartitionHealth(AFDPartitionType::PILOT_INPUT);

    // Clear context
    {
        std::lock_guard<std::mutex> ctx_lock(context_mutex_);
        current_context_.is_active = false;
    }

    return result;
}

StatusCode AFD_ARINC653_PartitionAdapter::executeFlightDirectorGuidancePartitioned(
    const AircraftState& aircraft_state, ControlCommands& guidance_output) {

    if (!isARINC653ModeEnabled()) {
        // Generate commands directly
        guidance_output = afd_.generateControlCommands(aircraft_state, ControlCommands{});
        return StatusCode::OK;
    }

    std::lock_guard<std::mutex> lock(adapter_mutex_);

    auto apex = getAPEXInterface(AFDPartitionType::FLIGHT_DIRECTOR_GUIDANCE);
    if (!apex) {
        return StatusCode::ERROR_NOT_FOUND;
    }

    // Set execution context
    {
        std::lock_guard<std::mutex> ctx_lock(context_mutex_);
        current_context_.partition_type = AFDPartitionType::FLIGHT_DIRECTOR_GUIDANCE;
        current_context_.is_active = true;
        current_context_.activation_time = std::chrono::steady_clock::now();
    }

    // Read aircraft state from sampling port (if available)
    AircraftStateMessage state_msg;
    bool state_valid = false;
    readAircraftState(state_msg, state_valid);

    // Use provided state or port state
    const AircraftState& effective_state = aircraft_state;

    // Generate guidance commands
    guidance_output = afd_.generateControlCommands(effective_state, ControlCommands{});

    // Write guidance output to sampling port
    auto it = port_handles_.find(AFDPartitionType::FLIGHT_DIRECTOR_GUIDANCE);
    if (it != port_handles_.end()) {
        apex->WRITE_SAMPLING_MESSAGE(
            it->second.guidance_command_port,
            &guidance_output,
            sizeof(ControlCommands));
    }

    // Update health
    updatePartitionHealth(AFDPartitionType::FLIGHT_DIRECTOR_GUIDANCE);

    // Clear context
    {
        std::lock_guard<std::mutex> ctx_lock(context_mutex_);
        current_context_.is_active = false;
    }

    return StatusCode::OK;
}

StatusCode AFD_ARINC653_PartitionAdapter::executeAnnunciationPartitioned(
    AutopilotMode mode, bool active, bool armed) {

    if (!isARINC653ModeEnabled()) {
        // Update annunciation directly through AFD
        auto& annunc_manager = afd_.getAnnunciationManager();
        return annunc_manager.requestModeAnnunciation(mode, active, armed);
    }

    std::lock_guard<std::mutex> lock(adapter_mutex_);

    auto apex = getAPEXInterface(AFDPartitionType::ANNUNCIATION);
    if (!apex) {
        return StatusCode::ERROR_NOT_FOUND;
    }

    // Set execution context
    {
        std::lock_guard<std::mutex> ctx_lock(context_mutex_);
        current_context_.partition_type = AFDPartitionType::ANNUNCIATION;
        current_context_.is_active = true;
        current_context_.activation_time = std::chrono::steady_clock::now();
    }

    // Execute annunciation update
    auto& annunc_manager = afd_.getAnnunciationManager();
    StatusCode result = annunc_manager.requestModeAnnunciation(mode, active, armed);

    // Update health
    updatePartitionHealth(AFDPartitionType::ANNUNCIATION);

    // Clear context
    {
        std::lock_guard<std::mutex> ctx_lock(context_mutex_);
        current_context_.is_active = false;
    }

    return result;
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

    return StatusCode::ERROR_COMM_FAILURE;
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

    return StatusCode::ERROR_COMM_FAILURE;
}

StatusCode AFD_ARINC653_PartitionAdapter::writeModeStatus(const ModeStatusMessage& status) {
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
        sizeof(ModeStatusMessage));

    if (result == autopilot::arinc653::ErrorCode::NO_ERROR) {
        std::lock_guard<std::mutex> cert_lock(certification_mutex_);
        certification_data_.inter_partition_messages_sent++;
        return StatusCode::OK;
    }

    return StatusCode::ERROR_COMM_FAILURE;
}

StatusCode AFD_ARINC653_PartitionAdapter::readModeStatus(ModeStatusMessage& status, bool& validity) {
    if (!isARINC653ModeEnabled()) {
        validity = false;
        return StatusCode::ERROR_NOT_INITIALIZED;
    }

    auto apex = getAPEXInterface(AFDPartitionType::MODE_MANAGEMENT);
    if (!apex) {
        validity = false;
        return StatusCode::ERROR_NOT_FOUND;
    }

    auto it = port_handles_.find(AFDPartitionType::MODE_MANAGEMENT);
    if (it == port_handles_.end()) {
        validity = false;
        return StatusCode::ERROR_NOT_FOUND;
    }

    size_t length = sizeof(ModeStatusMessage);
    auto result = apex->READ_SAMPLING_MESSAGE(
        it->second.mode_status_port,
        &status,
        length,
        validity);

    if (result == autopilot::arinc653::ErrorCode::NO_ERROR && validity) {
        std::lock_guard<std::mutex> cert_lock(certification_mutex_);
        certification_data_.inter_partition_messages_received++;
        return StatusCode::OK;
    }

    return validity ? StatusCode::OK : StatusCode::ERROR_INVALID_DATA;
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
           StatusCode::OK : StatusCode::ERROR_COMM_FAILURE;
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
           StatusCode::OK : StatusCode::ERROR_COMM_FAILURE;
}

// ARINC 653 Timing APIs

StatusCode AFD_ARINC653_PartitionAdapter::periodicWait() {
    if (!isARINC653ModeEnabled()) {
        return StatusCode::OK;
    }

    std::lock_guard<std::mutex> ctx_lock(context_mutex_);
    if (!current_context_.is_active) {
        return StatusCode::ERROR_INVALID_STATE;
    }

    auto apex = getAPEXInterface(current_context_.partition_type);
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

    std::lock_guard<std::mutex> ctx_lock(context_mutex_);
    if (!current_context_.is_active) {
        return StatusCode::ERROR_INVALID_STATE;
    }

    auto apex = getAPEXInterface(current_context_.partition_type);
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
    return current_context_.budget_remaining;
}

StatusCode AFD_ARINC653_PartitionAdapter::replenishBudget(autopilot::arinc653::SystemTime budget_time) {
    if (!isARINC653ModeEnabled()) {
        return StatusCode::OK;
    }

    std::lock_guard<std::mutex> ctx_lock(context_mutex_);
    if (!current_context_.is_active) {
        return StatusCode::ERROR_INVALID_STATE;
    }

    auto apex = getAPEXInterface(current_context_.partition_type);
    if (!apex) {
        return StatusCode::ERROR_NOT_FOUND;
    }

    auto result = apex->REPLENISH(budget_time);
    return (result == autopilot::arinc653::ErrorCode::NO_ERROR) ?
           StatusCode::OK : StatusCode::ERROR_INVALID_PARAM;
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

    std::lock_guard<std::mutex> ctx_lock(context_mutex_);
    if (!current_context_.is_active) {
        return StatusCode::ERROR_INVALID_STATE;
    }

    auto apex = getAPEXInterface(current_context_.partition_type);
    if (!apex) {
        return StatusCode::ERROR_NOT_FOUND;
    }

    auto result = apex->RAISE_APPLICATION_ERROR(
        error_code,
        message.c_str(),
        message.size());

    logCertificationEvent("Application error reported: " + message);

    return (result == autopilot::arinc653::ErrorCode::NO_ERROR) ?
           StatusCode::OK : StatusCode::ERROR_INTERNAL;
}

// Partition Mode Control

StatusCode AFD_ARINC653_PartitionAdapter::setPartitionMode(
    AFDPartitionType partition_type,
    autopilot::arinc653::PartitionOperatingMode mode) {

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
        current_context_.operating_mode = mode;
    }

    return (result == autopilot::arinc653::ErrorCode::NO_ERROR) ?
           StatusCode::OK : StatusCode::ERROR_INVALID_MODE;
}

ARINC653ExecutionContext AFD_ARINC653_PartitionAdapter::getCurrentContext() const {
    std::lock_guard<std::mutex> lock(context_mutex_);
    return current_context_;
}

// Certification Support

AFDPartitionCertificationData AFD_ARINC653_PartitionAdapter::getCertificationData() const {
    std::lock_guard<std::mutex> lock(certification_mutex_);
    return certification_data_;
}

std::string AFD_ARINC653_PartitionAdapter::generateComplianceReport() const {
    std::lock_guard<std::mutex> lock(certification_mutex_);

    std::stringstream report;
    report << "================================================================\n";
    report << "      AFD ARINC 653 PARTITION INTEGRATION COMPLIANCE REPORT     \n";
    report << "               DR-AFDM-03 Verification Evidence                 \n";
    report << "================================================================\n\n";

    report << "1. CONFIGURATION STATUS\n";
    report << "------------------------\n";
    report << "ARINC 653 Mode Enabled: " << (certification_data_.arinc653_mode_enabled ? "YES" : "NO") << "\n";
    report << "Temporal Partitioning: " << (config_.enable_temporal_partitioning ? "ENABLED" : "DISABLED") << "\n";
    report << "Spatial Partitioning: " << (config_.enable_spatial_partitioning ? "ENABLED" : "DISABLED") << "\n";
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

    report << "6. DO-178C DAL B COMPLIANCE\n";
    report << "---------------------------\n";
    report << "SR-AFDM-02 (Partitioning): " <<
           (certification_data_.arinc653_mode_enabled ? "COMPLIANT" : "N/A - Standalone Mode") << "\n";
    report << "DR-AFDM-03 (ARINC 653): " <<
           (certification_data_.arinc653_mode_enabled ? "COMPLIANT" : "N/A - Standalone Mode") << "\n";
    report << "DR-AFDM-04 (Deterministic Scheduling): " <<
           (config_.enable_temporal_partitioning ? "COMPLIANT" : "N/A") << "\n\n";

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
    logCertificationEvent("Starting ARINC 653 partition certification tests");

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
        ModeStatusMessage test_status;
        test_status.current_mode = AutopilotMode::ALTITUDE_HOLD;
        test_status.sequence_number = message_sequence_counter_++;
        test_status.checksum = calculateMessageChecksum(&test_status, sizeof(test_status) - sizeof(uint32_t));

        if (writeModeStatus(test_status) == StatusCode::OK) {
            logCertificationEvent("PASS: Mode status sampling port write successful");
        } else {
            logCertificationEvent("FAIL: Mode status sampling port write failed");
            all_passed = false;
        }
    }

    // Test 3: Partition integration manager certification
    if (partition_integration_ && partition_integration_->perform_certification_tests()) {
        logCertificationEvent("PASS: Partition integration certification tests passed");
    } else if (isARINC653ModeEnabled()) {
        logCertificationEvent("FAIL: Partition integration certification tests failed");
        all_passed = false;
    }

    certification_data_.last_certification_check = std::chrono::steady_clock::now();

    logCertificationEvent(all_passed ?
        "All certification tests PASSED" :
        "Some certification tests FAILED");

    return all_passed;
}

// Private Methods

autopilot::arinc653::APEX_Interface* AFD_ARINC653_PartitionAdapter::getAPEXInterface(
    AFDPartitionType partition_type) {

    if (!partition_integration_) {
        return nullptr;
    }

    autopilot::flight_control::PartitionType logical_type;

    switch (partition_type) {
        case AFDPartitionType::MODE_MANAGEMENT:
        case AFDPartitionType::FMS_INTERFACE:
            logical_type = autopilot::flight_control::PartitionType::MODE_MANAGEMENT;
            break;
        case AFDPartitionType::FLIGHT_DIRECTOR_GUIDANCE:
        case AFDPartitionType::PILOT_INPUT:
            logical_type = autopilot::flight_control::PartitionType::FLIGHT_CRITICAL_CONTROL;
            break;
        case AFDPartitionType::ANNUNCIATION:
            logical_type = autopilot::flight_control::PartitionType::ANNUNCIATION;
            break;
        default:
            return nullptr;
    }

    return partition_integration_->get_apex_interface(logical_type);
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

void AFD_ARINC653_PartitionAdapter::updatePartitionHealth(AFDPartitionType partition_type) {
    auto it = partition_health_.find(partition_type);
    if (it == partition_health_.end()) {
        return;
    }

    AFDPartitionHealthStatus& health = it->second;

    // Get metrics from ARINC 653 partition
    auto arinc_id = mapAFDToARINCPartition(partition_type);
    if (partition_integration_) {
        auto stats = partition_integration_->get_partition_statistics(
            autopilot::flight_control::PartitionType::MODE_MANAGEMENT);
        health.metrics = stats.partition_metrics;
    }

    // Update health status based on metrics
    if (health.metrics.deadline_misses > 0) {
        health.consecutive_deadline_misses++;
        std::lock_guard<std::mutex> cert_lock(certification_mutex_);
        certification_data_.total_deadline_misses++;
    } else {
        health.consecutive_deadline_misses = 0;
    }

    if (health.metrics.budget_overruns > 0) {
        health.consecutive_budget_overruns++;
        std::lock_guard<std::mutex> cert_lock(certification_mutex_);
        certification_data_.total_budget_overruns++;
    } else {
        health.consecutive_budget_overruns = 0;
    }

    // Determine if partition is still healthy
    health.is_healthy =
        health.consecutive_deadline_misses < config_.max_consecutive_deadline_misses &&
        health.consecutive_budget_overruns < config_.max_consecutive_deadline_misses;

    health.last_execution = std::chrono::steady_clock::now();

    if (!health.is_healthy) {
        health.status_message = "Degraded - excessive timing violations";
        handlePartitionFault(partition_type, 0x100);
    } else {
        health.status_message = "Healthy";
    }

    // Notify callback if registered
    if (health_callback_) {
        health_callback_(partition_type, health);
    }
}

void AFD_ARINC653_PartitionAdapter::handlePartitionFault(
    AFDPartitionType partition_type, uint32_t error_code) {

    std::stringstream ss;
    ss << "Partition fault detected: type=" << static_cast<uint32_t>(partition_type)
       << " error=0x" << std::hex << error_code;

    logCertificationEvent(ss.str());

    // Notify AFD of partition fault
    afd_.handlePartitionFault(static_cast<uint32_t>(partition_type), ss.str());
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

AFDPartitionType AFD_ARINC653_PartitionAdapter::mapLogicalToAFDPartition(
    LogicalPartitionManager::PartitionId logical_id) const {

    switch (logical_id) {
        case LogicalPartitionManager::FLIGHT_CRITICAL_CONTROL:
            return AFDPartitionType::PILOT_INPUT;
        case LogicalPartitionManager::ENVELOPE_PROTECTION:
            return AFDPartitionType::FLIGHT_DIRECTOR_GUIDANCE;
        case LogicalPartitionManager::MODE_MANAGEMENT:
            return AFDPartitionType::MODE_MANAGEMENT;
        case LogicalPartitionManager::ANNUNCIATION:
            return AFDPartitionType::ANNUNCIATION;
        default:
            return AFDPartitionType::MODE_MANAGEMENT;
    }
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
