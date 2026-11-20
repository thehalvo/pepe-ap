#include "control_surface_actuator_manager.h"
#include "logger.h"
#include "certification.h"
#include <algorithm>
#include <numeric>
#include <sstream>
#include <iomanip>
#include <cmath>
#include <set>
#include <utility>

namespace ap {

namespace {

constexpr auto kActuatorHealthCheckPeriod = std::chrono::milliseconds(50);

std::string surfaceIdentifier(ControlSurfaceType type) {
    switch (type) {
        case ControlSurfaceType::ELEVATOR_LEFT: return "ELEVATOR_LEFT";
        case ControlSurfaceType::ELEVATOR_RIGHT: return "ELEVATOR_RIGHT";
        case ControlSurfaceType::HORIZONTAL_STABILIZER: return "HORIZONTAL_STABILIZER";
        case ControlSurfaceType::AILERON_LEFT: return "AILERON_LEFT";
        case ControlSurfaceType::AILERON_RIGHT: return "AILERON_RIGHT";
        case ControlSurfaceType::RUDDER_UPPER: return "RUDDER_UPPER";
        case ControlSurfaceType::RUDDER_LOWER: return "RUDDER_LOWER";
        case ControlSurfaceType::SPOILER_LEFT: return "SPOILER_LEFT";
        case ControlSurfaceType::SPOILER_RIGHT: return "SPOILER_RIGHT";
        case ControlSurfaceType::ELEVON_LEFT: return "ELEVON_LEFT";
        case ControlSurfaceType::ELEVON_RIGHT: return "ELEVON_RIGHT";
        case ControlSurfaceType::FLAPERON_LEFT: return "FLAPERON_LEFT";
        case ControlSurfaceType::FLAPERON_RIGHT: return "FLAPERON_RIGHT";
        case ControlSurfaceType::CUSTOM: return "CUSTOM";
        default: return "UNKNOWN";
    }
}

ActuatorConfig createSurfaceActuatorConfig(ControlSurfaceType type) {
    ActuatorConfig config;

    switch (type) {
        case ControlSurfaceType::ELEVATOR_LEFT:
        case ControlSurfaceType::ELEVATOR_RIGHT:
        case ControlSurfaceType::ELEVON_LEFT:
        case ControlSurfaceType::ELEVON_RIGHT:
            config.type = ActuatorType::ELEVATOR;
            config.min_position = -25.0;
            config.max_position = 25.0;
            config.max_rate = 15.0;
            break;

        case ControlSurfaceType::AILERON_LEFT:
        case ControlSurfaceType::AILERON_RIGHT:
        case ControlSurfaceType::FLAPERON_LEFT:
        case ControlSurfaceType::FLAPERON_RIGHT:
            config.type = ActuatorType::AILERON;
            config.min_position = -20.0;
            config.max_position = 20.0;
            config.max_rate = 20.0;
            break;

        case ControlSurfaceType::RUDDER_UPPER:
        case ControlSurfaceType::RUDDER_LOWER:
            config.type = ActuatorType::RUDDER;
            config.min_position = -25.0;
            config.max_position = 25.0;
            config.max_rate = 15.0;
            break;

        case ControlSurfaceType::HORIZONTAL_STABILIZER:
            config.type = ActuatorType::STABILIZER;
            config.min_position = -10.0;
            config.max_position = 10.0;
            config.max_rate = 5.0;
            break;

        case ControlSurfaceType::SPOILER_LEFT:
        case ControlSurfaceType::SPOILER_RIGHT:
            config.type = ActuatorType::SPOILER;
            config.min_position = 0.0;
            config.max_position = 60.0;
            config.max_rate = 30.0;
            break;

        default:
            config.type = ActuatorType::CUSTOM;
            config.min_position = -30.0;
            config.max_position = 30.0;
            config.max_rate = 15.0;
            break;
    }

    config.bus_type = BusType::CAN_AEROSPACE;
    config.update_rate_hz = 50.0;
    config.feedback_rate_hz = 50.0;
    config.deadband = 0.1;
    config.position_tolerance = 0.5;
    config.rate_tolerance = 1.0;
    config.max_temperature_celsius = 85.0;
    config.max_current_amps = 10.0;
    return config;
}

const std::vector<ControlSurfaceType>& conventionalSurfaceTypes() {
    static const std::vector<ControlSurfaceType> surfaces = {
        ControlSurfaceType::ELEVATOR_LEFT,
        ControlSurfaceType::ELEVATOR_RIGHT,
        ControlSurfaceType::AILERON_LEFT,
        ControlSurfaceType::AILERON_RIGHT,
        ControlSurfaceType::RUDDER_UPPER
    };
    return surfaces;
}

std::shared_ptr<ActuatorInterface> makeSharedActuator(const ActuatorConfig& config) {
    std::unique_ptr<ActuatorInterface> actuator =
        ActuatorInterfaceFactory::createActuator(config);
    if (!actuator) {
        return nullptr;
    }
    return std::shared_ptr<ActuatorInterface>(std::move(actuator));
}

std::unique_ptr<ControlSurfaceActuatorManager> createPathConfiguration(
    const std::string& primary_device,
    const std::string& secondary_device,
    bool redundant,
    bool simulated) {
    if (primary_device.empty() || (redundant && secondary_device.empty())) {
        return nullptr;
    }

    auto manager = std::make_unique<ControlSurfaceActuatorManager>();
    const auto& surfaces = conventionalSurfaceTypes();

    for (size_t index = 0; index < surfaces.size(); ++index) {
        const ControlSurfaceType surface = surfaces[index];
        const uint32_t primary_channel = static_cast<uint32_t>(100 + index);

        ActuatorConfig primary_config = createSurfaceActuatorConfig(surface);
        primary_config.actuator_id =
            (simulated ? "SIM_" : "FCC_") + surfaceIdentifier(surface) + "_PRIMARY";
        primary_config.bus_device = primary_device;
        primary_config.channel_number = primary_channel;
        primary_config.redundant_channel = redundant;
        primary_config.redundant_channel_num =
            redundant ? static_cast<uint32_t>(200 + index) : 0;

        auto primary = makeSharedActuator(primary_config);
        if (!primary ||
            manager->addActuator(surface, primary, redundant) != StatusCode::OK) {
            return nullptr;
        }

        if (redundant) {
            ActuatorConfig secondary_config = createSurfaceActuatorConfig(surface);
            secondary_config.actuator_id =
                "FCC_" + surfaceIdentifier(surface) + "_SECONDARY";
            secondary_config.bus_device = secondary_device;
            secondary_config.channel_number = static_cast<uint32_t>(200 + index);
            secondary_config.redundant_channel = true;
            secondary_config.redundant_channel_num = primary_channel;

            auto secondary = makeSharedActuator(secondary_config);
            if (!secondary ||
                manager->addActuator(surface, secondary, true) != StatusCode::OK) {
                return nullptr;
            }
        }
    }

    return manager;
}

} // namespace

// Constructor
ControlSurfaceActuatorManager::ControlSurfaceActuatorManager()
    : initialized_(false),
      total_commands_sent_(0),
      failed_commands_(0),
      actuator_failures_(0) {
    last_command_time_ = std::chrono::steady_clock::now();
}

// Initialize
StatusCode ControlSurfaceActuatorManager::initialize() {
    AP_REQUIREMENT_TRACE("FCC-ACT-1.1", "Initialize actuator manager for control surface command distribution");
    AP_REQUIREMENT_TRACE("FCC-ACT-1.2", "Configure actuator health monitoring and fault detection");

    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL, "Initializing Control Surface Actuator Manager");

    if (initialized_) {
        return StatusCode::OK;
    }

    actuator_health_.clear();
    last_health_check_times_.clear();
    last_commanded_positions_.clear();
    failover_transient_active_ = false;
    bool initialization_failed = false;
    std::map<std::string, bool> configured_ids;

    // Initialize all configured actuators
    for (auto& [surface_type, actuators] : actuator_map_) {
        for (size_t actuator_index = 0; actuator_index < actuators.size(); ++actuator_index) {
            auto& actuator = actuators[actuator_index];
            if (!actuator) {
                AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL,
                           "Null actuator found for surface: " + surfaceTypeToString(surface_type));
                initialization_failed = true;
                continue;
            }

            ActuatorConfig config = getDefaultActuatorConfig(surface_type);
            const ActuatorConfig configured_config = actuator->getConfig();
            if (!configured_config.actuator_id.empty()) {
                config = configured_config;
            } else {
                config.actuator_id = surfaceIdentifier(surface_type) + "_" +
                                     std::to_string(actuator_index + 1);
            }

            const auto redundancy_it = actuator_redundancy_flags_.find(actuator.get());
            if (redundancy_it != actuator_redundancy_flags_.end()) {
                config.redundant_channel = config.redundant_channel || redundancy_it->second;
            }

            if (configured_ids.find(config.actuator_id) != configured_ids.end()) {
                AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL,
                             "Duplicate actuator identifier: " + config.actuator_id);
                initialization_failed = true;
                continue;
            }
            configured_ids[config.actuator_id] = true;

            // Initialize the actuator
            StatusCode status = actuator->initialize(config);
            if (status != StatusCode::OK) {
                AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL,
                           "Failed to initialize actuator for surface: " + surfaceTypeToString(surface_type));
                initialization_failed = true;
                continue;
            }

            // Enable the actuator
            status = actuator->setEnabled(true);
            if (status != StatusCode::OK) {
                AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL,
                             "Failed to enable actuator for surface: " + surfaceTypeToString(surface_type));
                initialization_failed = true;
                continue;
            }

            // Initialize health status
            const ActuatorConfig& act_config = actuator->getConfig();
            actuator_health_[act_config.actuator_id] = ActuatorHealth::HEALTHY;
        }

        // Initialize last commanded position to neutral
        last_commanded_positions_[surface_type] = 0.0;
    }

    if (initialization_failed) {
        for (auto& [surface_type, actuators] : actuator_map_) {
            for (auto& actuator : actuators) {
                if (actuator) {
                    actuator->setEnabled(false);
                }
            }
        }
        actuator_health_.clear();
        last_health_check_times_.clear();
        last_commanded_positions_.clear();
        failover_transient_active_ = false;
        return StatusCode::ERROR_HARDWARE_FAILURE;
    }

    // Reset metrics
    total_commands_sent_ = 0;
    failed_commands_ = 0;
    actuator_failures_ = 0;

    // PR-FCC-07: Reset resolution metrics
    resolution_metrics_.reset();
    failover_transient_metrics_.reset();

    initialized_ = true;

    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL, "Control Surface Actuator Manager initialized successfully");
    return StatusCode::OK;
}

// Add actuator
StatusCode ControlSurfaceActuatorManager::addActuator(
    ControlSurfaceType surface_type,
    std::shared_ptr<ActuatorInterface> actuator,
    bool redundant) {

    if (!actuator) {
        return StatusCode::INVALID_PARAMETER;
    }

    if (initialized_) {
        return StatusCode::ERROR_INVALID_STATE;
    }

    for (const auto& [existing_surface, actuators] : actuator_map_) {
        for (const auto& existing_actuator : actuators) {
            if (existing_actuator.get() == actuator.get()) {
                return StatusCode::ALREADY_EXISTS;
            }

            const std::string& existing_id = existing_actuator->getConfig().actuator_id;
            const std::string& new_id = actuator->getConfig().actuator_id;
            if (!existing_id.empty() && existing_id == new_id) {
                return StatusCode::ALREADY_EXISTS;
            }
        }
    }

    actuator_map_[surface_type].push_back(actuator);
    actuator_redundancy_flags_[actuator.get()] = redundant;

    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL,
                "Added actuator for surface: " + surfaceTypeToString(surface_type) +
                (redundant ? " (redundant)" : ""));

    return StatusCode::OK;
}

// Remove actuator
StatusCode ControlSurfaceActuatorManager::removeActuator(
    ControlSurfaceType surface_type,
    const std::string& actuator_id) {

    auto it = actuator_map_.find(surface_type);
    if (it == actuator_map_.end()) {
        return StatusCode::NOT_FOUND;
    }

    auto& actuators = it->second;
    auto actuator_it = std::remove_if(actuators.begin(), actuators.end(),
        [&actuator_id](const std::shared_ptr<ActuatorInterface>& act) {
            return act->getConfig().actuator_id == actuator_id;
        });

    if (actuator_it == actuators.end()) {
        return StatusCode::NOT_FOUND;
    }

    for (auto erased_it = actuator_it; erased_it != actuators.end(); ++erased_it) {
        actuator_redundancy_flags_.erase(erased_it->get());
    }
    actuators.erase(actuator_it, actuators.end());

    // Remove from health map
    actuator_health_.erase(actuator_id);
    last_health_check_times_.erase(actuator_id);

    return StatusCode::OK;
}

size_t ControlSurfaceActuatorManager::getConfiguredActuatorCount() const {
    size_t count = 0;
    for (const auto& [surface_type, actuators] : actuator_map_) {
        (void)surface_type;
        count += actuators.size();
    }
    return count;
}

std::vector<ControlSurfaceType>
ControlSurfaceActuatorManager::getConfiguredSurfaces() const {
    std::vector<ControlSurfaceType> surfaces;
    surfaces.reserve(actuator_map_.size());
    for (const auto& [surface_type, actuators] : actuator_map_) {
        if (!actuators.empty()) {
            surfaces.push_back(surface_type);
        }
    }
    return surfaces;
}

bool ControlSurfaceActuatorManager::hasRedundantPath(
    ControlSurfaceType surface_type) const {
    const auto it = actuator_map_.find(surface_type);
    return it != actuator_map_.end() && it->second.size() >= 2;
}

bool ControlSurfaceActuatorManager::hasIndependentPhysicalPaths(
    ControlSurfaceType surface_type) const {
    const auto paths = actuator_map_.find(surface_type);
    if (paths == actuator_map_.end() || paths->second.size() < 2) {
        return false;
    }

    std::set<std::string> actuator_serials;
    std::set<std::string> controller_serials;
    std::set<std::string> power_source_serials;
    std::set<std::string> io_board_serials;
    std::set<std::string> isolation_domains;

    for (const auto& actuator : paths->second) {
        if (!actuator) {
            return false;
        }

        const ActuatorHardwareIdentity identity = actuator->getHardwareIdentity();
        if (!identity.verified ||
            identity.actuator_serial_number.empty() ||
            identity.controller_serial_number.empty() ||
            identity.power_source_serial_number.empty() ||
            identity.io_board_serial_number.empty() ||
            identity.isolation_domain.empty() ||
            !actuator_serials.insert(identity.actuator_serial_number).second ||
            !controller_serials.insert(identity.controller_serial_number).second ||
            !power_source_serials.insert(identity.power_source_serial_number).second ||
            !io_board_serials.insert(identity.io_board_serial_number).second ||
            !isolation_domains.insert(identity.isolation_domain).second) {
            return false;
        }
    }

    return true;
}

bool ControlSurfaceActuatorManager::hasIndependentPhysicalPaths() const {
    if (actuator_map_.empty()) {
        return false;
    }

    return std::all_of(
        actuator_map_.begin(), actuator_map_.end(),
        [this](const auto& binding) {
            return hasIndependentPhysicalPaths(binding.first);
        });
}

std::vector<ActuatorHardwareIdentity>
ControlSurfaceActuatorManager::getHardwareIdentities() const {
    std::vector<ActuatorHardwareIdentity> identities;
    for (const auto& [surface_type, actuators] : actuator_map_) {
        (void)surface_type;
        for (const auto& actuator : actuators) {
            identities.push_back(actuator
                ? actuator->getHardwareIdentity()
                : ActuatorHardwareIdentity{});
        }
    }
    return identities;
}

StatusCode ControlSurfaceActuatorManager::sendCommands(
    const ControlSurfaceDeflections& deflections) {
    return sendCommandsInternal(deflections, false);
}

StatusCode ControlSurfaceActuatorManager::sendFailoverCommands(
    const ControlSurfaceDeflections& deflections) {
    return sendCommandsInternal(deflections, true);
}

StatusCode ControlSurfaceActuatorManager::sendCommandsInternal(
    const ControlSurfaceDeflections& deflections,
    bool failover_command) {
    AP_REQUIREMENT_TRACE("FCC-ACT-2.1", "Convert surface deflections to actuator commands");
    AP_REQUIREMENT_TRACE("FCC-ACT-2.2", "Distribute commands to all configured actuators");

    if (!initialized_) {
        AP_LOG_WARNING(Subsystem::FLIGHT_CONTROL,
                     "Actuator manager not initialized");
        return StatusCode::NOT_INITIALIZED;
    }

    auto command_start = std::chrono::steady_clock::now();
    current_commands_.clear();

    if (failover_command) {
        failover_transient_active_ = true;
        ++failover_transient_metrics_.failover_events;
    }
    const bool failover_path_active = failover_command || failover_transient_active_;
    bool failover_target_reached = failover_path_active;

    StatusCode overall_status = StatusCode::OK;
    bool any_command_failed = false;

    // Map deflections to actuator commands for each surface
    std::map<ControlSurfaceType, Degrees> deflection_map = {
        {ControlSurfaceType::ELEVATOR_LEFT, deflections.elevator_left},
        {ControlSurfaceType::ELEVATOR_RIGHT, deflections.elevator_right},
        {ControlSurfaceType::HORIZONTAL_STABILIZER, deflections.horizontal_stabilizer},
        {ControlSurfaceType::AILERON_LEFT, deflections.aileron_left},
        {ControlSurfaceType::AILERON_RIGHT, deflections.aileron_right},
        {ControlSurfaceType::RUDDER_UPPER, deflections.rudder_upper},
        {ControlSurfaceType::RUDDER_LOWER, deflections.rudder_lower},
        {ControlSurfaceType::SPOILER_LEFT, deflections.spoiler_left},
        {ControlSurfaceType::SPOILER_RIGHT, deflections.spoiler_right},
        {ControlSurfaceType::ELEVON_LEFT, deflections.elevon_left},
        {ControlSurfaceType::ELEVON_RIGHT, deflections.elevon_right},
        {ControlSurfaceType::FLAPERON_LEFT, deflections.flaperon_left},
        {ControlSurfaceType::FLAPERON_RIGHT, deflections.flaperon_right}
    };

    std::vector<ControlSurfaceType> command_surfaces;
    if (actuator_map_.empty()) {
        for (const auto& [surface_type, deflection] : deflection_map) {
            (void)deflection;
            command_surfaces.push_back(surface_type);
        }
    } else {
        command_surfaces = getConfiguredSurfaces();
    }

    size_t degraded_surface_count = 0;
    for (const ControlSurfaceType surface_type : command_surfaces) {
        const auto deflection_it = deflection_map.find(surface_type);
        const Degrees deflection = deflection_it == deflection_map.end()
            ? 0.0
            : deflection_it->second;
        Degrees reference_position = 0.0;
        bool failover_constrained = false;
        const Degrees command_deflection = failover_path_active
            ? limitFailoverDeflection(
                surface_type,
                deflection,
                reference_position,
                failover_constrained)
            : deflection;
        if (failover_path_active && failover_constrained) {
            failover_target_reached = false;
        }

        ActuatorCommand command = createActuatorCommand(surface_type, command_deflection);
        auto actuator_it = actuator_map_.find(surface_type);

        if (actuator_it == actuator_map_.end() || actuator_it->second.empty()) {
            ExtendedActuatorCommand ext_cmd;
            ext_cmd.command = command;
            ext_cmd.surface_type = surface_type;
            ext_cmd.failover_transient_constrained = failover_constrained;
            ext_cmd.requested_position = deflection;
            ext_cmd.failover_reference_position = reference_position;
            ext_cmd.actuator_id = "unconfigured_" + surfaceTypeToString(surface_type);
            ext_cmd.command_valid = false;
            ext_cmd.actuator_healthy = false;
            ext_cmd.fault_description = "No actuator configured";
            current_commands_.push_back(ext_cmd);
            last_commanded_positions_[surface_type] =
                failover_path_active && !actuator_map_.empty()
                    ? reference_position
                    : command.position;
            if (!actuator_map_.empty()) {
                any_command_failed = true;
            }
            continue;
        }

        bool delivered = false;
        size_t failed_paths = 0;
        for (auto& actuator : actuator_it->second) {
            ExtendedActuatorCommand ext_cmd;
            ext_cmd.command = command;
            ext_cmd.surface_type = surface_type;
            ext_cmd.failover_transient_constrained = failover_constrained;
            ext_cmd.requested_position = deflection;
            ext_cmd.failover_reference_position = reference_position;

            StatusCode status = StatusCode::ERROR_GENERAL;
            if (actuator) {
                const ActuatorConfig& config = actuator->getConfig();
                ext_cmd.actuator_id = config.actuator_id;
                ext_cmd.bus_device = config.bus_device;
                ext_cmd.channel_number = config.channel_number;
                ext_cmd.redundant_path = config.redundant_channel;
                status = sendCommandToActuator(actuator, command, surface_type);
            } else {
                ext_cmd.actuator_id = "null_" + surfaceTypeToString(surface_type);
                ext_cmd.fault_description = "Null actuator interface";
            }

            const auto health_it = actuator_health_.find(ext_cmd.actuator_id);
            const bool healthy = health_it != actuator_health_.end() &&
                                 health_it->second == ActuatorHealth::HEALTHY;
            ext_cmd.command_valid = status == StatusCode::OK;
            ext_cmd.actuator_healthy = status == StatusCode::OK &&
                                      actuator && actuator->isEnabled() && healthy;

            if (status == StatusCode::OK) {
                delivered = true;
            } else {
                ext_cmd.command_valid = false;
                if (ext_cmd.fault_description.empty()) {
                    ext_cmd.fault_description = "Command send failed";
                }
                ++failed_paths;
                ++failed_commands_;
                if (health_it != actuator_health_.end() &&
                    health_it->second == ActuatorHealth::HEALTHY) {
                    actuator_health_[ext_cmd.actuator_id] = ActuatorHealth::DEGRADED;
                }
            }

            current_commands_.push_back(ext_cmd);
            ++total_commands_sent_;
        }

        if (!delivered) {
            any_command_failed = true;
        } else if (failed_paths > 0) {
            ++degraded_surface_count;
        }

        last_commanded_positions_[surface_type] =
            failover_path_active && !delivered
                ? reference_position
                : command.position;
    }

    // Update timing metrics
    auto command_end = std::chrono::steady_clock::now();
    double command_time_ms = std::chrono::duration<double, std::milli>(command_end - command_start).count();
    timing_metrics_["last_command_time_ms"] = command_time_ms;
    timing_metrics_["total_commands_sent"] = static_cast<double>(total_commands_sent_);
    timing_metrics_["failed_commands"] = static_cast<double>(failed_commands_);
    timing_metrics_["degraded_surface_count"] = static_cast<double>(degraded_surface_count);
    timing_metrics_["failover_transient_events"] =
        static_cast<double>(failover_transient_metrics_.failover_events);
    timing_metrics_["failover_transient_surfaces_checked"] =
        static_cast<double>(failover_transient_metrics_.surfaces_checked);
    timing_metrics_["failover_transient_commands_constrained"] =
        static_cast<double>(failover_transient_metrics_.constrained_commands);
    timing_metrics_["failover_transient_max_applied_step_deg"] =
        failover_transient_metrics_.max_applied_step_deg;

    if (failover_path_active && failover_target_reached && !any_command_failed) {
        failover_transient_active_ = false;
    }

    last_command_time_ = command_end;

    if (any_command_failed) {
        overall_status = StatusCode::ERROR_GENERAL;
    }

    return overall_status;
}

Degrees ControlSurfaceActuatorManager::limitFailoverDeflection(
    ControlSurfaceType surface_type,
    Degrees requested_deflection,
    Degrees& reference_position,
    bool& constrained) {
    const auto previous_position_it = last_commanded_positions_.find(surface_type);
    reference_position = previous_position_it == last_commanded_positions_.end()
        ? 0.0
        : previous_position_it->second;

    if (!std::isfinite(reference_position)) {
        reference_position = 0.0;
    }

    ++failover_transient_metrics_.surfaces_checked;
    constrained = false;

    if (!std::isfinite(requested_deflection)) {
        constrained = true;
        ++failover_transient_metrics_.constrained_commands;
        return reference_position;
    }

    const double requested_step = std::abs(requested_deflection - reference_position);
    failover_transient_metrics_.max_requested_step_deg = std::max(
        failover_transient_metrics_.max_requested_step_deg,
        requested_step);

    const Degrees lower_limit = reference_position - PHYSICAL_FAILOVER_TRANSIENT_LIMIT_DEG;
    const Degrees upper_limit = reference_position + PHYSICAL_FAILOVER_TRANSIENT_LIMIT_DEG;
    const Degrees limited_deflection = std::clamp(
        requested_deflection,
        lower_limit,
        upper_limit);
    constrained = std::abs(limited_deflection - requested_deflection) > 1e-9;

    if (constrained) {
        ++failover_transient_metrics_.constrained_commands;
        failover_transient_metrics_.max_excess_step_deg = std::max(
            failover_transient_metrics_.max_excess_step_deg,
            std::max(0.0, requested_step - PHYSICAL_FAILOVER_TRANSIENT_LIMIT_DEG));
        AP_LOG_WARNING(
            Subsystem::FLIGHT_CONTROL,
            "Physical failover transient limit applied to " +
            surfaceTypeToString(surface_type) + ": requested step " +
            std::to_string(requested_step) + " degrees");
    }

    const double applied_step = std::abs(limited_deflection - reference_position);
    failover_transient_metrics_.max_applied_step_deg = std::max(
        failover_transient_metrics_.max_applied_step_deg,
        applied_step);
    if (applied_step > PHYSICAL_FAILOVER_TRANSIENT_LIMIT_DEG + 1e-9) {
        failover_transient_metrics_.all_steps_within_limit = false;
    }

    return limited_deflection;
}

// Quantize deflection angle to command resolution per PR-FCC-07
Degrees ControlSurfaceActuatorManager::quantizeToResolution(Degrees deflection_deg) {
    AP_REQUIREMENT_TRACE("PR-FCC-07", "Maintain actuator command resolution of at least 0.1 degrees");

    // Store original value for metrics
    const Degrees original = deflection_deg;

    // Quantize to ACTUATOR_COMMAND_RESOLUTION_DEG (0.1 degrees)
    // Using round-to-nearest with banker's rounding to minimize cumulative bias
    const double scale = 1.0 / ACTUATOR_COMMAND_RESOLUTION_DEG;
    const double scaled = deflection_deg * scale;

    // Round to nearest integer (standard rounding)
    // For deterministic behavior required by DO-178C, use explicit rounding
    double rounded;
    if (scaled >= 0.0) {
        rounded = std::floor(scaled + 0.5);
    } else {
        rounded = std::ceil(scaled - 0.5);
    }

    const Degrees quantized = rounded / scale;

    // Update metrics for certification
    resolution_metrics_.total_commands_quantized++;

    const double adjustment = std::abs(quantized - original);
    if (adjustment > 1e-9) {  // Non-trivial adjustment (account for floating point)
        resolution_metrics_.commands_modified_by_quantization++;
        resolution_metrics_.accumulated_quantization_error_deg += adjustment;

        if (adjustment > resolution_metrics_.max_quantization_adjustment_deg) {
            resolution_metrics_.max_quantization_adjustment_deg = adjustment;
        }
    }

    return quantized;
}

// Create actuator command from deflection angle
ActuatorCommand ControlSurfaceActuatorManager::createActuatorCommand(
    ControlSurfaceType surface_type,
    Degrees deflection_deg) {

    AP_REQUIREMENT_TRACE("FCC-ACT-2.4", "Convert deflection angle to quantized actuator command");
    AP_REQUIREMENT_TRACE("PR-FCC-07", "Apply 0.1 degree resolution to actuator position commands");

    ActuatorCommand command;
    command.timestamp = std::chrono::steady_clock::now();

    // PR-FCC-07: Quantize deflection angle to 0.1 degree resolution
    // This ensures all actuator commands maintain the minimum required resolution
    Degrees quantized_deflection = quantizeToResolution(deflection_deg);

    // Map quantized deflection angle to actuator position
    // Actuator position is normalized to range [min_position, max_position]
    // which is typically [-1.0, 1.0] or actual angle range in degrees

    // For this implementation, assume actuator accepts position in degrees
    command.position = quantized_deflection;

    // Calculate rate based on last commanded position
    auto it = last_commanded_positions_.find(surface_type);
    if (it != last_commanded_positions_.end()) {
        Degrees last_position = it->second;
        double dt = std::chrono::duration<double>(
            command.timestamp - last_command_time_).count();

        if (dt > 0.0 && dt < 1.0) {  // Sanity check on dt
            // Rate is calculated from quantized positions for consistency
            command.rate = (quantized_deflection - last_position) / dt;
        } else {
            command.rate = 0.0;
        }
    } else {
        command.rate = 0.0;
    }

    // Set force to default (not used for position-controlled actuators)
    command.force = 0.0;

    // Enable the command
    command.engage = true;

    return command;
}

// Send command to a single actuator
StatusCode ControlSurfaceActuatorManager::sendCommandToActuator(
    std::shared_ptr<ActuatorInterface> actuator,
    const ActuatorCommand& command,
    ControlSurfaceType surface_type) {

    AP_REQUIREMENT_TRACE("FCC-ACT-2.3", "Send actuator commands with error handling");

    if (!actuator || !actuator->isEnabled()) {
        return StatusCode::ERROR_GENERAL;
    }

    // Check actuator health before sending
    if (!checkActuatorHealth(actuator)) {
        AP_LOG_WARNING(Subsystem::FLIGHT_CONTROL,
                     "Actuator health check failed for surface: " + surfaceTypeToString(surface_type));
        return StatusCode::ERROR_HARDWARE_FAILURE;
    }

    // Send the command
    StatusCode status = actuator->sendCommand(command);

    if (status != StatusCode::OK) {
        AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL,
                   "Failed to send command to actuator for surface: " + surfaceTypeToString(surface_type));
    }

    return status;
}

// Get feedback for a specific surface
AggregatedActuatorFeedback ControlSurfaceActuatorManager::getFeedback(
    ControlSurfaceType surface_type) const {

    auto it = actuator_map_.find(surface_type);
    if (it == actuator_map_.end()) {
        return AggregatedActuatorFeedback();
    }

    return consolidateFeedback(it->second, surface_type);
}

// Get feedback for all surfaces
std::map<ControlSurfaceType, AggregatedActuatorFeedback>
ControlSurfaceActuatorManager::getAllFeedback() const {

    std::map<ControlSurfaceType, AggregatedActuatorFeedback> feedback_map;

    for (const auto& [surface_type, actuators] : actuator_map_) {
        feedback_map[surface_type] = consolidateFeedback(actuators, surface_type);
    }

    return feedback_map;
}

// Consolidate feedback from multiple actuators
AggregatedActuatorFeedback ControlSurfaceActuatorManager::consolidateFeedback(
    const std::vector<std::shared_ptr<ActuatorInterface>>& actuators,
    ControlSurfaceType surface_type) const {

    AggregatedActuatorFeedback feedback;
    feedback.surface_type = surface_type;
    feedback.total_actuators = static_cast<int>(actuators.size());
    feedback.num_healthy_actuators = 0;

    if (actuators.empty()) {
        feedback.position_valid = false;
        return feedback;
    }

    // Collect feedback from all actuators
    std::vector<double> positions;
    std::vector<double> rates;
    bool any_failed = false;

    for (const auto& actuator : actuators) {
        if (!actuator) {
            any_failed = true;
            continue;
        }

        ActuatorStatus status;
        StatusCode result = actuator->getStatus(status);

        if (result == StatusCode::OK && status.position_valid &&
            status.health == ActuatorHealth::HEALTHY) {
            positions.push_back(status.actual_position);
            rates.push_back(status.actual_rate);
            feedback.num_healthy_actuators++;
        } else {
            any_failed = true;
        }
    }

    feedback.any_actuator_failed = any_failed;

    // Calculate average position and rate if valid data available
    if (!positions.empty()) {
        feedback.actual_position = std::accumulate(positions.begin(), positions.end(), 0.0) / positions.size();
        feedback.actual_rate = std::accumulate(rates.begin(), rates.end(), 0.0) / rates.size();
        feedback.position_valid = true;

        // Get commanded position
        auto cmd_it = last_commanded_positions_.find(surface_type);
        if (cmd_it != last_commanded_positions_.end()) {
            feedback.commanded_position = cmd_it->second;
            feedback.position_error = feedback.actual_position - feedback.commanded_position;
        }
    } else {
        feedback.position_valid = false;
    }

    return feedback;
}

// Check if all actuators are healthy
bool ControlSurfaceActuatorManager::areAllActuatorsHealthy() const {
    for (const auto& [id, health] : actuator_health_) {
        if (health != ActuatorHealth::HEALTHY) {
            return false;
        }
    }
    return true;
}

// Get failed actuators
std::vector<std::string> ControlSurfaceActuatorManager::getFailedActuators() const {
    std::vector<std::string> failed;

    for (const auto& [id, health] : actuator_health_) {
        if (health == ActuatorHealth::FAILED) {
            failed.push_back(id);
        }
    }

    return failed;
}

// Perform self-test
StatusCode ControlSurfaceActuatorManager::performSelfTest() {
    AP_REQUIREMENT_TRACE("FCC-ACT-3.1", "Perform actuator self-tests for fault detection");

    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL, "Performing actuator self-tests");

    bool all_passed = true;

    for (auto& [surface_type, actuators] : actuator_map_) {
        for (auto& actuator : actuators) {
            if (!actuator) {
                all_passed = false;
                ++actuator_failures_;
                continue;
            }

            StatusCode status = actuator->performSelfTest();

            if (status != StatusCode::OK) {
                AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL,
                           "Self-test failed for actuator on surface: " + surfaceTypeToString(surface_type));
                actuator_health_[actuator->getConfig().actuator_id] = ActuatorHealth::FAILED;
                actuator_failures_++;
                all_passed = false;
            } else {
                actuator_health_[actuator->getConfig().actuator_id] = ActuatorHealth::HEALTHY;
            }
        }
    }

    return all_passed ? StatusCode::OK : StatusCode::FAILURE;
}

// Check actuator health
bool ControlSurfaceActuatorManager::checkActuatorHealth(std::shared_ptr<ActuatorInterface> actuator) {
    if (!actuator) {
        return false;
    }

    const std::string actuator_id = actuator->getConfig().actuator_id;
    const auto now = std::chrono::steady_clock::now();
    const auto last_check_it = last_health_check_times_.find(actuator_id);
    const auto health_it = actuator_health_.find(actuator_id);
    if (last_check_it != last_health_check_times_.end() &&
        health_it != actuator_health_.end() &&
        health_it->second == ActuatorHealth::HEALTHY &&
        now - last_check_it->second < kActuatorHealthCheckPeriod) {
        return true;
    }

    ActuatorStatus status;
    StatusCode result = actuator->getStatus(status);
    last_health_check_times_[actuator_id] = now;

    if (result != StatusCode::OK) {
        actuator_health_[actuator_id] = ActuatorHealth::FAILED;
        return false;
    }

    // Update health status
    actuator_health_[actuator_id] = status.health;

    return (status.health == ActuatorHealth::HEALTHY);
}

// Set actuator enabled
StatusCode ControlSurfaceActuatorManager::setActuatorEnabled(
    const std::string& actuator_id,
    bool enable) {

    // Find the actuator
    for (auto& [surface_type, actuators] : actuator_map_) {
        for (auto& actuator : actuators) {
            if (actuator && actuator->getConfig().actuator_id == actuator_id) {
                const StatusCode status = actuator->setEnabled(enable);
                if (status == StatusCode::OK) {
                    actuator_health_[actuator_id] = enable
                        ? ActuatorHealth::HEALTHY
                        : ActuatorHealth::DEGRADED;
                    last_health_check_times_.erase(actuator_id);
                }
                return status;
            }
        }
    }

    return StatusCode::NOT_FOUND;
}

// Get current commands
std::vector<ExtendedActuatorCommand> ControlSurfaceActuatorManager::getCurrentCommands() const {
    return current_commands_;
}

// Get actuator health status
std::map<std::string, ActuatorHealth> ControlSurfaceActuatorManager::getActuatorHealthStatus() const {
    return actuator_health_;
}

// Get timing metrics
std::map<std::string, double> ControlSurfaceActuatorManager::getTimingMetrics() const {
    return timing_metrics_;
}

// Get resolution metrics for PR-FCC-07 compliance
const ActuatorResolutionMetrics& ControlSurfaceActuatorManager::getResolutionMetrics() const {
    return resolution_metrics_;
}

// Reset resolution metrics
void ControlSurfaceActuatorManager::resetResolutionMetrics() {
    resolution_metrics_.reset();
    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL, "Resolution metrics reset for new certification period");
}

const PhysicalFailoverTransientMetrics&
ControlSurfaceActuatorManager::getFailoverTransientMetrics() const {
    return failover_transient_metrics_;
}

void ControlSurfaceActuatorManager::resetFailoverTransientMetrics() {
    failover_transient_metrics_.reset();
    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL,
                "Physical failover transient metrics reset for new certification period");
}

// Get certification report
std::string ControlSurfaceActuatorManager::getCertificationReport() const {
    std::ostringstream report;

    report << "Control Surface Actuator Manager Certification Report\n";
    report << "=====================================================\n\n";

    report << "Total Commands Sent: " << total_commands_sent_ << "\n";
    report << "Failed Commands: " << failed_commands_ << "\n";
    report << "Actuator Failures: " << actuator_failures_ << "\n";

    if (total_commands_sent_ > 0) {
        double failure_rate = (100.0 * failed_commands_) / total_commands_sent_;
        report << "Command Failure Rate: " << std::fixed << std::setprecision(2)
               << failure_rate << "%\n\n";
    }

    // PR-FCC-07 Compliance Section
    report << "PR-FCC-07 Actuator Command Resolution Compliance\n";
    report << "------------------------------------------------\n";
    report << "Required Resolution: " << std::fixed << std::setprecision(1)
           << ACTUATOR_COMMAND_RESOLUTION_DEG << " degrees\n";
    report << "Total Commands Quantized: " << resolution_metrics_.total_commands_quantized << "\n";
    report << "Commands Modified by Quantization: " << resolution_metrics_.commands_modified_by_quantization << "\n";

    if (resolution_metrics_.total_commands_quantized > 0) {
        double modification_rate = (100.0 * resolution_metrics_.commands_modified_by_quantization) /
                                   resolution_metrics_.total_commands_quantized;
        report << "Quantization Modification Rate: " << std::fixed << std::setprecision(2)
               << modification_rate << "%\n";
    }

    report << "Maximum Quantization Adjustment: " << std::fixed << std::setprecision(4)
           << resolution_metrics_.max_quantization_adjustment_deg << " degrees\n";
    report << "Accumulated Quantization Error: " << std::fixed << std::setprecision(4)
           << resolution_metrics_.accumulated_quantization_error_deg << " degrees\n";

    // Compliance status
    bool resolution_compliant = (resolution_metrics_.max_quantization_adjustment_deg <=
                                 ACTUATOR_COMMAND_RESOLUTION_DEG / 2.0 + 1e-9);
    report << "PR-FCC-07 Compliance Status: " << (resolution_compliant ? "COMPLIANT" : "NON-COMPLIANT") << "\n\n";

    report << "Physical Failover Transient Compliance\n";
    report << "Required Step Limit: " << std::fixed << std::setprecision(1)
           << PHYSICAL_FAILOVER_TRANSIENT_LIMIT_DEG << " degrees\n";
    report << "Failover Events: " << failover_transient_metrics_.failover_events << "\n";
    report << "Surfaces Checked: " << failover_transient_metrics_.surfaces_checked << "\n";
    report << "Commands Constrained: " << failover_transient_metrics_.constrained_commands << "\n";
    report << "Maximum Requested Step: " << std::fixed << std::setprecision(4)
           << failover_transient_metrics_.max_requested_step_deg << " degrees\n";
    report << "Maximum Applied Step: " << std::fixed << std::setprecision(4)
           << failover_transient_metrics_.max_applied_step_deg << " degrees\n";
    report << "Maximum Excess Step: " << std::fixed << std::setprecision(4)
           << failover_transient_metrics_.max_excess_step_deg << " degrees\n";
    const bool physical_failover_compliant =
        failover_transient_metrics_.all_steps_within_limit &&
        failover_transient_metrics_.max_applied_step_deg <=
            PHYSICAL_FAILOVER_TRANSIENT_LIMIT_DEG + 1e-9;
    report << "Physical Failover Compliance Status: "
           << (physical_failover_compliant ? "COMPLIANT" : "NON-COMPLIANT") << "\n\n";

    report << "Configured Actuators:\n";
    for (const auto& [surface_type, actuators] : actuator_map_) {
        report << "  " << surfaceTypeToString(surface_type) << ":\n";
        for (const auto& actuator : actuators) {
            const ActuatorConfig& config = actuator->getConfig();
            report << "    - ID: " << config.actuator_id << "\n";
            report << "      Type: " << static_cast<int>(config.type) << "\n";
            report << "      Enabled: " << (actuator->isEnabled() ? "Yes" : "No") << "\n";

            auto health_it = actuator_health_.find(config.actuator_id);
            if (health_it != actuator_health_.end()) {
                report << "      Health: ";
                switch (health_it->second) {
                    case ActuatorHealth::HEALTHY:
                        report << "HEALTHY\n";
                        break;
                    case ActuatorHealth::DEGRADED:
                        report << "DEGRADED\n";
                        break;
                    case ActuatorHealth::FAILED:
                        report << "FAILED\n";
                        break;
                    case ActuatorHealth::UNKNOWN:
                        report << "UNKNOWN\n";
                        break;
                }
            }
        }
    }

    report << "\nTiming Metrics:\n";
    for (const auto& [metric, value] : timing_metrics_) {
        report << "  " << metric << ": " << value << "\n";
    }

    return report.str();
}

// Reset to neutral
StatusCode ControlSurfaceActuatorManager::resetToNeutral() {
    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL, "Resetting all actuators to neutral position");

    ControlSurfaceDeflections neutral_deflections;
    return sendCommands(neutral_deflections);
}

// Emergency shutdown
StatusCode ControlSurfaceActuatorManager::emergencyShutdown() {
    AP_LOG_WARNING(Subsystem::FLIGHT_CONTROL, "Emergency shutdown of all actuators");

    bool all_disabled = true;

    for (auto& [surface_type, actuators] : actuator_map_) {
        for (auto& actuator : actuators) {
            if (!actuator) {
                all_disabled = false;
                continue;
            }

            StatusCode status = actuator->setEnabled(false);
            if (status != StatusCode::OK) {
                all_disabled = false;
            } else {
                actuator_health_[actuator->getConfig().actuator_id] = ActuatorHealth::DEGRADED;
            }
        }
    }

    return all_disabled ? StatusCode::OK : StatusCode::ERROR_GENERAL;
}

// Surface type to string
std::string ControlSurfaceActuatorManager::surfaceTypeToString(ControlSurfaceType type) const {
    switch (type) {
        case ControlSurfaceType::ELEVATOR_LEFT: return "Elevator Left";
        case ControlSurfaceType::ELEVATOR_RIGHT: return "Elevator Right";
        case ControlSurfaceType::HORIZONTAL_STABILIZER: return "Horizontal Stabilizer";
        case ControlSurfaceType::AILERON_LEFT: return "Aileron Left";
        case ControlSurfaceType::AILERON_RIGHT: return "Aileron Right";
        case ControlSurfaceType::RUDDER_UPPER: return "Rudder Upper";
        case ControlSurfaceType::RUDDER_LOWER: return "Rudder Lower";
        case ControlSurfaceType::SPOILER_LEFT: return "Spoiler Left";
        case ControlSurfaceType::SPOILER_RIGHT: return "Spoiler Right";
        case ControlSurfaceType::ELEVON_LEFT: return "Elevon Left";
        case ControlSurfaceType::ELEVON_RIGHT: return "Elevon Right";
        case ControlSurfaceType::FLAPERON_LEFT: return "Flaperon Left";
        case ControlSurfaceType::FLAPERON_RIGHT: return "Flaperon Right";
        case ControlSurfaceType::CUSTOM: return "Custom Surface";
        default: return "Unknown Surface";
    }
}

// Get default actuator config
ActuatorConfig ControlSurfaceActuatorManager::getDefaultActuatorConfig(ControlSurfaceType type) const {
    return createSurfaceActuatorConfig(type);
}

// Factory method - simulated configuration
std::unique_ptr<ControlSurfaceActuatorManager>
ControlSurfaceActuatorManagerFactory::createSimulatedConfiguration() {

    auto manager = createPathConfiguration(
        "SIMULATED_CONTROL_SURFACE_BUS", "", false, true);
    if (!manager) {
        AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL,
                     "Failed to create simulated control surface actuator configuration");
        return nullptr;
    }

    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL,
                "Created simulated actuator manager configuration");

    return manager;
}

// Factory method - CAN-FD configuration
std::unique_ptr<ControlSurfaceActuatorManager>
ControlSurfaceActuatorManagerFactory::createCANFDConfiguration(
    const std::string& can_device) {

    auto manager = createPathConfiguration(can_device, "", false, false);
    if (!manager) {
        AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL,
                     "Failed to create CAN actuator manager configuration");
        return nullptr;
    }

    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL,
                "Created CAN actuator manager configuration on device: " + can_device);

    return manager;
}

// Factory method - redundant configuration
std::unique_ptr<ControlSurfaceActuatorManager>
ControlSurfaceActuatorManagerFactory::createRedundantConfiguration(
    const std::string& primary_device,
    const std::string& redundant_device) {

    auto manager = createPathConfiguration(
        primary_device, redundant_device, true, false);
    if (!manager) {
        AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL,
                     "Failed to create redundant control surface actuator configuration");
        return nullptr;
    }

    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL,
                "Created redundant actuator manager configuration. Primary: " + primary_device +
                ", Secondary: " + redundant_device);

    return manager;
}

} // namespace ap
