#include "control_surface_actuator_manager.h"
#include "control_path_lock.h"
#include "logger.h"
#include "certification.h"
#include <algorithm>
#include <numeric>
#include <sstream>
#include <iomanip>
#include <limits>
#include <cmath>
#include <set>
#include <utility>

namespace ap {

namespace {

constexpr auto kActuatorHealthCheckPeriod = std::chrono::milliseconds(50);
constexpr auto kTransferFeedbackPeriod = std::chrono::milliseconds(20);

}

bool ControlSurfaceActuatorManager::readHealthyFeedback(
    ActuatorInterface& actuator, ActuatorStatus& status) {
    // A successful driver return must include a measurement and its sample time.
    status.timestamp = {};
    status.health = ActuatorHealth::UNKNOWN;
    status.position_valid = false;
    status.rate_valid = false;
    if (!actuator.isEnabled() || actuator.getStatus(status) != StatusCode::OK) {
        return false;
    }
    const auto& config = actuator.getConfig();
    const auto now = std::chrono::steady_clock::now();
    return status.timestamp != TimePoint{} && status.timestamp <= now &&
           status.timestamp > now - kActuatorHealthCheckPeriod &&
           status.health == ActuatorHealth::HEALTHY && status.fault_code == 0 &&
           status.position_valid && status.rate_valid &&
           std::isfinite(status.actual_position) && std::isfinite(status.actual_rate) &&
           status.actual_position >= config.min_position &&
           status.actual_position <= config.max_position;
}

namespace {

using Frame = ControlSurfaceDeflections;

struct SurfaceFields {
    Degrees Frame::*position;
    Degrees Frame::*rate = nullptr;
    DegreesPerSecond ControlSurfaceRateLimits::*limit = nullptr;

    std::optional<DegreesPerSecond> rateLimit(const Frame& frame) const noexcept {
        if (!frame.rate_limits || !limit) return std::nullopt;
        return (*frame.rate_limits).*limit;
    }
};

constexpr SurfaceFields surfaceFields(ControlSurfaceType type) {
    switch (type) {
        case ControlSurfaceType::ELEVATOR_LEFT:
            return {&Frame::elevator_left, &Frame::elevator_left_rate, &ControlSurfaceRateLimits::elevator};
        case ControlSurfaceType::ELEVATOR_RIGHT:
            return {&Frame::elevator_right, &Frame::elevator_right_rate, &ControlSurfaceRateLimits::elevator};
        case ControlSurfaceType::HORIZONTAL_STABILIZER:
            return {&Frame::horizontal_stabilizer};
        case ControlSurfaceType::AILERON_LEFT:
            return {&Frame::aileron_left, &Frame::aileron_left_rate, &ControlSurfaceRateLimits::aileron};
        case ControlSurfaceType::AILERON_RIGHT:
            return {&Frame::aileron_right, &Frame::aileron_right_rate, &ControlSurfaceRateLimits::aileron};
        case ControlSurfaceType::RUDDER_UPPER:
            return {&Frame::rudder_upper, &Frame::rudder_rate, &ControlSurfaceRateLimits::rudder};
        case ControlSurfaceType::RUDDER_LOWER:
            return {&Frame::rudder_lower};
        case ControlSurfaceType::SPOILER_LEFT:
            return {&Frame::spoiler_left};
        case ControlSurfaceType::SPOILER_RIGHT:
            return {&Frame::spoiler_right};
        case ControlSurfaceType::ELEVON_LEFT:
            return {&Frame::elevon_left};
        case ControlSurfaceType::ELEVON_RIGHT:
            return {&Frame::elevon_right};
        case ControlSurfaceType::FLAPERON_LEFT:
            return {&Frame::flaperon_left};
        case ControlSurfaceType::FLAPERON_RIGHT:
            return {&Frame::flaperon_right};
        default:
            return {nullptr};
    }
}

constexpr double kCommandScale = 1.0 / ACTUATOR_COMMAND_RESOLUTION_DEG;

bool validReference(Degrees value) {
    const double scaled = value * kCommandScale;
    return std::isfinite(scaled) && std::abs(scaled - std::round(scaled)) <= 1e-9;
}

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

ActuatorInventoryEntry inventoryEntry(ControlSurfaceType surface, size_t index,
                                      const std::shared_ptr<ActuatorInterface>& actuator) {
    ActuatorInventoryEntry entry;
    entry.surface = surface;
    entry.actuator = actuator;
    if (actuator) {
        try {
            entry.actuator_id = actuator->getConfig().actuator_id;
            entry.identity_valid = !entry.actuator_id.empty();
        } catch (...) {
            entry.self_test_status = StatusCode::ERROR_HARDWARE_FAILURE;
        }
    }
    if (!entry.identity_valid) {
        entry.actuator_id = surfaceIdentifier(surface) + "_" + std::to_string(index + 1);
    }
    return entry;
}

ActuatorConfig createSurfaceActuatorConfig(ControlSurfaceType type) {
    ActuatorConfig config;
    const auto apply_limits = [&](const ControlSurfaceParameters& limits) {
        config.min_position = limits.min_deflection_deg;
        config.max_position = limits.max_deflection_deg;
        config.max_rate = limits.max_rate_deg_per_sec;
    };

    switch (type) {
        case ControlSurfaceType::ELEVATOR_LEFT:
        case ControlSurfaceType::ELEVATOR_RIGHT:
        case ControlSurfaceType::ELEVON_LEFT:
        case ControlSurfaceType::ELEVON_RIGHT:
            config.type = ActuatorType::ELEVATOR;
            apply_limits(CONVENTIONAL_SURFACE_LIMITS.elevator);
            break;

        case ControlSurfaceType::AILERON_LEFT:
        case ControlSurfaceType::AILERON_RIGHT:
        case ControlSurfaceType::FLAPERON_LEFT:
        case ControlSurfaceType::FLAPERON_RIGHT:
            config.type = ActuatorType::AILERON;
            apply_limits(CONVENTIONAL_SURFACE_LIMITS.aileron);
            break;

        case ControlSurfaceType::RUDDER_UPPER:
        case ControlSurfaceType::RUDDER_LOWER:
            config.type = ActuatorType::RUDDER;
            apply_limits(CONVENTIONAL_SURFACE_LIMITS.rudder);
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
            manager->addActuator(surface, primary, false) != StatusCode::OK) {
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
      actuator_failures_(0) {}

// Initialize
StatusCode ControlSurfaceActuatorManager::initialize() {
    std::scoped_lock lock(operation_mutex_, topology_mutex_);
    AP_REQUIREMENT_TRACE("FCC-ACT-1.1", "Initialize actuator manager for control surface command distribution");
    AP_REQUIREMENT_TRACE("FCC-ACT-1.2", "Configure actuator health monitoring and fault detection");

    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL, "Initializing Control Surface Actuator Manager");

    if (initialized_) {
        return StatusCode::OK;
    }

    if (actuator_map_.empty()) {
        AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL, "No actuator paths configured");
        return StatusCode::ERROR_INSUFFICIENT_REDUNDANCY;
    }

    actuator_health_.clear();
    delivery_history_.clear();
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

            const ActuatorConfig& act_config = actuator->getConfig();
            if (act_config.actuator_id != config.actuator_id || !actuator->isEnabled() ||
                !std::isfinite(act_config.min_position) ||
                !std::isfinite(act_config.max_position) ||
                act_config.min_position >= act_config.max_position ||
                !std::isfinite(act_config.max_rate) || act_config.max_rate <= 0.0) {
                AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL, "Invalid active actuator configuration");
                initialization_failed = true;
                continue;
            }
            actuator_health_[act_config.actuator_id] = ActuatorHealth::HEALTHY;
        }

        delivery_history_.try_emplace(surface_type);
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
        delivery_history_.clear();
        return StatusCode::ERROR_HARDWARE_FAILURE;
    }

    // Reset metrics
    total_commands_sent_ = 0;
    failed_commands_ = 0;
    actuator_failures_ = 0;

    // PR-FCC-07: Reset resolution metrics
    resolution_metrics_.reset();
    failover_transient_metrics_.reset();

    pending_commands_.reserve(configured_ids.size());
    pending_feedback_.reserve(configured_ids.size());
    path_history_.resize(configured_ids.size());
    {
        std::lock_guard<std::mutex> snapshot_lock(snapshot_mutex_);
        current_commands_.reserve(configured_ids.size());
        current_feedback_.reserve(configured_ids.size());
    }
    initialized_ = true;

    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL, "Control Surface Actuator Manager initialized successfully");
    return StatusCode::OK;
}

// Add actuator
StatusCode ControlSurfaceActuatorManager::addActuator(
    ControlSurfaceType surface_type,
    std::shared_ptr<ActuatorInterface> actuator,
    bool redundant) {
    std::scoped_lock lock(operation_mutex_, topology_mutex_);

    if (!actuator || !surfaceFields(surface_type).position) {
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
    std::scoped_lock lock(operation_mutex_, topology_mutex_);
    if (initialized_) {
        return StatusCode::ERROR_INVALID_STATE;
    }

    auto it = actuator_map_.find(surface_type);
    if (it == actuator_map_.end()) {
        return StatusCode::NOT_FOUND;
    }

    auto& actuators = it->second;
    auto actuator_it = std::find_if(actuators.begin(), actuators.end(),
        [&actuator_id](const std::shared_ptr<ActuatorInterface>& act) {
            return act->getConfig().actuator_id == actuator_id;
        });

    if (actuator_it == actuators.end()) {
        return StatusCode::NOT_FOUND;
    }

    actuator_redundancy_flags_.erase(actuator_it->get());
    actuators.erase(actuator_it);
    if (actuators.empty()) {
        actuator_map_.erase(it);
    }

    return StatusCode::OK;
}

size_t ControlSurfaceActuatorManager::getConfiguredActuatorCount() const {
    std::lock_guard<std::mutex> lock(topology_mutex_);
    size_t count = 0;
    for (const auto& [surface_type, actuators] : actuator_map_) {
        (void)surface_type;
        count += actuators.size();
    }
    return count;
}

std::vector<ActuatorInventoryEntry>
ControlSurfaceActuatorManager::getConfiguredActuatorInventory() const {
    std::lock_guard<std::mutex> lock(topology_mutex_);
    std::vector<ActuatorInventoryEntry> inventory;
    for (const auto& [surface, actuators] : actuator_map_) {
        for (size_t index = 0; index < actuators.size(); ++index) {
            inventory.push_back(inventoryEntry(surface, index, actuators[index]));
        }
    }
    return inventory;
}

std::vector<ControlSurfaceType>
ControlSurfaceActuatorManager::getConfiguredSurfaces() const {
    std::lock_guard<std::mutex> lock(topology_mutex_);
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
    std::lock_guard<std::mutex> lock(topology_mutex_);
    const auto it = actuator_map_.find(surface_type);
    return it != actuator_map_.end() && it->second.size() >= 2;
}

bool ControlSurfaceActuatorManager::hasIndependentPhysicalPaths(
    ControlSurfaceType surface_type) const {
    std::lock_guard<std::mutex> lock(topology_mutex_);
    return independentPathsLocked(surface_type);
}

bool ControlSurfaceActuatorManager::independentPathsLocked(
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
        if (!identity.verified || !identity.enforces_command_deadline ||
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
    std::lock_guard<std::mutex> lock(topology_mutex_);
    if (actuator_map_.empty()) {
        return false;
    }

    return std::all_of(
        actuator_map_.begin(), actuator_map_.end(),
        [this](const auto& binding) {
            return independentPathsLocked(binding.first);
        });
}

std::vector<ActuatorHardwareIdentity>
ControlSurfaceActuatorManager::getHardwareIdentities() const {
    std::lock_guard<std::mutex> lock(topology_mutex_);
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

StatusCode ControlSurfaceActuatorManager::sendFailoverCommands(
    const ControlSurfaceDeflections& deflections,
    const ControlSurfaceDeflections& last_accepted) {
    return sendCommandsInternal(deflections, true, &last_accepted);
}

void ControlSurfaceActuatorManager::invalidateCommands(const std::string* actuator_id) {
    std::lock_guard<std::mutex> lock(snapshot_mutex_);
    for (auto& path : current_commands_) {
        if (!actuator_id || path.actuator_id == *actuator_id) {
            path.command_valid = false;
            path.actuator_healthy = false;
        }
    }
}

StatusCode ControlSurfaceActuatorManager::sendCommandsInternal(
    const ControlSurfaceDeflections& deflections,
    bool failover_command,
    const ControlSurfaceDeflections* last_accepted,
    SendPermit* permit) {
    std::unique_lock<std::mutex> lock(operation_mutex_, std::defer_lock);
    if (permit) {
        if (!lock.try_lock()) return StatusCode::ERROR_TIMEOUT;
        if (!permit->check()) return StatusCode::ERROR_TIMING_VIOLATION;
    } else {
        lock.lock();
    }
    AP_REQUIREMENT_TRACE("FR-FCC-03", "Track acceptance on each configured actuator path");
    AP_REQUIREMENT_TRACE("IR-FCC-02", "Distribute commands to all configured actuators");
    AP_REQUIREMENT_TRACE("SR-FCC-07", "Bound transfer from measured surface positions");

    if (!initialized_) {
        return StatusCode::NOT_INITIALIZED;
    }
    const auto command_start = std::chrono::steady_clock::now();
    if (last_accepted && (!failover_command || last_accepted->timestamp <= TimePoint{} ||
                          last_accepted->timestamp > command_start)) {
        invalidateCommands();
        return StatusCode::INVALID_PARAMETER;
    }
    // Reject malformed frames before writing any part of a command to a driver.
    for (const auto& binding : actuator_map_) {
        const auto fields = surfaceFields(binding.first);
        const auto limit = fields.rateLimit(deflections);
        if (!fields.position || !std::isfinite((deflections.*fields.position) * kCommandScale) ||
            (limit && (!std::isfinite(*limit) || *limit <= 0.0 || !std::isfinite(deflections.*fields.rate))) ||
            (last_accepted && !validReference(last_accepted->*fields.position))) {
            invalidateCommands();
            return StatusCode::INVALID_PARAMETER;
        }
    }

    if (failover_command) {
        ++failover_transient_metrics_.failover_events;
    }
    ControlSurfaceDeflections reference;
    reference.timestamp = TimePoint{};
    reference.rate_limits = deflections.rate_limits;
    reference.elevator_saturated = deflections.elevator_saturated;
    reference.aileron_saturated = deflections.aileron_saturated;
    reference.rudder_saturated = deflections.rudder_saturated;
    bool any_command_failed = false;
    size_t degraded_surface_count = 0;
    TimePoint oldest_feedback = command_start;
    size_t path_index = 0;
    pending_commands_.resize(actuator_health_.size());
    pending_feedback_.resize(actuator_health_.size());

    const auto release = permit ? permit->release : failover::FeedbackExchange::Release{};
    bool monitoring = false;
    // Sample each physical path exactly once before either board writes.
    for (const auto& [surface_type, actuators] : actuator_map_) {
        const auto& history = delivery_history_.at(surface_type);
        const bool guarded = failover_command || history.recovering || history.origin || history.slewing;
        monitoring = monitoring || guarded;
        auto& feedback = measurements_[static_cast<size_t>(surface_type)];
        feedback = {};
        for (const auto& actuator : actuators) {
            auto& sample = path_history_[path_index].sample_time;
            auto& observation = pending_feedback_[path_index++];
            const auto& config = actuator->getConfig();
            observation.surface = surface_type;
            observation.actuator_id = config.actuator_id;
            observation.feedback = {};
            observation.operational = false;
            try {
                if (!permit || permit->check()) {
                    observation.operational = readHealthyFeedback(*actuator, observation.feedback);
                }
            } catch (...) {
                observation.operational = false;
            }
            if (!observation.operational) continue;
            const auto stamp = observation.feedback.timestamp;
            if (guarded || release.exchange) {
                if (stamp <= sample || stamp < std::chrono::steady_clock::now() - kTransferFeedbackPeriod) {
                    observation.operational = false;
                    continue;
                }
                feedback.positions.add(observation.feedback.actual_position, config.position_tolerance);
                feedback.transfer = failover_command || history.recovering;
                feedback.oldest = std::min(feedback.oldest, stamp);
            }
            sample = std::max(sample, stamp);
        }
    }
    if (release.exchange &&
        !release.exchange->compare(release.sequence, measurements_, monitoring)) {
        invalidateCommands();
        return StatusCode::ERROR_TIMING_VIOLATION;
    }

    path_index = 0;
    for (const auto& [surface_type, actuators] : actuator_map_) {
        const auto fields = surfaceFields(surface_type);
        auto& history = delivery_history_.at(surface_type);
        const size_t surface_begin = path_index;
        const auto& feedback = measurements_[static_cast<size_t>(surface_type)];
        const bool transfer = failover_command || history.recovering ||
                              (feedback.transfer && !history.origin);
        const bool limit_step = transfer || history.origin || history.slewing ||
                                feedback.positions.disagrees();
        const bool use_peer = last_accepted && last_accepted->timestamp > history.timestamp;
        const Degrees previous = use_peer ? last_accepted->*fields.position : history.position;
        const auto previous_time = use_peer ? last_accepted->timestamp : history.timestamp;
        const Degrees requested = deflections.*fields.position;
        const bool revoked = permit && permit->revoked;
        const auto decision = limit_step && !revoked
            ? limitFailoverDeflection(history, actuators, surface_begin, requested,
                                      command_start, transfer, previous, previous_time, feedback)
            : SurfaceDecision{requested, previous, previous};
        auto command = createActuatorCommand(decision.measured, previous_time,
                                             decision.target, command_start);
        command.engage = !decision.fault;
        if (permit) command.valid_until = permit->deadline;
        // Position rounding can increase the apparent rate between accepted commands.
        auto max_rate = std::numeric_limits<DegreesPerSecond>::max();
        for (const auto& actuator : actuators) {
            max_rate = std::min(max_rate, actuator->getConfig().max_rate);
        }
        if (const auto limit = fields.rateLimit(deflections)) {
            max_rate = std::min(max_rate, *limit);
            command.rate_limit = max_rate;
            if (!limit_step && previous_time == TimePoint{} && command.position != previous) {
                command.rate = deflections.*fields.rate;
            }
        }
        command.rate = std::clamp(command.rate, -max_rate, max_rate);

        size_t accepted_paths = 0;
        for (const auto& actuator : actuators) {
            auto& observation = pending_feedback_[path_index];
            auto& path = pending_commands_[path_index++];
            const auto& config = actuator->getConfig();
            path.actuator_id = config.actuator_id;
            path.bus_device = config.bus_device;
            path.channel_number = config.channel_number;
            path.redundant_path = actuator_redundancy_flags_.at(actuator.get());
            path.surface_type = surface_type;
            path.command = command;
            path.requested_position = requested;
            path.failover_reference_position = history.origin && observation.operational
                ? path_history_[path_index - 1].movement.reference() : decision.reference;
            path.failover_transient_constrained = decision.constrained;
            if (decision.fault) {
                path.actuator_healthy = false;
                path.command_valid = false;
                path.fault_description = decision.fault;
                observation.health = observation.operational ? ActuatorHealth::DEGRADED : ActuatorHealth::FAILED;
                observation.operational = false;
                actuator_health_.at(path.actuator_id) = observation.health;
                ++failed_commands_;
                ++total_commands_sent_;
                continue;
            }
            StatusCode status = StatusCode::ERROR_GENERAL;
            bool actuator_enabled = false;
            bool driver_threw = false;
            try {
                status = sendCommandToActuator(*actuator, command, observation, permit);
                actuator_enabled = actuator->isEnabled();
            } catch (...) {
                driver_threw = true;
                observation.operational = false;
                observation.health = ActuatorHealth::FAILED;
            }
            if (observation.operational) {
                oldest_feedback = std::min(oldest_feedback, observation.feedback.timestamp);
            }
            if (permit && permit->revoked) {
                path.actuator_healthy = false;
                path.command_valid = false;
                path.fault_description = "Delivery authority expired";
                continue;
            }
            auto health_entry = actuator_health_.find(path.actuator_id);
            if (health_entry == actuator_health_.end()) {
                path.actuator_healthy = false;
                path.command_valid = false;
                path.fault_description = "Actuator health registration is missing";
                any_command_failed = true;
                continue;
            }
            auto& health = health_entry->second;
            if (driver_threw) health = ActuatorHealth::FAILED;
            path.actuator_healthy = status == StatusCode::OK &&
                actuator_enabled && health == ActuatorHealth::HEALTHY;
            path.command_valid = path.actuator_healthy;
            if (path.command_valid) {
                ++accepted_paths;
                path.fault_description.clear();
            } else {
                path.fault_description = driver_threw
                    ? "Actuator path raised an exception"
                    : "Command send failed";
                ++failed_commands_;
                if (health == ActuatorHealth::HEALTHY) {
                    health = ActuatorHealth::DEGRADED;
                }
            }
            observation.health = health;
            ++total_commands_sent_;
        }

        // A failed send cannot advance a surface reference, even on the normal path.
        history.recovering = accepted_paths == 0;
        if (accepted_paths == 0) {
            any_command_failed = true;
        } else {
            if (accepted_paths < actuators.size()) {
                ++degraded_surface_count;
            }
            if (limit_step) {
                const double step = std::abs(command.position - decision.reference);
                auto& metrics = failover_transient_metrics_;
                metrics.max_applied_step_deg = std::max(metrics.max_applied_step_deg, step);
                if (step > PHYSICAL_FAILOVER_TRANSIENT_LIMIT_DEG + 1e-9) {
                    metrics.all_steps_within_limit = false;
                }
            }
            history.slewing = decision.constrained;
            history.position = command.position;
            history.timestamp = command.timestamp;
            if (fields.rate) {
                reference.*fields.rate = command.rate;
            }
        }
        for (size_t i = surface_begin; i < path_index; ++i) {
            pending_feedback_[i].commanded_position = history.position;
        }
        reference.*fields.position = history.position;
        reference.timestamp = std::max(reference.timestamp, history.timestamp);
    }

    bool expired = permit && !permit->check();
    {
        auto snapshot_lock = lockWithDeadline(
            snapshot_mutex_, permit ? permit->deadline : TimePoint::max());
        if (!snapshot_lock.owns_lock()) return StatusCode::ERROR_TIMEOUT;
        current_commands_.swap(pending_commands_);
        current_feedback_.swap(pending_feedback_);
        feedback_time_ = availableForEachSurface(current_feedback_) ? oldest_feedback : TimePoint{};
        published_metrics_.resolution = resolution_metrics_;
        published_metrics_.failover = failover_transient_metrics_;
        published_metrics_.total = total_commands_sent_;
        published_metrics_.failed = failed_commands_;
        published_metrics_.actuator_failures = actuator_failures_;
        published_metrics_.degraded_surfaces = degraded_surface_count;
        published_metrics_.duration_ms = std::chrono::duration<double, std::milli>(
            std::chrono::steady_clock::now() - command_start).count();
        if (reference.timestamp != TimePoint{}) {
            failover_reference_ = reference;
        }
        // The caller's predicate can read actuator state. Never invoke it
        // under the snapshot lock.
        expired = expired || (permit && std::chrono::steady_clock::now() >= permit->deadline);
        if (!any_command_failed && !expired) {
            last_accepted_ = reference;
            if (permit && permit->accepted_command_time) {
                *permit->accepted_command_time = reference.timestamp;
            }
        }
    }

    if (expired) return StatusCode::ERROR_TIMING_VIOLATION;
    return any_command_failed ? StatusCode::ERROR_GENERAL : StatusCode::OK;
}

ControlSurfaceActuatorManager::SurfaceDecision
ControlSurfaceActuatorManager::limitFailoverDeflection(
    SurfaceHistory& history, const SurfaceActuators& actuators,
    size_t begin, Degrees requested, TimePoint command_start,
    bool transfer, Degrees previous, TimePoint previous_time,
    const failover::SurfaceFeedback& feedback) {
    AP_REQUIREMENT_TRACE("FR-FCC-07", "Intersect measured travel and installed actuator limits");
    AP_REQUIREMENT_TRACE("SR-FCC-07", "Monitor physical displacement through transfer and settling");
    auto& metrics = failover_transient_metrics_;
    ++metrics.surfaces_checked;
    const auto sample = feedback.positions.agreed();
    history.disagreement = feedback.positions.disagrees();
    if (history.disagreement) {
        ++metrics.feedback_disagreements;
        return {0.0, 0.0, 0.0, true, "Actuator positions disagree"};
    }
    if (!sample || feedback.oldest < std::chrono::steady_clock::now() - kTransferFeedbackPeriod) {
        ++metrics.missing_measurements;
        return {0.0, 0.0, 0.0, true, "Physical position unavailable"};
    }

    failover::TrackingError tracking;
    if (previous_time != TimePoint{}) {
        tracking.observe(previous, sample->low, feedback.positions.tolerance());
        tracking.observe(previous, sample->high, feedback.positions.tolerance());
    }
    const Degrees measured = (sample->low + sample->high) / 2.0;
    metrics.max_tracking_error_deg = std::max(metrics.max_tracking_error_deg, tracking.maximum());
    if (tracking.outsideTolerance()) ++metrics.tracking_errors;

    if (transfer) {
        // A repeated transfer prolongs protection without restoring any travel.
        history.window.start(command_start);
        if (!history.origin) {
            history.origin = sample;
            history.low_movement = {};
            history.high_movement = {};
            for (size_t i = 0; i < actuators.size(); ++i) {
                path_history_[begin + i].movement = {};
            }
        }
    }

    const auto origin = history.origin.value_or(*sample);
    failover::CommandBounds bounds(origin);
    if (history.origin) {
        // Track the surface across loss of a path and each independent sensor
        // so opposing changes cannot disappear in the combined reading.
        const auto observe = [&](failover::TravelMonitor& motion, Degrees position) {
            motion.observe(position);
            metrics.max_measured_displacement_deg = std::max(
                metrics.max_measured_displacement_deg, motion.displacement());
            metrics.max_cumulative_travel_deg = std::max(
                metrics.max_cumulative_travel_deg, motion.travel());
            if (motion.exceeded()) history.exceeded = true;
            bounds.restrictTo(position - motion.remaining(), position + motion.remaining());
        };
        observe(history.low_movement, sample->low);
        observe(history.high_movement, sample->high);
        // A change in sensor ordering must not hide an excursion on the other board.
        const auto excursion = std::max(sample->high - origin.low, origin.high - sample->low);
        if (excursion > PHYSICAL_FAILOVER_TRANSIENT_LIMIT_DEG + failover::measurement_roundoff) {
            history.exceeded = true;
            metrics.max_measured_displacement_deg = std::max(
                metrics.max_measured_displacement_deg, excursion);
        }
        for (size_t i = 0; i < actuators.size(); ++i) {
            const auto& path = pending_feedback_[begin + i];
            if (path.operational) {
                observe(path_history_[begin + i].movement, path.feedback.actual_position);
            }
        }
        if (history.exceeded) {
            ++metrics.measured_violations;
            metrics.all_steps_within_limit = false;
            return {measured, (origin.low + origin.high) / 2.0, measured, true,
                    "Physical failover travel exceeded"};
        }
        // Validate the final reading before releasing the fixed reference.
        if (!transfer && history.window.canRelease(feedback.oldest, history.timestamp,
                                                   !tracking.outsideTolerance())) {
            history.origin.reset();
            bounds = failover::CommandBounds(*sample);
        }
    }

    for (const auto& actuator : actuators) {
        const auto& config = actuator->getConfig();
        bounds.restrictTo(config.min_position, config.max_position);
    }
    tracking.constrain(bounds);
    const auto reference = history.origin.value_or(*sample);
    const auto target = bounds.limit(requested);
    if (!target) {
        return {measured, (reference.low + reference.high) / 2.0, measured, true,
                "No admissible actuator position"};
    }
    const Degrees limiting_position = *target > (reference.low + reference.high) / 2.0
        ? reference.low : reference.high;
    const auto requested_step = std::max(std::abs(requested - reference.low),
                                         std::abs(requested - reference.high));
    metrics.max_requested_step_deg = std::max(metrics.max_requested_step_deg, requested_step);
    const bool constrained = *target != std::round(requested * kCommandScale) / kCommandScale;
    if (constrained) {
        ++metrics.constrained_commands;
        metrics.max_excess_step_deg = std::max(metrics.max_excess_step_deg,
            requested_step - PHYSICAL_FAILOVER_TRANSIENT_LIMIT_DEG);
    }
    return {*target, limiting_position, measured, constrained};
}

// Quantize deflection angle to command resolution per PR-FCC-07
Degrees ControlSurfaceActuatorManager::quantizeToResolution(Degrees deflection_deg) {
    AP_REQUIREMENT_TRACE("PR-FCC-07", "Maintain actuator command resolution of at least 0.1 degrees");

    // Store original value for metrics
    const Degrees original = deflection_deg;

    // Quantize to ACTUATOR_COMMAND_RESOLUTION_DEG (0.1 degrees)
    // Using round-to-nearest with banker's rounding to minimize cumulative bias
    const double scale = kCommandScale;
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
    Degrees position,
    TimePoint previous_time,
    Degrees deflection_deg,
    TimePoint timestamp) {
    AP_REQUIREMENT_TRACE("FCC-ACT-2.4", "Convert deflection angle to quantized actuator command");
    AP_REQUIREMENT_TRACE("PR-FCC-07", "Apply 0.1 degree resolution to actuator position commands");

    ActuatorCommand command;
    command.timestamp = timestamp;
    command.position = quantizeToResolution(deflection_deg);
    if (previous_time != TimePoint{} && timestamp > previous_time) {
        const double dt = std::chrono::duration<double>(timestamp - previous_time).count();
        command.rate = (command.position - position) / dt;
    }
    command.engage = true;

    return command;
}

// Send command to a single actuator
StatusCode ControlSurfaceActuatorManager::sendCommandToActuator(
    ActuatorInterface& actuator,
    const ActuatorCommand& command,
    ActuatorPathStatus& path,
    SendPermit* permit) {
    AP_REQUIREMENT_TRACE("FCC-ACT-2.3", "Send actuator commands with error handling");
    if (permit && !permit->check()) return StatusCode::ERROR_TIMING_VIOLATION;
    auto& health = actuator_health_.at(path.actuator_id);
    const bool was_healthy = health == ActuatorHealth::HEALTHY;
    health = path.operational ? ActuatorHealth::HEALTHY : ActuatorHealth::FAILED;
    const auto& config = actuator.getConfig();
    if (!std::isfinite(command.rate) || !std::isfinite(command.position) ||
        command.position < config.min_position || command.position > config.max_position) {
        return StatusCode::INVALID_PARAMETER;
    }
    StatusCode status = StatusCode::ERROR_HARDWARE_FAILURE;
    if (path.operational) {
        if (permit && !permit->check()) return StatusCode::ERROR_TIMING_VIOLATION;
        status = actuator.sendCommand(command);
        path.operational = actuator.isEnabled();
    }
    if (status != StatusCode::OK && was_healthy) {
        AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL,
                     "Actuator path rejected command for " + surfaceTypeToString(path.surface) +
                     " on " + config.actuator_id);
    }
    return status;
}

void ControlSurfaceActuatorManager::clearFeedbackSnapshot() {
    std::lock_guard<std::mutex> lock(snapshot_mutex_);
    feedback_time_ = {};
    published_metrics_.actuator_failures = actuator_failures_;
}

std::vector<ActuatorPathStatus> ControlSurfaceActuatorManager::inspectActuatorPaths() const {
    // A live dispatcher samples every path. Readers of that frame do no driver I/O
    // and never own the writer lock. Idle managers still need live standby checks.
    {
        std::lock_guard<std::mutex> lock(snapshot_mutex_);
        if (feedback_time_ != TimePoint{} &&
            std::chrono::steady_clock::now() - feedback_time_ < kActuatorHealthCheckPeriod) {
            return current_feedback_;
        }
    }
    std::unique_lock<std::mutex> lock(operation_mutex_, std::try_to_lock);
    if (!lock.owns_lock() || !initialized_) return {};
    std::vector<ActuatorPathStatus> paths;
    paths.reserve(actuator_health_.size());
    for (const auto& [surface, actuators] : actuator_map_) {
        const auto begin = paths.size();
        const auto& history = delivery_history_.at(surface);
        const bool transferring = history.origin || history.recovering || history.slewing;
        failover::PositionAgreement agreement;
        for (const auto& actuator : actuators) {
            auto& path = paths.emplace_back();
            path.surface = surface;
            path.actuator_id = actuator->getConfig().actuator_id;
            try {
                path.operational = readHealthyFeedback(*actuator, path.feedback);
            } catch (...) {
                path.operational = false;
            }
            if (path.operational && transferring) {
                path.operational = path.feedback.timestamp >=
                    std::chrono::steady_clock::now() - kTransferFeedbackPeriod;
                if (path.operational) {
                    agreement.add(path.feedback.actual_position, actuator->getConfig().position_tolerance);
                }
            }
            path.health = path.operational ? actuator_health_.at(path.actuator_id) : ActuatorHealth::FAILED;
            path.commanded_position = history.position;
        }
        if (agreement.disagrees() || history.disagreement || history.exceeded) {
            for (size_t i = begin; i < paths.size(); ++i) {
                paths[i].operational = false;
                paths[i].health = ActuatorHealth::FAILED;
            }
        }
    }
    return paths;
}

void ControlSurfaceActuatorManager::includeFeedback(
    AggregatedActuatorFeedback& summary, const ActuatorPathStatus& path) {
    summary.surface_type = path.surface;
    summary.commanded_position = path.commanded_position;
    ++summary.total_actuators;
    if (path.operational) {
        summary.timestamp = std::min(summary.timestamp, path.feedback.timestamp);
        const double n = ++summary.num_healthy_actuators;
        summary.actual_position += (path.feedback.actual_position - summary.actual_position) / n;
        summary.actual_rate += (path.feedback.actual_rate - summary.actual_rate) / n;
        summary.position_error = summary.actual_position - summary.commanded_position;
    } else {
        summary.any_actuator_failed = true;
    }
    summary.position_valid = summary.num_healthy_actuators > 0;
}

AggregatedActuatorFeedback ControlSurfaceActuatorManager::getFeedback(
    ControlSurfaceType surface_type) const {
    AggregatedActuatorFeedback summary;
    summary.surface_type = surface_type;
    summary.position_valid = false;
    for (const auto& path : inspectActuatorPaths()) {
        if (path.surface == surface_type) includeFeedback(summary, path);
    }
    return summary;
}

std::map<ControlSurfaceType, AggregatedActuatorFeedback>
ControlSurfaceActuatorManager::getAllFeedback() const {
    std::map<ControlSurfaceType, AggregatedActuatorFeedback> feedback;
    for (const auto& path : inspectActuatorPaths()) {
        includeFeedback(feedback[path.surface], path);
    }
    return feedback;
}

bool ControlSurfaceActuatorManager::availableForEachSurface(
    const std::vector<ActuatorPathStatus>& paths) {
    // Both live and idle samples follow the surface map order.
    if (paths.empty()) return false;
    auto surface = paths.front().surface;
    bool available = false;
    for (const auto& path : paths) {
        if (surface != path.surface) {
            if (!available) return false;
            surface = path.surface;
            available = false;
        }
        available = available || path.operational;
    }
    return available;
}

bool ControlSurfaceActuatorManager::hasOperationalPathToEachSurface() const {
    {
        std::lock_guard<std::mutex> lock(snapshot_mutex_);
        if (feedback_time_ != TimePoint{} &&
            std::chrono::steady_clock::now() - feedback_time_ < kActuatorHealthCheckPeriod) {
            return availableForEachSurface(current_feedback_);
        }
    }
    return availableForEachSurface(inspectActuatorPaths());
}

bool ControlSurfaceActuatorManager::areAllActuatorsHealthy() const {
    const auto paths = inspectActuatorPaths();
    return !paths.empty() && std::all_of(paths.begin(), paths.end(), [](const auto& path) {
        return path.operational && path.health == ActuatorHealth::HEALTHY;
    });
}

std::vector<std::string> ControlSurfaceActuatorManager::getFailedActuators() const {
    std::vector<std::string> failed;
    for (const auto& path : inspectActuatorPaths()) {
        if (path.health == ActuatorHealth::FAILED) failed.push_back(path.actuator_id);
    }
    return failed;
}

StatusCode ControlSurfaceActuatorManager::performSelfTest() {
    std::lock_guard<std::mutex> lock(operation_mutex_);
    if (!initialized_) {
        return StatusCode::NOT_INITIALIZED;
    }

    const auto results = performSelfTestsLocked();
    if (results.empty()) {
        return StatusCode::ERROR_INSUFFICIENT_REDUNDANCY;
    }
    const bool all_passed = std::all_of(
        results.begin(), results.end(), [](const auto& result) {
            return result.self_test_status == StatusCode::OK && result.identity_valid;
        });
    return all_passed ? StatusCode::OK : StatusCode::FAILURE;
}

std::vector<ActuatorInventoryEntry> ControlSurfaceActuatorManager::performSelfTests() {
    std::lock_guard<std::mutex> lock(operation_mutex_);
    return performSelfTestsLocked();
}

std::vector<ActuatorInventoryEntry> ControlSurfaceActuatorManager::performSelfTestsLocked() {
    AP_REQUIREMENT_TRACE("FCC-ACT-3.1", "Run actuator self tests for fault detection");

    std::vector<ActuatorInventoryEntry> results;

    for (auto& [surface_type, actuators] : actuator_map_) {
        for (size_t index = 0; index < actuators.size(); ++index) {
            auto& actuator = actuators[index];
            auto result = inventoryEntry(surface_type, index, actuator);
            if (!initialized_) {
                result.self_test_status = StatusCode::ERROR_NOT_INITIALIZED;
            } else if (!result.identity_valid) {
                result.self_test_status = StatusCode::ERROR_HARDWARE_FAILURE;
            } else {
                try {
                    result.self_test_status = actuator->performSelfTest();
                    if (result.self_test_status == StatusCode::OK && !actuator->isEnabled()) {
                        result.self_test_status = StatusCode::ERROR_HARDWARE_FAILURE;
                    }
                } catch (...) {
                    result.self_test_status = StatusCode::ERROR_HARDWARE_FAILURE;
                }
            }

            if (initialized_) {
                const bool passed = result.self_test_status == StatusCode::OK;
                if (result.identity_valid) {
                    actuator_health_[result.actuator_id] =
                        passed ? ActuatorHealth::HEALTHY : ActuatorHealth::FAILED;
                }
                if (!passed) {
                    invalidateCommands(result.identity_valid ? &result.actuator_id : nullptr);
                    ++actuator_failures_;
                    AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL,
                                 "Actuator self test failed for " + result.actuator_id);
                }
            }
            results.push_back(std::move(result));
        }
    }

    clearFeedbackSnapshot();
    return results;
}

StatusCode ControlSurfaceActuatorManager::setActuatorEnabled(
    const std::string& actuator_id,
    bool enable) {
    std::lock_guard<std::mutex> lock(operation_mutex_);
    if (!initialized_) {
        return StatusCode::NOT_INITIALIZED;
    }

    // Find the actuator
    for (auto& [surface_type, actuators] : actuator_map_) {
        for (auto& actuator : actuators) {
            if (actuator && actuator->getConfig().actuator_id == actuator_id) {
                const StatusCode status = actuator->setEnabled(enable);
                if (status == StatusCode::OK) {
                    actuator_health_[actuator_id] = enable
                        ? ActuatorHealth::UNKNOWN
                        : ActuatorHealth::DEGRADED;
                    clearFeedbackSnapshot();
                    if (!enable) {
                        invalidateCommands(&actuator_id);
                    }
                }
                return status;
            }
        }
    }

    return StatusCode::NOT_FOUND;
}

// Get current commands
std::vector<ExtendedActuatorCommand> ControlSurfaceActuatorManager::getCurrentCommands() const {
    std::lock_guard<std::mutex> lock(snapshot_mutex_);
    return current_commands_;
}

std::optional<ControlSurfaceDeflections>
ControlSurfaceActuatorManager::getLastAcceptedDeflections() const {
    std::lock_guard<std::mutex> lock(snapshot_mutex_);
    return last_accepted_;
}

bool ControlSurfaceActuatorManager::tryGetLastAcceptedDeflections(
    std::optional<ControlSurfaceDeflections>& result, TimePoint deadline) const {
    auto lock = lockForControl(snapshot_mutex_, deadline);
    if (!lock.owns_lock()) return false;
    result = last_accepted_;
    return true;
}

std::optional<ControlSurfaceDeflections>
ControlSurfaceActuatorManager::getFailoverReference() const {
    std::lock_guard<std::mutex> lock(snapshot_mutex_);
    return failover_reference_;
}

// Get actuator health status
std::map<std::string, ActuatorHealth> ControlSurfaceActuatorManager::getActuatorHealthStatus() const {
    std::map<std::string, ActuatorHealth> health;
    for (const auto& path : inspectActuatorPaths()) {
        health.emplace(path.actuator_id, path.health);
    }
    return health;
}

// Get timing metrics
std::map<std::string, double> ControlSurfaceActuatorManager::TransmissionMetrics::asMap() const {
    if (total == 0) return {};
    return {
        {"last_command_time_ms", duration_ms},
        {"total_commands_sent", static_cast<double>(total)},
        {"failed_commands", static_cast<double>(failed)},
        {"degraded_surface_count", static_cast<double>(degraded_surfaces)},
        {"failover_transient_events", static_cast<double>(failover.failover_events)},
        {"failover_transient_surfaces_checked", static_cast<double>(failover.surfaces_checked)},
        {"failover_transient_commands_constrained", static_cast<double>(failover.constrained_commands)},
        {"failover_transient_max_applied_step_deg", failover.max_applied_step_deg},
        {"failover_max_measured_displacement_deg", failover.max_measured_displacement_deg},
        {"failover_max_cumulative_travel_deg", failover.max_cumulative_travel_deg},
        {"failover_max_tracking_error_deg", failover.max_tracking_error_deg},
        {"failover_feedback_disagreements", static_cast<double>(failover.feedback_disagreements)},
        {"failover_missing_measurements", static_cast<double>(failover.missing_measurements)},
        {"failover_tracking_errors", static_cast<double>(failover.tracking_errors)},
        {"failover_measured_violations", static_cast<double>(failover.measured_violations)}
    };
}

std::map<std::string, double> ControlSurfaceActuatorManager::getTimingMetrics() const {
    TransmissionMetrics metrics;
    {
        std::lock_guard<std::mutex> lock(snapshot_mutex_);
        metrics = published_metrics_;
    }
    return metrics.asMap();
}

ActuatorResolutionMetrics ControlSurfaceActuatorManager::getResolutionMetrics() const {
    std::lock_guard<std::mutex> lock(snapshot_mutex_);
    return published_metrics_.resolution;
}

// Reset resolution metrics
void ControlSurfaceActuatorManager::resetResolutionMetrics() {
    std::lock_guard<std::mutex> lock(operation_mutex_);
    std::lock_guard<std::mutex> snapshot_lock(snapshot_mutex_);
    published_metrics_.resolution.reset();
    resolution_metrics_.reset();
    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL, "Resolution metrics reset for new certification period");
}

PhysicalFailoverTransientMetrics
ControlSurfaceActuatorManager::getFailoverTransientMetrics() const {
    std::lock_guard<std::mutex> lock(snapshot_mutex_);
    return published_metrics_.failover;
}

void ControlSurfaceActuatorManager::resetFailoverTransientMetrics() {
    std::lock_guard<std::mutex> lock(operation_mutex_);
    std::lock_guard<std::mutex> snapshot_lock(snapshot_mutex_);
    published_metrics_.failover.reset();
    failover_transient_metrics_.reset();
    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL,
                "Physical failover transient metrics reset for new certification period");
}

// Get certification report
std::string ControlSurfaceActuatorManager::getCertificationReport() const {
    TransmissionMetrics metrics;
    {
        std::lock_guard<std::mutex> lock(snapshot_mutex_);
        metrics = published_metrics_;
    }
    const auto health_by_id = getActuatorHealthStatus();
    const auto& resolution = metrics.resolution;
    const auto& failover = metrics.failover;
    std::lock_guard<std::mutex> lock(topology_mutex_);
    std::ostringstream report;

    report << "Control Surface Actuator Manager Certification Report\n";
    report << "=====================================================\n\n";

    report << "Total Commands Sent: " << metrics.total << "\n";
    report << "Failed Commands: " << metrics.failed << "\n";
    report << "Actuator Failures: " << metrics.actuator_failures << "\n";

    if (metrics.total > 0) {
        double failure_rate = (100.0 * metrics.failed) / metrics.total;
        report << "Command Failure Rate: " << std::fixed << std::setprecision(2)
               << failure_rate << "%\n\n";
    }

    // PR-FCC-07 Compliance Section
    report << "PR-FCC-07 Actuator Command Resolution Compliance\n";
    report << "------------------------------------------------\n";
    report << "Required Resolution: " << std::fixed << std::setprecision(1)
           << ACTUATOR_COMMAND_RESOLUTION_DEG << " degrees\n";
    report << "Total Commands Quantized: " << resolution.total_commands_quantized << "\n";
    report << "Commands Modified by Quantization: " << resolution.commands_modified_by_quantization << "\n";

    if (resolution.total_commands_quantized > 0) {
        double modification_rate = (100.0 * resolution.commands_modified_by_quantization) /
                                   resolution.total_commands_quantized;
        report << "Quantization Modification Rate: " << std::fixed << std::setprecision(2)
               << modification_rate << "%\n";
    }

    report << "Maximum Quantization Adjustment: " << std::fixed << std::setprecision(4)
           << resolution.max_quantization_adjustment_deg << " degrees\n";
    report << "Accumulated Quantization Error: " << std::fixed << std::setprecision(4)
           << resolution.accumulated_quantization_error_deg << " degrees\n";

    // Compliance status
    bool resolution_compliant = (resolution.max_quantization_adjustment_deg <=
                                 ACTUATOR_COMMAND_RESOLUTION_DEG / 2.0 + 1e-9);
    report << "PR-FCC-07 Compliance Status: " << (resolution_compliant ? "COMPLIANT" : "NON-COMPLIANT") << "\n\n";

    report << "Physical Failover Transient Compliance\n";
    report << "Required Step Limit: " << std::fixed << std::setprecision(1)
           << PHYSICAL_FAILOVER_TRANSIENT_LIMIT_DEG << " degrees\n";
    report << "Failover Events: " << failover.failover_events << "\n";
    report << "Surfaces Checked: " << failover.surfaces_checked << "\n";
    report << "Commands Constrained: " << failover.constrained_commands << "\n";
    report << "Maximum Requested Step: " << std::fixed << std::setprecision(4)
           << failover.max_requested_step_deg << " degrees\n";
    report << "Maximum Applied Step: " << std::fixed << std::setprecision(4)
           << failover.max_applied_step_deg << " degrees\n";
    report << "Maximum Excess Step: " << std::fixed << std::setprecision(4)
           << failover.max_excess_step_deg << " degrees\n";
    report << "Maximum Measured Displacement: " << failover.max_measured_displacement_deg << " degrees\n";
    report << "Maximum Cumulative Travel: " << failover.max_cumulative_travel_deg << " degrees\n";
    report << "Maximum Tracking Error: " << failover.max_tracking_error_deg << " degrees\n";
    report << "Position Disagreements: " << failover.feedback_disagreements << "\n";
    report << "Missing Measurements: " << failover.missing_measurements << "\n";
    report << "Measured Violations: " << failover.measured_violations << "\n";
    const bool physical_failover_compliant =
        failover.all_steps_within_limit &&
        failover.feedback_disagreements == 0 && failover.missing_measurements == 0 &&
        failover.max_applied_step_deg <=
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

            auto health_it = health_by_id.find(config.actuator_id);
            if (health_it != health_by_id.end()) {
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
    for (const auto& [metric, value] : metrics.asMap()) {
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
    std::lock_guard<std::mutex> lock(operation_mutex_);
    AP_LOG_WARNING(Subsystem::FLIGHT_CONTROL, "Emergency shutdown of all actuators");

    if (!initialized_) {
        return StatusCode::NOT_INITIALIZED;
    }
    invalidateCommands();
    for (auto& entry : delivery_history_) {
        entry.second.recovering = true;
    }
    bool all_disabled = true;

    for (auto& [surface_type, actuators] : actuator_map_) {
        for (auto& actuator : actuators) {
            if (!actuator) {
                all_disabled = false;
                continue;
            }

            try {
                const bool disabled = actuator->setEnabled(false) == StatusCode::OK &&
                                      !actuator->isEnabled();
                all_disabled = all_disabled && disabled;
                actuator_health_[actuator->getConfig().actuator_id] =
                    disabled ? ActuatorHealth::DEGRADED : ActuatorHealth::FAILED;
            } catch (...) {
                // A fault on one path must not prevent shutdown of the others.
                all_disabled = false;
            }
        }
    }

    // A measured excursion inhibits the surface until a complete shutdown.
    // Reenabling it requires a new transfer from fresh physical feedback.
    if (all_disabled) {
        for (auto& [surface, history] : delivery_history_) {
            history.origin.reset();
            history.exceeded = false;
            history.disagreement = false;
        }
    }
    clearFeedbackSnapshot();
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
