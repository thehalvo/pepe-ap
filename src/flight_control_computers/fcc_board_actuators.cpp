#include "fcc_board_actuators.h"

#include "aircraft_configuration.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <new>
#include <utility>

namespace ap {
namespace {

constexpr double kBoardActuatorRateHz = 50.0;
constexpr double kRateComparisonTolerance = 1e-9;

struct SurfaceLimits {
    ActuatorType type;
    double minimum;
    double maximum;
    double maximum_rate;
};

constexpr std::array<ControlSurfaceType, 5> kRequiredSurfaces = {
    ControlSurfaceType::ELEVATOR_LEFT,
    ControlSurfaceType::ELEVATOR_RIGHT,
    ControlSurfaceType::AILERON_LEFT,
    ControlSurfaceType::AILERON_RIGHT,
    ControlSurfaceType::RUDDER_UPPER
};

bool getSurfaceLimits(ControlSurfaceType surface,
                      const AircraftConfiguration& aircraft_configuration,
                      SurfaceLimits& limits) {
    const ControlSurfaceParameters* parameters = nullptr;
    ActuatorType type;
    const auto& profile = aircraft_configuration.control_surfaces;
    switch (surface) {
        case ControlSurfaceType::ELEVATOR_LEFT:
        case ControlSurfaceType::ELEVATOR_RIGHT:
            parameters = &profile.elevator;
            type = ActuatorType::ELEVATOR;
            break;
        case ControlSurfaceType::AILERON_LEFT:
        case ControlSurfaceType::AILERON_RIGHT:
            parameters = &profile.aileron;
            type = ActuatorType::AILERON;
            break;
        case ControlSurfaceType::RUDDER_UPPER:
            parameters = &profile.rudder;
            type = ActuatorType::RUDDER;
            break;
        default:
            return false;
    }

    limits = {type, parameters->min_deflection_deg,
              parameters->max_deflection_deg,
              parameters->max_rate_deg_per_sec};
    return true;
}

bool sameRate(double left, double right) {
    return std::isfinite(left) && std::abs(left - right) <= kRateComparisonTolerance;
}

bool sameConfiguration(const ActuatorConfig& left, const ActuatorConfig& right) {
    return left.actuator_id == right.actuator_id &&
           left.bus_device == right.bus_device &&
           left.type == right.type &&
           left.bus_type == right.bus_type &&
           left.channel_number == right.channel_number &&
           left.min_position == right.min_position &&
           left.max_position == right.max_position &&
           left.max_rate == right.max_rate &&
           left.max_force == right.max_force &&
           left.deadband == right.deadband &&
           left.update_rate_hz == right.update_rate_hz &&
           left.feedback_rate_hz == right.feedback_rate_hz &&
           left.redundant_channel == right.redundant_channel &&
           left.redundant_channel_num == right.redundant_channel_num &&
           left.position_tolerance == right.position_tolerance &&
           left.rate_tolerance == right.rate_tolerance &&
           left.max_temperature_celsius == right.max_temperature_celsius &&
           left.max_current_amps == right.max_current_amps;
}

bool validConfiguration(const FCCBoardActuatorBinding& binding,
                        const AircraftConfiguration& aircraft_configuration) {
    const auto& config = binding.config;
    SurfaceLimits limits{};
    if (!binding.driver ||
        !getSurfaceLimits(binding.surface_type, aircraft_configuration, limits) ||
        config.type != limits.type || config.actuator_id.empty() || config.bus_device.empty() ||
        !std::isfinite(config.min_position) || !std::isfinite(config.max_position) ||
        !std::isfinite(config.max_rate) || !std::isfinite(config.max_force) ||
        !std::isfinite(config.deadband) || !std::isfinite(config.position_tolerance) ||
        !std::isfinite(config.rate_tolerance) ||
        !std::isfinite(config.max_temperature_celsius) ||
        !std::isfinite(config.max_current_amps) ||
        !sameRate(config.update_rate_hz, kBoardActuatorRateHz) ||
        !sameRate(config.feedback_rate_hz, kBoardActuatorRateHz) ||
        config.min_position != limits.minimum ||
        config.max_position != limits.maximum ||
        config.max_rate != limits.maximum_rate ||
        config.min_position >= config.max_position || config.max_rate <= 0.0 ||
        config.max_force <= 0.0 || config.deadband < 0.0 ||
        config.position_tolerance <= 0.0 || config.rate_tolerance <= 0.0 ||
        config.max_temperature_celsius <= 0.0 || config.max_current_amps <= 0.0) {
        return false;
    }

    try {
        return !binding.driver->isEnabled() &&
               sameConfiguration(binding.driver->getConfig(), config);
    } catch (...) {
        return false;
    }
}

bool completePhysicalIdentity(const ActuatorHardwareIdentity& identity) {
    return identity.verified && identity.enforces_command_deadline &&
           !identity.actuator_serial_number.empty() &&
           !identity.controller_serial_number.empty() &&
           !identity.power_source_serial_number.empty() &&
           !identity.io_board_serial_number.empty() &&
           !identity.isolation_domain.empty();
}

size_t surfaceIndex(ControlSurfaceType surface) {
    for (size_t index = 0; index < kRequiredSurfaces.size(); ++index) {
        if (kRequiredSurfaces[index] == surface) return index;
    }
    return kRequiredSurfaces.size();
}

bool validateInventory(const std::vector<FCCBoardActuatorBinding>& bindings,
                       const AircraftConfiguration& aircraft_configuration) {
    if (bindings.empty()) return false;

    struct PathCounts {
        size_t paths = 0;
        size_t primary = 0;
        size_t redundant = 0;
    };
    std::array<PathCounts, kRequiredSurfaces.size()> counts{};

    for (size_t index = 0; index < bindings.size(); ++index) {
        const auto& binding = bindings[index];
        const size_t target = surfaceIndex(binding.surface_type);
        if (target == kRequiredSurfaces.size() ||
            !validConfiguration(binding, aircraft_configuration)) {
            return false;
        }

        for (size_t prior_index = 0; prior_index < index; ++prior_index) {
            const auto& prior = bindings[prior_index];
            if (prior.driver.get() == binding.driver.get() ||
                prior.config.actuator_id == binding.config.actuator_id ||
                (prior.config.bus_device == binding.config.bus_device &&
                 prior.config.channel_number == binding.config.channel_number)) {
                return false;
            }
        }

        ++counts[target].paths;
        if (binding.redundant_path) {
            ++counts[target].redundant;
        } else {
            ++counts[target].primary;
        }
    }

    for (const auto& count : counts) {
        if (count.paths < 2 || count.primary != 1 || count.redundant < 1) {
            return false;
        }
    }
    return true;
}

bool disableDrivers(const std::vector<FCCBoardActuatorBinding>& bindings) noexcept {
    bool all_disabled = true;
    for (size_t index = 0; index < bindings.size(); ++index) {
        const auto& binding = bindings[index];
        if (!binding.driver) continue;
        bool already_seen = false;
        for (size_t prior_index = 0; prior_index < index; ++prior_index) {
            if (bindings[prior_index].driver.get() == binding.driver.get()) {
                already_seen = true;
                break;
            }
        }
        if (already_seen) continue;
        try {
            if (binding.driver->setEnabled(false) != StatusCode::OK || binding.driver->isEnabled()) {
                all_disabled = false;
            }
        } catch (...) {
            all_disabled = false;
        }
    }
    return all_disabled;
}

StatusCode cleanup(const std::vector<FCCBoardActuatorBinding>& bindings,
                   const std::shared_ptr<ControlSurfaceActuatorManager>& manager,
                   StatusCode failure) noexcept {
    bool safe = true;
    if (manager) {
        try {
            const StatusCode shutdown_status = manager->emergencyShutdown();
            if (shutdown_status != StatusCode::OK &&
                shutdown_status != StatusCode::NOT_INITIALIZED &&
                shutdown_status != StatusCode::ERROR_NOT_INITIALIZED) {
                safe = false;
            }
        } catch (...) {
            safe = false;
        }
    }
    if (!disableDrivers(bindings)) safe = false;
    return safe ? failure : StatusCode::ERROR_HARDWARE_FAILURE;
}

} // namespace

StatusCode FCCBoardActuatorManagerFactory::validateChannelPair(
    const std::vector<FCCBoardActuatorBinding>& primary,
    const std::vector<FCCBoardActuatorBinding>& secondary,
    const AircraftConfiguration& aircraft_configuration) {
    bool valid = validateControlSurfaces(aircraft_configuration) &&
                 validateInventory(primary, aircraft_configuration) &&
                 validateInventory(secondary, aircraft_configuration);
    for (const auto& left : primary) {
        for (const auto& right : secondary) {
            if (left.driver == right.driver ||
                (left.config.bus_device == right.config.bus_device &&
                 left.config.channel_number == right.config.channel_number)) {
                valid = false;
            }
        }
    }
    if (valid) return StatusCode::OK;
    const bool first_disabled = disableDrivers(primary);
    const bool second_disabled = disableDrivers(secondary);
    return first_disabled && second_disabled ? StatusCode::ERROR_INVALID_PARAMETER
                                             : StatusCode::ERROR_HARDWARE_FAILURE;
}

StatusCode FCCBoardActuatorManagerFactory::createVerifiedManager(
    const std::vector<FCCBoardActuatorBinding>& bindings,
    const AircraftConfiguration& aircraft_configuration,
    std::shared_ptr<ControlSurfaceActuatorManager>& manager) {
    if (manager) return StatusCode::ERROR_INVALID_STATE;
    if (!validateControlSurfaces(aircraft_configuration) ||
        !validateInventory(bindings, aircraft_configuration)) {
        const bool disabled = disableDrivers(bindings);
        return disabled ? StatusCode::ERROR_INVALID_PARAMETER
                        : StatusCode::ERROR_HARDWARE_FAILURE;
    }

    std::shared_ptr<ControlSurfaceActuatorManager> candidate;
    try {
        candidate = std::make_shared<ControlSurfaceActuatorManager>();
        for (const auto& binding : bindings) {
            const StatusCode status = candidate->addActuator(
                binding.surface_type, binding.driver, binding.redundant_path);
            if (status != StatusCode::OK) {
                return cleanup(bindings, candidate, status);
            }
        }

        const StatusCode initialize_status = candidate->initialize();
        if (initialize_status != StatusCode::OK) {
            return cleanup(bindings, candidate, initialize_status);
        }

        for (const auto& binding : bindings) {
            ActuatorConfig expected = binding.config;
            expected.redundant_channel =
                expected.redundant_channel || binding.redundant_path;
            if (!sameConfiguration(binding.driver->getConfig(), expected) ||
                !binding.driver->isEnabled() ||
                !completePhysicalIdentity(binding.driver->getHardwareIdentity())) {
                return cleanup(bindings, candidate, StatusCode::ERROR_HARDWARE_FAILURE);
            }
        }

        if (!candidate->hasIndependentPhysicalPaths()) {
            return cleanup(bindings, candidate, StatusCode::ERROR_HARDWARE_FAILURE);
        }

        const auto self_test_results = candidate->performSelfTests();
        if (self_test_results.size() != bindings.size() ||
            !std::all_of(self_test_results.begin(), self_test_results.end(),
                [](const ActuatorInventoryEntry& entry) {
                    return entry.identity_valid && entry.self_test_status &&
                           *entry.self_test_status == StatusCode::OK;
                })) {
            return cleanup(bindings, candidate, StatusCode::ERROR_SELF_TEST_FAILURE);
        }

        if (!candidate->areAllActuatorsHealthy() ||
            !candidate->hasOperationalPathToEachSurface()) {
            return cleanup(bindings, candidate, StatusCode::ERROR_HARDWARE_FAILURE);
        }

        manager = std::move(candidate);
        return StatusCode::OK;
    } catch (const std::bad_alloc&) {
        return cleanup(bindings, candidate, StatusCode::ERROR_MEMORY_ALLOCATION_FAILED);
    } catch (...) {
        return cleanup(bindings, candidate, StatusCode::ERROR_HARDWARE_FAILURE);
    }
}

}
