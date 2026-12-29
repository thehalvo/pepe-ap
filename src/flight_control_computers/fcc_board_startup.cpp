#include "fcc_board_startup.h"

#include "fcc_board_memory.h"
#include "rtos_integration_specification.h"

#include <algorithm>
#include <array>
#include <cstdio>
#include <cstdint>
#include <set>
#include <string>

namespace ap {
namespace {

using autopilot::hal::BoardSupportPackage;
using autopilot::hal::HALResult;
using autopilot::hal::HALState;
using autopilot::hal::HardwarePlatform;
using autopilot::hal::BoardType;
using autopilot::hal::MemoryProtectionUnit;
using autopilot::hal::platform::PlatformHAL;

template <typename Left, typename Right>
bool aliases(const std::shared_ptr<Left>& left, const std::shared_ptr<Right>& right) {
    if (!left || !right) return false;
    return static_cast<const void*>(left.get()) == static_cast<const void*>(right.get());
}

bool usableRTOSFactory(const std::shared_ptr<RTOSFactoryInterface>& factory) {
    if (!factory) return false;

    const auto available = factory->getAvailableRTOSInfo();
    return std::any_of(available.begin(), available.end(), [&](const RTOSInfo& info) {
        const bool level_a =
            info.certification == RTOSCertificationLevel::DO_178C_LEVEL_A ||
            info.certification == RTOSCertificationLevel::DO_178B_LEVEL_A;
        return !info.name.empty() && factory->isRTOSAvailable(info.name) &&
               level_a && info.supports_time_partitioning &&
               info.supports_space_partitioning && info.supports_deadline_monitoring;
    });
}

bool validPhysicalPlatform(const std::shared_ptr<PlatformHAL>& platform) {
    if (!platform || !platform->is_initialized() || platform->is_error() ||
        platform->get_platform() == HardwarePlatform::SIMULATION ||
        platform->get_board_type() == BoardType::SIMULATION_BOARD ||
        platform->get_unique_device_id() == 0) {
        return false;
    }

    const auto state = platform->get_state();
    return state == HALState::READY || state == HALState::ACTIVE;
}

bool usableBoardIdentity(const BoardSupportPackage::BoardConfiguration& configuration,
                         const FCCHardwareConfig& hardware,
                         const PlatformHAL& platform) {
    return configuration.board_type != BoardType::SIMULATION_BOARD &&
           (configuration.board_type == BoardType::AVIONICS_FCC ||
            configuration.board_type == platform.get_board_type()) &&
           !configuration.serial_number.empty() &&
           configuration.serial_number == hardware.expected_board_serial_number &&
           !hardware.expected_board_serial_number.empty() &&
           hardware.expected_processor_device_id != 0 &&
           platform.get_unique_device_id() == hardware.expected_processor_device_id &&
           hardware.instance_id >= 0 &&
           hardware.physical_resources.channel_id == hardware.instance_id &&
           !hardware.physical_resources.processor.processor_id.empty();
}

bool validBoardIdentifier(const std::array<uint8_t, 16>& identifier) {
    const bool all_zero = std::all_of(identifier.begin(), identifier.end(),
                                      [](uint8_t byte) { return byte == 0; });
    const bool all_ones = std::all_of(identifier.begin(), identifier.end(),
                                      [](uint8_t byte) { return byte == 0xff; });
    return !all_zero && !all_ones;
}

}

StatusCode FCCBoardStartup::initialize(const FCCBoardInventory& inventory,
                                       std::string& error) {
    std::lock_guard<std::mutex> lock(lifecycle_mutex_);
    error.clear();
    if (initialized_) return StatusCode::ALREADY_INITIALIZED;

    const auto reject = [&](const char* reason) {
        error = reason;
        shutdownLocked();
        return StatusCode::ERROR_HARDWARE_FAILURE;
    };

    if (!inventory.application_platform) {
        return reject("FCC application platform is unavailable");
    }
    for (size_t index = 0; index < inventory.channels.size(); ++index) {
        const auto& hardware = inventory.channels[index].hardware;
        if (!hardware.platform_hal || !hardware.board_support_package ||
            hardware.instance_id != static_cast<int>(index) ||
            hardware.physical_resources.channel_id != static_cast<int>(index) ||
            hardware.expected_processor_device_id == 0 ||
            hardware.expected_board_serial_number.empty() ||
            hardware.physical_resources.processor.processor_id.empty()) {
            return reject("FCC board inventory is incomplete");
        }
    }

    if (aliases(inventory.application_platform,
                inventory.channels[0].hardware.platform_hal) ||
        aliases(inventory.application_platform,
                inventory.channels[1].hardware.platform_hal) ||
        aliases(inventory.channels[0].hardware.platform_hal,
                inventory.channels[1].hardware.platform_hal) ||
        aliases(inventory.channels[0].hardware.board_support_package,
                inventory.channels[1].hardware.board_support_package)) {
        return reject("FCC application and board resources are aliased");
    }

    application_ = inventory.application_platform;
    for (size_t index = 0; index < inventory.channels.size(); ++index) {
        platforms_[index] = inventory.channels[index].hardware.platform_hal;
        boards_[index] = inventory.channels[index].hardware.board_support_package;
    }

    try {
        const auto initialize_platform = [&](const std::shared_ptr<Platform>& platform,
                                             bool& owned) {
            const auto state = platform->get_state();
            if (state == HALState::UNINITIALIZED || state == HALState::SHUTDOWN) {
                owned = true;
                const auto result = platform->initialize();
                if (result == HALResult::ERROR_ALREADY_INITIALIZED) {
                    owned = false;
                } else if (result != HALResult::SUCCESS) {
                    return false;
                }
            } else if (state != HALState::READY && state != HALState::ACTIVE) {
                return false;
            }

            if (!validPhysicalPlatform(platform) ||
                platform->perform_self_test() != HALResult::SUCCESS) {
                return false;
            }
            return true;
        };

        if (!initialize_platform(application_, application_owned_)) {
            return reject("FCC application platform startup or self test failed");
        }

        for (size_t index = 0; index < platforms_.size(); ++index) {
            if (!initialize_platform(platforms_[index], platforms_owned_[index])) {
                return reject("FCC board platform startup or self test failed");
            }
        }

        const auto application_id = application_->get_unique_device_id();
        const std::array<uint32_t, 2> processor_ids = {
            platforms_[0]->get_unique_device_id(),
            platforms_[1]->get_unique_device_id()};
        if (processor_ids[0] == processor_ids[1] ||
            processor_ids[0] == application_id || processor_ids[1] == application_id) {
            return reject("FCC physical device identities are not independent");
        }

        const std::array<std::shared_ptr<Platform>, 3> all_platforms = {
            application_, platforms_[0], platforms_[1]};
        std::array<std::shared_ptr<MemoryProtectionUnit>, 3> memory_units;
        for (size_t index = 0; index < all_platforms.size(); ++index) {
            memory_units[index] = all_platforms[index]->get_mpu();
            if (!memory_units[index]) {
                return reject("FCC platform did not provide a memory protection unit");
            }
        }
        for (size_t left = 0; left < all_platforms.size(); ++left) {
            if (aliases(all_platforms[left], memory_units[left])) {
                return reject("FCC platform and memory protection resources are aliased");
            }
            for (size_t right = left + 1; right < all_platforms.size(); ++right) {
                if (aliases(all_platforms[left], all_platforms[right]) ||
                    aliases(memory_units[left], memory_units[right]) ||
                    aliases(all_platforms[left], memory_units[right]) ||
                    aliases(memory_units[left], all_platforms[right])) {
                    return reject("FCC platform and memory protection resources are aliased");
                }
            }
        }

        for (const auto& platform : platforms_) {
            if (preflightFCCBoardMemoryProtection(platform) != StatusCode::SUCCESS) {
                return reject("FCC board memory protection preflight failed");
            }
        }

        const auto rtos_factory = application_->get_rtos_factory();
        if (!usableRTOSFactory(rtos_factory)) {
            return reject("FCC application platform lacks a protected partitioned RTOS");
        }

        std::array<std::array<uint8_t, 16>, 2> board_identifiers{};
        std::set<uint32_t> verified_processor_ids;
        std::set<std::string> verified_serial_numbers;
        for (size_t index = 0; index < boards_.size(); ++index) {
            boards_owned_[index] = true;
            const auto initialize_result = boards_[index]->initialize();
            if (initialize_result == HALResult::ERROR_ALREADY_INITIALIZED) {
                boards_owned_[index] = false;
            } else if (initialize_result != HALResult::SUCCESS) {
                return reject("FCC board support package initialization failed");
            }

            const auto configuration = boards_[index]->get_configuration();
            if (!usableBoardIdentity(configuration,
                                     inventory.channels[index].hardware,
                                     *platforms_[index]) ||
                !verified_processor_ids.insert(processor_ids[index]).second ||
                !verified_serial_numbers.insert(configuration.serial_number).second) {
                return reject("FCC board identity verification failed");
            }

            if (boards_[index]->get_unique_id(board_identifiers[index].data(),
                                              board_identifiers[index].size()) !=
                    HALResult::SUCCESS ||
                !validBoardIdentifier(board_identifiers[index])) {
                return reject("FCC board unique identity is unavailable");
            }
        }

        if (board_identifiers[0] == board_identifiers[1]) {
            return reject("FCC board unique identities are not independent");
        }

        std::array<std::shared_ptr<Board>, 2> all_boards = {boards_[0], boards_[1]};
        for (const auto& board : all_boards) {
            if (aliases(board, application_) || aliases(board, platforms_[0]) ||
                aliases(board, platforms_[1])) {
                return reject("FCC board and platform resources are aliased");
            }
            for (const auto& memory_unit : memory_units) {
                if (aliases(board, memory_unit)) {
                    return reject("FCC board and memory protection resources are aliased");
                }
            }
        }

        initialized_ = true;
        return StatusCode::SUCCESS;
    } catch (...) {
        return reject("FCC board startup raised an exception");
    }
}

void FCCBoardStartup::shutdownLocked() noexcept {
    initialized_ = false;
    for (size_t offset = boards_.size(); offset > 0; --offset) {
        const size_t index = offset - 1;
        if (boards_[index] && boards_owned_[index]) {
            try {
                if (boards_[index]->shutdown() != HALResult::SUCCESS) {
                    std::fprintf(stderr, "FCC board %zu shutdown failed\n", index);
                }
            } catch (...) {
                std::fprintf(stderr, "FCC board %zu shutdown raised an exception\n", index);
            }
        }
        boards_owned_[index] = false;
        boards_[index].reset();
    }

    for (size_t offset = platforms_.size(); offset > 0; --offset) {
        const size_t index = offset - 1;
        if (platforms_[index] && platforms_owned_[index]) {
            try {
                if (platforms_[index]->shutdown() != HALResult::SUCCESS) {
                    std::fprintf(stderr, "FCC platform %zu shutdown failed\n", index);
                }
            } catch (...) {
                std::fprintf(stderr, "FCC platform %zu shutdown raised an exception\n", index);
            }
        }
        platforms_owned_[index] = false;
        platforms_[index].reset();
    }

    if (application_ && application_owned_) {
        try {
            if (application_->shutdown() != HALResult::SUCCESS) {
                std::fprintf(stderr, "FCC application platform shutdown failed\n");
            }
        } catch (...) {
            std::fprintf(stderr, "FCC application platform shutdown raised an exception\n");
        }
    }
    application_owned_ = false;
    application_.reset();
}

void FCCBoardStartup::shutdown() noexcept {
    std::lock_guard<std::mutex> lock(lifecycle_mutex_);
    shutdownLocked();
}

}
