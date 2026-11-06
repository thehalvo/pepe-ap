#include "fep_stall_protection_coordinator.h"

#include <map>
#include <utility>
#include <vector>

namespace ap {
namespace {

bool hasHigherPriority(
    const ProtectionStatus& candidate,
    const ProtectionStatus& current) {
    return static_cast<int>(candidate.priority) >
               static_cast<int>(current.priority) ||
           (candidate.priority == current.priority &&
            candidate.activation_time < current.activation_time);
}

std::map<ProtectionSystem, ProtectionStatus> collectFEPStatuses(
    const FlightEnvelopeProtection& fep,
    const std::vector<EnvelopeLimit>& limits) {
    std::map<ProtectionSystem, ProtectionStatus> statuses;

    for (const auto& limit : limits) {
        const ProtectionStatus status = fep.getProtectionStatus(limit.type);
        if (status.system == ProtectionSystem::NONE ||
            status.system == ProtectionSystem::STALL_PROTECTION) {
            continue;
        }

        auto [entry, inserted] = statuses.emplace(status.system, status);
        if (inserted) {
            continue;
        }

        ProtectionStatus& aggregate = entry->second;
        if (status.active &&
            (!aggregate.active || hasHigherPriority(status, aggregate))) {
            aggregate = status;
        } else if (!aggregate.active && !status.active &&
                   status.activation_time > aggregate.activation_time) {
            aggregate = status;
        }
    }

    return statuses;
}

} // namespace

FEPStallProtectionCoordinator::FEPStallProtectionCoordinator(
    std::shared_ptr<FlightEnvelopeProtection> fep,
    std::shared_ptr<StallProtectionSystem> sps)
    : fep_(std::move(fep)), sps_(std::move(sps)), initialized_(false) {}

StatusCode FEPStallProtectionCoordinator::initialize() {
    if (!fep_ || !sps_) {
        return StatusCode::INVALID_ARGUMENT;
    }

    initialized_.store(true);
    const StatusCode status = synchronize();
    if (status != StatusCode::OK) {
        initialized_.store(false);
    }
    return status;
}

StatusCode FEPStallProtectionCoordinator::synchronize() {
    std::lock_guard<std::mutex> lock(synchronization_mutex_);
    if (!initialized_.load()) {
        return StatusCode::ERROR_NOT_INITIALIZED;
    }
    if (!fep_ || !sps_) {
        return StatusCode::INVALID_ARGUMENT;
    }

    const auto limits = fep_->getLimits();
    if (limits.empty()) {
        return StatusCode::ERROR_NOT_INITIALIZED;
    }
    const auto fep_statuses = collectFEPStatuses(*fep_, limits);

    StatusCode result = StatusCode::OK;
    for (const auto& [system, status] : fep_statuses) {
        (void)system;
        if (sps_->notifyProtectionStatus(status) != StatusCode::OK) {
            result = StatusCode::ERROR_GENERAL;
        }
    }

    if (fep_->notifyProtectionStatus(sps_->getProtectionStatus()) != StatusCode::OK) {
        result = StatusCode::ERROR_GENERAL;
    }

    return result;
}

bool FEPStallProtectionCoordinator::isInitialized() const {
    return initialized_.load();
}

} // namespace ap
