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

void markDisabled(ProtectionStatus& status, const char* reason) {
    status.priority = ProtectionPriority::NONE;
    status.active = false;
    status.reason = reason;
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

StatusCode FEPStallProtectionCoordinator::prepareForUpdate(
    const AircraftState& state) {
    std::unique_lock<std::mutex> lock(synchronization_mutex_, std::try_to_lock);
    if (!lock) return StatusCode::ERROR_TIMEOUT;
    if (!initialized_.load()) {
        return StatusCode::ERROR_NOT_INITIALIZED;
    }
    if (!fep_ || !sps_) {
        return StatusCode::INVALID_ARGUMENT;
    }

    StallProtectionThresholds thresholds{};
    if (!sps_->tryGetThresholdsForState(state, thresholds)) return StatusCode::ERROR_TIMEOUT;
    fep_->setCoordinatedStallThresholds(thresholds);
    return StatusCode::OK;
}

StatusCode FEPStallProtectionCoordinator::synchronize() {
    std::unique_lock<std::mutex> lock(synchronization_mutex_, std::try_to_lock);
    if (!lock) return StatusCode::ERROR_TIMEOUT;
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
    auto fep_statuses = collectFEPStatuses(*fep_, limits);
    if (!fep_->isEnabled()) {
        for (auto& [system, status] : fep_statuses) {
            (void)system;
            markDisabled(status, "FEP disabled");
        }
    }

    StatusCode result = StatusCode::OK;
    for (const auto& [system, status] : fep_statuses) {
        (void)system;
        if (sps_->notifyProtectionStatus(status) != StatusCode::OK) {
            result = StatusCode::ERROR_GENERAL;
        }
    }

    ProtectionStatus sps_status = sps_->getProtectionStatus();
    if (!sps_->isEnabled()) {
        markDisabled(sps_status, "SPS disabled");
    }
    if (fep_->notifyProtectionStatus(sps_status) != StatusCode::OK) {
        result = StatusCode::ERROR_GENERAL;
    }

    return result;
}

bool FEPStallProtectionCoordinator::isInitialized() const {
    return initialized_.load();
}

} // namespace ap
