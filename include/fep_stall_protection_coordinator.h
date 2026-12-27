#ifndef FEP_STALL_PROTECTION_COORDINATOR_H
#define FEP_STALL_PROTECTION_COORDINATOR_H

#include "flight_envelope_protection.h"
#include "stall_protection.h"

#include <atomic>
#include <memory>
#include <mutex>

namespace ap {

class FEPStallProtectionCoordinator {
public:
    FEPStallProtectionCoordinator(
        std::shared_ptr<FlightEnvelopeProtection> fep,
        std::shared_ptr<StallProtectionSystem> sps);

    StatusCode initialize();
    StatusCode prepareForUpdate(const AircraftState& state);
    StatusCode synchronize();
    bool isInitialized() const;

private:
    std::shared_ptr<FlightEnvelopeProtection> fep_;
    std::shared_ptr<StallProtectionSystem> sps_;
    std::atomic<bool> initialized_;
    std::mutex synchronization_mutex_;
};

} // namespace ap

#endif
