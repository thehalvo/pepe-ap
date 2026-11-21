#ifndef AIRCRAFT_STATE_PUBLISHER_H
#define AIRCRAFT_STATE_PUBLISHER_H

#include "ap_types.h"
#include <chrono>
#include <cstdint>
#include <mutex>
#include <optional>

namespace ap {

class AircraftStatePublisher {
public:
    StatusCode publish(const AircraftState& state,
                       const SensorFusionMetadata& metadata);

    std::optional<AircraftStatePublication> getLatestPublication() const;

    bool hasPublication() const;

    bool isFresh(std::chrono::steady_clock::duration maximum_age,
                 TimePoint now = std::chrono::steady_clock::now()) const;

    void reset();

private:
    static bool isValidPublication(const AircraftState& state,
                                   const SensorFusionMetadata& metadata);

    mutable std::mutex mutex_;
    std::optional<AircraftStatePublication> latest_publication_;
    uint64_t next_sequence_number_ = 1;
};

}

#endif
