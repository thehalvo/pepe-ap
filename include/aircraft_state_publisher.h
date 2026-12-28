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
    static constexpr auto maximum_control_state_age = std::chrono::milliseconds(50);

    static TimePoint oldestContributingSample(const SensorData& sample) noexcept;

    static bool isFreshSensorSample(
        const SensorData& sample,
        TimePoint now = std::chrono::steady_clock::now()) noexcept;

    static bool isFreshForControl(
        const AircraftState& state, TimePoint now = std::chrono::steady_clock::now()) {
        return state.origin != SensorDataOrigin::FUSED_STATE_ESTIMATE ||
               (state.oldest_contributing_sample != TimePoint{} &&
                state.oldest_contributing_sample <= state.timestamp && state.timestamp <= now &&
                state.oldest_contributing_sample > now - maximum_control_state_age);
    }

    StatusCode publish(const AircraftState& state,
                       const SensorFusionMetadata& metadata);

    std::optional<AircraftStatePublication> getLatestPublication() const;

    bool hasPublication() const;

    bool isFresh(std::chrono::steady_clock::duration maximum_age,
                 TimePoint now = std::chrono::steady_clock::now()) const;

    void reset();

    static bool hasValidCriticalSensors(const AircraftState& state);
    static bool criticalMeasurementsAgree(
        const AircraftState& first, const AircraftState& second);
    static StatusCode validateSelectionMetadata(const SensorData& sample,
                                               const std::string& source_id,
                                               TimePoint now);
    static StatusCode validateControlSource(const SensorData& sample,
                                           const std::string& source_id,
                                           TimePoint now);
    static bool isValidPublication(const AircraftState& state,
                                   const SensorFusionMetadata& metadata);

private:
    mutable std::mutex mutex_;
    std::optional<AircraftStatePublication> latest_publication_;
    uint64_t next_sequence_number_ = 1;
};

}

#endif
