#pragma once

#include <cmath>
#include <cstdint>

#include "ap_types.h"

namespace avionics {

enum class AircraftConfigurationStatusFormat : uint8_t {
    UNSPECIFIED,
    PROJECT_V1
};

}

namespace ap {
namespace arinc429_aircraft_configuration {

struct ConfigurationStatus {
    double flap_position_deg{0.0};
    double slat_position_deg{0.0};
    bool gear_extended{false};
    bool gear_down_locked{false};
    bool gear_in_transit{false};
};

inline bool hasFiniteConfiguration(const AircraftState& state) noexcept {
    return std::isfinite(state.flap_position_deg) &&
           std::isfinite(state.slat_position_deg);
}

inline bool sameConfiguration(const AircraftState& first,
                              const AircraftState& second) noexcept {
    return first.flap_position_deg == second.flap_position_deg &&
           first.slat_position_deg == second.slat_position_deg &&
           first.flaps_extended == second.flaps_extended &&
           first.gear_extended == second.gear_extended &&
           first.gear_down == second.gear_down &&
           first.gear_in_transit == second.gear_in_transit;
}

inline void copyConfiguration(const AircraftState& source,
                              AircraftState& destination) noexcept {
    destination.flap_position_deg = source.flap_position_deg;
    destination.flaps_extended = source.flaps_extended;
    destination.flap_position = source.flap_position;
    destination.slat_position_deg = source.slat_position_deg;
    destination.gear_extended = source.gear_extended;
    destination.gear_down = source.gear_down;
    destination.gear_in_transit = source.gear_in_transit;
    destination.aircraft_configuration_required =
        source.aircraft_configuration_required;
    destination.aircraft_configuration_valid =
        source.aircraft_configuration_valid;
    destination.aircraft_configuration_timestamp =
        source.aircraft_configuration_timestamp;
}

// Project format for the simulator and explicitly matched hardware.
// The 19 data bits hold a format marker, whole degrees for flaps and slats,
// three gear flags and a reserved zero bit. Bit zero is the payload LSB.
struct ProjectV1 {
    static constexpr uint32_t PAYLOAD_MASK = (1U << 19U) - 1U;
    static constexpr uint32_t FORMAT_MARKER = 0b101U;
    static constexpr uint32_t FORMAT_MARKER_SHIFT = 16U;
    static constexpr uint32_t FORMAT_MARKER_MASK = 0b111U << FORMAT_MARKER_SHIFT;
    static constexpr uint32_t FLAP_POSITION_SHIFT = 10U;
    static constexpr uint32_t SLAT_POSITION_SHIFT = 4U;
    static constexpr uint32_t MAX_FLAP_POSITION_DEG = 40U;
    static constexpr uint32_t MAX_SLAT_POSITION_DEG = 63U;
    static constexpr uint32_t GEAR_EXTENDED_MASK = 1U << 3U;
    static constexpr uint32_t GEAR_DOWN_LOCKED_MASK = 1U << 2U;
    static constexpr uint32_t GEAR_IN_TRANSIT_MASK = 1U << 1U;
    static constexpr uint32_t RESERVED_MASK = 1U;

    static bool encode(const ConfigurationStatus& configuration,
                       uint32_t& payload) noexcept {
        payload = 0U;
        if (!isWholeDegreeInRange(configuration.flap_position_deg,
                                  MAX_FLAP_POSITION_DEG) ||
            !isWholeDegreeInRange(configuration.slat_position_deg,
                                  MAX_SLAT_POSITION_DEG) ||
            !isValidGearState(configuration.gear_extended,
                              configuration.gear_down_locked,
                              configuration.gear_in_transit)) {
            return false;
        }

        const auto flap = static_cast<uint32_t>(configuration.flap_position_deg);
        const auto slat = static_cast<uint32_t>(configuration.slat_position_deg);
        payload = (FORMAT_MARKER << FORMAT_MARKER_SHIFT) |
                  (flap << FLAP_POSITION_SHIFT) |
                  (slat << SLAT_POSITION_SHIFT) |
                  (configuration.gear_extended ? GEAR_EXTENDED_MASK : 0U) |
                  (configuration.gear_down_locked ? GEAR_DOWN_LOCKED_MASK : 0U) |
                  (configuration.gear_in_transit ? GEAR_IN_TRANSIT_MASK : 0U);
        return true;
    }

    static bool decode(uint32_t payload,
                       ConfigurationStatus& configuration) noexcept {
        if ((payload & ~PAYLOAD_MASK) != 0U ||
            (payload & FORMAT_MARKER_MASK) !=
                (FORMAT_MARKER << FORMAT_MARKER_SHIFT) ||
            (payload & RESERVED_MASK) != 0U) {
            return false;
        }

        const uint32_t flap = (payload >> FLAP_POSITION_SHIFT) & 0x3FU;
        const uint32_t slat = (payload >> SLAT_POSITION_SHIFT) & 0x3FU;
        const bool gear_extended = (payload & GEAR_EXTENDED_MASK) != 0U;
        const bool gear_down_locked = (payload & GEAR_DOWN_LOCKED_MASK) != 0U;
        const bool gear_in_transit = (payload & GEAR_IN_TRANSIT_MASK) != 0U;
        if (flap > MAX_FLAP_POSITION_DEG ||
            slat > MAX_SLAT_POSITION_DEG ||
            !isValidGearState(gear_extended, gear_down_locked,
                              gear_in_transit)) {
            return false;
        }

        configuration.flap_position_deg = static_cast<double>(flap);
        configuration.slat_position_deg = static_cast<double>(slat);
        configuration.gear_extended = gear_extended;
        configuration.gear_down_locked = gear_down_locked;
        configuration.gear_in_transit = gear_in_transit;
        return true;
    }

private:
    static bool isWholeDegreeInRange(double value, uint32_t maximum) noexcept {
        return std::isfinite(value) && value >= 0.0 &&
               value <= static_cast<double>(maximum) &&
               value == std::floor(value);
    }

    static bool isValidGearState(bool gear_extended,
                                 bool gear_down_locked,
                                 bool gear_in_transit) noexcept {
        if (!gear_down_locked) return true;
        return gear_extended && !gear_in_transit;
    }
};

}
}
