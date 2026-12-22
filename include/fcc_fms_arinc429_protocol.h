#ifndef FCC_FMS_ARINC429_PROTOCOL_H
#define FCC_FMS_ARINC429_PROTOCOL_H

#include "fcc_fms_navigation_interface.h"

#include <cstddef>
#include <cstdint>
#include <optional>
#include <vector>

namespace ap::fcc_fms_arinc429 {

/*
Plan words arrive in label order from FMS_PLAN_START through FMS_PLAN_COMMIT.
The start data uses bits 0 through 15 for the revision and bits 16 through 18
for the protocol version. Each waypoint uses nineteen words. Coordinates map
the full latitude or longitude range into 25 unsigned bits, sent as nineteen
high bits and six low bits. Courses use 500 units per degree. Distances use
100 units per nautical mile. Text uses three six bit characters per word.

Guidance words arrive from FMS_GUIDANCE_START through FMS_GUIDANCE_COMMIT.
The start data uses the same version and sequence fields. The next word carries
the matching plan revision. The flags word carries validity, mode flags and
the active waypoint index. Clearing both validity bits withdraws guidance for
the current leg and consumes the sequence number. Angles use the scales below.
Signed values use nineteen bit two's complement. Every transfer ends with a CRC 16 value over
the preceding complete words, including label and SSM bits but excluding
parity. Every word uses normal operation SSM and valid odd parity.
*/
inline constexpr uint8_t PROTOCOL_VERSION = 1;
inline constexpr size_t PLAN_HEADER_WORD_COUNT = 14;
inline constexpr size_t PLAN_WORDS_PER_WAYPOINT = 19;
inline constexpr size_t MAX_PLAN_TRANSFER_WORDS =
    PLAN_HEADER_WORD_COUNT +
    FMSValidationCriteria::MAX_WAYPOINTS_PER_PLAN * PLAN_WORDS_PER_WAYPOINT + 1;
inline constexpr size_t GUIDANCE_TRANSFER_WORD_COUNT = 17;
inline constexpr size_t MAX_FLIGHT_PLAN_ID_LENGTH = 18;
inline constexpr size_t MAX_PROCEDURE_NAME_LENGTH = 18;
inline constexpr double COURSE_UNITS_PER_DEGREE = 500.0;
inline constexpr double DISTANCE_UNITS_PER_NM = 100.0;
inline constexpr double ANGLE_UNITS_PER_DEGREE = 1000.0;
inline constexpr double TRACK_UNITS_PER_DEGREE = 500.0;
inline constexpr double VERTICAL_SPEED_UNITS_PER_FPM = 10.0;
inline constexpr double VERTICAL_DEVIATION_UNITS_PER_FOOT = 10.0;
inline constexpr double FLIGHT_PATH_ANGLE_UNITS_PER_DEGREE = 10000.0;
inline constexpr int32_t COORDINATE_MAXIMUM = (1 << 25) - 1;

struct FlightPlanRevision {
    uint16_t revision = 0;
    FlightPlan flight_plan;
};

struct NavigationGuidanceSnapshot {
    uint16_t sequence = 0;
    uint16_t plan_revision = 0;
    uint8_t active_waypoint_index = 0;
    FCCLateralGuidance lateral;
    FCCVerticalGuidance vertical;
};

std::optional<std::vector<avionics::ARINC429Word>> encodeFlightPlan(
    const FlightPlan& flight_plan,
    uint16_t revision);

std::optional<FlightPlanRevision> decodeFlightPlan(
    const std::vector<avionics::ARINC429Word>& words);

std::optional<std::vector<avionics::ARINC429Word>> encodeGuidance(
    const FCCLateralGuidance& lateral,
    const FCCVerticalGuidance& vertical,
    uint16_t sequence,
    uint16_t plan_revision,
    uint8_t active_waypoint_index);

std::optional<NavigationGuidanceSnapshot> decodeGuidance(
    const std::vector<avionics::ARINC429Word>& words);

bool isPlanLabel(uint8_t label) noexcept;
bool isGuidanceLabel(uint8_t label) noexcept;
StatusCode validateWordBatch(const std::vector<avionics::ARINC429Word>& words) noexcept;

}

#endif
