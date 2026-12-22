#include "fcc_fms_arinc429_protocol.h"

#include <array>
#include <cmath>
#include <limits>
#include <string_view>

namespace ap::fcc_fms_arinc429 {
namespace {

using avionics::ARINC429Label;
using avionics::ARINC429Word;

constexpr uint32_t DATA_MASK = 0x7FFFFU;
constexpr uint16_t CRC_INITIAL_VALUE = 0xFFFFU;
constexpr uint16_t CRC_POLYNOMIAL = 0x1021U;
constexpr std::string_view TEXT_ALPHABET =
    "ABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789.-/_";

ARINC429Word makeWord(ARINC429Label label, uint32_t data) {
    ARINC429Word word;
    word.setLabel(static_cast<uint8_t>(label));
    word.setData(data & DATA_MASK);
    word.setSSM(static_cast<uint8_t>(avionics::ARINC429SSM::NORMAL_OPERATION));
    word.calculateParity();
    return word;
}

bool validWord(const ARINC429Word& word) {
    return word.isValid() &&
           word.getSSM() ==
               static_cast<uint8_t>(avionics::ARINC429SSM::NORMAL_OPERATION);
}

uint16_t updateCRC(uint16_t crc, const ARINC429Word& word) {
    const uint32_t raw = word.raw_word & ~ARINC429Word::PARITY_MASK;
    for (int shift = 24; shift >= 0; shift -= 8) {
        crc ^= static_cast<uint16_t>(((raw >> shift) & 0xFFU) << 8U);
        for (unsigned bit = 0; bit < 8; ++bit) {
            crc = (crc & 0x8000U) != 0
                ? static_cast<uint16_t>((crc << 1U) ^ CRC_POLYNOMIAL)
                : static_cast<uint16_t>(crc << 1U);
        }
    }
    return crc;
}

uint16_t checksum(const std::vector<ARINC429Word>& words, size_t count) {
    uint16_t crc = CRC_INITIAL_VALUE;
    for (size_t index = 0; index < count; ++index) {
        crc = updateCRC(crc, words[index]);
    }
    return crc;
}

void appendWord(
    std::vector<ARINC429Word>& words,
    ARINC429Label label,
    uint32_t data) {
    words.push_back(makeWord(label, data));
}

std::optional<uint32_t> encodeTextBlock(
    const std::string& text,
    size_t start) {
    uint32_t block = 0;
    for (size_t offset = 0; offset < 3; ++offset) {
        uint32_t code = 0;
        if (start + offset < text.size()) {
            const auto character = text[start + offset];
            const size_t index = TEXT_ALPHABET.find(character);
            if (index == std::string_view::npos) {
                return std::nullopt;
            }
            code = static_cast<uint32_t>(index + 1U);
        }
        block = (block << 6U) | code;
    }
    return block;
}

std::optional<std::string> decodeTextBlocks(
    const std::vector<ARINC429Word>& words,
    size_t start,
    size_t count,
    size_t maximum_length) {
    std::string text;
    bool padding_started = false;
    for (size_t word_index = 0; word_index < count; ++word_index) {
        uint32_t block = words[start + word_index].getData();
        std::array<uint32_t, 3> codes{};
        for (int character = 2; character >= 0; --character) {
            codes[static_cast<size_t>(character)] = block & 0x3FU;
            block >>= 6U;
        }
        for (const uint32_t code : codes) {
            if (code == 0) {
                padding_started = true;
                continue;
            }
            if (padding_started || code > TEXT_ALPHABET.size() ||
                text.size() >= maximum_length) {
                return std::nullopt;
            }
            text.push_back(TEXT_ALPHABET[code - 1U]);
        }
    }
    return text;
}

std::optional<uint32_t> encodeAirportGroup(
    const std::string& airport,
    size_t start,
    size_t count) {
    uint32_t value = 0;
    for (size_t offset = 0; offset < count; ++offset) {
        uint32_t code = 0;
        if (start + offset < airport.size()) {
            const char character = airport[start + offset];
            if (character < 'A' || character > 'Z') {
                return std::nullopt;
            }
            code = static_cast<uint32_t>(character - 'A' + 1);
        }
        value = (value << 5U) | code;
    }
    return value;
}

std::optional<std::string> decodeAirport(
    const std::vector<ARINC429Word>& words,
    size_t first_word,
    bool optional) {
    const uint32_t first = words[first_word].getData();
    const uint32_t final = words[first_word + 1].getData();
    if ((first & ~0x7FFFU) != 0) {
        return std::nullopt;
    }
    std::array<uint32_t, 4> codes{
        (first >> 10U) & 0x1FU,
        (first >> 5U) & 0x1FU,
        first & 0x1FU,
        final & 0x1FU};
    if ((final & ~0x1FU) != 0) {
        return std::nullopt;
    }

    std::string airport;
    bool padding_started = false;
    for (const uint32_t code : codes) {
        if (code == 0) {
            padding_started = true;
        } else {
            if (padding_started || code > 26) {
                return std::nullopt;
            }
            airport.push_back(static_cast<char>('A' + code - 1U));
        }
    }
    if ((optional && airport.empty()) || airport.size() == 4) {
        return airport;
    }
    return std::nullopt;
}

std::optional<uint32_t> encodeWaypointIdentifier(const std::string& identifier) {
    if (identifier.empty() || identifier.size() > 5) {
        return std::nullopt;
    }
    uint32_t value = 0;
    for (size_t index = 0; index < 5; ++index) {
        uint32_t code = 0;
        if (index < identifier.size()) {
            const char character = identifier[index];
            if (character >= 'A' && character <= 'Z') {
                code = static_cast<uint32_t>(character - 'A' + 1);
            } else if (character >= '0' && character <= '9') {
                code = static_cast<uint32_t>(character - '0' + 27);
            } else {
                return std::nullopt;
            }
        }
        value = (value << 6U) | code;
    }
    return value;
}

std::optional<std::string> decodeWaypointIdentifier(
    const std::vector<ARINC429Word>& words,
    size_t first_word) {
    const uint64_t value =
        (static_cast<uint64_t>(words[first_word].getData()) << 11U) |
        (words[first_word + 1].getData() & 0x7FFU);
    std::array<uint32_t, 5> codes{};
    uint64_t remaining = value;
    for (int index = 4; index >= 0; --index) {
        codes[static_cast<size_t>(index)] =
            static_cast<uint32_t>(remaining & 0x3FU);
        remaining >>= 6U;
    }

    std::string identifier;
    bool padding_started = false;
    for (const uint32_t code : codes) {
        if (code == 0) {
            padding_started = true;
        } else {
            if (padding_started || code > 36) {
                return std::nullopt;
            }
            identifier.push_back(code <= 26
                ? static_cast<char>('A' + code - 1U)
                : static_cast<char>('0' + code - 27U));
        }
    }
    return identifier.empty() ? std::nullopt
                              : std::optional<std::string>(identifier);
}

bool isFinite(double value) {
    return std::isfinite(value);
}

std::optional<uint32_t> encodeUnsigned(double value, double scale, uint32_t maximum) {
    if (!isFinite(value) || value < 0.0 || !isFinite(scale) || scale <= 0.0) {
        return std::nullopt;
    }
    const double scaled = std::round(value * scale);
    if (!isFinite(scaled) || scaled > maximum) {
        return std::nullopt;
    }
    return static_cast<uint32_t>(scaled);
}

std::optional<uint32_t> encodeSigned(double value, double scale) {
    if (!isFinite(value) || !isFinite(scale) || scale <= 0.0) {
        return std::nullopt;
    }
    const double scaled = std::round(value * scale);
    if (scaled < -262144.0 || scaled > 262143.0) {
        return std::nullopt;
    }
    return static_cast<uint32_t>(static_cast<int32_t>(scaled)) & DATA_MASK;
}

int32_t decodeSigned(uint32_t data) {
    data &= DATA_MASK;
    return (data & 0x40000U) != 0
        ? static_cast<int32_t>(data | ~DATA_MASK)
        : static_cast<int32_t>(data);
}

std::optional<uint32_t> encodeAltitude(double altitude, double minimum) {
    if (!isFinite(altitude) || altitude < minimum || altitude > 60000.0) {
        return std::nullopt;
    }
    return static_cast<uint32_t>(std::round(altitude - minimum));
}

double decodeAltitude(uint32_t data, double minimum) {
    return static_cast<double>(data) + minimum;
}

std::optional<uint32_t> encodeCoordinate(double coordinate, double limit) {
    if (!isFinite(coordinate) || std::abs(coordinate) > limit) {
        return std::nullopt;
    }
    const double normalized =
        (coordinate + limit) * static_cast<double>(COORDINATE_MAXIMUM) /
        (2.0 * limit);
    return static_cast<uint32_t>(std::llround(normalized));
}

double decodeCoordinate(uint32_t value, double limit) {
    return static_cast<double>(value) * (2.0 * limit) /
               static_cast<double>(COORDINATE_MAXIMUM) - limit;
}

bool matches(const ARINC429Word& word, ARINC429Label label) {
    return word.getLabel() == static_cast<uint8_t>(label);
}

bool validAll(const std::vector<ARINC429Word>& words) {
    for (const auto& word : words) {
        if (!validWord(word)) {
            return false;
        }
    }
    return true;
}

}

std::optional<std::vector<ARINC429Word>> encodeFlightPlan(
    const FlightPlan& flight_plan,
    uint16_t revision) {
    if (revision == 0 || flight_plan.waypoints.empty() ||
        flight_plan.waypoints.size() > FMSValidationCriteria::MAX_WAYPOINTS_PER_PLAN ||
        flight_plan.active_waypoint_index >= flight_plan.waypoints.size() ||
        flight_plan.flight_plan_id.empty() ||
        flight_plan.flight_plan_id.size() > MAX_FLIGHT_PLAN_ID_LENGTH ||
        flight_plan.departure_airport.size() != 4 ||
        flight_plan.arrival_airport.size() != 4 ||
        (!flight_plan.alternate_airport.empty() &&
         flight_plan.alternate_airport.size() != 4)) {
        return std::nullopt;
    }

    std::vector<ARINC429Word> words;
    words.reserve(PLAN_HEADER_WORD_COUNT +
                  flight_plan.waypoints.size() * PLAN_WORDS_PER_WAYPOINT + 1);
    appendWord(words, ARINC429Label::FMS_PLAN_START,
               (static_cast<uint32_t>(PROTOCOL_VERSION) << 16U) | revision);
    for (size_t index = 0; index < MAX_FLIGHT_PLAN_ID_LENGTH; index += 3) {
        const auto block = encodeTextBlock(flight_plan.flight_plan_id, index);
        if (!block) return std::nullopt;
        appendWord(words, static_cast<ARINC429Label>(
            static_cast<uint16_t>(ARINC429Label::FMS_PLAN_ID_0) + index / 3), *block);
    }

    appendWord(words, ARINC429Label::FMS_PLAN_COUNT,
        static_cast<uint32_t>(flight_plan.waypoints.size()) |
        (flight_plan.active_waypoint_index << 7U));

    const std::array<std::string, 3> airports{
        flight_plan.departure_airport,
        flight_plan.arrival_airport,
        flight_plan.alternate_airport};
    const std::array<ARINC429Label, 3> airport_labels{
        ARINC429Label::FMS_PLAN_DEPARTURE_0,
        ARINC429Label::FMS_PLAN_ARRIVAL_0,
        ARINC429Label::FMS_PLAN_ALTERNATE_0};
    for (size_t airport_index = 0; airport_index < airports.size(); ++airport_index) {
        const auto& airport = airports[airport_index];
        if (airport.empty()) {
            appendWord(words, airport_labels[airport_index], 0);
            appendWord(words, static_cast<ARINC429Label>(
                static_cast<uint16_t>(airport_labels[airport_index]) + 1U), 0);
            continue;
        }
        const auto first = encodeAirportGroup(airport, 0, 3);
        const auto second = encodeAirportGroup(airport, 3, 1);
        if (!first || !second) return std::nullopt;
        appendWord(words, airport_labels[airport_index], *first);
        appendWord(words, static_cast<ARINC429Label>(
            static_cast<uint16_t>(airport_labels[airport_index]) + 1U), *second);
    }

    for (size_t index = 0; index < flight_plan.waypoints.size(); ++index) {
        const Waypoint& waypoint = flight_plan.waypoints[index];
        if (static_cast<uint8_t>(waypoint.type) > 8 ||
            static_cast<uint8_t>(waypoint.leg_type) > 10 ||
            !isFinite(waypoint.distance_nm) || waypoint.distance_nm < 0.0) {
            return std::nullopt;
        }
        const auto identifier = encodeWaypointIdentifier(waypoint.identifier);
        const auto latitude = encodeCoordinate(waypoint.position.latitude_degrees, 90.0);
        const auto longitude = encodeCoordinate(waypoint.position.longitude_degrees, 180.0);
        const auto position_altitude = encodeAltitude(
            waypoint.position.altitude_msl, -10000.0);
        const auto target_altitude = encodeAltitude(waypoint.target_altitude, -1000.0);
        const auto target_speed = encodeUnsigned(waypoint.target_speed, 1.0, 500U);
        const auto course = encodeUnsigned(
            waypoint.course_to_waypoint, COURSE_UNITS_PER_DEGREE, 180000U);
        const auto distance = encodeUnsigned(
            waypoint.distance_nm, DISTANCE_UNITS_PER_NM, DATA_MASK);
        if (!identifier || !latitude || !longitude || !position_altitude ||
            !target_altitude || !target_speed || !course || !distance ||
            !waypoint.position.position_valid ||
            waypoint.procedure_name.size() > MAX_PROCEDURE_NAME_LENGTH) {
            return std::nullopt;
        }

        appendWord(words, ARINC429Label::FMS_PLAN_WAYPOINT_START,
                   static_cast<uint32_t>(index));
        appendWord(words, ARINC429Label::FMS_PLAN_WAYPOINT_ID_HIGH,
                   *identifier >> 11U);
        appendWord(words, ARINC429Label::FMS_PLAN_WAYPOINT_ID_LOW,
                   *identifier & 0x7FFU);
        appendWord(words, ARINC429Label::FMS_PLAN_WAYPOINT_LATITUDE_HIGH,
                   *latitude >> 6U);
        appendWord(words, ARINC429Label::FMS_PLAN_WAYPOINT_LATITUDE_LOW,
                   *latitude & 0x3FU);
        appendWord(words, ARINC429Label::FMS_PLAN_WAYPOINT_LONGITUDE_HIGH,
                   *longitude >> 6U);
        appendWord(words, ARINC429Label::FMS_PLAN_WAYPOINT_LONGITUDE_LOW,
                   *longitude & 0x3FU);
        appendWord(words, ARINC429Label::FMS_PLAN_WAYPOINT_POSITION_ALTITUDE,
                   *position_altitude);
        appendWord(words, ARINC429Label::FMS_PLAN_WAYPOINT_TARGET_ALTITUDE,
                   *target_altitude);
        appendWord(words, ARINC429Label::FMS_PLAN_WAYPOINT_TARGET_SPEED,
                   *target_speed);
        appendWord(words, ARINC429Label::FMS_PLAN_WAYPOINT_COURSE, *course);
        appendWord(words, ARINC429Label::FMS_PLAN_WAYPOINT_DISTANCE, *distance);
        const uint32_t metadata =
            static_cast<uint32_t>(waypoint.type) |
            (static_cast<uint32_t>(waypoint.leg_type) << 4U) |
            (static_cast<uint32_t>(waypoint.altitude_constraint) << 8U) |
            (static_cast<uint32_t>(waypoint.speed_constraint) << 9U);
        appendWord(words, ARINC429Label::FMS_PLAN_WAYPOINT_METADATA, metadata);
        for (size_t procedure_offset = 0;
             procedure_offset < MAX_PROCEDURE_NAME_LENGTH;
             procedure_offset += 3) {
            const auto procedure = encodeTextBlock(
                waypoint.procedure_name, procedure_offset);
            if (!procedure) return std::nullopt;
            appendWord(words, static_cast<ARINC429Label>(
                static_cast<uint16_t>(ARINC429Label::FMS_PLAN_WAYPOINT_PROCEDURE_0) +
                procedure_offset / 3), *procedure);
        }
    }

    appendWord(words, ARINC429Label::FMS_PLAN_COMMIT,
               checksum(words, words.size()));
    return words;
}

std::optional<FlightPlanRevision> decodeFlightPlan(
    const std::vector<ARINC429Word>& words) {
    if (words.size() < PLAN_HEADER_WORD_COUNT + PLAN_WORDS_PER_WAYPOINT + 1 ||
        words.size() > MAX_PLAN_TRANSFER_WORDS || !validAll(words) ||
        !matches(words.front(), ARINC429Label::FMS_PLAN_START) ||
        !matches(words.back(), ARINC429Label::FMS_PLAN_COMMIT) ||
        (words.back().getData() & 0x7FFFFU) !=
            checksum(words, words.size() - 1)) {
        return std::nullopt;
    }

    const uint32_t header = words.front().getData();
    const uint16_t revision = static_cast<uint16_t>(header & 0xFFFFU);
    if (revision == 0 || ((header >> 16U) & 0x7U) != PROTOCOL_VERSION ||
        (header & ~0x7FFFFU) != 0) {
        return std::nullopt;
    }

    size_t cursor = 1;
    for (size_t index = 0; index < 6; ++index) {
        if (!matches(words[cursor + index], static_cast<ARINC429Label>(
                static_cast<uint16_t>(ARINC429Label::FMS_PLAN_ID_0) + index))) {
            return std::nullopt;
        }
        if (words[cursor + index].getData() > 0x3FFFFU) {
            return std::nullopt;
        }
    }
    const auto plan_id = decodeTextBlocks(words, cursor, 6, MAX_FLIGHT_PLAN_ID_LENGTH);
    if (!plan_id || plan_id->empty()) return std::nullopt;
    cursor += 6;

    if (!matches(words[cursor], ARINC429Label::FMS_PLAN_COUNT)) return std::nullopt;
    const uint32_t count_data = words[cursor++].getData();
    const uint32_t waypoint_count = count_data & 0x7FU;
    const uint32_t active_index = (count_data >> 7U) & 0x7FU;
    if (waypoint_count == 0 ||
        waypoint_count > FMSValidationCriteria::MAX_WAYPOINTS_PER_PLAN ||
        active_index >= waypoint_count || (count_data >> 14U) != 0) {
        return std::nullopt;
    }
    if (words.size() != PLAN_HEADER_WORD_COUNT +
                        waypoint_count * PLAN_WORDS_PER_WAYPOINT + 1) {
        return std::nullopt;
    }

    const std::array<ARINC429Label, 3> airport_labels{
        ARINC429Label::FMS_PLAN_DEPARTURE_0,
        ARINC429Label::FMS_PLAN_ARRIVAL_0,
        ARINC429Label::FMS_PLAN_ALTERNATE_0};
    std::array<std::string, 3> airports;
    for (size_t index = 0; index < airport_labels.size(); ++index) {
        if (!matches(words[cursor], airport_labels[index]) ||
            !matches(words[cursor + 1], static_cast<ARINC429Label>(
                static_cast<uint16_t>(airport_labels[index]) + 1U))) {
            return std::nullopt;
        }
        const auto airport = decodeAirport(words, cursor, index == 2);
        if (!airport) return std::nullopt;
        airports[index] = *airport;
        cursor += 2;
    }

    FlightPlan plan;
    plan.flight_plan_id = *plan_id;
    plan.active_waypoint_index = active_index;
    plan.departure_airport = airports[0];
    plan.arrival_airport = airports[1];
    plan.alternate_airport = airports[2];
    plan.creation_time = std::chrono::steady_clock::now();
    plan.modification_time = plan.creation_time;
    plan.waypoints.reserve(waypoint_count);

    for (uint32_t index = 0; index < waypoint_count; ++index) {
        const size_t word_start = cursor;
        const std::array<ARINC429Label, PLAN_WORDS_PER_WAYPOINT> expected{
            ARINC429Label::FMS_PLAN_WAYPOINT_START,
            ARINC429Label::FMS_PLAN_WAYPOINT_ID_HIGH,
            ARINC429Label::FMS_PLAN_WAYPOINT_ID_LOW,
            ARINC429Label::FMS_PLAN_WAYPOINT_LATITUDE_HIGH,
            ARINC429Label::FMS_PLAN_WAYPOINT_LATITUDE_LOW,
            ARINC429Label::FMS_PLAN_WAYPOINT_LONGITUDE_HIGH,
            ARINC429Label::FMS_PLAN_WAYPOINT_LONGITUDE_LOW,
            ARINC429Label::FMS_PLAN_WAYPOINT_POSITION_ALTITUDE,
            ARINC429Label::FMS_PLAN_WAYPOINT_TARGET_ALTITUDE,
            ARINC429Label::FMS_PLAN_WAYPOINT_TARGET_SPEED,
            ARINC429Label::FMS_PLAN_WAYPOINT_COURSE,
            ARINC429Label::FMS_PLAN_WAYPOINT_DISTANCE,
            ARINC429Label::FMS_PLAN_WAYPOINT_METADATA,
            ARINC429Label::FMS_PLAN_WAYPOINT_PROCEDURE_0,
            ARINC429Label::FMS_PLAN_WAYPOINT_PROCEDURE_1,
            ARINC429Label::FMS_PLAN_WAYPOINT_PROCEDURE_2,
            ARINC429Label::FMS_PLAN_WAYPOINT_PROCEDURE_3,
            ARINC429Label::FMS_PLAN_WAYPOINT_PROCEDURE_4,
            ARINC429Label::FMS_PLAN_WAYPOINT_PROCEDURE_5};
        for (size_t field = 0; field < expected.size(); ++field) {
            if (!matches(words[word_start + field], expected[field])) {
                return std::nullopt;
            }
            if (field >= 13 && words[word_start + field].getData() > 0x3FFFFU) {
                return std::nullopt;
            }
        }
        if (words[word_start].getData() != index ||
            (words[word_start + 4].getData() & ~0x3FU) != 0 ||
            (words[word_start + 6].getData() & ~0x3FU) != 0 ||
            (words[word_start + 9].getData() & ~0x1FFU) != 0 ||
            words[word_start + 10].getData() > 180000U ||
            words[word_start + 11].getData() > DATA_MASK ||
            words[word_start + 7].getData() > 70000U ||
            words[word_start + 8].getData() > 61000U ||
            words[word_start + 9].getData() > 500U ||
            (words[word_start + 12].getData() & ~0x3FFU) != 0) {
            return std::nullopt;
        }

        const auto identifier = decodeWaypointIdentifier(words, word_start + 1);
        const auto procedure = decodeTextBlocks(
            words, word_start + 13, 6, MAX_PROCEDURE_NAME_LENGTH);
        if (!identifier || !procedure) return std::nullopt;
        const uint32_t latitude =
            ((words[word_start + 3].getData() & 0x7FFFFU) << 6U) |
            words[word_start + 4].getData();
        const uint32_t longitude =
            ((words[word_start + 5].getData() & 0x7FFFFU) << 6U) |
            words[word_start + 6].getData();
        const uint32_t metadata = words[word_start + 12].getData();
        Waypoint waypoint{};
        waypoint.identifier = *identifier;
        waypoint.position = Position(
            decodeCoordinate(latitude, 90.0),
            decodeCoordinate(longitude, 180.0),
            decodeAltitude(words[word_start + 7].getData(), -10000.0),
            true);
        waypoint.target_altitude =
            decodeAltitude(words[word_start + 8].getData(), -1000.0);
        waypoint.target_speed = static_cast<double>(words[word_start + 9].getData());
        waypoint.course_to_waypoint =
            static_cast<double>(words[word_start + 10].getData()) /
            COURSE_UNITS_PER_DEGREE;
        waypoint.distance_nm =
            static_cast<double>(words[word_start + 11].getData()) /
            DISTANCE_UNITS_PER_NM;
        waypoint.type = static_cast<WaypointType>(metadata & 0xFU);
        waypoint.leg_type = static_cast<LegType>((metadata >> 4U) & 0xFU);
        if (static_cast<uint8_t>(waypoint.type) > 8 ||
            static_cast<uint8_t>(waypoint.leg_type) > 10) {
            return std::nullopt;
        }
        waypoint.altitude_constraint = (metadata & (1U << 8U)) != 0;
        waypoint.speed_constraint = (metadata & (1U << 9U)) != 0;
        waypoint.procedure_name = *procedure;
        plan.waypoints.push_back(std::move(waypoint));
        cursor += PLAN_WORDS_PER_WAYPOINT;
    }

    if (cursor + 1 != words.size()) return std::nullopt;
    for (const auto& waypoint : plan.waypoints) {
        plan.total_distance_nm += waypoint.distance_nm;
    }
    return FlightPlanRevision{revision, std::move(plan)};
}

std::optional<std::vector<ARINC429Word>> encodeGuidance(
    const FCCLateralGuidance& lateral_input,
    const FCCVerticalGuidance& vertical_input,
    uint16_t sequence,
    uint16_t plan_revision,
    uint8_t active_waypoint_index) {
    if (sequence == 0 || plan_revision == 0 || active_waypoint_index >= 100) {
        return std::nullopt;
    }
    // An unavailable axis carries no targets and must not block the other axis.
    const auto lateral = lateral_input.guidance_valid ? lateral_input : FCCLateralGuidance{};
    const auto vertical = vertical_input.guidance_valid ? vertical_input : FCCVerticalGuidance{};
    const auto desired_track = encodeUnsigned(
        lateral.desired_track, TRACK_UNITS_PER_DEGREE, 180000U);
    const auto target_heading = encodeUnsigned(
        lateral.target_heading, TRACK_UNITS_PER_DEGREE, 180000U);
    const auto cross_track = encodeSigned(
        lateral.cross_track_error_nm, DISTANCE_UNITS_PER_NM);
    const auto track_error = encodeSigned(
        lateral.track_angle_error_deg, ANGLE_UNITS_PER_DEGREE);
    const auto roll = encodeSigned(
        lateral.roll_steering_command_deg, ANGLE_UNITS_PER_DEGREE);
    const auto bearing = encodeUnsigned(
        lateral.waypoint_bearing, TRACK_UNITS_PER_DEGREE, 180000U);
    const auto waypoint_distance = encodeUnsigned(
        lateral.waypoint_distance_nm, DISTANCE_UNITS_PER_NM, DATA_MASK);
    const auto target_altitude = encodeAltitude(vertical.target_altitude, -1000.0);
    const auto vertical_speed = encodeSigned(
        vertical.target_vertical_speed_fpm, VERTICAL_SPEED_UNITS_PER_FPM);
    const auto vertical_deviation = encodeSigned(
        vertical.vertical_deviation_ft, VERTICAL_DEVIATION_UNITS_PER_FOOT);
    const auto flight_path_angle = encodeSigned(
        vertical.flight_path_angle_deg, FLIGHT_PATH_ANGLE_UNITS_PER_DEGREE);
    const auto pitch = encodeSigned(
        vertical.pitch_steering_command_deg, ANGLE_UNITS_PER_DEGREE);
    const auto distance_to_tod = encodeUnsigned(
        vertical.distance_to_tod_nm, DISTANCE_UNITS_PER_NM, DATA_MASK);
    if (!desired_track || !target_heading || !cross_track || !track_error || !roll ||
        !bearing || !waypoint_distance || !target_altitude || !vertical_speed ||
        !vertical_deviation || !flight_path_angle || !pitch || !distance_to_tod) {
        return std::nullopt;
    }

    std::vector<ARINC429Word> words;
    words.reserve(GUIDANCE_TRANSFER_WORD_COUNT);
    appendWord(words, ARINC429Label::FMS_GUIDANCE_START,
               (static_cast<uint32_t>(PROTOCOL_VERSION) << 16U) | sequence);
    appendWord(words, ARINC429Label::FMS_GUIDANCE_PLAN_REVISION,
               (static_cast<uint32_t>(PROTOCOL_VERSION) << 16U) | plan_revision);
    appendWord(words, ARINC429Label::FMS_GUIDANCE_DESIRED_TRACK, *desired_track);
    appendWord(words, ARINC429Label::FMS_GUIDANCE_TARGET_HEADING, *target_heading);
    appendWord(words, ARINC429Label::FMS_GUIDANCE_CROSS_TRACK_ERROR, *cross_track);
    appendWord(words, ARINC429Label::FMS_GUIDANCE_TRACK_ANGLE_ERROR, *track_error);
    appendWord(words, ARINC429Label::FMS_GUIDANCE_ROLL_STEERING, *roll);
    appendWord(words, ARINC429Label::FMS_GUIDANCE_WAYPOINT_BEARING, *bearing);
    appendWord(words, ARINC429Label::FMS_GUIDANCE_WAYPOINT_DISTANCE, *waypoint_distance);
    appendWord(words, ARINC429Label::FMS_GUIDANCE_TARGET_ALTITUDE, *target_altitude);
    appendWord(words, ARINC429Label::FMS_GUIDANCE_TARGET_VERTICAL_SPEED, *vertical_speed);
    appendWord(words, ARINC429Label::FMS_GUIDANCE_VERTICAL_DEVIATION,
               *vertical_deviation);
    appendWord(words, ARINC429Label::FMS_GUIDANCE_FLIGHT_PATH_ANGLE,
               *flight_path_angle);
    appendWord(words, ARINC429Label::FMS_GUIDANCE_PITCH_STEERING, *pitch);
    appendWord(words, ARINC429Label::FMS_GUIDANCE_DISTANCE_TO_TOD, *distance_to_tod);
    const uint32_t flags =
        static_cast<uint32_t>(lateral.guidance_valid) |
        (static_cast<uint32_t>(vertical.guidance_valid) << 1U) |
        (static_cast<uint32_t>(lateral.capture_mode) << 2U) |
        (static_cast<uint32_t>(vertical.top_of_descent_reached) << 3U) |
        (static_cast<uint32_t>(vertical.vnav_path_mode) << 4U) |
        (static_cast<uint32_t>(vertical.vnav_altitude_mode) << 5U) |
        (static_cast<uint32_t>(active_waypoint_index) << 6U);
    appendWord(words, ARINC429Label::FMS_GUIDANCE_FLAGS, flags);
    appendWord(words, ARINC429Label::FMS_GUIDANCE_COMMIT,
               checksum(words, words.size()));
    return words;
}

std::optional<NavigationGuidanceSnapshot> decodeGuidance(
    const std::vector<ARINC429Word>& words) {
    constexpr std::array<ARINC429Label, GUIDANCE_TRANSFER_WORD_COUNT> expected{
        ARINC429Label::FMS_GUIDANCE_START,
        ARINC429Label::FMS_GUIDANCE_PLAN_REVISION,
        ARINC429Label::FMS_GUIDANCE_DESIRED_TRACK,
        ARINC429Label::FMS_GUIDANCE_TARGET_HEADING,
        ARINC429Label::FMS_GUIDANCE_CROSS_TRACK_ERROR,
        ARINC429Label::FMS_GUIDANCE_TRACK_ANGLE_ERROR,
        ARINC429Label::FMS_GUIDANCE_ROLL_STEERING,
        ARINC429Label::FMS_GUIDANCE_WAYPOINT_BEARING,
        ARINC429Label::FMS_GUIDANCE_WAYPOINT_DISTANCE,
        ARINC429Label::FMS_GUIDANCE_TARGET_ALTITUDE,
        ARINC429Label::FMS_GUIDANCE_TARGET_VERTICAL_SPEED,
        ARINC429Label::FMS_GUIDANCE_VERTICAL_DEVIATION,
        ARINC429Label::FMS_GUIDANCE_FLIGHT_PATH_ANGLE,
        ARINC429Label::FMS_GUIDANCE_PITCH_STEERING,
        ARINC429Label::FMS_GUIDANCE_DISTANCE_TO_TOD,
        ARINC429Label::FMS_GUIDANCE_FLAGS,
        ARINC429Label::FMS_GUIDANCE_COMMIT};
    if (words.size() != expected.size() || !validAll(words)) return std::nullopt;
    for (size_t index = 0; index < expected.size(); ++index) {
        if (!matches(words[index], expected[index])) return std::nullopt;
    }
    if ((words.back().getData() & 0xFFFFU) !=
            checksum(words, words.size() - 1) ||
        words.back().getData() > 0xFFFFU) {
        return std::nullopt;
    }
    const uint32_t header = words.front().getData();
    const uint16_t sequence = static_cast<uint16_t>(header & 0xFFFFU);
    const uint32_t revision_header = words[1].getData();
    const uint16_t plan_revision =
        static_cast<uint16_t>(revision_header & 0xFFFFU);
    const uint32_t flags = words[15].getData();
    const uint8_t active_waypoint_index =
        static_cast<uint8_t>((flags >> 6U) & 0x7FU);
    if (sequence == 0 || ((header >> 16U) & 0x7U) != PROTOCOL_VERSION ||
        (header & ~0x7FFFFU) != 0 || plan_revision == 0 ||
        ((revision_header >> 16U) & 0x7U) != PROTOCOL_VERSION ||
        (revision_header & ~0x7FFFFU) != 0 || (flags & ~0x1FFFU) != 0 ||
        active_waypoint_index >= 100) {
        return std::nullopt;
    }

    NavigationGuidanceSnapshot snapshot;
    snapshot.sequence = sequence;
    snapshot.plan_revision = plan_revision;
    snapshot.active_waypoint_index = active_waypoint_index;
    snapshot.lateral.guidance_valid = (flags & 0x1U) != 0;
    snapshot.vertical.guidance_valid = (flags & 0x2U) != 0;
    snapshot.lateral.desired_track =
        static_cast<double>(words[2].getData()) / TRACK_UNITS_PER_DEGREE;
    snapshot.lateral.target_heading =
        static_cast<double>(words[3].getData()) / TRACK_UNITS_PER_DEGREE;
    snapshot.lateral.cross_track_error_nm =
        static_cast<double>(decodeSigned(words[4].getData())) /
        DISTANCE_UNITS_PER_NM;
    snapshot.lateral.track_angle_error_deg =
        static_cast<double>(decodeSigned(words[5].getData())) /
        ANGLE_UNITS_PER_DEGREE;
    snapshot.lateral.roll_steering_command_deg =
        static_cast<double>(decodeSigned(words[6].getData())) /
        ANGLE_UNITS_PER_DEGREE;
    snapshot.lateral.waypoint_bearing =
        static_cast<double>(words[7].getData()) / TRACK_UNITS_PER_DEGREE;
    snapshot.lateral.waypoint_distance_nm =
        static_cast<double>(words[8].getData()) / DISTANCE_UNITS_PER_NM;
    snapshot.vertical.target_altitude =
        decodeAltitude(words[9].getData(), -1000.0);
    snapshot.vertical.target_vertical_speed_fpm =
        static_cast<double>(decodeSigned(words[10].getData())) /
        VERTICAL_SPEED_UNITS_PER_FPM;
    snapshot.vertical.vertical_deviation_ft =
        static_cast<double>(decodeSigned(words[11].getData())) /
        VERTICAL_DEVIATION_UNITS_PER_FOOT;
    snapshot.vertical.flight_path_angle_deg =
        static_cast<double>(decodeSigned(words[12].getData())) /
        FLIGHT_PATH_ANGLE_UNITS_PER_DEGREE;
    snapshot.vertical.pitch_steering_command_deg =
        static_cast<double>(decodeSigned(words[13].getData())) /
        ANGLE_UNITS_PER_DEGREE;
    snapshot.vertical.distance_to_tod_nm =
        static_cast<double>(words[14].getData()) / DISTANCE_UNITS_PER_NM;
    snapshot.lateral.capture_mode = (flags & (1U << 2U)) != 0;
    snapshot.vertical.top_of_descent_reached = (flags & (1U << 3U)) != 0;
    snapshot.vertical.vnav_path_mode = (flags & (1U << 4U)) != 0;
    snapshot.vertical.vnav_altitude_mode = (flags & (1U << 5U)) != 0;
    if (!snapshot.lateral.guidance_valid) snapshot.lateral = {};
    if (!snapshot.vertical.guidance_valid) snapshot.vertical = {};
    snapshot.lateral.timestamp = words.back().timestamp;
    snapshot.vertical.timestamp = words.back().timestamp;

    if (snapshot.lateral.desired_track >= 360.0 ||
        snapshot.lateral.target_heading >= 360.0 ||
        std::abs(snapshot.lateral.cross_track_error_nm) >
            FCCFMSValidation::MAX_CROSS_TRACK_ERROR_NM ||
        std::abs(snapshot.lateral.track_angle_error_deg) >
            FCCFMSValidation::MAX_TRACK_ERROR_DEG ||
        std::abs(snapshot.lateral.roll_steering_command_deg) > 30.0 ||
        snapshot.lateral.waypoint_bearing >= 360.0 ||
        snapshot.lateral.waypoint_distance_nm > 10000.0 ||
        std::abs(snapshot.vertical.target_vertical_speed_fpm) >
            FCCFMSValidation::MAX_VERTICAL_SPEED_FPM ||
        std::abs(snapshot.vertical.vertical_deviation_ft) >
            FCCFMSValidation::MAX_VERTICAL_DEVIATION_FT ||
        std::abs(snapshot.vertical.flight_path_angle_deg) >
            FCCFMSValidation::MAX_FLIGHT_PATH_ANGLE_DEG ||
        std::abs(snapshot.vertical.pitch_steering_command_deg) > 15.0 ||
        snapshot.vertical.target_altitude < -1000.0 ||
        snapshot.vertical.target_altitude > 60000.0 ||
        snapshot.vertical.distance_to_tod_nm > 10000.0) {
        return std::nullopt;
    }
    return snapshot;
}

StatusCode validateWordBatch(const std::vector<ARINC429Word>& words) noexcept {
    if (words.empty() || words.size() > FCCFMSNavigationInterface::MAX_EXTERNAL_WORD_BATCH) {
        return StatusCode::INVALID_PARAMETER;
    }
    const auto now = std::chrono::steady_clock::now();
    TimePoint previous{};
    for (const auto& word : words) {
        if (!isPlanLabel(word.getLabel()) && !isGuidanceLabel(word.getLabel())) {
            return StatusCode::INVALID_PARAMETER;
        }
        if (word.timestamp <= TimePoint{} || word.timestamp > now || word.timestamp < previous) {
            return StatusCode::ERROR_TIMING_VIOLATION;
        }
        previous = word.timestamp;
    }
    return StatusCode::OK;
}

bool isPlanLabel(uint8_t label) noexcept {
    return label >= static_cast<uint8_t>(ARINC429Label::FMS_PLAN_START) &&
           label <= static_cast<uint8_t>(ARINC429Label::FMS_PLAN_ABORT);
}

bool isGuidanceLabel(uint8_t label) noexcept {
    return label >= static_cast<uint8_t>(ARINC429Label::FMS_GUIDANCE_START) &&
           label <= static_cast<uint8_t>(ARINC429Label::FMS_GUIDANCE_PLAN_REVISION);
}

}
