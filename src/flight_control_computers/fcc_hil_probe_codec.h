#pragma once

#include <cstdint>
#include <vector>

namespace ap::fcc::test::probe {

inline std::vector<uint8_t> encodeLittleEndian32(uint32_t value) {
    return {static_cast<uint8_t>(value), static_cast<uint8_t>(value >> 8),
            static_cast<uint8_t>(value >> 16), static_cast<uint8_t>(value >> 24)};
}

inline std::vector<uint8_t> encodeBigEndian32(uint32_t value) {
    return {static_cast<uint8_t>(value >> 24), static_cast<uint8_t>(value >> 16),
            static_cast<uint8_t>(value >> 8), static_cast<uint8_t>(value)};
}

inline uint32_t readLittleEndian32(const uint8_t* bytes) {
    return uint32_t{bytes[0]} | (uint32_t{bytes[1]} << 8) |
           (uint32_t{bytes[2]} << 16) | (uint32_t{bytes[3]} << 24);
}

inline bool decodeLittleEndian32(const std::vector<uint8_t>& bytes, uint32_t& value) {
    if (bytes.size() != 4) return false;
    value = readLittleEndian32(bytes.data());
    return true;
}

inline uint32_t readBigEndian32(const uint8_t* bytes) {
    return (uint32_t{bytes[0]} << 24) | (uint32_t{bytes[1]} << 16) |
           (uint32_t{bytes[2]} << 8) | uint32_t{bytes[3]};
}

}
