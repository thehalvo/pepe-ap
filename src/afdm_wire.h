#ifndef AP_AFDM_WIRE_H
#define AP_AFDM_WIRE_H

#include <array>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <fcntl.h>
#include <sys/socket.h>
#include <sys/un.h>

namespace ap::afdm_wire {

class WireWriter {
public:
    template <std::size_t N>
    explicit WireWriter(std::array<uint8_t, N>& bytes)
        : bytes_(bytes.data()), capacity_(N) {}

    void byte(uint8_t value) {
        if (offset_ < capacity_) bytes_[offset_] = value;
        ++offset_;
    }

    void uint32(uint32_t value) {
        for (unsigned int index = 0U; index < 4U; ++index) {
            byte(static_cast<uint8_t>(value >> (index * 8U)));
        }
    }

    void uint64(uint64_t value) {
        for (unsigned int index = 0U; index < 8U; ++index) {
            byte(static_cast<uint8_t>(value >> (index * 8U)));
        }
    }

    void real(double value) {
        uint64_t bits = 0U;
        static_assert(sizeof(bits) == sizeof(value), "Unexpected double size");
        std::memcpy(&bits, &value, sizeof(bits));
        uint64(bits);
    }

    std::size_t offset() const { return offset_; }

private:
    uint8_t* bytes_;
    const std::size_t capacity_;
    std::size_t offset_ = 0U;
};

class WireReader {
public:
    template <std::size_t N>
    explicit WireReader(const std::array<uint8_t, N>& bytes)
        : bytes_(bytes.data()), capacity_(N) {}

    uint8_t byte() {
        const auto index = offset_++;
        return index < capacity_ ? bytes_[index] : 0U;
    }

    uint32_t uint32() {
        uint32_t value = 0U;
        for (unsigned int index = 0U; index < 4U; ++index) {
            value |= static_cast<uint32_t>(byte()) << (index * 8U);
        }
        return value;
    }

    uint64_t uint64() {
        uint64_t value = 0U;
        for (unsigned int index = 0U; index < 8U; ++index) {
            value |= static_cast<uint64_t>(byte()) << (index * 8U);
        }
        return value;
    }

    double real() {
        const uint64_t bits = uint64();
        double value = 0.0;
        std::memcpy(&value, &bits, sizeof(value));
        return value;
    }

    std::size_t offset() const { return offset_; }

private:
    const uint8_t* bytes_;
    const std::size_t capacity_;
    std::size_t offset_ = 0U;
};

inline uint32_t calculateWireCrc(const uint8_t* bytes, std::size_t size) {
    uint32_t crc = 0xFFFFFFFFU;
    for (std::size_t index = 0U; index < size; ++index) {
        crc ^= static_cast<uint32_t>(bytes[index]);
        for (unsigned int bit = 0U; bit < 8U; ++bit) {
            const uint32_t mask = 0U - (crc & 1U);
            crc = (crc >> 1U) ^ (0xEDB88320U & mask);
        }
    }
    return ~crc;
}

inline bool configureDescriptor(int descriptor) {
    const int status_flags = fcntl(descriptor, F_GETFL, 0);
    if (status_flags < 0 || fcntl(descriptor, F_SETFL, status_flags | O_NONBLOCK) < 0) {
        return false;
    }
    const int descriptor_flags = fcntl(descriptor, F_GETFD, 0);
    if (descriptor_flags < 0 ||
        fcntl(descriptor, F_SETFD, descriptor_flags | FD_CLOEXEC) < 0) {
        return false;
    }
#ifdef SO_NOSIGPIPE
    const int no_sigpipe = 1;
    if (setsockopt(descriptor, SOL_SOCKET, SO_NOSIGPIPE,
                   &no_sigpipe, sizeof(no_sigpipe)) != 0) {
        return false;
    }
#endif
    return true;
}

inline bool isPrivateUnixDatagramEndpoint(int descriptor) {
    int socket_type = 0;
    socklen_t option_size = sizeof(socket_type);
    if (getsockopt(descriptor, SOL_SOCKET, SO_TYPE,
                   &socket_type, &option_size) != 0 ||
        socket_type != SOCK_DGRAM) {
        return false;
    }

    sockaddr_un local_address{};
    sockaddr_un peer_address{};
    socklen_t local_length = sizeof(local_address);
    socklen_t peer_length = sizeof(peer_address);
    if (getsockname(descriptor, reinterpret_cast<sockaddr*>(&local_address),
                    &local_length) != 0 ||
        getpeername(descriptor, reinterpret_cast<sockaddr*>(&peer_address),
                    &peer_length) != 0 ||
        local_address.sun_family != AF_UNIX || peer_address.sun_family != AF_UNIX) {
        return false;
    }

    for (const char value : local_address.sun_path) {
        if (value != '\0') return false;
    }
    for (const char value : peer_address.sun_path) {
        if (value != '\0') return false;
    }
    return true;
}

}

#endif
