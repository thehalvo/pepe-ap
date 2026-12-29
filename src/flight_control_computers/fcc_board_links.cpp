#include "fcc_board_links.h"

#include <algorithm>
#include <array>
#include <cstdint>
#include <cstring>
#include <fcntl.h>
#include <new>
#include <utility>

#include <arpa/inet.h>
#include <ifaddrs.h>
#include <net/if.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#if defined(__linux__)
#include <net/if_arp.h>
#include <netpacket/packet.h>
#endif

namespace ap {
namespace {

void setError(std::string* error, const char* message) noexcept {
    if (!error) return;
    try {
        *error = message;
    } catch (...) {
    }
}

bool parseAddress(const std::string& text, in_addr& address) {
    if (text.empty() || text.find('\0') != std::string::npos ||
        inet_pton(AF_INET, text.c_str(), &address) != 1) {
        return false;
    }
    const uint32_t host_address = ntohl(address.s_addr);
    return host_address != INADDR_ANY && host_address != INADDR_BROADCAST &&
           (host_address & 0xff000000U) != 0x7f000000U &&
           (host_address & 0xf0000000U) != 0xe0000000U;
}

bool interfaceOwnsAddress(const std::string& name, const in_addr& address,
                          unsigned int& interface_index) {
    if (name.empty() || name.find('\0') != std::string::npos ||
        name.size() >= IFNAMSIZ) {
        return false;
    }
    interface_index = if_nametoindex(name.c_str());
    if (interface_index == 0U) return false;

#if defined(__linux__)
    ifaddrs* entries = nullptr;
    if (getifaddrs(&entries) != 0) return false;

    bool address_found = false;
    bool interface_operational = false;
    bool ethernet = false;
    for (const ifaddrs* entry = entries; entry != nullptr; entry = entry->ifa_next) {
        if (!entry->ifa_name || name != entry->ifa_name) continue;
        if ((entry->ifa_flags & IFF_LOOPBACK) != 0U) continue;
        if ((entry->ifa_flags & IFF_UP) != 0U &&
            (entry->ifa_flags & IFF_RUNNING) != 0U &&
            (entry->ifa_flags & IFF_BROADCAST) != 0U) {
            interface_operational = true;
        }
        if (entry->ifa_addr && entry->ifa_addr->sa_family == AF_INET) {
            const auto* endpoint =
                reinterpret_cast<const sockaddr_in*>(entry->ifa_addr);
            address_found = address_found ||
                endpoint->sin_addr.s_addr == address.s_addr;
        }
        if (entry->ifa_addr && entry->ifa_addr->sa_family == AF_PACKET) {
            const auto* endpoint =
                reinterpret_cast<const sockaddr_ll*>(entry->ifa_addr);
            ethernet = ethernet || endpoint->sll_hatype == ARPHRD_ETHER;
        }
    }
    freeifaddrs(entries);
    return interface_operational && ethernet && address_found;
#else
    (void)address;
    return false;
#endif
}

#if defined(__linux__) && defined(SO_BINDTODEVICE)
bool socketUsesInterface(int descriptor, const std::string& interface_name) {
    std::array<char, IFNAMSIZ> actual_name{};
    socklen_t actual_size = static_cast<socklen_t>(actual_name.size());
    if (getsockopt(descriptor, SOL_SOCKET, SO_BINDTODEVICE,
                   actual_name.data(), &actual_size) != 0 ||
        actual_size == 0U || actual_size > actual_name.size()) {
        return false;
    }
    const size_t length = strnlen(actual_name.data(), actual_size);
    return length == interface_name.size() &&
           std::strncmp(actual_name.data(), interface_name.c_str(), length) == 0;
}

bool endpointMatches(const sockaddr_storage& storage, socklen_t size,
                     const std::string& address, uint16_t port) {
    if (size < sizeof(sockaddr_in)) return false;
    const auto* endpoint = reinterpret_cast<const sockaddr_in*>(&storage);
    in_addr expected{};
    return endpoint->sin_family == AF_INET && parseAddress(address, expected) &&
           endpoint->sin_addr.s_addr == expected.s_addr &&
           endpoint->sin_port == htons(port);
}

bool descriptorMatches(int descriptor, const FCCHardwareConfig& local,
                       const FCCHardwareConfig& remote) {
    if (descriptor < 0 || !socketUsesInterface(descriptor, local.network_interface_id)) {
        return false;
    }

    const int descriptor_flags = fcntl(descriptor, F_GETFL);
    int socket_type = 0;
    socklen_t option_size = sizeof(socket_type);
    if (descriptor_flags < 0 || (descriptor_flags & O_NONBLOCK) == 0 ||
        getsockopt(descriptor, SOL_SOCKET, SO_TYPE, &socket_type,
                   &option_size) != 0 || socket_type != SOCK_DGRAM) {
        return false;
    }

    sockaddr_storage local_endpoint{};
    sockaddr_storage remote_endpoint{};
    socklen_t local_size = sizeof(local_endpoint);
    socklen_t remote_size = sizeof(remote_endpoint);
    return getsockname(descriptor, reinterpret_cast<sockaddr*>(&local_endpoint),
                       &local_size) == 0 &&
           getpeername(descriptor, reinterpret_cast<sockaddr*>(&remote_endpoint),
                       &remote_size) == 0 &&
           endpointMatches(local_endpoint, local_size,
                           local.cross_channel_bind_address,
                           local.cross_channel_bind_port) &&
           endpointMatches(remote_endpoint, remote_size,
                           remote.cross_channel_bind_address,
                           remote.cross_channel_bind_port);
}
#endif

bool validateChannelPair(const std::vector<FCCHardwareConfig>& channels,
                         const FCCHardwareConfig*& primary,
                         const FCCHardwareConfig*& secondary,
                         std::string* error) {
    if (channels.size() != 2U) {
        setError(error, "Exactly two physical FCC channels are required");
        return false;
    }

    primary = nullptr;
    secondary = nullptr;
    for (const auto& channel : channels) {
        if (channel.instance_id == 0) primary = &channel;
        else if (channel.instance_id == 1) secondary = &channel;
        else {
            setError(error, "Physical FCC channel identifiers must be zero and one");
            return false;
        }
    }

    in_addr primary_address{};
    in_addr secondary_address{};
    if (!primary || !secondary ||
        primary->network_interface_id == secondary->network_interface_id ||
        primary->cross_channel_bind_port == 0U ||
        secondary->cross_channel_bind_port == 0U ||
        !parseAddress(primary->cross_channel_bind_address, primary_address) ||
        !parseAddress(secondary->cross_channel_bind_address, secondary_address) ||
        primary_address.s_addr == secondary_address.s_addr) {
        setError(error, "FCC channel interfaces and IPv4 endpoints must be distinct and configured");
        return false;
    }

    unsigned int primary_index = 0;
    unsigned int secondary_index = 0;
    if (!interfaceOwnsAddress(primary->network_interface_id, primary_address,
                              primary_index) ||
        !interfaceOwnsAddress(secondary->network_interface_id, secondary_address,
                              secondary_index) ||
        primary_index == secondary_index) {
        setError(error, "Each FCC endpoint must belong to a distinct active Ethernet interface");
        return false;
    }
    return true;
}

bool peersMatch(const FCCHardwareConfig& local,
                const FCCHardwareConfig& remote) {
    if (local.cross_channel_peer_endpoints.size() != 1U) return false;
    const auto& peer = local.cross_channel_peer_endpoints.front();
    return peer.channel_id == remote.instance_id &&
           peer.address == remote.cross_channel_bind_address &&
           peer.port == remote.cross_channel_bind_port;
}

#if defined(__linux__) && defined(SO_BINDTODEVICE)
bool createConnectedSocket(const FCCHardwareConfig& local,
                           const FCCHardwareConfig& remote,
                           int& descriptor) {
    descriptor = socket(AF_INET, SOCK_DGRAM | SOCK_CLOEXEC | SOCK_NONBLOCK, 0);
    if (descriptor < 0) return false;

    const socklen_t interface_size =
        static_cast<socklen_t>(local.network_interface_id.size() + 1U);
    if (setsockopt(descriptor, SOL_SOCKET, SO_BINDTODEVICE,
                   local.network_interface_id.c_str(), interface_size) != 0 ||
        !socketUsesInterface(descriptor, local.network_interface_id)) {
        return false;
    }

    sockaddr_in local_endpoint{};
    local_endpoint.sin_family = AF_INET;
    local_endpoint.sin_port = htons(local.cross_channel_bind_port);
    if (inet_pton(AF_INET, local.cross_channel_bind_address.c_str(),
                  &local_endpoint.sin_addr) != 1 ||
        bind(descriptor, reinterpret_cast<const sockaddr*>(&local_endpoint),
             sizeof(local_endpoint)) != 0) {
        return false;
    }

    sockaddr_in remote_endpoint{};
    remote_endpoint.sin_family = AF_INET;
    remote_endpoint.sin_port = htons(remote.cross_channel_bind_port);
    if (inet_pton(AF_INET, remote.cross_channel_bind_address.c_str(),
                  &remote_endpoint.sin_addr) != 1 ||
        connect(descriptor, reinterpret_cast<const sockaddr*>(&remote_endpoint),
                sizeof(remote_endpoint)) != 0) {
        return false;
    }
    return descriptorMatches(descriptor, local, remote);
}
#endif

bool validateUDPPeers(const FCCHardwareConfig& primary,
                      const FCCHardwareConfig& secondary,
                      std::string* error) {
    const auto valid = [](const FCCHardwareConfig& local,
                          const FCCHardwareConfig& remote) {
        if (local.cross_channel_peer_endpoints.empty()) return true;
        return peersMatch(local, remote) &&
               local.cross_channel_peer_endpoints.front().connected_datagram_fd < 0;
    };
    if (!valid(primary, secondary) || !valid(secondary, primary)) {
        setError(error, "Configured UDP peers must point to the other FCC endpoints");
        return false;
    }
    return true;
}

}

FCCBoardLinkResources::~FCCBoardLinkResources() {
    reset();
}

StatusCode FCCBoardLinkResources::provision(
    std::vector<FCCHardwareConfig>& channels, std::string* error) {
    if (error) error->clear();
    if (owned_descriptors_[0] >= 0 || owned_descriptors_[1] >= 0) {
        setError(error, "FCC communication resources are already provisioned");
        return StatusCode::ERROR_INVALID_STATE;
    }
    if (std::any_of(channels.begin(), channels.end(),
                    [](const FCCHardwareConfig& channel) {
                        return channel.cross_channel_transport ==
                            CrossChannelTransport::SIMULATION_SOCKETPAIR;
                    })) {
        setError(error, "FCC board links require a physical datagram transport");
        return StatusCode::ERROR_INVALID_PARAMETER;
    }

    try {
        const FCCHardwareConfig* primary = nullptr;
        const FCCHardwareConfig* secondary = nullptr;
        if (!validateChannelPair(channels, primary, secondary, error)) {
            return StatusCode::ERROR_INVALID_PARAMETER;
        }

        const auto transport = primary->cross_channel_transport;
        if (transport != secondary->cross_channel_transport ||
            (transport != CrossChannelTransport::UDP_DATAGRAM &&
             transport != CrossChannelTransport::CONNECTED_DATAGRAM)) {
            setError(error, "Both FCC channels must use the same physical datagram transport");
            return StatusCode::ERROR_INVALID_PARAMETER;
        }
        if (transport == CrossChannelTransport::UDP_DATAGRAM &&
            !validateUDPPeers(*primary, *secondary, error)) {
            return StatusCode::ERROR_INVALID_PARAMETER;
        }
#if defined(__linux__) && defined(SO_BINDTODEVICE)
        // Commit the endpoints together. Local ownership closes every descriptor
        // if preparing either side or allocating a peer record fails.
        FCCBoardLinkResources pending;
        std::array<std::vector<CrossChannelPeerEndpoint>, 2> peers;
        for (size_t i = 0; i < channels.size(); ++i) {
            const auto& local = channels[i];
            const auto& remote = channels[1U - i];
            auto& descriptor = pending.owned_descriptors_[i];
            if (transport == CrossChannelTransport::UDP_DATAGRAM) {
                if (!createConnectedSocket(local, remote, descriptor)) {
                    setError(error, "A bound FCC communication socket could not be verified");
                    return StatusCode::ERROR_HARDWARE_FAILURE;
                }
            } else {
                if (!peersMatch(local, remote)) {
                    setError(error, "Each FCC must have one peer at the other endpoint");
                    return StatusCode::ERROR_INVALID_PARAMETER;
                }
                const int source = local.cross_channel_peer_endpoints.front().connected_datagram_fd;
                if (!descriptorMatches(source, local, remote)) {
                    setError(error, "A board supplied FCC socket does not match its interface and peer");
                    return StatusCode::ERROR_HARDWARE_FAILURE;
                }
                descriptor = fcntl(source, F_DUPFD_CLOEXEC, 0);
                if (!descriptorMatches(descriptor, local, remote)) {
                    setError(error, "A board supplied FCC socket could not be adopted");
                    return StatusCode::ERROR_HARDWARE_FAILURE;
                }
            }
            peers[i].push_back({remote.instance_id, remote.cross_channel_bind_address,
                                remote.cross_channel_bind_port, descriptor});
        }
        for (size_t i = 0; i < channels.size(); ++i) {
            channels[i].cross_channel_transport = CrossChannelTransport::CONNECTED_DATAGRAM;
            channels[i].cross_channel_peer_endpoints.swap(peers[i]);
        }
        owned_descriptors_.swap(pending.owned_descriptors_);
        return StatusCode::SUCCESS;
#else
        setError(error, "The platform cannot verify physical FCC socket interfaces");
        return StatusCode::ERROR_NOT_SUPPORTED;
#endif
    } catch (const std::bad_alloc&) {
        setError(error, "FCC communication resource allocation failed");
        return StatusCode::ERROR_MEMORY_ALLOCATION_FAILED;
    } catch (...) {
        setError(error, "FCC communication resource provisioning failed");
        return StatusCode::ERROR_HARDWARE_FAILURE;
    }
}

void FCCBoardLinkResources::reset() noexcept {
    for (auto& descriptor : owned_descriptors_) {
        if (descriptor >= 0) ::close(descriptor);
        descriptor = -1;
    }
}

}
