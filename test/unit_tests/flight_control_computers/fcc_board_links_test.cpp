#include "fcc_board_links.h"

#include <gtest/gtest.h>

#include <string>
#include <vector>

namespace ap {
namespace test {
namespace {

std::string localLoopbackName() {
#if defined(__APPLE__)
    return "lo0";
#else
    return "lo";
#endif
}

std::vector<FCCHardwareConfig> loopbackChannels() {
    std::vector<FCCHardwareConfig> channels(2);
    channels[0].instance_id = 0;
    channels[0].network_interface_id = localLoopbackName();
    channels[0].cross_channel_bind_address = "127.0.0.1";
    channels[0].cross_channel_bind_port = 45100;
    channels[1].instance_id = 1;
    channels[1].network_interface_id = localLoopbackName();
    channels[1].cross_channel_bind_address = "127.0.0.2";
    channels[1].cross_channel_bind_port = 45101;
    return channels;
}

}

TEST(FCCBoardLinkResourcesTest, RejectsLoopbackAddressesWithoutMutation) {
    auto channels = loopbackChannels();
    channels[1].network_interface_id = "fcc_absent_secondary";
    const auto original = channels;
    FCCBoardLinkResources resources;
    std::string error;

    EXPECT_EQ(resources.provision(channels, &error),
              StatusCode::ERROR_INVALID_PARAMETER);
    EXPECT_FALSE(error.empty());
    ASSERT_EQ(channels.size(), original.size());
    for (size_t index = 0; index < channels.size(); ++index) {
        EXPECT_EQ(channels[index].cross_channel_transport,
                  original[index].cross_channel_transport);
        EXPECT_EQ(channels[index].cross_channel_bind_address,
                  original[index].cross_channel_bind_address);
        EXPECT_EQ(channels[index].cross_channel_bind_port,
                  original[index].cross_channel_bind_port);
        EXPECT_EQ(channels[index].cross_channel_peer_endpoints.size(),
                  original[index].cross_channel_peer_endpoints.size());
    }
}

TEST(FCCBoardLinkResourcesTest, RejectsMissingPhysicalInterfaces) {
    auto channels = loopbackChannels();
    channels[0].network_interface_id = "fcc_absent_primary";
    channels[1].network_interface_id = "fcc_absent_secondary";
    channels[0].cross_channel_bind_address = "198.18.0.1";
    channels[1].cross_channel_bind_address = "198.18.0.2";
    FCCBoardLinkResources resources;
    std::string error;

    EXPECT_EQ(resources.provision(channels, &error),
              StatusCode::ERROR_INVALID_PARAMETER);
    EXPECT_FALSE(error.empty());
    EXPECT_TRUE(channels[0].cross_channel_peer_endpoints.empty());
    EXPECT_TRUE(channels[1].cross_channel_peer_endpoints.empty());
}

TEST(FCCBoardLinkResourcesTest, RejectsSimulationTransportWithoutFallback) {
    std::vector<FCCHardwareConfig> channels(2);
    channels[0].instance_id = 0;
    channels[0].cross_channel_transport =
        CrossChannelTransport::SIMULATION_SOCKETPAIR;
    channels[1].instance_id = 1;
    channels[1].cross_channel_transport =
        CrossChannelTransport::SIMULATION_SOCKETPAIR;
    FCCBoardLinkResources resources;
    std::string error;

    EXPECT_EQ(resources.provision(channels, &error),
              StatusCode::ERROR_INVALID_PARAMETER);
    EXPECT_NE(error.find("physical datagram transport"), std::string::npos);
}

}
}
