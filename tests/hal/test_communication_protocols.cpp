#include <gtest/gtest.h>
#include <thread>
#include <chrono>
#include "hal/milstd1553_hal_interface.h"
#include "hal/afdx_hal_interface.h"
#include "hal/can_hal_interface.h"

namespace autopilot {
namespace hal {
namespace test {

// MIL-STD-1553 Tests
class MilStd1553HALTest : public ::testing::Test {
protected:
    std::unique_ptr<MilStd1553HAL> hal;
    
    void SetUp() override {
        hal = create_milstd1553_hal("/dev/milstd1553");
        ASSERT_TRUE(hal != nullptr);
        ASSERT_EQ(hal->initialize().code, HALStatusCode::SUCCESS);
    }
    
    void TearDown() override {
        if (hal) {
            hal->deinitialize();
        }
    }
};

TEST_F(MilStd1553HALTest, ConfigurationTest) {
    MilStd1553Config config;
    config.mode = MilStd1553Mode::REMOTE_TERMINAL;
    config.terminal_address = 5;
    config.parity_checking = true;
    config.bus_speed_hz = 1000000;
    
    EXPECT_EQ(hal->configure(config).code, HALStatusCode::SUCCESS);
    
    auto retrieved_config = hal->get_configuration();
    EXPECT_EQ(retrieved_config.mode, config.mode);
    EXPECT_EQ(retrieved_config.terminal_address, config.terminal_address);
    EXPECT_EQ(retrieved_config.parity_checking, config.parity_checking);
}

TEST_F(MilStd1553HALTest, BusControllerOperations) {
    MilStd1553Config config;
    config.mode = MilStd1553Mode::BUS_CONTROLLER;
    config.terminal_address = 1;
    
    ASSERT_EQ(hal->configure(config).code, HALStatusCode::SUCCESS);
    ASSERT_EQ(hal->start_bus().code, HALStatusCode::SUCCESS);
    
    // Send command word
    EXPECT_EQ(hal->send_command(5, 1, false, 4).code, HALStatusCode::SUCCESS);
    
    // Send data words
    std::vector<uint16_t> data = {0x1234, 0x5678, 0x9ABC, 0xDEF0};
    EXPECT_EQ(hal->send_data_words(data).code, HALStatusCode::SUCCESS);
    
    // Receive status word
    auto status = hal->receive_status_word(std::chrono::milliseconds(100));
    EXPECT_TRUE(status.has_value());
}

TEST_F(MilStd1553HALTest, RemoteTerminalOperations) {
    MilStd1553Config config;
    config.mode = MilStd1553Mode::REMOTE_TERMINAL;
    config.terminal_address = 5;
    
    ASSERT_EQ(hal->configure(config).code, HALStatusCode::SUCCESS);
    ASSERT_EQ(hal->start_bus().code, HALStatusCode::SUCCESS);
    
    // Set RT data
    std::vector<uint16_t> rt_data = {0xAAAA, 0xBBBB, 0xCCCC, 0xDDDD};
    EXPECT_EQ(hal->set_rt_data(1, rt_data).code, HALStatusCode::SUCCESS);
    
    // Get RT data
    auto retrieved_data = hal->get_rt_data(1);
    ASSERT_TRUE(retrieved_data.has_value());
    EXPECT_EQ(retrieved_data->size(), rt_data.size());
    
    // Set status word
    EXPECT_EQ(hal->set_status_word(0x0800).code, HALStatusCode::SUCCESS);
}

TEST_F(MilStd1553HALTest, MonitorModeOperations) {
    MilStd1553Config config;
    config.mode = MilStd1553Mode::MONITOR;
    
    ASSERT_EQ(hal->configure(config).code, HALStatusCode::SUCCESS);
    ASSERT_EQ(hal->start_bus().code, HALStatusCode::SUCCESS);
    
    // Monitor bus
    auto message = hal->monitor_bus(std::chrono::milliseconds(200));
    EXPECT_TRUE(message.has_value());
    
    if (message) {
        EXPECT_TRUE(message->remote_terminal_address >= 1 && 
                   message->remote_terminal_address <= 30);
        EXPECT_TRUE(message->word_count >= 1 && message->word_count <= 32);
    }
}

TEST_F(MilStd1553HALTest, LoopbackTest) {
    MilStd1553Config config;
    config.mode = MilStd1553Mode::BUS_CONTROLLER;
    config.loopback_test = true;
    
    ASSERT_EQ(hal->configure(config).code, HALStatusCode::SUCCESS);
    ASSERT_EQ(hal->start_bus().code, HALStatusCode::SUCCESS);
    
    EXPECT_EQ(hal->run_loopback_test().code, HALStatusCode::SUCCESS);
}

TEST_F(MilStd1553HALTest, ErrorInjection) {
    ASSERT_EQ(hal->start_bus().code, HALStatusCode::SUCCESS);
    
    // Test error injection
    EXPECT_EQ(hal->inject_parity_error(true).code, HALStatusCode::SUCCESS);
    EXPECT_EQ(hal->inject_manchester_error(true).code, HALStatusCode::SUCCESS);
    EXPECT_EQ(hal->inject_sync_error(true).code, HALStatusCode::SUCCESS);
    
    // Disable error injection
    EXPECT_EQ(hal->inject_parity_error(false).code, HALStatusCode::SUCCESS);
    EXPECT_EQ(hal->inject_manchester_error(false).code, HALStatusCode::SUCCESS);
    EXPECT_EQ(hal->inject_sync_error(false).code, HALStatusCode::SUCCESS);
}

// AFDX Tests
class AFDXHALTest : public ::testing::Test {
protected:
    std::unique_ptr<AFDXHAL> hal;
    
    void SetUp() override {
        hal = create_afdx_hal("/dev/afdx");
        ASSERT_TRUE(hal != nullptr);
        ASSERT_EQ(hal->initialize().code, HALStatusCode::SUCCESS);
    }
    
    void TearDown() override {
        if (hal) {
            hal->deinitialize();
        }
    }
};

TEST_F(AFDXHALTest, EndSystemConfiguration) {
    AFDXEndSystemConfig config;
    config.es_name = "TestES";
    config.ip_address = "10.0.1.100";
    config.subnet_mask = "255.255.255.0";
    config.integrity_checking = true;
    config.redundancy_management = true;
    
    EXPECT_EQ(hal->configure_end_system(config).code, HALStatusCode::SUCCESS);
    
    auto retrieved_config = hal->get_end_system_config();
    EXPECT_EQ(retrieved_config.es_name, config.es_name);
    EXPECT_EQ(retrieved_config.ip_address, config.ip_address);
}

TEST_F(AFDXHALTest, VirtualLinkManagement) {
    VirtualLinkConfig vl_config;
    vl_config.vl_id = 100;
    vl_config.bag_usec = 8000;  // 8ms
    vl_config.max_frame_size = 1518;
    vl_config.multicast_address = "239.255.0.100";
    vl_config.priority = 1;
    
    EXPECT_EQ(hal->create_virtual_link(vl_config).code, HALStatusCode::SUCCESS);
    
    auto retrieved_vl = hal->get_virtual_link_config(100);
    ASSERT_TRUE(retrieved_vl.has_value());
    EXPECT_EQ(retrieved_vl->vl_id, vl_config.vl_id);
    EXPECT_EQ(retrieved_vl->bag_usec, vl_config.bag_usec);
    
    auto vl_ids = hal->get_virtual_link_ids();
    EXPECT_EQ(vl_ids.size(), 1);
    EXPECT_EQ(vl_ids[0], 100);
    
    EXPECT_EQ(hal->delete_virtual_link(100).code, HALStatusCode::SUCCESS);
}

TEST_F(AFDXHALTest, PortManagement) {
    // Create VL first
    VirtualLinkConfig vl_config;
    vl_config.vl_id = 200;
    vl_config.bag_usec = 4000;
    ASSERT_EQ(hal->create_virtual_link(vl_config).code, HALStatusCode::SUCCESS);
    
    // Create sampling port
    AFDXPortConfig port_config;
    port_config.port_id = 1001;
    port_config.port_name = "TestPort";
    port_config.port_type = AFDXPortType::SAMPLING;
    port_config.max_message_size = 1000;
    port_config.refresh_period_usec = 10000;
    port_config.vl_ids = {200};
    
    EXPECT_EQ(hal->create_port(port_config).code, HALStatusCode::SUCCESS);
    
    auto retrieved_port = hal->get_port_config(1001);
    ASSERT_TRUE(retrieved_port.has_value());
    EXPECT_EQ(retrieved_port->port_id, port_config.port_id);
    EXPECT_EQ(retrieved_port->port_name, port_config.port_name);
    
    EXPECT_EQ(hal->delete_port(1001).code, HALStatusCode::SUCCESS);
}

TEST_F(AFDXHALTest, DataTransmission) {
    // Setup
    VirtualLinkConfig vl_config;
    vl_config.vl_id = 300;
    vl_config.bag_usec = 8000;
    ASSERT_EQ(hal->create_virtual_link(vl_config).code, HALStatusCode::SUCCESS);
    
    AFDXPortConfig port_config;
    port_config.port_id = 2001;
    port_config.port_type = AFDXPortType::SAMPLING;
    port_config.vl_ids = {300};
    ASSERT_EQ(hal->create_port(port_config).code, HALStatusCode::SUCCESS);
    
    ASSERT_EQ(hal->start_network().code, HALStatusCode::SUCCESS);
    
    // Send sampling message
    std::vector<uint8_t> test_data = {0x01, 0x02, 0x03, 0x04, 0x05};
    EXPECT_EQ(hal->send_sampling_message(2001, test_data).code, 
              HALStatusCode::SUCCESS);
    
    // Receive sampling message
    auto received_data = hal->receive_sampling_message(2001);
    ASSERT_TRUE(received_data.has_value());
    EXPECT_EQ(*received_data, test_data);
}

TEST_F(AFDXHALTest, RedundancyManagement) {
    ASSERT_EQ(hal->start_network().code, HALStatusCode::SUCCESS);
    
    // Test network enable/disable
    EXPECT_EQ(hal->enable_network(true, false).code, HALStatusCode::SUCCESS);
    EXPECT_FALSE(hal->is_network_enabled(true));
    
    EXPECT_EQ(hal->enable_network(true, true).code, HALStatusCode::SUCCESS);
    EXPECT_TRUE(hal->is_network_enabled(true));
    
    // Both networks should be enabled by default
    EXPECT_TRUE(hal->is_network_enabled(false));
}

TEST_F(AFDXHALTest, BuiltInTests) {
    VirtualLinkConfig vl_config;
    vl_config.vl_id = 400;
    vl_config.bag_usec = 4000;
    ASSERT_EQ(hal->create_virtual_link(vl_config).code, HALStatusCode::SUCCESS);
    ASSERT_EQ(hal->start_network().code, HALStatusCode::SUCCESS);
    
    EXPECT_EQ(hal->run_loopback_test(400).code, HALStatusCode::SUCCESS);
    EXPECT_EQ(hal->run_redundancy_test(400).code, HALStatusCode::SUCCESS);
    EXPECT_EQ(hal->run_integrity_test().code, HALStatusCode::SUCCESS);
}

// CAN/CANopen Tests
class CANHALTest : public ::testing::Test {
protected:
    std::unique_ptr<CANHAL> hal;
    
    void SetUp() override {
        hal = create_can_hal("/dev/can0");
        ASSERT_TRUE(hal != nullptr);
        ASSERT_EQ(hal->initialize().code, HALStatusCode::SUCCESS);
    }
    
    void TearDown() override {
        if (hal) {
            hal->deinitialize();
        }
    }
};

TEST_F(CANHALTest, BasicConfiguration) {
    CANConfig config;
    config.bus_speed = CANBusSpeed::CAN_500KBPS;
    config.silent_mode = false;
    config.loopback_mode = true;
    config.auto_retransmit = true;
    
    EXPECT_EQ(hal->configure(config).code, HALStatusCode::SUCCESS);
    
    auto retrieved_config = hal->get_configuration();
    EXPECT_EQ(retrieved_config.bus_speed, config.bus_speed);
    EXPECT_EQ(retrieved_config.loopback_mode, config.loopback_mode);
}

TEST_F(CANHALTest, FrameTransmission) {
    CANConfig config;
    config.loopback_mode = true;
    ASSERT_EQ(hal->configure(config).code, HALStatusCode::SUCCESS);
    ASSERT_EQ(hal->start_bus().code, HALStatusCode::SUCCESS);
    
    // Send standard frame
    CANFrame frame;
    frame.id = 0x123;
    frame.dlc = 8;
    frame.data = {0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07, 0x08};
    frame.type = CANFrameType::STANDARD;
    
    EXPECT_EQ(hal->send_frame(frame).code, HALStatusCode::SUCCESS);
    
    // Receive frame
    auto received = hal->receive_frame(std::chrono::milliseconds(100));
    ASSERT_TRUE(received.has_value());
    EXPECT_EQ(received->id, frame.id);
    EXPECT_EQ(received->dlc, frame.dlc);
    EXPECT_EQ(received->data, frame.data);
}

TEST_F(CANHALTest, FilterManagement) {
    CANFilter filter;
    filter.id = 0x100;
    filter.mask = 0x7F0;  // Accept IDs 0x100-0x10F
    filter.accept_standard = true;
    filter.accept_extended = false;
    
    EXPECT_EQ(hal->add_filter(filter).code, HALStatusCode::SUCCESS);
    EXPECT_EQ(hal->remove_filter(0x100).code, HALStatusCode::SUCCESS);
    EXPECT_EQ(hal->clear_filters().code, HALStatusCode::SUCCESS);
}

TEST_F(CANHALTest, CANopenInitialization) {
    ASSERT_EQ(hal->start_bus().code, HALStatusCode::SUCCESS);
    
    // Initialize CANopen node
    EXPECT_EQ(hal->canopen_init(10).code, HALStatusCode::SUCCESS);
    EXPECT_EQ(hal->canopen_get_state(), CANopenNodeState::PRE_OPERATIONAL);
    
    // Send NMT command to start node
    EXPECT_EQ(hal->canopen_nmt_command(CANopenNMTCommand::START_REMOTE_NODE, 10).code,
              HALStatusCode::SUCCESS);
    EXPECT_EQ(hal->canopen_get_state(), CANopenNodeState::OPERATIONAL);
}

TEST_F(CANHALTest, CANopenSDOTransfer) {
    ASSERT_EQ(hal->start_bus().code, HALStatusCode::SUCCESS);
    ASSERT_EQ(hal->canopen_init(10).code, HALStatusCode::SUCCESS);
    
    // Write SDO
    CANopenSDO sdo;
    sdo.node_id = 10;
    sdo.index = 0x2000;
    sdo.subindex = 1;
    sdo.data = {0x12, 0x34, 0x56, 0x78};
    sdo.expedited = true;
    
    EXPECT_EQ(hal->canopen_sdo_write(sdo).code, HALStatusCode::SUCCESS);
    
    // Read SDO
    auto read_data = hal->canopen_sdo_read(10, 0x2000, 1, 
                                           std::chrono::milliseconds(100));
    EXPECT_TRUE(read_data.has_value());
}

TEST_F(CANHALTest, CANopenPDOConfiguration) {
    ASSERT_EQ(hal->start_bus().code, HALStatusCode::SUCCESS);
    ASSERT_EQ(hal->canopen_init(10).code, HALStatusCode::SUCCESS);
    
    // Configure TPDO
    CANopenPDO pdo_config;
    pdo_config.cob_id = 0x180 + 10;  // TPDO1 COB-ID
    pdo_config.transmission_type = 1;  // Synchronous
    pdo_config.inhibit_time_100us = 100;  // 10ms
    
    EXPECT_EQ(hal->canopen_configure_tpdo(1, pdo_config).code, 
              HALStatusCode::SUCCESS);
    
    // Start node for PDO transmission
    ASSERT_EQ(hal->canopen_nmt_command(CANopenNMTCommand::START_REMOTE_NODE, 10).code,
              HALStatusCode::SUCCESS);
    
    // Send PDO
    std::vector<uint8_t> pdo_data = {0xAA, 0xBB, 0xCC, 0xDD};
    EXPECT_EQ(hal->canopen_send_pdo(1, pdo_data).code, HALStatusCode::SUCCESS);
}

TEST_F(CANHALTest, CANopenHeartbeat) {
    ASSERT_EQ(hal->start_bus().code, HALStatusCode::SUCCESS);
    ASSERT_EQ(hal->canopen_init(10).code, HALStatusCode::SUCCESS);
    
    // Start heartbeat
    EXPECT_EQ(hal->canopen_start_heartbeat(100).code, HALStatusCode::SUCCESS);
    
    // Let it run for a bit
    std::this_thread::sleep_for(std::chrono::milliseconds(250));
    
    // Stop heartbeat
    EXPECT_EQ(hal->canopen_stop_heartbeat().code, HALStatusCode::SUCCESS);
}

TEST_F(CANHALTest, ErrorInjection) {
    ASSERT_EQ(hal->start_bus().code, HALStatusCode::SUCCESS);
    
    // Test error injection
    EXPECT_EQ(hal->inject_bus_error(true).code, HALStatusCode::SUCCESS);
    EXPECT_EQ(hal->inject_stuff_error(true).code, HALStatusCode::SUCCESS);
    EXPECT_EQ(hal->inject_crc_error(true).code, HALStatusCode::SUCCESS);
    EXPECT_EQ(hal->inject_ack_error(true).code, HALStatusCode::SUCCESS);
    
    // Disable error injection
    EXPECT_EQ(hal->inject_bus_error(false).code, HALStatusCode::SUCCESS);
    EXPECT_EQ(hal->inject_stuff_error(false).code, HALStatusCode::SUCCESS);
    EXPECT_EQ(hal->inject_crc_error(false).code, HALStatusCode::SUCCESS);
    EXPECT_EQ(hal->inject_ack_error(false).code, HALStatusCode::SUCCESS);
}

TEST_F(CANHALTest, Statistics) {
    CANConfig config;
    config.loopback_mode = true;
    ASSERT_EQ(hal->configure(config).code, HALStatusCode::SUCCESS);
    ASSERT_EQ(hal->start_bus().code, HALStatusCode::SUCCESS);
    
    // Send some frames
    for (int i = 0; i < 10; ++i) {
        CANFrame frame;
        frame.id = 0x100 + i;
        frame.dlc = 4;
        hal->send_frame(frame);
    }
    
    auto stats = hal->get_statistics();
    EXPECT_EQ(stats.frames_transmitted, 10);
    EXPECT_EQ(stats.frames_received, 10);  // Due to loopback
    EXPECT_EQ(stats.transmit_errors, 0);
    EXPECT_EQ(stats.receive_errors, 0);
    
    // Reset statistics
    EXPECT_EQ(hal->reset_statistics().code, HALStatusCode::SUCCESS);
    stats = hal->get_statistics();
    EXPECT_EQ(stats.frames_transmitted, 0);
}

// Integration test across all protocols
TEST(CommunicationProtocolsIntegration, AllProtocolsBasicOperation) {
    // Create all HALs
    auto milstd = create_milstd1553_hal("/dev/milstd1553");
    auto afdx = create_afdx_hal("/dev/afdx");
    auto can = create_can_hal("/dev/can0");
    
    // Initialize all
    ASSERT_EQ(milstd->initialize().code, HALStatusCode::SUCCESS);
    ASSERT_EQ(afdx->initialize().code, HALStatusCode::SUCCESS);
    ASSERT_EQ(can->initialize().code, HALStatusCode::SUCCESS);
    
    // Configure all
    MilStd1553Config milstd_config;
    milstd_config.mode = MilStd1553Mode::BUS_CONTROLLER;
    EXPECT_EQ(milstd->configure(milstd_config).code, HALStatusCode::SUCCESS);
    
    AFDXEndSystemConfig afdx_config;
    afdx_config.es_name = "TestES";
    EXPECT_EQ(afdx->configure_end_system(afdx_config).code, HALStatusCode::SUCCESS);
    
    CANConfig can_config;
    can_config.bus_speed = CANBusSpeed::CAN_250KBPS;
    EXPECT_EQ(can->configure(can_config).code, HALStatusCode::SUCCESS);
    
    // Start all buses
    EXPECT_EQ(milstd->start_bus().code, HALStatusCode::SUCCESS);
    EXPECT_EQ(afdx->start_network().code, HALStatusCode::SUCCESS);
    EXPECT_EQ(can->start_bus().code, HALStatusCode::SUCCESS);
    
    // Verify all are active
    EXPECT_TRUE(milstd->is_bus_active());
    EXPECT_TRUE(afdx->is_network_active());
    EXPECT_TRUE(can->is_bus_active());
    
    // Clean up
    milstd->stop_bus();
    afdx->stop_network();
    can->stop_bus();
    
    milstd->deinitialize();
    afdx->deinitialize();
    can->deinitialize();
}

}  // namespace test
}  // namespace hal
}  // namespace autopilot