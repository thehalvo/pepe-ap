// AFDX Hardware Drivers Unit Tests
// DO-178C DAL A/B Compliant Test Suite for IR-FCC-02
// Tests hardware driver initialization, configuration, and operation

#include "hal/afdx_hal_interface.h"
#include "hal/afdx_hardware_drivers.h"
#include <gtest/gtest.h>
#include <memory>
#include <chrono>
#include <thread>

namespace autopilot {
namespace hal {
namespace test {

class AFDXHardwareDriversTest : public ::testing::Test {
protected:
    void SetUp() override {
    }

    void TearDown() override {
    }
};

// Factory Function Tests

TEST_F(AFDXHardwareDriversTest, FactoryReturnsSimulationHALForEmptyPath) {
    auto hal = create_afdx_hal("");
    ASSERT_NE(hal, nullptr);
    EXPECT_TRUE(hal->is_simulated());
}

TEST_F(AFDXHardwareDriversTest, FactoryReturnsSimulationHALForDefaultPath) {
    auto hal = create_afdx_hal("/dev/afdx");
    ASSERT_NE(hal, nullptr);
    EXPECT_TRUE(hal->is_simulated());
}

TEST_F(AFDXHardwareDriversTest, FactoryReturnsSimulationHALForSimPath) {
    auto hal = create_afdx_hal("/dev/afdx_sim");
    ASSERT_NE(hal, nullptr);
    EXPECT_TRUE(hal->is_simulated());
}

// Production Factory Tests

TEST_F(AFDXHardwareDriversTest, ProductionFactoryDetectsHardwareTypeFromPath) {
    EXPECT_EQ(ProductionAFDXHALFactory::detect_hardware("/dev/alta_anet0"),
              AFDXHardwareType::ALTA_ANET);
    EXPECT_EQ(ProductionAFDXHALFactory::detect_hardware("/dev/anet0"),
              AFDXHardwareType::ALTA_ANET);
    EXPECT_EQ(ProductionAFDXHALFactory::detect_hardware("/dev/techsat0"),
              AFDXHardwareType::TECHSAT);
    EXPECT_EQ(ProductionAFDXHALFactory::detect_hardware("/dev/condor0"),
              AFDXHardwareType::CONDOR_CEI);
    EXPECT_EQ(ProductionAFDXHALFactory::detect_hardware("/dev/cei0"),
              AFDXHardwareType::CONDOR_CEI);
    EXPECT_EQ(ProductionAFDXHALFactory::detect_hardware("/dev/afdx_sim"),
              AFDXHardwareType::SIMULATION);
    EXPECT_EQ(ProductionAFDXHALFactory::detect_hardware("/dev/unknown"),
              AFDXHardwareType::UNKNOWN);
}

TEST_F(AFDXHardwareDriversTest, ProductionFactoryValidatesConfiguration) {
    AFDXHardwareConfig valid_config;
    valid_config.base_address = 0x40000000;
    valid_config.tx_buffer_size = 65536;
    valid_config.rx_buffer_size = 131072;
    EXPECT_TRUE(ProductionAFDXHALFactory::validate_hardware_configuration(valid_config));

    AFDXHardwareConfig invalid_config;
    invalid_config.base_address = 0;
    invalid_config.device_path = "";
    EXPECT_FALSE(ProductionAFDXHALFactory::validate_hardware_configuration(invalid_config));

    AFDXHardwareConfig small_buffer_config;
    small_buffer_config.base_address = 0x40000000;
    small_buffer_config.tx_buffer_size = 512;
    small_buffer_config.rx_buffer_size = 512;
    EXPECT_FALSE(ProductionAFDXHALFactory::validate_hardware_configuration(small_buffer_config));
}

// HALStatus Tests

TEST_F(AFDXHardwareDriversTest, HALStatusComparison) {
    AFDXHALStatus success = AFDXHALStatus{HALStatusCode::SUCCESS, "Success"};
    EXPECT_TRUE(success == HALStatusCode::SUCCESS);
    EXPECT_FALSE(success != HALStatusCode::SUCCESS);
    EXPECT_TRUE(static_cast<bool>(success));

    AFDXHALStatus error = AFDXHALStatus{HALStatusCode::HARDWARE_FAULT, "Error"};
    EXPECT_FALSE(error == HALStatusCode::SUCCESS);
    EXPECT_TRUE(error != HALStatusCode::SUCCESS);
    EXPECT_FALSE(static_cast<bool>(error));
}

TEST_F(AFDXHardwareDriversTest, HALStatusFactoryMethods) {
    auto success = AFDXHALStatus::success("Test success");
    EXPECT_EQ(success.code, HALStatusCode::SUCCESS);
    EXPECT_EQ(success.message, "Test success");

    auto error = AFDXHALStatus::error(HALStatusCode::TIMEOUT, "Timeout occurred");
    EXPECT_EQ(error.code, HALStatusCode::TIMEOUT);
    EXPECT_EQ(error.message, "Timeout occurred");
}

// Simulation HAL Tests via Factory

class AFDXSimulationHALTest : public ::testing::Test {
protected:
    std::unique_ptr<AFDXHAL> hal;

    void SetUp() override {
        hal = create_afdx_hal("/dev/afdx_sim");
        ASSERT_NE(hal, nullptr);
        auto status = hal->initialize();
        ASSERT_EQ(status.code, HALStatusCode::SUCCESS);
    }

    void TearDown() override {
        if (hal) {
            hal->deinitialize();
        }
    }
};

TEST_F(AFDXSimulationHALTest, InitializationSucceeds) {
    EXPECT_TRUE(hal->is_initialized());
    EXPECT_TRUE(hal->is_simulated());
}

TEST_F(AFDXSimulationHALTest, EndSystemConfigurationWorks) {
    AFDXEndSystemConfig config;
    config.es_name = "TestES";
    config.ip_address = "10.0.1.100";
    config.subnet_mask = "255.255.255.0";
    config.integrity_checking = true;
    config.redundancy_management = true;

    EXPECT_EQ(hal->configure_end_system(config).code, HALStatusCode::SUCCESS);

    auto retrieved = hal->get_end_system_config();
    EXPECT_EQ(retrieved.es_name, config.es_name);
    EXPECT_EQ(retrieved.ip_address, config.ip_address);
}

TEST_F(AFDXSimulationHALTest, VirtualLinkCreationWorks) {
    VirtualLinkConfig vl_config;
    vl_config.vl_id = 100;
    vl_config.bag_usec = 8000;
    vl_config.max_frame_size = 1518;
    vl_config.multicast_address = "239.255.0.100";
    vl_config.priority = 1;
    vl_config.redundancy_enabled = true;

    EXPECT_EQ(hal->create_virtual_link(vl_config).code, HALStatusCode::SUCCESS);

    auto retrieved = hal->get_virtual_link_config(100);
    ASSERT_TRUE(retrieved.has_value());
    EXPECT_EQ(retrieved->vl_id, vl_config.vl_id);
    EXPECT_EQ(retrieved->bag_usec, vl_config.bag_usec);

    auto vl_ids = hal->get_virtual_link_ids();
    EXPECT_EQ(vl_ids.size(), 1);
    EXPECT_EQ(vl_ids[0], 100);
}

TEST_F(AFDXSimulationHALTest, VirtualLinkDeletionWorks) {
    VirtualLinkConfig vl_config;
    vl_config.vl_id = 200;
    vl_config.bag_usec = 4000;

    ASSERT_EQ(hal->create_virtual_link(vl_config).code, HALStatusCode::SUCCESS);
    EXPECT_EQ(hal->delete_virtual_link(200).code, HALStatusCode::SUCCESS);

    auto retrieved = hal->get_virtual_link_config(200);
    EXPECT_FALSE(retrieved.has_value());
}

TEST_F(AFDXSimulationHALTest, InvalidVirtualLinkConfigRejected) {
    VirtualLinkConfig invalid_config;
    invalid_config.vl_id = 100;
    invalid_config.bag_usec = 500;

    auto status = hal->create_virtual_link(invalid_config);
    EXPECT_NE(status.code, HALStatusCode::SUCCESS);

    invalid_config.bag_usec = 8000;
    invalid_config.max_frame_size = 2000;

    status = hal->create_virtual_link(invalid_config);
    EXPECT_NE(status.code, HALStatusCode::SUCCESS);
}

TEST_F(AFDXSimulationHALTest, PortCreationWorks) {
    VirtualLinkConfig vl_config;
    vl_config.vl_id = 300;
    vl_config.bag_usec = 8000;
    ASSERT_EQ(hal->create_virtual_link(vl_config).code, HALStatusCode::SUCCESS);

    AFDXPortConfig port_config;
    port_config.port_id = 1001;
    port_config.port_name = "TestPort";
    port_config.port_type = AFDXPortType::SAMPLING;
    port_config.max_message_size = 1000;
    port_config.refresh_period_usec = 10000;
    port_config.vl_ids = {300};

    EXPECT_EQ(hal->create_port(port_config).code, HALStatusCode::SUCCESS);

    auto retrieved = hal->get_port_config(1001);
    ASSERT_TRUE(retrieved.has_value());
    EXPECT_EQ(retrieved->port_id, port_config.port_id);
    EXPECT_EQ(retrieved->port_name, port_config.port_name);
}

TEST_F(AFDXSimulationHALTest, NetworkStartStopWorks) {
    EXPECT_FALSE(hal->is_network_active());
    EXPECT_EQ(hal->start_network().code, HALStatusCode::SUCCESS);
    EXPECT_TRUE(hal->is_network_active());
    EXPECT_EQ(hal->stop_network().code, HALStatusCode::SUCCESS);
    EXPECT_FALSE(hal->is_network_active());
}

TEST_F(AFDXSimulationHALTest, NetworkEnableDisableWorks) {
    EXPECT_EQ(hal->start_network().code, HALStatusCode::SUCCESS);

    EXPECT_TRUE(hal->is_network_enabled(true));
    EXPECT_TRUE(hal->is_network_enabled(false));

    EXPECT_EQ(hal->enable_network(true, false).code, HALStatusCode::SUCCESS);
    EXPECT_FALSE(hal->is_network_enabled(true));

    EXPECT_EQ(hal->enable_network(true, true).code, HALStatusCode::SUCCESS);
    EXPECT_TRUE(hal->is_network_enabled(true));
}

TEST_F(AFDXSimulationHALTest, SamplingMessageTransmission) {
    VirtualLinkConfig vl_config;
    vl_config.vl_id = 400;
    vl_config.bag_usec = 8000;
    ASSERT_EQ(hal->create_virtual_link(vl_config).code, HALStatusCode::SUCCESS);

    AFDXPortConfig port_config;
    port_config.port_id = 2001;
    port_config.port_type = AFDXPortType::SAMPLING;
    port_config.vl_ids = {400};
    port_config.max_message_size = 1000;
    port_config.refresh_period_usec = 20000;
    ASSERT_EQ(hal->create_port(port_config).code, HALStatusCode::SUCCESS);

    ASSERT_EQ(hal->start_network().code, HALStatusCode::SUCCESS);

    std::vector<uint8_t> test_data = {0x01, 0x02, 0x03, 0x04, 0x05};
    EXPECT_EQ(hal->send_sampling_message(2001, test_data).code, HALStatusCode::SUCCESS);

    auto received = hal->receive_sampling_message(2001);
    ASSERT_TRUE(received.has_value());
    EXPECT_EQ(*received, test_data);
}

TEST_F(AFDXSimulationHALTest, QueuingMessageTransmission) {
    VirtualLinkConfig vl_config;
    vl_config.vl_id = 500;
    vl_config.bag_usec = 8000;
    ASSERT_EQ(hal->create_virtual_link(vl_config).code, HALStatusCode::SUCCESS);

    AFDXPortConfig port_config;
    port_config.port_id = 3001;
    port_config.port_type = AFDXPortType::QUEUING;
    port_config.vl_ids = {500};
    port_config.max_message_size = 1000;
    port_config.queue_depth = 10;
    ASSERT_EQ(hal->create_port(port_config).code, HALStatusCode::SUCCESS);

    ASSERT_EQ(hal->start_network().code, HALStatusCode::SUCCESS);

    std::vector<uint8_t> test_data = {0xAA, 0xBB, 0xCC, 0xDD};
    EXPECT_EQ(hal->send_queuing_message(3001, test_data).code, HALStatusCode::SUCCESS);

    auto received = hal->receive_queuing_message(3001, std::chrono::milliseconds(100));
    ASSERT_TRUE(received.has_value());
    EXPECT_EQ(*received, test_data);
}

TEST_F(AFDXSimulationHALTest, VLStatisticsTracking) {
    VirtualLinkConfig vl_config;
    vl_config.vl_id = 600;
    vl_config.bag_usec = 8000;
    ASSERT_EQ(hal->create_virtual_link(vl_config).code, HALStatusCode::SUCCESS);

    AFDXPortConfig port_config;
    port_config.port_id = 4001;
    port_config.port_type = AFDXPortType::SAMPLING;
    port_config.vl_ids = {600};
    ASSERT_EQ(hal->create_port(port_config).code, HALStatusCode::SUCCESS);

    ASSERT_EQ(hal->start_network().code, HALStatusCode::SUCCESS);

    std::vector<uint8_t> test_data = {0x01};
    hal->send_sampling_message(4001, test_data);

    auto stats = hal->get_vl_statistics(600);
    EXPECT_GT(stats.frames_transmitted, 0);

    EXPECT_EQ(hal->reset_vl_statistics(600).code, HALStatusCode::SUCCESS);
    stats = hal->get_vl_statistics(600);
    EXPECT_EQ(stats.frames_transmitted, 0);
}

TEST_F(AFDXSimulationHALTest, BuiltInTests) {
    VirtualLinkConfig vl_config;
    vl_config.vl_id = 700;
    vl_config.bag_usec = 8000;
    ASSERT_EQ(hal->create_virtual_link(vl_config).code, HALStatusCode::SUCCESS);
    ASSERT_EQ(hal->start_network().code, HALStatusCode::SUCCESS);

    EXPECT_EQ(hal->run_loopback_test(700).code, HALStatusCode::SUCCESS);
    EXPECT_EQ(hal->run_redundancy_test(700).code, HALStatusCode::SUCCESS);
    EXPECT_EQ(hal->run_integrity_test().code, HALStatusCode::SUCCESS);
}

TEST_F(AFDXSimulationHALTest, CallbackRegistration) {
    VirtualLinkConfig vl_config;
    vl_config.vl_id = 800;
    vl_config.bag_usec = 8000;
    ASSERT_EQ(hal->create_virtual_link(vl_config).code, HALStatusCode::SUCCESS);

    bool callback_invoked = false;
    auto callback = [&callback_invoked](const AFDXFrame& frame) {
        callback_invoked = true;
    };

    EXPECT_EQ(hal->register_frame_callback(800, callback).code, HALStatusCode::SUCCESS);

    AFDXPortConfig port_config;
    port_config.port_id = 5001;
    port_config.port_type = AFDXPortType::SAMPLING;
    port_config.vl_ids = {800};
    ASSERT_EQ(hal->create_port(port_config).code, HALStatusCode::SUCCESS);

    ASSERT_EQ(hal->start_network().code, HALStatusCode::SUCCESS);

    std::vector<uint8_t> test_data = {0x01};
    hal->send_sampling_message(5001, test_data);

    EXPECT_TRUE(callback_invoked);

    EXPECT_EQ(hal->unregister_frame_callback(800).code, HALStatusCode::SUCCESS);
}

TEST_F(AFDXSimulationHALTest, ErrorCallbackRegistration) {
    bool error_callback_invoked = false;
    auto error_callback = [&error_callback_invoked](uint16_t vl_id, const std::string& msg) {
        error_callback_invoked = true;
    };

    EXPECT_EQ(hal->register_error_callback(error_callback).code, HALStatusCode::SUCCESS);
    EXPECT_EQ(hal->unregister_error_callback().code, HALStatusCode::SUCCESS);
}

TEST_F(AFDXSimulationHALTest, ConfigurationExport) {
    AFDXEndSystemConfig es_config;
    es_config.es_name = "ExportTestES";
    es_config.ip_address = "10.0.2.50";
    hal->configure_end_system(es_config);

    VirtualLinkConfig vl_config;
    vl_config.vl_id = 900;
    vl_config.bag_usec = 4000;
    hal->create_virtual_link(vl_config);

    std::string config_export = hal->export_configuration();
    EXPECT_FALSE(config_export.empty());
    EXPECT_NE(config_export.find("ExportTestES"), std::string::npos);
}

TEST_F(AFDXSimulationHALTest, MemoryAndCPUUsage) {
    uint32_t memory_usage = hal->get_memory_usage();
    EXPECT_GE(memory_usage, 0);

    uint32_t cpu_usage = hal->get_cpu_usage();
    EXPECT_GE(cpu_usage, 0);
    EXPECT_LE(cpu_usage, 100);
}

TEST_F(AFDXSimulationHALTest, RedundancyStateReset) {
    VirtualLinkConfig vl_config;
    vl_config.vl_id = 1000;
    vl_config.bag_usec = 8000;
    ASSERT_EQ(hal->create_virtual_link(vl_config).code, HALStatusCode::SUCCESS);

    EXPECT_EQ(hal->reset_redundancy_state(1000).code, HALStatusCode::SUCCESS);

    EXPECT_NE(hal->reset_redundancy_state(9999).code, HALStatusCode::SUCCESS);
}

TEST_F(AFDXSimulationHALTest, BAGComplianceCheck) {
    VirtualLinkConfig vl_config;
    vl_config.vl_id = 1100;
    vl_config.bag_usec = 8000;
    ASSERT_EQ(hal->create_virtual_link(vl_config).code, HALStatusCode::SUCCESS);

    EXPECT_TRUE(hal->check_bag_compliance(1100));
}

TEST_F(AFDXSimulationHALTest, RedundancyHealthCheck) {
    VirtualLinkConfig vl_config;
    vl_config.vl_id = 1200;
    vl_config.bag_usec = 8000;
    ASSERT_EQ(hal->create_virtual_link(vl_config).code, HALStatusCode::SUCCESS);

    EXPECT_TRUE(hal->check_redundancy_health(1200));
}

// IR-FCC-02 Compliance Tests

TEST_F(AFDXSimulationHALTest, IRFCC02_DualRedundantDataPaths) {
    ASSERT_EQ(hal->start_network().code, HALStatusCode::SUCCESS);

    EXPECT_TRUE(hal->is_network_enabled(true));
    EXPECT_TRUE(hal->is_network_enabled(false));

    VirtualLinkConfig vl_config;
    vl_config.vl_id = 2000;
    vl_config.bag_usec = 8000;
    vl_config.redundancy_enabled = true;
    ASSERT_EQ(hal->create_virtual_link(vl_config).code, HALStatusCode::SUCCESS);

    AFDXPortConfig port_config;
    port_config.port_id = 6001;
    port_config.port_type = AFDXPortType::SAMPLING;
    port_config.vl_ids = {2000};
    ASSERT_EQ(hal->create_port(port_config).code, HALStatusCode::SUCCESS);

    std::vector<uint8_t> actuator_command = {0x01, 0x02, 0x03, 0x04};
    EXPECT_EQ(hal->send_sampling_message(6001, actuator_command).code, HALStatusCode::SUCCESS);

    auto stats = hal->get_vl_statistics(2000);
    EXPECT_GT(stats.frames_transmitted, 0);
}

TEST_F(AFDXSimulationHALTest, IRFCC02_NetworkFailover) {
    ASSERT_EQ(hal->start_network().code, HALStatusCode::SUCCESS);

    VirtualLinkConfig vl_config;
    vl_config.vl_id = 2100;
    vl_config.bag_usec = 8000;
    vl_config.redundancy_enabled = true;
    ASSERT_EQ(hal->create_virtual_link(vl_config).code, HALStatusCode::SUCCESS);

    AFDXPortConfig port_config;
    port_config.port_id = 6002;
    port_config.port_type = AFDXPortType::SAMPLING;
    port_config.vl_ids = {2100};
    ASSERT_EQ(hal->create_port(port_config).code, HALStatusCode::SUCCESS);

    EXPECT_EQ(hal->enable_network(true, false).code, HALStatusCode::SUCCESS);
    EXPECT_FALSE(hal->is_network_enabled(true));
    EXPECT_TRUE(hal->is_network_enabled(false));

    std::vector<uint8_t> test_data = {0x01};
    EXPECT_EQ(hal->send_sampling_message(6002, test_data).code, HALStatusCode::SUCCESS);

    EXPECT_EQ(hal->enable_network(true, true).code, HALStatusCode::SUCCESS);
    EXPECT_EQ(hal->enable_network(false, false).code, HALStatusCode::SUCCESS);

    EXPECT_EQ(hal->send_sampling_message(6002, test_data).code, HALStatusCode::SUCCESS);
}

// CR-HW-01 Compliance Tests

TEST_F(AFDXSimulationHALTest, CRHW01_IntegrityChecking) {
    VirtualLinkConfig vl_config;
    vl_config.vl_id = 3000;
    vl_config.bag_usec = 8000;
    ASSERT_EQ(hal->create_virtual_link(vl_config).code, HALStatusCode::SUCCESS);
    ASSERT_EQ(hal->start_network().code, HALStatusCode::SUCCESS);

    EXPECT_EQ(hal->run_integrity_test().code, HALStatusCode::SUCCESS);
}

// AFDXDiagnosticData Tests

TEST_F(AFDXHardwareDriversTest, DiagnosticDataReset) {
    AFDXDiagnosticData diag;
    diag.total_frames_transmitted = 1000;
    diag.total_frames_received = 950;
    diag.sequence_errors = 5;
    diag.bit_test_passed = true;
    diag.link_a_up = true;

    diag.reset();

    EXPECT_EQ(diag.total_frames_transmitted, 0);
    EXPECT_EQ(diag.total_frames_received, 0);
    EXPECT_EQ(diag.sequence_errors, 0);
    EXPECT_FALSE(diag.bit_test_passed);
    EXPECT_FALSE(diag.link_a_up);
    EXPECT_FALSE(diag.link_b_up);
    EXPECT_FLOAT_EQ(diag.link_a_quality_percent, 100.0f);
    EXPECT_FLOAT_EQ(diag.link_b_quality_percent, 100.0f);
}

// AFDXHardwareConfig Tests

TEST_F(AFDXHardwareDriversTest, HardwareConfigDefaults) {
    AFDXHardwareConfig config;

    EXPECT_EQ(config.base_address, 0);
    EXPECT_EQ(config.irq_number, 0);
    EXPECT_EQ(config.dma_channel_tx, 0);
    EXPECT_EQ(config.dma_channel_rx, 0);
    EXPECT_TRUE(config.use_dma);
    EXPECT_TRUE(config.use_interrupts);
    EXPECT_EQ(config.tx_buffer_size, 65536);
    EXPECT_EQ(config.rx_buffer_size, 131072);
    EXPECT_TRUE(config.device_path.empty());
}

// VirtualLinkConfig Tests

TEST_F(AFDXHardwareDriversTest, VirtualLinkConfigDefaults) {
    VirtualLinkConfig config;

    EXPECT_EQ(config.vl_id, 0);
    EXPECT_EQ(config.bag_usec, 1000);
    EXPECT_EQ(config.max_frame_size, 1518);
    EXPECT_EQ(config.skew_max_usec, 500);
    EXPECT_TRUE(config.multicast_address.empty());
    EXPECT_EQ(config.priority, 0);
    EXPECT_TRUE(config.redundancy_enabled);
}

// AFDXPortConfig Tests

TEST_F(AFDXHardwareDriversTest, PortConfigDefaults) {
    AFDXPortConfig config;

    EXPECT_EQ(config.port_id, 0);
    EXPECT_TRUE(config.port_name.empty());
    EXPECT_EQ(config.port_type, AFDXPortType::SAMPLING);
    EXPECT_EQ(config.max_message_size, 1471);
    EXPECT_EQ(config.refresh_period_usec, 10000);
    EXPECT_EQ(config.queue_depth, 1);
    EXPECT_TRUE(config.vl_ids.empty());
}

// AFDXFrame Tests

TEST_F(AFDXHardwareDriversTest, FrameDefaults) {
    AFDXFrame frame;

    EXPECT_EQ(frame.vl_id, 0);
    EXPECT_EQ(frame.sequence_number, 0);
    EXPECT_TRUE(frame.payload.empty());
    EXPECT_EQ(frame.timestamp.count(), 0);
    EXPECT_TRUE(frame.network_a);
    EXPECT_EQ(frame.integrity_check, 0);
}

// AFDXVLStatistics Tests

TEST_F(AFDXHardwareDriversTest, VLStatisticsDefaults) {
    AFDXVLStatistics stats;

    EXPECT_EQ(stats.frames_transmitted, 0);
    EXPECT_EQ(stats.frames_received, 0);
    EXPECT_EQ(stats.frames_dropped, 0);
    EXPECT_EQ(stats.sequence_errors, 0);
    EXPECT_EQ(stats.redundancy_errors, 0);
    EXPECT_EQ(stats.bag_violations, 0);
    EXPECT_EQ(stats.integrity_errors, 0);
    EXPECT_EQ(stats.last_transmission.count(), 0);
    EXPECT_EQ(stats.last_reception.count(), 0);
}

// AFDXEndSystemConfig Tests

TEST_F(AFDXHardwareDriversTest, EndSystemConfigDefaults) {
    AFDXEndSystemConfig config;

    EXPECT_EQ(config.es_name, "ES1");
    EXPECT_EQ(config.ip_address, "10.0.0.1");
    EXPECT_EQ(config.subnet_mask, "255.255.255.0");
    EXPECT_TRUE(config.integrity_checking);
    EXPECT_TRUE(config.redundancy_management);
    EXPECT_EQ(config.max_skew_usec, 1000);
    EXPECT_EQ(config.max_memory_blocks, 1024);
}

}  // namespace test
}  // namespace hal
}  // namespace autopilot
