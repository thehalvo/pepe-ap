#include <gtest/gtest.h>
#include "../../include/hal/canfd_hal_interface.h"
#include <thread>
#include <chrono>
#include <cstring>

namespace autopilot {
namespace hal {
namespace test {

class CANFDHALTest : public ::testing::Test {
protected:
    void SetUp() override {
        canfd_hal_ = create_canfd_simulation_hal();
        ASSERT_NE(canfd_hal_, nullptr);
        ASSERT_EQ(canfd_hal_->initialize(), HALResult::SUCCESS);
    }

    void TearDown() override {
        if (canfd_hal_) {
            canfd_hal_->shutdown();
        }
    }

    std::unique_ptr<CANFDHAL> canfd_hal_;
};

TEST_F(CANFDHALTest, InitializationTest) {
    EXPECT_EQ(canfd_hal_->get_state(), HALState::READY);
    EXPECT_EQ(canfd_hal_->get_platform(), HardwarePlatform::SIMULATION);
    EXPECT_EQ(canfd_hal_->get_board_type(), BoardType::SIMULATION_BOARD);

    auto version = canfd_hal_->get_hardware_version();
    EXPECT_EQ(version.major, 1);
    EXPECT_FALSE(version.revision_string.empty());
}

TEST_F(CANFDHALTest, ConfigurationTest) {
    CANFDConfig config;
    config.nominal_rate = CANFDNominalBitRate::RATE_500KBPS;
    config.data_rate = CANFDDataBitRate::RATE_5MBPS;
    config.auto_retransmit = true;
    config.auto_bus_off_recovery = true;
    config.transmit_fifo_size = 32;
    config.receive_fifo0_size = 64;

    EXPECT_EQ(canfd_hal_->configure(config), HALResult::SUCCESS);

    auto retrieved_config = canfd_hal_->get_configuration();
    EXPECT_EQ(retrieved_config.nominal_rate, CANFDNominalBitRate::RATE_500KBPS);
    EXPECT_EQ(retrieved_config.data_rate, CANFDDataBitRate::RATE_5MBPS);
    EXPECT_TRUE(retrieved_config.auto_retransmit);
}

TEST_F(CANFDHALTest, NominalBitTimingTest) {
    CANFDNominalBitTiming timing;
    timing.prescaler = 4;
    timing.time_seg1 = 13;
    timing.time_seg2 = 2;
    timing.sync_jump_width = 1;
    timing.sample_point_percent = 87;

    EXPECT_EQ(canfd_hal_->configure_nominal_timing(timing), HALResult::SUCCESS);

    auto retrieved_timing = canfd_hal_->get_nominal_timing();
    EXPECT_EQ(retrieved_timing.prescaler, 4);
    EXPECT_EQ(retrieved_timing.sample_point_percent, 87);
}

TEST_F(CANFDHALTest, DataBitTimingTest) {
    CANFDDataBitTiming timing;
    timing.prescaler = 2;
    timing.time_seg1 = 5;
    timing.time_seg2 = 2;
    timing.sync_jump_width = 1;
    timing.sample_point_percent = 75;

    EXPECT_EQ(canfd_hal_->configure_data_timing(timing), HALResult::SUCCESS);

    auto retrieved_timing = canfd_hal_->get_data_timing();
    EXPECT_EQ(retrieved_timing.prescaler, 2);
    EXPECT_EQ(retrieved_timing.sample_point_percent, 75);
}

TEST_F(CANFDHALTest, InvalidTimingTest) {
    CANFDNominalBitTiming invalid_timing;
    invalid_timing.sample_point_percent = 95;

    EXPECT_EQ(canfd_hal_->configure_nominal_timing(invalid_timing),
              HALResult::ERROR_INVALID_PARAMETER);

    invalid_timing.sample_point_percent = 40;
    EXPECT_EQ(canfd_hal_->configure_nominal_timing(invalid_timing),
              HALResult::ERROR_INVALID_PARAMETER);
}

TEST_F(CANFDHALTest, OperatingModeTest) {
    EXPECT_EQ(canfd_hal_->get_operating_mode(), CANFDOperatingMode::CONFIGURATION);

    EXPECT_EQ(canfd_hal_->set_operating_mode(CANFDOperatingMode::NORMAL),
              HALResult::SUCCESS);
    EXPECT_EQ(canfd_hal_->get_operating_mode(), CANFDOperatingMode::NORMAL);

    EXPECT_EQ(canfd_hal_->set_operating_mode(CANFDOperatingMode::LOOPBACK_INTERNAL),
              HALResult::SUCCESS);
}

TEST_F(CANFDHALTest, DelayCompensationTest) {
    CANFDDelayCompensation tdc;
    tdc.mode = CANFDTDCMode::MANUAL;
    tdc.offset = 5;
    tdc.filter_window = 3;

    EXPECT_EQ(canfd_hal_->configure_delay_compensation(tdc), HALResult::SUCCESS);

    auto retrieved_tdc = canfd_hal_->get_delay_compensation();
    EXPECT_EQ(retrieved_tdc.mode, CANFDTDCMode::MANUAL);
    EXPECT_EQ(retrieved_tdc.offset, 5);

    int8_t delay = canfd_hal_->measure_transceiver_delay();
    EXPECT_GE(delay, 0);
}

TEST_F(CANFDHALTest, BusControlTest) {
    EXPECT_FALSE(canfd_hal_->is_bus_active());

    EXPECT_EQ(canfd_hal_->start_bus(), HALResult::ERROR_INVALID_MODE);

    EXPECT_EQ(canfd_hal_->set_operating_mode(CANFDOperatingMode::NORMAL),
              HALResult::SUCCESS);
    EXPECT_EQ(canfd_hal_->start_bus(), HALResult::SUCCESS);
    EXPECT_TRUE(canfd_hal_->is_bus_active());

    EXPECT_EQ(canfd_hal_->get_state(), HALState::ACTIVE);

    EXPECT_EQ(canfd_hal_->stop_bus(), HALResult::SUCCESS);
    EXPECT_FALSE(canfd_hal_->is_bus_active());

    EXPECT_EQ(canfd_hal_->get_error_state(), CANFDErrorState::ERROR_ACTIVE);
}

TEST_F(CANFDHALTest, ClassicCANFrameTransmissionTest) {
    canfd_hal_->set_operating_mode(CANFDOperatingMode::LOOPBACK_INTERNAL);
    canfd_hal_->start_bus();

    uint8_t data[8] = {0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77, 0x88};
    EXPECT_EQ(canfd_hal_->send_classic_frame(0x123, data, 8, false),
              HALResult::SUCCESS);

    auto stats = canfd_hal_->get_statistics();
    EXPECT_EQ(stats.classic_frames_transmitted, 1);
}

TEST_F(CANFDHALTest, CANFDFrameTransmissionTest) {
    canfd_hal_->set_operating_mode(CANFDOperatingMode::LOOPBACK_INTERNAL);
    canfd_hal_->start_bus();

    CANFDFrame frame{};
    frame.id = 0x456;
    frame.dlc = 15;
    frame.format = CANFDFrameFormat::CANFD_BRS;
    frame.bit_rate_switch = true;

    for (uint8_t i = 0; i < 64; i++) {
        frame.data[i] = i;
    }

    EXPECT_EQ(canfd_hal_->send_frame(frame), HALResult::SUCCESS);

    auto stats = canfd_hal_->get_statistics();
    EXPECT_EQ(stats.fd_brs_frames_transmitted, 1);
}

TEST_F(CANFDHALTest, CANFDFrameWithoutBRSTest) {
    canfd_hal_->set_operating_mode(CANFDOperatingMode::LOOPBACK_INTERNAL);
    canfd_hal_->start_bus();

    CANFDFrame frame{};
    frame.id = 0x789;
    frame.dlc = 13;
    frame.format = CANFDFrameFormat::CANFD;
    frame.bit_rate_switch = false;

    for (uint8_t i = 0; i < 32; i++) {
        frame.data[i] = i ^ 0xFF;
    }

    EXPECT_EQ(canfd_hal_->send_frame(frame), HALResult::SUCCESS);

    auto stats = canfd_hal_->get_statistics();
    EXPECT_EQ(stats.fd_frames_transmitted, 1);
}

TEST_F(CANFDHALTest, LoopbackReceptionTest) {
    canfd_hal_->set_operating_mode(CANFDOperatingMode::LOOPBACK_INTERNAL);
    canfd_hal_->start_bus();

    CANFDFrame tx_frame{};
    tx_frame.id = 0x100;
    tx_frame.dlc = 8;
    tx_frame.format = CANFDFrameFormat::CANFD_BRS;
    tx_frame.bit_rate_switch = true;

    for (uint8_t i = 0; i < 8; i++) {
        tx_frame.data[i] = i + 1;
    }

    EXPECT_EQ(canfd_hal_->send_frame(tx_frame), HALResult::SUCCESS);

    auto rx_frame = canfd_hal_->receive_frame(std::chrono::milliseconds(100));
    ASSERT_TRUE(rx_frame.has_value());

    EXPECT_EQ(rx_frame->id, tx_frame.id);
    EXPECT_EQ(rx_frame->dlc, tx_frame.dlc);
    EXPECT_EQ(rx_frame->format, tx_frame.format);

    for (uint8_t i = 0; i < 8; i++) {
        EXPECT_EQ(rx_frame->data[i], tx_frame.data[i]);
    }
}

TEST_F(CANFDHALTest, DLCToLengthConversionTest) {
    EXPECT_EQ(CANFDFrame::dlc_to_length(0), 0);
    EXPECT_EQ(CANFDFrame::dlc_to_length(1), 1);
    EXPECT_EQ(CANFDFrame::dlc_to_length(8), 8);
    EXPECT_EQ(CANFDFrame::dlc_to_length(9), 12);
    EXPECT_EQ(CANFDFrame::dlc_to_length(10), 16);
    EXPECT_EQ(CANFDFrame::dlc_to_length(11), 20);
    EXPECT_EQ(CANFDFrame::dlc_to_length(12), 24);
    EXPECT_EQ(CANFDFrame::dlc_to_length(13), 32);
    EXPECT_EQ(CANFDFrame::dlc_to_length(14), 48);
    EXPECT_EQ(CANFDFrame::dlc_to_length(15), 64);
}

TEST_F(CANFDHALTest, LengthToDLCConversionTest) {
    EXPECT_EQ(CANFDFrame::length_to_dlc(0), 0);
    EXPECT_EQ(CANFDFrame::length_to_dlc(8), 8);
    EXPECT_EQ(CANFDFrame::length_to_dlc(9), 9);
    EXPECT_EQ(CANFDFrame::length_to_dlc(12), 9);
    EXPECT_EQ(CANFDFrame::length_to_dlc(13), 10);
    EXPECT_EQ(CANFDFrame::length_to_dlc(16), 10);
    EXPECT_EQ(CANFDFrame::length_to_dlc(24), 12);
    EXPECT_EQ(CANFDFrame::length_to_dlc(32), 13);
    EXPECT_EQ(CANFDFrame::length_to_dlc(48), 14);
    EXPECT_EQ(CANFDFrame::length_to_dlc(64), 15);
}

TEST_F(CANFDHALTest, FilterManagementTest) {
    CANFDFilter filter1;
    filter1.id = 0x100;
    filter1.mask = 0x7FF;
    filter1.accept_standard = true;
    filter1.accept_extended = false;
    filter1.accept_classic = true;
    filter1.accept_fd = true;
    filter1.accept_fd_brs = true;

    EXPECT_EQ(canfd_hal_->add_filter(filter1), HALResult::SUCCESS);

    auto filters = canfd_hal_->get_filters();
    EXPECT_EQ(filters.size(), 1);
    EXPECT_EQ(filters[0].id, 0x100);

    CANFDFilter filter2;
    filter2.id = 0x200;
    filter2.mask = 0x7FF;

    EXPECT_EQ(canfd_hal_->add_filter(filter2), HALResult::SUCCESS);
    EXPECT_EQ(canfd_hal_->get_filters().size(), 2);

    EXPECT_EQ(canfd_hal_->remove_filter(0x100), HALResult::SUCCESS);
    EXPECT_EQ(canfd_hal_->get_filters().size(), 1);

    EXPECT_EQ(canfd_hal_->clear_filters(), HALResult::SUCCESS);
    EXPECT_EQ(canfd_hal_->get_filters().size(), 0);
}

TEST_F(CANFDHALTest, MessageBufferConfigurationTest) {
    CANFDMessageBuffer buffer;
    buffer.buffer_id = 0;
    buffer.filter_id = 0x100;
    buffer.priority = 1;
    buffer.enabled = true;
    buffer.is_transmit = true;
    buffer.accepted_format = CANFDFrameFormat::CANFD_BRS;

    EXPECT_EQ(canfd_hal_->configure_message_buffer(buffer), HALResult::SUCCESS);

    auto retrieved = canfd_hal_->get_message_buffer_config(0);
    ASSERT_TRUE(retrieved.has_value());
    EXPECT_EQ(retrieved->filter_id, 0x100);
    EXPECT_TRUE(retrieved->is_transmit);

    EXPECT_GT(canfd_hal_->get_available_message_buffers(), 0);
}

TEST_F(CANFDHALTest, StatisticsTest) {
    canfd_hal_->set_operating_mode(CANFDOperatingMode::LOOPBACK_INTERNAL);
    canfd_hal_->start_bus();

    uint8_t data[8] = {0x00};
    canfd_hal_->send_classic_frame(0x123, data, 8);
    canfd_hal_->send_classic_frame(0x124, data, 8);

    CANFDFrame fd_frame{};
    fd_frame.id = 0x456;
    fd_frame.dlc = 15;
    fd_frame.format = CANFDFrameFormat::CANFD_BRS;
    fd_frame.bit_rate_switch = true;
    canfd_hal_->send_frame(fd_frame);

    auto stats = canfd_hal_->get_statistics();
    EXPECT_EQ(stats.classic_frames_transmitted, 2);
    EXPECT_EQ(stats.fd_brs_frames_transmitted, 1);
    EXPECT_EQ(stats.error_state, CANFDErrorState::ERROR_ACTIVE);

    EXPECT_EQ(canfd_hal_->reset_statistics(), HALResult::SUCCESS);
    stats = canfd_hal_->get_statistics();
    EXPECT_EQ(stats.classic_frames_transmitted, 0);
    EXPECT_EQ(stats.fd_brs_frames_transmitted, 0);
}

TEST_F(CANFDHALTest, ErrorCountersTest) {
    EXPECT_EQ(canfd_hal_->get_transmit_error_counter(), 0);
    EXPECT_EQ(canfd_hal_->get_receive_error_counter(), 0);

    auto stats = canfd_hal_->get_statistics();
    EXPECT_EQ(stats.transmit_error_counter, 0);
    EXPECT_EQ(stats.receive_error_counter, 0);
}

TEST_F(CANFDHALTest, BusLoadTest) {
    canfd_hal_->set_operating_mode(CANFDOperatingMode::LOOPBACK_INTERNAL);
    canfd_hal_->start_bus();

    uint8_t load = canfd_hal_->get_bus_load_percent();
    EXPECT_LE(load, 100);
}

TEST_F(CANFDHALTest, FIFOLevelsTest) {
    canfd_hal_->set_operating_mode(CANFDOperatingMode::LOOPBACK_INTERNAL);
    canfd_hal_->start_bus();

    uint8_t tx_free = canfd_hal_->get_transmit_fifo_free_level();
    EXPECT_GT(tx_free, 0);

    uint8_t rx_fill_0 = canfd_hal_->get_receive_fifo_fill_level(0);
    uint8_t rx_fill_1 = canfd_hal_->get_receive_fifo_fill_level(1);
    EXPECT_GE(rx_fill_0, 0);
    EXPECT_GE(rx_fill_1, 0);
}

TEST_F(CANFDHALTest, CallbackRegistrationTest) {
    bool frame_callback_called = false;
    bool fd_frame_callback_called = false;
    bool error_callback_called = false;

    canfd_hal_->register_frame_callback([&frame_callback_called](const CANFDFrame&) {
        frame_callback_called = true;
    });

    canfd_hal_->register_fd_frame_callback([&fd_frame_callback_called](const CANFDFrame&) {
        fd_frame_callback_called = true;
    });

    canfd_hal_->register_error_callback([&error_callback_called](CANFDErrorState, const std::string&) {
        error_callback_called = true;
    });

    canfd_hal_->set_operating_mode(CANFDOperatingMode::LOOPBACK_INTERNAL);
    canfd_hal_->start_bus();

    uint8_t data[8] = {0x00};
    canfd_hal_->send_classic_frame(0x100, data, 8);

    EXPECT_TRUE(frame_callback_called);

    CANFDFrame fd_frame{};
    fd_frame.id = 0x200;
    fd_frame.dlc = 15;
    fd_frame.format = CANFDFrameFormat::CANFD_BRS;
    canfd_hal_->send_frame(fd_frame);

    EXPECT_TRUE(fd_frame_callback_called);

    EXPECT_EQ(canfd_hal_->unregister_frame_callbacks(), HALResult::SUCCESS);
    EXPECT_EQ(canfd_hal_->unregister_error_callback(), HALResult::SUCCESS);
}

TEST_F(CANFDHALTest, BusOffCallbackTest) {
    bool bus_off_callback_called = false;

    canfd_hal_->register_bus_off_callback([&bus_off_callback_called](bool) {
        bus_off_callback_called = true;
    });

    EXPECT_EQ(canfd_hal_->unregister_bus_off_callback(), HALResult::SUCCESS);
}

TEST_F(CANFDHALTest, ProtocolExceptionCallbackTest) {
    bool protocol_exception_called = false;

    canfd_hal_->register_protocol_exception_callback([&protocol_exception_called](uint8_t) {
        protocol_exception_called = true;
    });

    canfd_hal_->inject_protocol_exception(true);
    EXPECT_TRUE(protocol_exception_called);

    canfd_hal_->inject_protocol_exception(false);
    EXPECT_EQ(canfd_hal_->unregister_protocol_exception_callback(), HALResult::SUCCESS);
}

TEST_F(CANFDHALTest, PowerOnSelfTestTest) {
    EXPECT_EQ(canfd_hal_->run_power_on_self_test(), HALResult::SUCCESS);
}

TEST_F(CANFDHALTest, LoopbackTestTest) {
    EXPECT_EQ(canfd_hal_->run_loopback_test(), HALResult::SUCCESS);
}

TEST_F(CANFDHALTest, BRSTimingTestTest) {
    EXPECT_EQ(canfd_hal_->run_brs_timing_test(), HALResult::SUCCESS);
}

TEST_F(CANFDHALTest, ProtocolConformanceTestTest) {
    EXPECT_EQ(canfd_hal_->run_protocol_conformance_test(), HALResult::SUCCESS);
}

TEST_F(CANFDHALTest, BusIntegrityTestTest) {
    EXPECT_EQ(canfd_hal_->run_bus_integrity_test(), HALResult::SUCCESS);
}

TEST_F(CANFDHALTest, ErrorInjectionTest) {
    EXPECT_EQ(canfd_hal_->inject_stuff_error(true), HALResult::SUCCESS);
    EXPECT_EQ(canfd_hal_->inject_stuff_error(false), HALResult::SUCCESS);

    EXPECT_EQ(canfd_hal_->inject_form_error(true), HALResult::SUCCESS);
    EXPECT_EQ(canfd_hal_->inject_form_error(false), HALResult::SUCCESS);

    EXPECT_EQ(canfd_hal_->inject_ack_error(true), HALResult::SUCCESS);
    EXPECT_EQ(canfd_hal_->inject_ack_error(false), HALResult::SUCCESS);

    EXPECT_EQ(canfd_hal_->inject_crc_error(true), HALResult::SUCCESS);
    EXPECT_EQ(canfd_hal_->inject_crc_error(false), HALResult::SUCCESS);

    EXPECT_EQ(canfd_hal_->inject_bit_error(true), HALResult::SUCCESS);
    EXPECT_EQ(canfd_hal_->inject_bit_error(false), HALResult::SUCCESS);
}

TEST_F(CANFDHALTest, ConfigurationExportTest) {
    CANFDConfig config;
    config.nominal_rate = CANFDNominalBitRate::RATE_1MBPS;
    config.data_rate = CANFDDataBitRate::RATE_5MBPS;
    canfd_hal_->configure(config);

    std::string exported = canfd_hal_->export_configuration();
    EXPECT_FALSE(exported.empty());
    EXPECT_NE(exported.find("nominal_rate"), std::string::npos);
    EXPECT_NE(exported.find("data_rate"), std::string::npos);
}

TEST_F(CANFDHALTest, UtilityFunctionsTest) {
    EXPECT_STREQ(canfd_frame_format_to_string(CANFDFrameFormat::CLASSIC_CAN), "CLASSIC_CAN");
    EXPECT_STREQ(canfd_frame_format_to_string(CANFDFrameFormat::CANFD), "CANFD");
    EXPECT_STREQ(canfd_frame_format_to_string(CANFDFrameFormat::CANFD_BRS), "CANFD_BRS");

    EXPECT_STREQ(canfd_error_state_to_string(CANFDErrorState::ERROR_ACTIVE), "ERROR_ACTIVE");
    EXPECT_STREQ(canfd_error_state_to_string(CANFDErrorState::ERROR_PASSIVE), "ERROR_PASSIVE");
    EXPECT_STREQ(canfd_error_state_to_string(CANFDErrorState::BUS_OFF), "BUS_OFF");

    EXPECT_STREQ(canfd_operating_mode_to_string(CANFDOperatingMode::NORMAL), "NORMAL");
    EXPECT_STREQ(canfd_operating_mode_to_string(CANFDOperatingMode::LISTEN_ONLY), "LISTEN_ONLY");
    EXPECT_STREQ(canfd_operating_mode_to_string(CANFDOperatingMode::LOOPBACK_INTERNAL), "LOOPBACK_INTERNAL");

    EXPECT_EQ(canfd_nominal_rate_to_bps(CANFDNominalBitRate::RATE_1MBPS), 1000000);
    EXPECT_EQ(canfd_data_rate_to_bps(CANFDDataBitRate::RATE_5MBPS), 5000000);
}

TEST_F(CANFDHALTest, ExtendedIdentifierTest) {
    canfd_hal_->set_operating_mode(CANFDOperatingMode::LOOPBACK_INTERNAL);
    canfd_hal_->start_bus();

    CANFDFrame frame{};
    frame.id = 0x1FFFFFFF;
    frame.dlc = 8;
    frame.format = CANFDFrameFormat::CANFD_BRS;
    frame.is_extended = true;
    frame.bit_rate_switch = true;

    EXPECT_EQ(canfd_hal_->send_frame(frame), HALResult::SUCCESS);

    auto rx_frame = canfd_hal_->receive_frame(std::chrono::milliseconds(100));
    ASSERT_TRUE(rx_frame.has_value());
    EXPECT_TRUE(rx_frame->is_extended);
    EXPECT_EQ(rx_frame->id, 0x1FFFFFFF);
}

TEST_F(CANFDHALTest, MaxPayloadTest) {
    canfd_hal_->set_operating_mode(CANFDOperatingMode::LOOPBACK_INTERNAL);
    canfd_hal_->start_bus();

    CANFDFrame frame{};
    frame.id = 0x100;
    frame.dlc = 15;
    frame.format = CANFDFrameFormat::CANFD_BRS;
    frame.bit_rate_switch = true;

    for (size_t i = 0; i < CANFD_MAX_PAYLOAD_SIZE; i++) {
        frame.data[i] = static_cast<uint8_t>(i);
    }

    EXPECT_EQ(canfd_hal_->send_frame(frame), HALResult::SUCCESS);

    auto rx_frame = canfd_hal_->receive_frame(std::chrono::milliseconds(100));
    ASSERT_TRUE(rx_frame.has_value());
    EXPECT_EQ(rx_frame->payload_size(), 64);

    for (size_t i = 0; i < CANFD_MAX_PAYLOAD_SIZE; i++) {
        EXPECT_EQ(rx_frame->data[i], static_cast<uint8_t>(i));
    }
}

TEST_F(CANFDHALTest, ListenOnlyModeTest) {
    canfd_hal_->set_operating_mode(CANFDOperatingMode::LISTEN_ONLY);
    canfd_hal_->start_bus();

    CANFDFrame frame{};
    frame.id = 0x100;
    frame.dlc = 8;

    EXPECT_EQ(canfd_hal_->send_frame(frame), HALResult::ERROR_INVALID_MODE);
}

TEST_F(CANFDHALTest, ClassicCANInvalidPayloadTest) {
    canfd_hal_->set_operating_mode(CANFDOperatingMode::NORMAL);
    canfd_hal_->start_bus();

    CANFDFrame frame{};
    frame.id = 0x100;
    frame.dlc = 15;
    frame.format = CANFDFrameFormat::CLASSIC_CAN;

    EXPECT_EQ(canfd_hal_->send_frame(frame), HALResult::ERROR_INVALID_PARAMETER);
}

TEST_F(CANFDHALTest, ResetBusTest) {
    canfd_hal_->set_operating_mode(CANFDOperatingMode::NORMAL);
    canfd_hal_->start_bus();

    EXPECT_EQ(canfd_hal_->reset_bus(), HALResult::SUCCESS);
    EXPECT_FALSE(canfd_hal_->is_bus_active());
    EXPECT_EQ(canfd_hal_->get_error_state(), CANFDErrorState::ERROR_ACTIVE);
}

TEST_F(CANFDHALTest, AbortTransmissionTest) {
    canfd_hal_->set_operating_mode(CANFDOperatingMode::NORMAL);
    canfd_hal_->start_bus();

    EXPECT_EQ(canfd_hal_->abort_transmission(0), HALResult::SUCCESS);
}

TEST_F(CANFDHALTest, ResetAndReinitializeTest) {
    EXPECT_EQ(canfd_hal_->reset(), HALResult::SUCCESS);
    EXPECT_EQ(canfd_hal_->get_operating_mode(), CANFDOperatingMode::CONFIGURATION);
    EXPECT_FALSE(canfd_hal_->is_bus_active());

    CANFDConfig config;
    config.nominal_rate = CANFDNominalBitRate::RATE_500KBPS;
    EXPECT_EQ(canfd_hal_->configure(config), HALResult::SUCCESS);
}

TEST_F(CANFDHALTest, DoubleInitializationTest) {
    EXPECT_EQ(canfd_hal_->initialize(), HALResult::ERROR_ALREADY_INITIALIZED);
}

TEST_F(CANFDHALTest, OperationsBeforeInitializationTest) {
    auto hal = create_canfd_simulation_hal();

    CANFDConfig config;
    EXPECT_EQ(hal->configure(config), HALResult::ERROR_NOT_INITIALIZED);
    EXPECT_EQ(hal->start_bus(), HALResult::ERROR_NOT_INITIALIZED);

    CANFDFrame frame{};
    EXPECT_EQ(hal->send_frame(frame), HALResult::ERROR_NOT_INITIALIZED);
}

TEST_F(CANFDHALTest, ErrorDescriptionTest) {
    std::string error_desc = canfd_hal_->get_error_description();
    EXPECT_FALSE(error_desc.empty());
}

TEST_F(CANFDHALTest, PerformSelfTestTest) {
    EXPECT_EQ(canfd_hal_->perform_self_test(), HALResult::SUCCESS);
}

TEST_F(CANFDHALTest, DataBitRateEnumValuesTest) {
    EXPECT_EQ(static_cast<uint32_t>(CANFDDataBitRate::RATE_1MBPS), 1000000);
    EXPECT_EQ(static_cast<uint32_t>(CANFDDataBitRate::RATE_2MBPS), 2000000);
    EXPECT_EQ(static_cast<uint32_t>(CANFDDataBitRate::RATE_4MBPS), 4000000);
    EXPECT_EQ(static_cast<uint32_t>(CANFDDataBitRate::RATE_5MBPS), 5000000);
}

TEST_F(CANFDHALTest, NominalBitRateEnumValuesTest) {
    EXPECT_EQ(static_cast<uint32_t>(CANFDNominalBitRate::RATE_125KBPS), 125000);
    EXPECT_EQ(static_cast<uint32_t>(CANFDNominalBitRate::RATE_250KBPS), 250000);
    EXPECT_EQ(static_cast<uint32_t>(CANFDNominalBitRate::RATE_500KBPS), 500000);
    EXPECT_EQ(static_cast<uint32_t>(CANFDNominalBitRate::RATE_1MBPS), 1000000);
}

}  // namespace test
}  // namespace hal
}  // namespace autopilot

int main(int argc, char** argv) {
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
