// ARINC 429 Hardware Drivers Unit Tests
// Tests IR-FCC-01, IR-SIF-01, IR-SIF-02, IR-AFDM-04 requirements
// DO-178C DAL B verification tests for production hardware drivers

#include <gtest/gtest.h>
#include <gmock/gmock.h>
#include <chrono>
#include <thread>
#include <array>
#include <cstring>

#include "hal/arinc429_hardware_drivers.h"
#include "hal/arinc_hal_interface.h"
#include "hal/hal_types.h"
#include "../../../src/hal/arinc429_rx_timestamp.h"

using namespace autopilot::hal;
using namespace testing;

TEST(ARINC429CaptureTimeTest, ExpandsWrappedCounterOnlyInsideConfirmedWindow) {
    RecordProperty("requirements", "PR-FCC-02 CR-PT-02");
    using arinc429_detail::expand_rx_timestamp;
    using Clock = std::chrono::steady_clock;
    using namespace std::chrono_literals;
    const auto wrap = Clock::time_point{std::chrono::microseconds{1LL << 32}};
    const auto empty = wrap - 8us;
    const auto received = wrap + 4us;

    EXPECT_EQ(expand_rx_timestamp(0xFFFFFFF8U, empty, received), empty);
    EXPECT_EQ(expand_rx_timestamp(0U, empty, received), wrap);
    EXPECT_EQ(expand_rx_timestamp(4U, empty, received), received);
    EXPECT_FALSE(expand_rx_timestamp(0xFFFFFFF7U, empty, received));
    EXPECT_FALSE(expand_rx_timestamp(5U, empty, received));
    EXPECT_FALSE(expand_rx_timestamp(0U, received, empty));
    EXPECT_FALSE(expand_rx_timestamp(0U, {}, received));
    EXPECT_FALSE(expand_rx_timestamp(0U, wrap - std::chrono::microseconds{1LL << 31}, wrap));
}

// Test fixture for HoltHI3593Driver tests
class HoltHI3593DriverTest : public ::testing::Test {
protected:
    static constexpr uintptr_t TEST_BASE_ADDRESS = 0x40000000;
    static constexpr size_t REGISTER_SPACE_SIZE = 0x100;

    void SetUp() override {
        // Allocate simulated register space
        register_space_ = new uint32_t[REGISTER_SPACE_SIZE / sizeof(uint32_t)]();
        simulated_base_ = reinterpret_cast<uintptr_t>(register_space_);

        // Initialize simulated hardware to sensible defaults
        // Status register: TX ready, RX empty
        register_space_[hi3593::REG_STATUS / sizeof(uint32_t)] =
            hi3593::STATUS_TX_READY | hi3593::STATUS_RX1_FIFO_EMPTY | hi3593::STATUS_RX2_FIFO_EMPTY;
    }

    void TearDown() override {
        delete[] register_space_;
    }

    ARINC429HAL::HardwareConfig createConfig() {
        ARINC429HAL::HardwareConfig config;
        config.channel_id = 0;
        config.transceiver_type = ARINC429HAL::HardwareConfig::TransceiverType::HOLT_HI_3593;
        config.clock_source = ARINC429HAL::HardwareConfig::ClockSource::INTERNAL;
        config.enable_parity_check = true;
        config.enable_hardware_filtering = true;
        config.rx_buffer_size = 32;
        config.tx_buffer_size = 32;
        config.base_address = simulated_base_;
        config.irq_number = 0;
        config.interrupt_priority = InterruptPriority::MEDIUM;
        return config;
    }

    void simulateRxData(uint32_t channel, uint32_t data) {
        uint32_t reg_offset = (channel == 0) ?
            hi3593::REG_RX1_DATA : hi3593::REG_RX2_DATA;
        register_space_[reg_offset / sizeof(uint32_t)] = data;

        // Clear the FIFO empty flag
        uint32_t empty_flag = (channel == 0) ?
            hi3593::STATUS_RX1_FIFO_EMPTY : hi3593::STATUS_RX2_FIFO_EMPTY;
        register_space_[hi3593::REG_STATUS / sizeof(uint32_t)] &= ~empty_flag;
    }

    uint32_t* register_space_;
    uintptr_t simulated_base_;
};

// Test fixture for HoltHI3598Driver tests
class HoltHI3598DriverTest : public ::testing::Test {
protected:
    static constexpr size_t REGISTER_SPACE_SIZE = 0x200;

    void SetUp() override {
        register_space_ = new uint32_t[REGISTER_SPACE_SIZE / sizeof(uint32_t)]();
        simulated_base_ = reinterpret_cast<uintptr_t>(register_space_);

        // Initialize status: all channels empty
        register_space_[hi3598::REG_STATUS / sizeof(uint32_t)] = hi3598::STATUS_FIFO_EMPTY_MASK;
    }

    void TearDown() override {
        delete[] register_space_;
    }

    ARINC429HAL::HardwareConfig createConfig() {
        ARINC429HAL::HardwareConfig config;
        config.channel_id = 0;
        config.transceiver_type = ARINC429HAL::HardwareConfig::TransceiverType::HOLT_HI_3598;
        config.clock_source = ARINC429HAL::HardwareConfig::ClockSource::INTERNAL;
        config.enable_parity_check = true;
        config.enable_hardware_filtering = true;
        config.rx_buffer_size = 64;
        config.tx_buffer_size = 0;  // RX only device
        config.base_address = simulated_base_;
        config.irq_number = 0;
        config.interrupt_priority = InterruptPriority::MEDIUM;
        return config;
    }

    void simulateRxData(uint32_t channel, uint32_t data) {
        const uint32_t data_register = hi3598::REG_RX_DATA_BASE +
            (channel * hi3598::CHANNEL_OFFSET);
        register_space_[data_register / sizeof(uint32_t)] = data;
        register_space_[hi3598::REG_STATUS / sizeof(uint32_t)] &=
            ~(1U << (channel + 8));
        register_space_[hi3598::REG_STATUS / sizeof(uint32_t)] |= 1U << channel;
    }

    uint32_t* register_space_;
    uintptr_t simulated_base_;
};

// Test fixture for DDCBU65170Driver tests
class DDCBU65170DriverTest : public ::testing::Test {
protected:
    static constexpr size_t REGISTER_SPACE_SIZE = 0x800;

    void SetUp() override {
        register_space_ = new uint32_t[REGISTER_SPACE_SIZE / sizeof(uint32_t)]();
        simulated_base_ = reinterpret_cast<uintptr_t>(register_space_);

        // Initialize board ID and firmware revision
        register_space_[bu65170::REG_BOARD_ID / sizeof(uint32_t)] = 0x65170001;
        register_space_[bu65170::REG_FIRMWARE_REV / sizeof(uint32_t)] = 0x00010000;

        // Initialize TX channel status: ready
        for (uint32_t ch = 0; ch < bu65170::NUM_TX_CHANNELS; ++ch) {
            uint32_t tx_base = bu65170::REG_TX_BASE + (ch * bu65170::TX_CHANNEL_SIZE);
            register_space_[(tx_base + bu65170::REG_TX_STATUS) / sizeof(uint32_t)] =
                bu65170::STATUS_READY;
        }

        // Initialize RX channel status: empty
        for (uint32_t ch = 0; ch < bu65170::NUM_RX_CHANNELS; ++ch) {
            uint32_t rx_base = bu65170::REG_RX_BASE + (ch * bu65170::RX_CHANNEL_SIZE);
            register_space_[(rx_base + bu65170::REG_RX_STATUS) / sizeof(uint32_t)] =
                bu65170::STATUS_READY | bu65170::STATUS_FIFO_EMPTY;
        }
    }

    void TearDown() override {
        delete[] register_space_;
    }

    ARINC429HAL::HardwareConfig createConfig() {
        ARINC429HAL::HardwareConfig config;
        config.channel_id = 0;
        config.transceiver_type = ARINC429HAL::HardwareConfig::TransceiverType::DDC_BU_65170;
        config.clock_source = ARINC429HAL::HardwareConfig::ClockSource::INTERNAL;
        config.enable_parity_check = true;
        config.enable_hardware_filtering = true;
        config.rx_buffer_size = 256;
        config.tx_buffer_size = 256;
        config.base_address = simulated_base_;
        config.irq_number = 0;
        config.interrupt_priority = InterruptPriority::HIGH;
        return config;
    }

    void simulateRxData(uint32_t channel, uint32_t data) {
        if (channel >= bu65170::NUM_RX_CHANNELS) return;

        uint32_t rx_base = bu65170::REG_RX_BASE + (channel * bu65170::RX_CHANNEL_SIZE);
        register_space_[(rx_base + bu65170::REG_RX_DATA) / sizeof(uint32_t)] = data;

        // Clear FIFO empty flag
        register_space_[(rx_base + bu65170::REG_RX_STATUS) / sizeof(uint32_t)] &=
            ~bu65170::STATUS_FIFO_EMPTY;
    }

    uint32_t* register_space_;
    uintptr_t simulated_base_;
};

// ============================================================================
// HoltHI3593Driver Tests
// ============================================================================

TEST_F(HoltHI3593DriverTest, InitializationSuccess) {
    HoltHI3593Driver driver(simulated_base_);
    auto config = createConfig();

    HALResult result = driver.initialize(config);
    EXPECT_EQ(result, HALResult::SUCCESS);
}

TEST_F(HoltHI3593DriverTest, DoubleInitializationFails) {
    HoltHI3593Driver driver(simulated_base_);
    auto config = createConfig();

    EXPECT_EQ(driver.initialize(config), HALResult::SUCCESS);
    EXPECT_EQ(driver.initialize(config), HALResult::ERROR_ALREADY_INITIALIZED);
}

TEST_F(HoltHI3593DriverTest, ShutdownSuccess) {
    HoltHI3593Driver driver(simulated_base_);
    auto config = createConfig();

    driver.initialize(config);
    HALResult result = driver.shutdown();
    EXPECT_EQ(result, HALResult::SUCCESS);
}

TEST_F(HoltHI3593DriverTest, ShutdownWithoutInitFails) {
    HoltHI3593Driver driver(simulated_base_);

    HALResult result = driver.shutdown();
    EXPECT_EQ(result, HALResult::ERROR_NOT_INITIALIZED);
}

TEST_F(HoltHI3593DriverTest, EnableTransmitter) {
    HoltHI3593Driver driver(simulated_base_);
    auto config = createConfig();

    driver.initialize(config);
    HALResult result = driver.enable_transmitter();
    EXPECT_EQ(result, HALResult::SUCCESS);

    // Verify TX enable bit is set in control register
    uint32_t control = register_space_[hi3593::REG_CONTROL / sizeof(uint32_t)];
    EXPECT_TRUE(control & hi3593::CTRL_TX_ENABLE);
}

TEST_F(HoltHI3593DriverTest, EnableReceiver) {
    HoltHI3593Driver driver(simulated_base_);
    auto config = createConfig();

    driver.initialize(config);
    HALResult result = driver.enable_receiver();
    EXPECT_EQ(result, HALResult::SUCCESS);

    // Verify RX enable bits are set
    uint32_t control = register_space_[hi3593::REG_CONTROL / sizeof(uint32_t)];
    EXPECT_TRUE(control & hi3593::CTRL_RX1_ENABLE);
    EXPECT_TRUE(control & hi3593::CTRL_RX2_ENABLE);
}

TEST_F(HoltHI3593DriverTest, WriteWordSuccess) {
    HoltHI3593Driver driver(simulated_base_);
    auto config = createConfig();

    driver.initialize(config);
    driver.enable_transmitter();

    uint32_t test_word = 0x12345678;
    HALResult result = driver.write_word(test_word);
    EXPECT_EQ(result, HALResult::SUCCESS);

    // Verify word was written to TX data register
    uint32_t written = register_space_[hi3593::REG_TX_DATA / sizeof(uint32_t)];
    EXPECT_EQ(written, test_word);
}

TEST_F(HoltHI3593DriverTest, WriteWordWithoutEnableFails) {
    HoltHI3593Driver driver(simulated_base_);
    auto config = createConfig();

    driver.initialize(config);
    // Note: transmitter not enabled

    uint32_t test_word = 0x12345678;
    HALResult result = driver.write_word(test_word);
    EXPECT_EQ(result, HALResult::ERROR_NOT_INITIALIZED);
}

TEST_F(HoltHI3593DriverTest, ReadWordSuccess) {
    HoltHI3593Driver driver(simulated_base_);
    auto config = createConfig();

    driver.initialize(config);
    driver.enable_receiver();

    // Simulate incoming data on RX1
    uint32_t expected_data = 0xABCDEF01;
    simulateRxData(0, expected_data);

    uint32_t received_word = 0;
    HALResult result = driver.read_word(received_word);
    EXPECT_EQ(result, HALResult::SUCCESS);
    EXPECT_EQ(received_word, expected_data);
}

TEST_F(HoltHI3593DriverTest, SynchronizedCaptureIsRejectedWhenUnavailable) {
    RecordProperty("requirements", "PR-FCC-02 CR-PT-02");
    HoltHI3593Driver driver(simulated_base_);
    auto config = createConfig();
    config.synchronized_rx_timestamps = true;

    EXPECT_EQ(driver.initialize(config), HALResult::ERROR_NOT_SUPPORTED);
}

TEST_F(HoltHI3593DriverTest, MissingHardwareStatusDoesNotEstablishEmptyBound) {
    RecordProperty("requirements", "PR-FCC-02 CR-PT-02");
    HoltHI3593Driver driver(simulated_base_);
    const auto config = createConfig();
    ASSERT_EQ(driver.initialize(config), HALResult::SUCCESS);

    register_space_[hi3593::REG_STATUS / sizeof(uint32_t)] = 0xFFFFFFFFU;
    EXPECT_EQ(driver.enable_receiver(), HALResult::ERROR_HARDWARE_FAULT);

    register_space_[hi3593::REG_STATUS / sizeof(uint32_t)] =
        hi3593::STATUS_TX_READY | hi3593::STATUS_RX2_FIFO_EMPTY;
    ASSERT_EQ(driver.enable_receiver(), HALResult::SUCCESS);
    simulateRxData(0, 0x10000004);

    uint32_t word = 0xA5A5A5A5;
    std::chrono::steady_clock::time_point timestamp;
    RxTimestampQuality quality = RxTimestampQuality::UNAVAILABLE;
    EXPECT_EQ(driver.read_timestamped_word(word, timestamp, quality), HALResult::TIMING_ERROR);
    EXPECT_EQ(word, 0xA5A5A5A5U);
    EXPECT_EQ(driver.get_diagnostics().total_words_received, 1U);
}

TEST_F(HoltHI3593DriverTest, ConservativeBoundSurvivesBacklogAndRefreshesAfterEmpty) {
    RecordProperty("requirements", "PR-FCC-02 CR-PT-02");
    HoltHI3593Driver driver(simulated_base_);
    const auto config = createConfig();
    ASSERT_EQ(driver.initialize(config), HALResult::SUCCESS);
    ASSERT_EQ(driver.enable_receiver(), HALResult::SUCCESS);
    const auto enabled_time = std::chrono::steady_clock::now();

    std::this_thread::sleep_for(std::chrono::milliseconds(2));
    simulateRxData(0, 0x10000001);
    uint32_t word = 0;
    std::chrono::steady_clock::time_point first_timestamp;
    RxTimestampQuality quality = RxTimestampQuality::CONSERVATIVE_FIFO_BOUND;
    ASSERT_EQ(driver.read_timestamped_word(word, first_timestamp, quality), HALResult::SUCCESS);
    EXPECT_EQ(word, 0x10000001U);
    EXPECT_LE(first_timestamp, enabled_time);
    EXPECT_EQ(quality, RxTimestampQuality::CONSERVATIVE_FIFO_BOUND);

    simulateRxData(0, 0x10000002);
    std::chrono::steady_clock::time_point backlog_timestamp;
    ASSERT_EQ(driver.read_timestamped_word(word, backlog_timestamp, quality), HALResult::SUCCESS);
    EXPECT_EQ(word, 0x10000002U);
    EXPECT_EQ(backlog_timestamp, first_timestamp);

    register_space_[hi3593::REG_STATUS / sizeof(uint32_t)] |= hi3593::STATUS_RX1_FIFO_EMPTY;
    EXPECT_EQ(driver.read_timestamped_word(word, backlog_timestamp, quality), HALResult::ERROR_TIMEOUT);
    std::this_thread::sleep_for(std::chrono::milliseconds(2));
    simulateRxData(0, 0x10000003);
    std::chrono::steady_clock::time_point refreshed_timestamp;
    ASSERT_EQ(driver.read_timestamped_word(word, refreshed_timestamp, quality), HALResult::SUCCESS);
    EXPECT_EQ(word, 0x10000003U);
    EXPECT_GT(refreshed_timestamp, first_timestamp);
}

TEST_F(HoltHI3593DriverTest, ReadWordFromEmptyFifoFails) {
    HoltHI3593Driver driver(simulated_base_);
    auto config = createConfig();

    driver.initialize(config);
    driver.enable_receiver();

    uint32_t word = 0;
    HALResult result = driver.read_word(word);
    EXPECT_EQ(result, HALResult::ERROR_TIMEOUT);
}

TEST_F(HoltHI3593DriverTest, IsDataAvailable) {
    HoltHI3593Driver driver(simulated_base_);
    auto config = createConfig();

    driver.initialize(config);
    driver.enable_receiver();

    EXPECT_FALSE(driver.is_data_available());

    simulateRxData(0, 0x12345678);
    EXPECT_TRUE(driver.is_data_available());
}

TEST_F(HoltHI3593DriverTest, LabelFilterConfiguration) {
    HoltHI3593Driver driver(simulated_base_);
    auto config = createConfig();

    driver.initialize(config);

    // Enable filter for label 0x10
    HALResult result = driver.set_label_filter(0x10, true);
    EXPECT_EQ(result, HALResult::SUCCESS);

    // Disable filter for label 0x20
    result = driver.set_label_filter(0x20, false);
    EXPECT_EQ(result, HALResult::SUCCESS);
}

TEST_F(HoltHI3593DriverTest, ClearAllFilters) {
    HoltHI3593Driver driver(simulated_base_);
    auto config = createConfig();

    driver.initialize(config);
    driver.set_label_filter(0x10, true);
    driver.set_label_filter(0x20, true);

    HALResult result = driver.clear_all_filters();
    EXPECT_EQ(result, HALResult::SUCCESS);
}

TEST_F(HoltHI3593DriverTest, LoopbackMode) {
    HoltHI3593Driver driver(simulated_base_);
    auto config = createConfig();

    driver.initialize(config);

    HALResult result = driver.enable_loopback_mode();
    EXPECT_EQ(result, HALResult::SUCCESS);

    uint32_t control = register_space_[hi3593::REG_CONTROL / sizeof(uint32_t)];
    EXPECT_TRUE(control & hi3593::CTRL_LOOPBACK);

    result = driver.disable_loopback_mode();
    EXPECT_EQ(result, HALResult::SUCCESS);

    control = register_space_[hi3593::REG_CONTROL / sizeof(uint32_t)];
    EXPECT_FALSE(control & hi3593::CTRL_LOOPBACK);
}

TEST_F(HoltHI3593DriverTest, TransceiverStatusReporting) {
    HoltHI3593Driver driver(simulated_base_);
    auto config = createConfig();

    driver.initialize(config);

    auto status = driver.get_transceiver_status();
    EXPECT_TRUE(status.tx_ready);
    EXPECT_TRUE(status.rx_fifo_empty);
    EXPECT_FALSE(status.tx_fifo_full);
    EXPECT_FALSE(status.parity_error);
}

TEST_F(HoltHI3593DriverTest, DiagnosticsTracking) {
    HoltHI3593Driver driver(simulated_base_);
    auto config = createConfig();

    driver.initialize(config);
    driver.enable_transmitter();

    // Write some words
    driver.write_word(0x11111111);
    driver.write_word(0x22222222);

    ARINC429DiagnosticData diagnostics = driver.get_diagnostics();
    EXPECT_EQ(diagnostics.total_words_transmitted, 2);
}

TEST_F(HoltHI3593DriverTest, Reset) {
    HoltHI3593Driver driver(simulated_base_);
    auto config = createConfig();

    driver.initialize(config);
    driver.enable_transmitter();
    driver.enable_receiver();

    HALResult result = driver.reset();
    EXPECT_EQ(result, HALResult::SUCCESS);

    // Verify reset was performed (control register should have been written)
    // After reset, device should be reconfigured with previous settings
}

// ============================================================================
// HoltHI3598Driver Tests
// ============================================================================

TEST_F(HoltHI3598DriverTest, InitializationSuccess) {
    HoltHI3598Driver driver(simulated_base_);
    auto config = createConfig();

    HALResult result = driver.initialize(config);
    EXPECT_EQ(result, HALResult::SUCCESS);
}

TEST_F(HoltHI3598DriverTest, TransmitNotSupported) {
    HoltHI3598Driver driver(simulated_base_);
    auto config = createConfig();

    driver.initialize(config);

    // HI-3598 is receive only
    HALResult result = driver.enable_transmitter();
    EXPECT_EQ(result, HALResult::ERROR_NOT_SUPPORTED);

    result = driver.write_word(0x12345678);
    EXPECT_EQ(result, HALResult::ERROR_NOT_SUPPORTED);
}

TEST_F(HoltHI3598DriverTest, EnableAllReceivers) {
    HoltHI3598Driver driver(simulated_base_);
    auto config = createConfig();

    driver.initialize(config);
    HALResult result = driver.enable_receiver();
    EXPECT_EQ(result, HALResult::SUCCESS);

    uint32_t control = register_space_[hi3598::REG_CONTROL / sizeof(uint32_t)];
    EXPECT_EQ(control & hi3598::CTRL_ENABLE_ALL, hi3598::CTRL_ENABLE_ALL);
}

TEST_F(HoltHI3598DriverTest, EnableIndividualChannel) {
    HoltHI3598Driver driver(simulated_base_);
    auto config = createConfig();

    driver.initialize(config);

    HALResult result = driver.enable_channel(3);
    EXPECT_EQ(result, HALResult::SUCCESS);

    uint32_t control = register_space_[hi3598::REG_CONTROL / sizeof(uint32_t)];
    EXPECT_TRUE(control & (1U << 3));
}

TEST_F(HoltHI3598DriverTest, EnableInvalidChannelFails) {
    HoltHI3598Driver driver(simulated_base_);
    auto config = createConfig();

    driver.initialize(config);

    HALResult result = driver.enable_channel(8);  // Only 0-7 valid
    EXPECT_EQ(result, HALResult::ERROR_INVALID_PARAMETER);
}

TEST_F(HoltHI3598DriverTest, ChannelStatus) {
    HoltHI3598Driver driver(simulated_base_);
    auto config = createConfig();

    driver.initialize(config);
    driver.enable_channel(0);

    ARINC429HAL::TransceiverStatus status;
    HALResult result = driver.get_channel_status(0, status);
    EXPECT_EQ(result, HALResult::SUCCESS);
    EXPECT_FALSE(status.tx_ready);  // RX only device
}

TEST_F(HoltHI3598DriverTest, TimestampedReadPairsChannelDataWithCaptureRegister) {
    RecordProperty("requirements", "PR-FCC-02 CR-PT-02");
    HoltHI3598Driver driver(simulated_base_);
    auto config = createConfig();
    config.synchronized_rx_timestamps = true;
    ASSERT_EQ(driver.initialize(config), HALResult::SUCCESS);
    ASSERT_EQ(driver.enable_channel(3), HALResult::SUCCESS);

    const auto expected_capture = std::chrono::duration_cast<std::chrono::microseconds>(
        std::chrono::steady_clock::now().time_since_epoch());
    const uint32_t timestamp_register = hi3598::REG_TIMESTAMP_BASE +
        (3 * hi3598::CHANNEL_OFFSET);
    register_space_[timestamp_register / sizeof(uint32_t)] =
        static_cast<uint32_t>(static_cast<uint64_t>(expected_capture.count()));
    simulateRxData(3, 0x30000003);

    uint32_t word = 0;
    std::chrono::steady_clock::time_point timestamp;
    RxTimestampQuality quality = RxTimestampQuality::CONSERVATIVE_FIFO_BOUND;
    ASSERT_EQ(driver.read_timestamped_word_from_channel(3, word, timestamp, quality),
              HALResult::SUCCESS);
    EXPECT_EQ(word, 0x30000003U);
    EXPECT_EQ(std::chrono::duration_cast<std::chrono::microseconds>(
                  timestamp.time_since_epoch()), expected_capture);
    EXPECT_EQ(quality, RxTimestampQuality::HARDWARE_CAPTURE);
}

TEST_F(HoltHI3598DriverTest, AmbiguousCaptureIsDiscardedWithoutPublishingPair) {
    RecordProperty("requirements", "PR-FCC-02 CR-PT-02");
    HoltHI3598Driver driver(simulated_base_);
    auto config = createConfig();
    config.synchronized_rx_timestamps = true;
    ASSERT_EQ(driver.initialize(config), HALResult::SUCCESS);
    ASSERT_EQ(driver.enable_channel(2), HALResult::SUCCESS);

    const auto now_us = std::chrono::duration_cast<std::chrono::microseconds>(
        std::chrono::steady_clock::now().time_since_epoch());
    const uint32_t timestamp_register = hi3598::REG_TIMESTAMP_BASE +
        (2 * hi3598::CHANNEL_OFFSET);
    register_space_[timestamp_register / sizeof(uint32_t)] = static_cast<uint32_t>(
        static_cast<uint64_t>(now_us.count()) + 0x80000000ULL);
    simulateRxData(2, 0x20000002);

    uint32_t word = 0xA5A5A5A5;
    const auto original_timestamp = std::chrono::steady_clock::time_point{};
    auto timestamp = original_timestamp;
    RxTimestampQuality quality = RxTimestampQuality::CONSERVATIVE_FIFO_BOUND;
    EXPECT_EQ(driver.read_timestamped_word_from_channel(2, word, timestamp, quality),
              HALResult::TIMING_ERROR);
    EXPECT_EQ(word, 0xA5A5A5A5U);
    EXPECT_EQ(timestamp, original_timestamp);
    EXPECT_EQ(quality, RxTimestampQuality::CONSERVATIVE_FIFO_BOUND);
    EXPECT_EQ(driver.get_diagnostics().total_words_received, 1U);
}

TEST_F(HoltHI3598DriverTest, EmptyBoundRequiresExplicitEmptyStatus) {
    RecordProperty("requirements", "PR-FCC-02 CR-PT-02");
    HoltHI3598Driver driver(simulated_base_);
    const auto config = createConfig();
    ASSERT_EQ(driver.initialize(config), HALResult::SUCCESS);

    register_space_[hi3598::REG_STATUS / sizeof(uint32_t)] = 0xFFFFFFFFU;
    EXPECT_EQ(driver.enable_channel(4), HALResult::ERROR_HARDWARE_FAULT);

    register_space_[hi3598::REG_STATUS / sizeof(uint32_t)] =
        hi3598::STATUS_FIFO_EMPTY_MASK & ~(1U << 12);
    ASSERT_EQ(driver.enable_channel(4), HALResult::SUCCESS);
    uint32_t word = 0xB6B6B6B6;
    std::chrono::steady_clock::time_point timestamp;
    RxTimestampQuality quality = RxTimestampQuality::UNAVAILABLE;
    EXPECT_EQ(driver.read_timestamped_word_from_channel(4, word, timestamp, quality),
              HALResult::ERROR_TIMEOUT);

    register_space_[hi3598::REG_STATUS / sizeof(uint32_t)] |= 1U << 4;
    register_space_[(hi3598::REG_RX_DATA_BASE + (4 * hi3598::CHANNEL_OFFSET)) /
                    sizeof(uint32_t)] = 0x40000004;
    EXPECT_EQ(driver.read_timestamped_word_from_channel(4, word, timestamp, quality),
              HALResult::TIMING_ERROR);
    EXPECT_EQ(word, 0xB6B6B6B6U);

    register_space_[hi3598::REG_STATUS / sizeof(uint32_t)] = 0xFFFFFFFFU;
    EXPECT_EQ(driver.read_timestamped_word_from_channel(4, word, timestamp, quality),
              HALResult::ERROR_HARDWARE_FAULT);
    register_space_[hi3598::REG_STATUS / sizeof(uint32_t)] = hi3598::STATUS_FIFO_EMPTY_MASK;
    EXPECT_EQ(driver.read_timestamped_word_from_channel(4, word, timestamp, quality),
              HALResult::ERROR_TIMEOUT);
    simulateRxData(4, 0x40000005U);
    ASSERT_EQ(driver.read_timestamped_word_from_channel(4, word, timestamp, quality),
              HALResult::SUCCESS);
    EXPECT_EQ(word, 0x40000005U);
    EXPECT_EQ(quality, RxTimestampQuality::CONSERVATIVE_FIFO_BOUND);
}

TEST_F(HoltHI3598DriverTest, LoopbackNotSupported) {
    HoltHI3598Driver driver(simulated_base_);
    auto config = createConfig();

    driver.initialize(config);

    // HI-3598 is receive only, loopback not possible
    HALResult result = driver.enable_loopback_mode();
    EXPECT_EQ(result, HALResult::ERROR_NOT_SUPPORTED);
}

TEST_F(HoltHI3598DriverTest, ChannelLabelFilter) {
    HoltHI3598Driver driver(simulated_base_);
    auto config = createConfig();

    driver.initialize(config);

    // Set filter for specific channel
    HALResult result = driver.set_channel_label_filter(2, 0x50, true);
    EXPECT_EQ(result, HALResult::SUCCESS);

    result = driver.set_channel_label_filter(8, 0x50, true);  // Invalid channel
    EXPECT_EQ(result, HALResult::ERROR_INVALID_PARAMETER);
}

// ============================================================================
// DDCBU65170Driver Tests
// ============================================================================

TEST_F(DDCBU65170DriverTest, InitializationSuccess) {
    DDCBU65170Driver driver(simulated_base_);
    auto config = createConfig();

    HALResult result = driver.initialize(config);
    EXPECT_EQ(result, HALResult::SUCCESS);
}

TEST_F(DDCBU65170DriverTest, InitializationWithInvalidBoardFails) {
    // Clear board ID to simulate missing hardware
    register_space_[bu65170::REG_BOARD_ID / sizeof(uint32_t)] = 0;

    DDCBU65170Driver driver(simulated_base_);
    auto config = createConfig();

    HALResult result = driver.initialize(config);
    EXPECT_EQ(result, HALResult::ERROR_HARDWARE_FAULT);
}

TEST_F(DDCBU65170DriverTest, MultipleTxChannels) {
    DDCBU65170Driver driver(simulated_base_);
    auto config = createConfig();

    driver.initialize(config);

    // Enable multiple TX channels
    HALResult result = driver.enable_tx_channel(0);
    EXPECT_EQ(result, HALResult::SUCCESS);

    result = driver.enable_tx_channel(1);
    EXPECT_EQ(result, HALResult::SUCCESS);

    result = driver.enable_tx_channel(2);
    EXPECT_EQ(result, HALResult::SUCCESS);

    // Invalid channel
    result = driver.enable_tx_channel(5);
    EXPECT_EQ(result, HALResult::ERROR_INVALID_PARAMETER);
}

TEST_F(DDCBU65170DriverTest, MultipleRxChannels) {
    DDCBU65170Driver driver(simulated_base_);
    auto config = createConfig();

    driver.initialize(config);

    // Enable multiple RX channels
    for (uint32_t ch = 0; ch < bu65170::NUM_RX_CHANNELS; ++ch) {
        HALResult result = driver.enable_rx_channel(ch);
        EXPECT_EQ(result, HALResult::SUCCESS);
    }

    // Invalid channel
    HALResult result = driver.enable_rx_channel(10);
    EXPECT_EQ(result, HALResult::ERROR_INVALID_PARAMETER);
}

TEST_F(DDCBU65170DriverTest, WriteToSpecificChannel) {
    DDCBU65170Driver driver(simulated_base_);
    auto config = createConfig();

    driver.initialize(config);
    driver.enable_tx_channel(2);

    uint32_t test_word = 0xDEADBEEF;
    HALResult result = driver.write_word_to_channel(2, test_word);
    EXPECT_EQ(result, HALResult::SUCCESS);

    // Verify word was written to correct channel
    uint32_t tx_base = bu65170::REG_TX_BASE + (2 * bu65170::TX_CHANNEL_SIZE);
    uint32_t written = register_space_[(tx_base + bu65170::REG_TX_DATA) / sizeof(uint32_t)];
    EXPECT_EQ(written, test_word);
}

TEST_F(DDCBU65170DriverTest, ReadFromSpecificChannel) {
    DDCBU65170Driver driver(simulated_base_);
    auto config = createConfig();

    driver.initialize(config);
    driver.enable_rx_channel(3);

    uint32_t expected = 0x87654321;
    simulateRxData(3, expected);

    uint32_t received = 0;
    HALResult result = driver.read_word_from_channel(3, received);
    EXPECT_EQ(result, HALResult::SUCCESS);
    EXPECT_EQ(received, expected);
}

TEST_F(DDCBU65170DriverTest, TimestampedReadUsesMatchingReceiverCaptureRegister) {
    RecordProperty("requirements", "PR-FCC-02 CR-PT-02");
    DDCBU65170Driver driver(simulated_base_);
    auto config = createConfig();
    config.synchronized_rx_timestamps = true;
    ASSERT_EQ(driver.initialize(config), HALResult::SUCCESS);
    ASSERT_EQ(driver.enable_rx_channel(5), HALResult::SUCCESS);

    const auto expected_capture = std::chrono::duration_cast<std::chrono::microseconds>(
        std::chrono::steady_clock::now().time_since_epoch());
    const uint32_t rx_base = bu65170::REG_RX_BASE +
        (5 * bu65170::RX_CHANNEL_SIZE);
    register_space_[(rx_base + bu65170::REG_RX_TIMESTAMP) / sizeof(uint32_t)] =
        static_cast<uint32_t>(static_cast<uint64_t>(expected_capture.count()));
    simulateRxData(5, 0x50000005);

    uint32_t word = 0;
    std::chrono::steady_clock::time_point timestamp;
    RxTimestampQuality quality = RxTimestampQuality::CONSERVATIVE_FIFO_BOUND;
    ASSERT_EQ(driver.read_timestamped_word_from_channel(5, word, timestamp, quality),
              HALResult::SUCCESS);
    EXPECT_EQ(word, 0x50000005U);
    EXPECT_EQ(std::chrono::duration_cast<std::chrono::microseconds>(
                  timestamp.time_since_epoch()), expected_capture);
    EXPECT_EQ(quality, RxTimestampQuality::HARDWARE_CAPTURE);
}

TEST_F(DDCBU65170DriverTest, FallbackTimestampUsesEmptyFifoBound) {
    RecordProperty("requirements", "PR-FCC-02 CR-PT-02");
    DDCBU65170Driver driver(simulated_base_);
    const auto config = createConfig();
    ASSERT_EQ(driver.initialize(config), HALResult::SUCCESS);
    ASSERT_EQ(driver.enable_rx_channel(3), HALResult::SUCCESS);
    const auto enabled_time = std::chrono::steady_clock::now();

    std::this_thread::sleep_for(std::chrono::milliseconds(2));
    simulateRxData(3, 0x30000003);

    uint32_t word = 0;
    std::chrono::steady_clock::time_point timestamp;
    RxTimestampQuality quality = RxTimestampQuality::HARDWARE_CAPTURE;
    ASSERT_EQ(driver.read_timestamped_word_from_channel(3, word, timestamp, quality),
              HALResult::SUCCESS);
    EXPECT_EQ(word, 0x30000003U);
    EXPECT_LE(timestamp, enabled_time);
    EXPECT_EQ(quality, RxTimestampQuality::CONSERVATIVE_FIFO_BOUND);
}

TEST_F(DDCBU65170DriverTest, MissingHardwareStatusDoesNotEstablishEmptyBound) {
    RecordProperty("requirements", "PR-FCC-02 CR-PT-02");
    DDCBU65170Driver driver(simulated_base_);
    const auto config = createConfig();
    ASSERT_EQ(driver.initialize(config), HALResult::SUCCESS);

    const uint32_t rx_base = bu65170::REG_RX_BASE +
        (3 * bu65170::RX_CHANNEL_SIZE);
    register_space_[(rx_base + bu65170::REG_RX_STATUS) / sizeof(uint32_t)] = 0xFFFFFFFFU;
    EXPECT_EQ(driver.enable_rx_channel(3), HALResult::ERROR_HARDWARE_FAULT);

    register_space_[(rx_base + bu65170::REG_RX_STATUS) / sizeof(uint32_t)] =
        bu65170::STATUS_READY;
    ASSERT_EQ(driver.enable_rx_channel(3), HALResult::SUCCESS);
    simulateRxData(3, 0x30000004);

    uint32_t word = 0xC7C7C7C7;
    std::chrono::steady_clock::time_point timestamp;
    RxTimestampQuality quality = RxTimestampQuality::UNAVAILABLE;
    EXPECT_EQ(driver.read_timestamped_word_from_channel(3, word, timestamp, quality),
              HALResult::TIMING_ERROR);
    EXPECT_EQ(word, 0xC7C7C7C7U);
}

TEST_F(DDCBU65170DriverTest, DmaConfiguration) {
    DDCBU65170Driver driver(simulated_base_);
    auto config = createConfig();

    driver.initialize(config);
    driver.enable_tx_channel(0);
    driver.enable_rx_channel(0);

    // Configure TX DMA
    uintptr_t tx_buffer = 0x20000000;
    HALResult result = driver.configure_tx_dma(0, tx_buffer, 100);
    EXPECT_EQ(result, HALResult::SUCCESS);

    // Configure RX DMA
    uintptr_t rx_buffer = 0x20001000;
    result = driver.configure_rx_dma(0, rx_buffer, 100);
    EXPECT_EQ(result, HALResult::SUCCESS);
}

TEST_F(DDCBU65170DriverTest, Arinc575Mode) {
    DDCBU65170Driver driver(simulated_base_);
    auto config = createConfig();

    driver.initialize(config);

    HALResult result = driver.set_arinc575_mode(true);
    EXPECT_EQ(result, HALResult::SUCCESS);

    uint32_t control = register_space_[bu65170::REG_GLOBAL_CONTROL / sizeof(uint32_t)];
    EXPECT_TRUE(control & bu65170::GCTRL_ARINC_575_MODE);

    result = driver.set_arinc575_mode(false);
    EXPECT_EQ(result, HALResult::SUCCESS);

    control = register_space_[bu65170::REG_GLOBAL_CONTROL / sizeof(uint32_t)];
    EXPECT_FALSE(control & bu65170::GCTRL_ARINC_575_MODE);
}

TEST_F(DDCBU65170DriverTest, FirmwareRevision) {
    DDCBU65170Driver driver(simulated_base_);
    auto config = createConfig();

    driver.initialize(config);

    uint32_t revision = 0;
    HALResult result = driver.get_firmware_revision(revision);
    EXPECT_EQ(result, HALResult::SUCCESS);
    EXPECT_EQ(revision, 0x00010000);
}

TEST_F(DDCBU65170DriverTest, BoardId) {
    DDCBU65170Driver driver(simulated_base_);
    auto config = createConfig();

    driver.initialize(config);

    uint32_t board_id = 0;
    HALResult result = driver.get_board_id(board_id);
    EXPECT_EQ(result, HALResult::SUCCESS);
    EXPECT_EQ(board_id, 0x65170001);
}

TEST_F(DDCBU65170DriverTest, LoopbackMode) {
    DDCBU65170Driver driver(simulated_base_);
    auto config = createConfig();

    driver.initialize(config);

    HALResult result = driver.enable_loopback_mode();
    EXPECT_EQ(result, HALResult::SUCCESS);

    result = driver.disable_loopback_mode();
    EXPECT_EQ(result, HALResult::SUCCESS);
}

// ============================================================================
// Factory Tests
// ============================================================================

class ProductionARINCHALFactoryTest : public ::testing::Test {
protected:
    void SetUp() override {
        // Allocate simulated register space for factory tests
        register_space_ = new uint32_t[0x200]();
        simulated_base_ = reinterpret_cast<uintptr_t>(register_space_);
    }

    void TearDown() override {
        delete[] register_space_;
    }

    uint32_t* register_space_;
    uintptr_t simulated_base_;
};

TEST_F(ProductionARINCHALFactoryTest, ValidateValidConfiguration) {
    ARINC429HAL::HardwareConfig config;
    config.channel_id = 0;
    config.transceiver_type = ARINC429HAL::HardwareConfig::TransceiverType::HOLT_HI_3593;
    config.base_address = 0x40000000;  // Properly aligned
    config.rx_buffer_size = 32;
    config.tx_buffer_size = 32;
    config.interrupt_priority = InterruptPriority::MEDIUM;

    bool valid = ProductionARINCHALFactory::validate_hardware_configuration(config);
    EXPECT_TRUE(valid);
}

TEST_F(ProductionARINCHALFactoryTest, ValidateInvalidBaseAddress) {
    ARINC429HAL::HardwareConfig config;
    config.channel_id = 0;
    config.transceiver_type = ARINC429HAL::HardwareConfig::TransceiverType::HOLT_HI_3593;
    config.base_address = 0;  // Invalid: zero
    config.rx_buffer_size = 32;
    config.tx_buffer_size = 32;
    config.interrupt_priority = InterruptPriority::MEDIUM;

    bool valid = ProductionARINCHALFactory::validate_hardware_configuration(config);
    EXPECT_FALSE(valid);
}

TEST_F(ProductionARINCHALFactoryTest, ValidateUnalignedBaseAddress) {
    ARINC429HAL::HardwareConfig config;
    config.channel_id = 0;
    config.transceiver_type = ARINC429HAL::HardwareConfig::TransceiverType::HOLT_HI_3593;
    config.base_address = 0x40000001;  // Invalid: not word aligned
    config.rx_buffer_size = 32;
    config.tx_buffer_size = 32;
    config.interrupt_priority = InterruptPriority::MEDIUM;

    bool valid = ProductionARINCHALFactory::validate_hardware_configuration(config);
    EXPECT_FALSE(valid);
}

TEST_F(ProductionARINCHALFactoryTest, ValidateZeroBufferSize) {
    ARINC429HAL::HardwareConfig config;
    config.channel_id = 0;
    config.transceiver_type = ARINC429HAL::HardwareConfig::TransceiverType::HOLT_HI_3593;
    config.base_address = 0x40000000;
    config.rx_buffer_size = 0;  // Invalid
    config.tx_buffer_size = 32;
    config.interrupt_priority = InterruptPriority::MEDIUM;

    bool valid = ProductionARINCHALFactory::validate_hardware_configuration(config);
    EXPECT_FALSE(valid);
}

// ============================================================================
// Integration Tests
// ============================================================================

class ARINC429HardwareIntegrationTest : public ::testing::Test {
protected:
    void SetUp() override {
        // Allocate larger register space for integration tests
        register_space_ = new uint32_t[0x1000]();
        simulated_base_ = reinterpret_cast<uintptr_t>(register_space_);

        // Initialize for HI-3593 simulation
        register_space_[hi3593::REG_STATUS / sizeof(uint32_t)] =
            hi3593::STATUS_TX_READY | hi3593::STATUS_RX1_FIFO_EMPTY | hi3593::STATUS_RX2_FIFO_EMPTY;
    }

    void TearDown() override {
        delete[] register_space_;
    }

    uint32_t* register_space_;
    uintptr_t simulated_base_;
};

TEST_F(ARINC429HardwareIntegrationTest, FullTransmitReceiveCycle) {
    HoltHI3593Driver driver(simulated_base_);

    ARINC429HAL::HardwareConfig config;
    config.channel_id = 0;
    config.transceiver_type = ARINC429HAL::HardwareConfig::TransceiverType::HOLT_HI_3593;
    config.enable_parity_check = true;
    config.enable_hardware_filtering = false;
    config.rx_buffer_size = 32;
    config.tx_buffer_size = 32;
    config.base_address = simulated_base_;
    config.interrupt_priority = InterruptPriority::MEDIUM;

    ASSERT_EQ(driver.initialize(config), HALResult::SUCCESS);
    ASSERT_EQ(driver.enable_transmitter(), HALResult::SUCCESS);
    ASSERT_EQ(driver.enable_receiver(), HALResult::SUCCESS);

    // Transmit a word
    uint32_t tx_word = 0x55AA55AA;
    ASSERT_EQ(driver.write_word(tx_word), HALResult::SUCCESS);

    // Verify transmission count
    auto diagnostics = driver.get_diagnostics();
    EXPECT_EQ(diagnostics.total_words_transmitted, 1);

    driver.shutdown();
}

TEST_F(ARINC429HardwareIntegrationTest, MultipleWordsTransmission) {
    HoltHI3593Driver driver(simulated_base_);

    ARINC429HAL::HardwareConfig config;
    config.channel_id = 0;
    config.transceiver_type = ARINC429HAL::HardwareConfig::TransceiverType::HOLT_HI_3593;
    config.enable_parity_check = true;
    config.enable_hardware_filtering = false;
    config.rx_buffer_size = 32;
    config.tx_buffer_size = 32;
    config.base_address = simulated_base_;
    config.interrupt_priority = InterruptPriority::MEDIUM;

    ASSERT_EQ(driver.initialize(config), HALResult::SUCCESS);
    ASSERT_EQ(driver.enable_transmitter(), HALResult::SUCCESS);

    // Transmit multiple words
    const int word_count = 10;
    for (int i = 0; i < word_count; ++i) {
        uint32_t word = static_cast<uint32_t>(i) << 16 | 0xABCD;
        ASSERT_EQ(driver.write_word(word), HALResult::SUCCESS);
    }

    auto diagnostics = driver.get_diagnostics();
    EXPECT_EQ(diagnostics.total_words_transmitted, word_count);

    driver.shutdown();
}

TEST_F(ARINC429HardwareIntegrationTest, SignalQualityCalculation) {
    HoltHI3593Driver driver(simulated_base_);

    ARINC429HAL::HardwareConfig config;
    config.channel_id = 0;
    config.transceiver_type = ARINC429HAL::HardwareConfig::TransceiverType::HOLT_HI_3593;
    config.enable_parity_check = true;
    config.rx_buffer_size = 32;
    config.tx_buffer_size = 32;
    config.base_address = simulated_base_;
    config.interrupt_priority = InterruptPriority::MEDIUM;

    ASSERT_EQ(driver.initialize(config), HALResult::SUCCESS);

    float quality = 0.0f;
    ASSERT_EQ(driver.get_signal_quality(quality), HALResult::SUCCESS);

    // Initial signal quality should be 100% (no errors)
    EXPECT_GE(quality, 90.0f);

    driver.shutdown();
}

// ============================================================================
// DO-178C Compliance Tests
// ============================================================================

// Test for requirement IR-FCC-01: Sensor data reception at minimum 50 Hz
TEST_F(ARINC429HardwareIntegrationTest, SensorDataReceptionRate) {
    HoltHI3593Driver driver(simulated_base_);

    ARINC429HAL::HardwareConfig config;
    config.channel_id = 0;
    config.transceiver_type = ARINC429HAL::HardwareConfig::TransceiverType::HOLT_HI_3593;
    config.enable_parity_check = true;
    config.rx_buffer_size = 32;
    config.tx_buffer_size = 32;
    config.base_address = simulated_base_;
    config.interrupt_priority = InterruptPriority::HIGH;

    ASSERT_EQ(driver.initialize(config), HALResult::SUCCESS);
    ASSERT_EQ(driver.enable_receiver(), HALResult::SUCCESS);

    // Simulate receiving data at 50 Hz (20ms intervals)
    const int sample_count = 50;  // 1 second worth
    const auto sample_interval = std::chrono::milliseconds(20);

    auto start_time = std::chrono::steady_clock::now();

    for (int i = 0; i < sample_count; ++i) {
        // Simulate incoming data
        uint32_t rx_data = (0x200 << 8) | (i & 0xFF);  // ARINC label 200 with sequence
        register_space_[hi3593::REG_RX1_DATA / sizeof(uint32_t)] = rx_data;
        register_space_[hi3593::REG_STATUS / sizeof(uint32_t)] &= ~hi3593::STATUS_RX1_FIFO_EMPTY;

        uint32_t received = 0;
        ASSERT_EQ(driver.read_word(received), HALResult::SUCCESS);

        // Reset FIFO empty flag for next iteration
        register_space_[hi3593::REG_STATUS / sizeof(uint32_t)] |= hi3593::STATUS_RX1_FIFO_EMPTY;
    }

    auto diagnostics = driver.get_diagnostics();
    EXPECT_EQ(diagnostics.total_words_received, sample_count);

    driver.shutdown();
}

// Test for requirement SR-FCC-03: Detect input data discrepancies within 100ms
TEST_F(ARINC429HardwareIntegrationTest, ErrorDetectionTiming) {
    HoltHI3593Driver driver(simulated_base_);

    ARINC429HAL::HardwareConfig config;
    config.channel_id = 0;
    config.transceiver_type = ARINC429HAL::HardwareConfig::TransceiverType::HOLT_HI_3593;
    config.enable_parity_check = true;
    config.rx_buffer_size = 32;
    config.tx_buffer_size = 32;
    config.base_address = simulated_base_;
    config.interrupt_priority = InterruptPriority::CRITICAL;

    ASSERT_EQ(driver.initialize(config), HALResult::SUCCESS);
    ASSERT_EQ(driver.enable_receiver(), HALResult::SUCCESS);

    // Inject a parity error
    register_space_[hi3593::REG_STATUS / sizeof(uint32_t)] |= hi3593::STATUS_PARITY_ERROR;
    register_space_[hi3593::REG_STATUS / sizeof(uint32_t)] &= ~hi3593::STATUS_RX1_FIFO_EMPTY;
    register_space_[hi3593::REG_RX1_DATA / sizeof(uint32_t)] = 0xBAD00001;

    uint32_t word = 0;
    auto start = std::chrono::steady_clock::now();
    driver.read_word(word);  // This should detect the parity error
    auto end = std::chrono::steady_clock::now();

    auto detection_time = std::chrono::duration_cast<std::chrono::milliseconds>(end - start);

    // Error detection should be immediate (well under 100ms requirement)
    EXPECT_LT(detection_time.count(), 100);

    auto diagnostics = driver.get_diagnostics();
    EXPECT_GT(diagnostics.parity_errors, 0);

    driver.shutdown();
}

// Test for requirement PR-SIF-01: Process sensor data at minimum 40 Hz
TEST_F(ARINC429HardwareIntegrationTest, SensorProcessingRate) {
    HoltHI3593Driver driver(simulated_base_);

    ARINC429HAL::HardwareConfig config;
    config.channel_id = 0;
    config.transceiver_type = ARINC429HAL::HardwareConfig::TransceiverType::HOLT_HI_3593;
    config.enable_parity_check = true;
    config.rx_buffer_size = 32;
    config.tx_buffer_size = 32;
    config.base_address = simulated_base_;
    config.interrupt_priority = InterruptPriority::HIGH;

    ASSERT_EQ(driver.initialize(config), HALResult::SUCCESS);
    ASSERT_EQ(driver.enable_receiver(), HALResult::SUCCESS);

    // Test that we can achieve 40 Hz (25ms per sample)
    const auto max_processing_time = std::chrono::milliseconds(25);
    int successful_reads = 0;

    for (int i = 0; i < 40; ++i) {
        // Simulate data
        register_space_[hi3593::REG_RX1_DATA / sizeof(uint32_t)] = 0x12340000 | i;
        register_space_[hi3593::REG_STATUS / sizeof(uint32_t)] &= ~hi3593::STATUS_RX1_FIFO_EMPTY;

        auto start = std::chrono::steady_clock::now();
        uint32_t word = 0;
        if (driver.read_word(word) == HALResult::SUCCESS) {
            successful_reads++;
        }
        auto elapsed = std::chrono::steady_clock::now() - start;

        EXPECT_LT(elapsed, max_processing_time);

        register_space_[hi3593::REG_STATUS / sizeof(uint32_t)] |= hi3593::STATUS_RX1_FIFO_EMPTY;
    }

    EXPECT_EQ(successful_reads, 40);

    driver.shutdown();
}

// Main function
int main(int argc, char **argv) {
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
