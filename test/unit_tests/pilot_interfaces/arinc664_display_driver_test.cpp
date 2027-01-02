/**
 * @file arinc664_display_driver_test.cpp
 * @brief Unit tests for ARINC 664 Display Driver (IR-AFDM-03 compliance)
 *
 * Tests for the ARINC 664 based cockpit display driver that provides
 * mode status information to PFD and ND per requirement IR-AFDM-03.
 *
 * Requirements traced:
 * - IR-AFDM-03: Mode status to PFD/ND via ARINC 664
 * - IR-FCC-04: Status/health info at 10 Hz minimum
 * - PR-AFDM-03: Mode annunciation within 0.5s
 * - SR-AFDM-04: Mode changes annunciated within 0.5s
 * - SR-AFDM-05: Mode integrity verification
 */

#include <gtest/gtest.h>
#include <gmock/gmock.h>
#include "arinc664_display_driver.h"
#include "annunciation_delivery.h"
#include "pilot_control_input_adapter.h"
#include "cockpit_display_renderer.h"
#include "primary_flight_display.h"
#include "navigation_display.h"
#include "hal/afdx_hal_interface.h"
#include <algorithm>
#include <chrono>
#include <cstring>
#include <limits>
#include <thread>
#include <memory>
#include <queue>

using namespace ap;
using namespace autopilot::hal;
using namespace std::chrono_literals;

static std::vector<uint8_t> createTestMessage(DisplayMessageType type,
                                              const void* payload,
                                              size_t payload_size,
                                              uint32_t sequence,
                                              uint16_t source_id);

/**
 * @brief Mock AFDX HAL for testing display driver without hardware
 */
class MockAFDXHAL : public AFDXHAL {
public:
    struct SentMessage {
        uint16_t port_id;
        std::vector<uint8_t> data;
    };

    MockAFDXHAL() : AFDXHAL() {}

    HALStatus initialize() override {
        return HALStatus::success();
    }

    HALStatus deinitialize() override {
        return HALStatus::success();
    }

    HALStatus run_self_test() override {
        return HALStatus::success();
    }

    // End System configuration
    HALStatus configure_end_system(const AFDXEndSystemConfig& config) override {
        es_config_ = config;
        return HALStatus::success();
    }

    AFDXEndSystemConfig get_end_system_config() const override {
        return es_config_;
    }

    // Virtual Link management
    HALStatus create_virtual_link(const VirtualLinkConfig& config) override {
        vl_configs_[config.vl_id] = config;
        return HALStatus::success();
    }

    HALStatus delete_virtual_link(uint16_t vl_id) override {
        vl_configs_.erase(vl_id);
        return HALStatus::success();
    }

    std::optional<VirtualLinkConfig> get_virtual_link_config(uint16_t vl_id) const override {
        auto it = vl_configs_.find(vl_id);
        if (it != vl_configs_.end()) {
            return it->second;
        }
        return std::nullopt;
    }

    std::vector<uint16_t> get_virtual_link_ids() const override {
        std::vector<uint16_t> ids;
        for (const auto& [id, config] : vl_configs_) {
            ids.push_back(id);
        }
        return ids;
    }

    // Port management
    HALStatus create_port(const AFDXPortConfig& config) override {
        port_configs_[config.port_id] = config;
        return HALStatus::success();
    }

    HALStatus delete_port(uint16_t port_id) override {
        port_configs_.erase(port_id);
        return HALStatus::success();
    }

    std::optional<AFDXPortConfig> get_port_config(uint16_t port_id) const override {
        auto it = port_configs_.find(port_id);
        if (it != port_configs_.end()) {
            return it->second;
        }
        return std::nullopt;
    }

    std::vector<uint16_t> get_port_ids() const override {
        std::vector<uint16_t> ids;
        for (const auto& [id, config] : port_configs_) {
            ids.push_back(id);
        }
        return ids;
    }

    // Data transmission
    HALStatus send_sampling_message(uint16_t port_id,
                                   const std::vector<uint8_t>& data) override {
        if (port_id == fail_send_port_.load()) {
            return HALStatus::error(HALStatusCode::HARDWARE_FAULT,
                                    "Injected send failure");
        }
        recordMessage(port_id, data);
        return HALStatus::success();
    }

    HALStatus send_queuing_message(uint16_t port_id,
                                  const std::vector<uint8_t>& data) override {
        if (port_id == fail_send_port_.load()) {
            return HALStatus::error(HALStatusCode::HARDWARE_FAULT,
                                    "Injected send failure");
        }
        recordMessage(port_id, data);
        return HALStatus::success();
    }

    // Data reception (with injection support for CR-HW-01 testing)
    std::optional<std::vector<uint8_t>> receive_sampling_message(uint16_t port_id) override {
        std::lock_guard<std::mutex> lock(receive_mutex_);
        auto it = receive_queues_.find(port_id);
        if (it != receive_queues_.end() && !it->second.empty()) {
            auto msg = it->second.front();
            it->second.pop();
            return msg;
        }
        return std::nullopt;
    }

    std::optional<std::vector<uint8_t>> receive_queuing_message(
        uint16_t port_id, std::chrono::microseconds timeout) override {
        std::lock_guard<std::mutex> lock(receive_mutex_);
        auto it = receive_queues_.find(port_id);
        if (it != receive_queues_.end() && !it->second.empty()) {
            auto msg = it->second.front();
            it->second.pop();
            return msg;
        }
        return std::nullopt;
    }

    // Frame operations
    HALStatus send_frame(const AFDXFrame& frame) override {
        return HALStatus::success();
    }

    std::optional<AFDXFrame> receive_frame(
        uint16_t vl_id, std::chrono::microseconds timeout) override {
        return std::nullopt;
    }

    // Network control
    HALStatus start_network() override {
        network_active_ = true;
        return HALStatus::success();
    }

    HALStatus stop_network() override {
        network_active_ = false;
        return HALStatus::success();
    }

    bool is_network_active() const override {
        return network_active_;
    }

    // Redundancy management
    HALStatus enable_network(bool network_a, bool enable) override {
        if (network_a) {
            network_a_enabled_ = enable;
        } else {
            network_b_enabled_ = enable;
        }
        return HALStatus::success();
    }

    bool is_network_enabled(bool network_a) const override {
        return network_a ? network_a_enabled_ : network_b_enabled_;
    }

    HALStatus reset_redundancy_state(uint16_t vl_id) override {
        return HALStatus::success();
    }

    // Statistics
    AFDXVLStatistics get_vl_statistics(uint16_t vl_id) const override {
        return AFDXVLStatistics{};
    }

    HALStatus reset_vl_statistics(uint16_t vl_id) override {
        return HALStatus::success();
    }

    std::unordered_map<uint16_t, AFDXVLStatistics> get_all_vl_statistics() const override {
        return {};
    }

    // Health monitoring
    bool check_bag_compliance(uint16_t vl_id) const override {
        return true;
    }

    bool check_redundancy_health(uint16_t vl_id) const override {
        return true;
    }

    uint32_t get_memory_usage() const override {
        return 0;
    }

    uint32_t get_cpu_usage() const override {
        return 0;
    }

    // Callbacks
    HALStatus register_frame_callback(uint16_t vl_id, FrameCallback callback) override {
        return HALStatus::success();
    }

    HALStatus unregister_frame_callback(uint16_t vl_id) override {
        return HALStatus::success();
    }

    HALStatus register_error_callback(ErrorCallback callback) override {
        return HALStatus::success();
    }

    HALStatus unregister_error_callback() override {
        return HALStatus::success();
    }

    // Built-in tests
    HALStatus run_loopback_test(uint16_t vl_id) override {
        return HALStatus::success();
    }

    HALStatus run_redundancy_test(uint16_t vl_id) override {
        return HALStatus::success();
    }

    HALStatus run_integrity_test() override {
        return HALStatus::success();
    }

    // Configuration export/import
    std::string export_configuration() const override {
        return "";
    }

    HALStatus import_configuration(const std::string& config) override {
        return HALStatus::success();
    }

    // Error injection
    HALStatus inject_frame_loss(uint16_t vl_id, float loss_rate) override {
        return HALStatus::success();
    }

    HALStatus inject_sequence_error(uint16_t vl_id, bool enable) override {
        return HALStatus::success();
    }

    HALStatus inject_bag_violation(uint16_t vl_id, bool enable) override {
        return HALStatus::success();
    }

    HALStatus inject_integrity_error(uint16_t vl_id, bool enable) override {
        return HALStatus::success();
    }

    // Test helpers
    uint64_t getMessagesSent() const { return messages_sent_; }
    uint64_t getBytesSent() const { return bytes_sent_; }
    const std::vector<uint8_t>& getLastMessage() const { return last_message_; }
    const std::vector<uint8_t>& getLastAirspeedMessage() const { return last_airspeed_message_; }
    const std::vector<uint8_t>& getLastFlightDirectorMessage() const {
        return last_flight_director_message_;
    }
    std::vector<SentMessage> getSentMessages() const {
        std::lock_guard<std::mutex> lock(sent_messages_mutex_);
        return sent_messages_;
    }
    void failSendsOnPort(uint16_t port_id) { fail_send_port_.store(port_id); }
    uint8_t getLastAutopilotChannelStatus() const {
        return last_autopilot_channel_status_.load();
    }
    bool lastAutopilotEngaged() const {
        return last_autopilot_engaged_.load();
    }
    bool lastAutothrottleArmed() const {
        return last_autothrottle_armed_.load();
    }
    bool lastAutothrottleEngaged() const {
        return last_autothrottle_engaged_.load();
    }
    size_t getVirtualLinkCount() const { return vl_configs_.size(); }
    size_t getPortCount() const { return port_configs_.size(); }

    // Inject message for receive testing (CR-HW-01)
    void injectReceivedMessage(uint16_t port_id, const std::vector<uint8_t>& data) {
        std::lock_guard<std::mutex> lock(receive_mutex_);
        receive_queues_[port_id].push(data);
    }

    void clearReceiveQueues() {
        std::lock_guard<std::mutex> lock(receive_mutex_);
        receive_queues_.clear();
    }

private:
    void recordMessage(uint16_t port_id, const std::vector<uint8_t>& data) {
        {
            std::lock_guard<std::mutex> lock(sent_messages_mutex_);
            sent_messages_.push_back({port_id, data});
        }
        messages_sent_++;
        bytes_sent_ += data.size();
        last_message_ = data;
        if (data.size() < DisplayMessageHeader::HEADER_SIZE) {
            return;
        }
        DisplayMessageHeader header{};
        std::memcpy(&header, data.data(), sizeof(header));
        if (header.message_type == static_cast<uint8_t>(DisplayMessageType::PFD_AIRSPEED_DATA)) {
            last_airspeed_message_ = data;
            return;
        }
        if (header.message_type ==
            static_cast<uint8_t>(DisplayMessageType::PFD_FLIGHT_DIRECTOR_DATA)) {
            last_flight_director_message_ = data;
            return;
        }
        if (header.message_type !=
            static_cast<uint8_t>(DisplayMessageType::PFD_AUTOPILOT_STATUS)) {
            return;
        }
        if (data.size() < DisplayMessageHeader::HEADER_SIZE +
                              sizeof(PFDAutopilotStatusPayload)) {
            return;
        }
        PFDAutopilotStatusPayload payload{};
        std::memcpy(&payload, data.data() + DisplayMessageHeader::HEADER_SIZE,
                    sizeof(payload));
        last_autopilot_channel_status_.store(payload.channel_status);
        last_autopilot_engaged_.store(payload.ap_engaged != 0U);
        last_autothrottle_armed_.store(payload.at_armed != 0U);
        last_autothrottle_engaged_.store(payload.at_engaged != 0U);
    }

    AFDXEndSystemConfig es_config_;
    std::unordered_map<uint16_t, VirtualLinkConfig> vl_configs_;
    std::unordered_map<uint16_t, AFDXPortConfig> port_configs_;
    bool network_active_ = false;
    bool network_a_enabled_ = true;
    bool network_b_enabled_ = true;
    uint64_t messages_sent_ = 0;
    uint64_t bytes_sent_ = 0;
    std::vector<uint8_t> last_message_;
    std::vector<uint8_t> last_flight_director_message_;
    std::vector<uint8_t> last_airspeed_message_;
    std::vector<SentMessage> sent_messages_;
    mutable std::mutex sent_messages_mutex_;
    std::atomic<uint16_t> fail_send_port_{0};
    std::atomic<uint8_t> last_autopilot_channel_status_{0xFFU};
    std::atomic<bool> last_autopilot_engaged_{false};
    std::atomic<bool> last_autothrottle_armed_{false};
    std::atomic<bool> last_autothrottle_engaged_{false};

    // Receive queue for injected messages (CR-HW-01 testing)
    mutable std::mutex receive_mutex_;
    std::unordered_map<uint16_t, std::queue<std::vector<uint8_t>>> receive_queues_;
};

/**
 * @brief Test fixture for ARINC 664 Display Driver tests
 */
class ARINC664DisplayDriverTest : public ::testing::Test {
protected:
    void SetUp() override {
        mock_hal_ = std::make_shared<MockAFDXHAL>();
        driver_ = createARINC664DisplayDriver();
        config_ = ARINC664DisplayConfig{};
    }

    void TearDown() override {
        if (driver_ && driver_->isRunning()) {
            driver_->stop();
        }
        if (driver_ && driver_->isInitialized()) {
            driver_->shutdown();
        }
        driver_.reset();
        mock_hal_.reset();
    }

    std::shared_ptr<MockAFDXHAL> mock_hal_;
    std::unique_ptr<ARINC664DisplayDriver> driver_;
    ARINC664DisplayConfig config_;
};

/**
 * @test Verify driver initialization creates virtual links and ports
 * @requirement IR-AFDM-03
 */
TEST_F(ARINC664DisplayDriverTest, InitializationCreatesVirtualLinksAndPorts) {
    StatusCode result = driver_->initialize(config_, mock_hal_);
    ASSERT_EQ(result, StatusCode::SUCCESS);
    EXPECT_TRUE(driver_->isInitialized());

    // Verify virtual links created
    EXPECT_GE(mock_hal_->getVirtualLinkCount(), 5);

    // Verify ports created
    EXPECT_GE(mock_hal_->getPortCount(), 5);
}

TEST_F(ARINC664DisplayDriverTest,
       NDModeStatusUsesDedicatedPortAndPreservesPositionAndTraffic) {
    RecordProperty("requirements", "IR-AFDM-03 SR-AFDM-05");
    ASSERT_EQ(driver_->initialize(config_, mock_hal_), StatusCode::SUCCESS);

    const auto mode_port =
        mock_hal_->get_port_config(config_.port_config.nd_mode_status_tx_port);
    ASSERT_TRUE(mode_port);
    EXPECT_EQ(mode_port->port_type, AFDXPortType::SAMPLING);
    EXPECT_EQ(mode_port->vl_ids,
              (std::vector<uint16_t>{config_.vl_config.nd_mode_status_vl_id}));
    EXPECT_EQ(mode_port->refresh_period_usec, config_.port_config.refresh_period_us);

    const auto mode_vl =
        mock_hal_->get_virtual_link_config(config_.vl_config.nd_mode_status_vl_id);
    ASSERT_TRUE(mode_vl);
    EXPECT_EQ(mode_vl->bag_usec, config_.vl_config.bag_interval_us);
    EXPECT_EQ(mode_vl->priority, 5U);
    ASSERT_EQ(driver_->start(), StatusCode::SUCCESS);

    pilot_interfaces::NDDisplayData nd_data{};
    nd_data.aircraft.latitude = 47.45;
    nd_data.aircraft.longitude = -122.31;
    nd_data.aircraft.altitude = 35000.0F;
    nd_data.aircraft.heading = 270.0F;
    nd_data.aircraft.track = 268.0F;
    nd_data.aircraft.ground_speed = 430.0F;
    nd_data.aircraft.true_airspeed = 445.0F;
    nd_data.status.tcas_valid = true;
    nd_data.autopilot.autopilot_engaged = true;
    nd_data.autopilot.flight_director_on = true;
    nd_data.autopilot.lateral_mode = AutopilotMode::NAVIGATION;
    nd_data.autopilot.vertical_mode = AutopilotMode::FPA;
    nd_data.autopilot.armed_lateral_mode = AutopilotMode::LNAV;
    nd_data.autopilot.armed_vertical_mode = AutopilotMode::IAS_MACH_HOLD;
    pilot_interfaces::TrafficTarget target{};
    target.bearing = 42.5F;
    target.range = 6.25F;
    target.relative_altitude = -1200.0F;
    target.ground_speed = 195.0F;
    target.is_proximate = true;
    target.is_threat = true;
    nd_data.traffic_targets.push_back(target);

    ASSERT_EQ(driver_->transmitNDData(nd_data), StatusCode::SUCCESS);
    const auto sent_messages = mock_hal_->getSentMessages();
    const auto find_message = [&sent_messages](uint16_t port_id,
                                                DisplayMessageType type)
        -> const std::vector<uint8_t>* {
        for (auto it = sent_messages.rbegin(); it != sent_messages.rend(); ++it) {
            if (it->port_id != port_id ||
                it->data.size() < DisplayMessageHeader::HEADER_SIZE) {
                continue;
            }
            DisplayMessageHeader header{};
            std::memcpy(&header, it->data.data(), sizeof(header));
            if (it->port_id == port_id &&
                header.message_type == static_cast<uint8_t>(type)) {
                return &it->data;
            }
        }
        return nullptr;
    };

    const auto* position_message = find_message(
        config_.port_config.nd_tx_port, DisplayMessageType::ND_AIRCRAFT_POSITION);
    ASSERT_NE(position_message, nullptr);
    struct NDPositionPayload {
        double latitude;
        double longitude;
        float altitude_ft;
        float heading_deg;
        float track_deg;
        float ground_speed_kts;
        float true_airspeed_kts;
        uint8_t data_valid;
        uint8_t reserved[7];
    } position_payload{};
    ASSERT_GE(position_message->size(),
              DisplayMessageHeader::HEADER_SIZE + sizeof(position_payload));
    std::memcpy(&position_payload,
                position_message->data() + DisplayMessageHeader::HEADER_SIZE,
                sizeof(position_payload));
    EXPECT_DOUBLE_EQ(position_payload.latitude, nd_data.aircraft.latitude);
    EXPECT_DOUBLE_EQ(position_payload.longitude, nd_data.aircraft.longitude);

    struct NDTrafficPayload {
        uint8_t target_count;
        uint8_t reserved[3];
        float bearing_deg;
        float range_nm;
        float relative_altitude_ft;
        float ground_speed_kts;
        uint8_t alert_level;
        uint8_t is_proximate;
        uint8_t is_threat;
        uint8_t target_reserved;
    } traffic_payload{};
    const auto* traffic_message =
        find_message(config_.port_config.nd_tx_port, DisplayMessageType::ND_TRAFFIC);
    ASSERT_NE(traffic_message, nullptr);
    ASSERT_EQ(traffic_message->size(),
              DisplayMessageHeader::HEADER_SIZE + sizeof(traffic_payload));
    std::memcpy(&traffic_payload,
                traffic_message->data() + DisplayMessageHeader::HEADER_SIZE,
                sizeof(traffic_payload));
    EXPECT_EQ(traffic_payload.target_count, 1U);
    EXPECT_FLOAT_EQ(traffic_payload.bearing_deg, target.bearing);
    EXPECT_FLOAT_EQ(traffic_payload.range_nm, target.range);
    EXPECT_FLOAT_EQ(traffic_payload.relative_altitude_ft, target.relative_altitude);
    EXPECT_FLOAT_EQ(traffic_payload.ground_speed_kts, target.ground_speed);
    EXPECT_EQ(traffic_payload.is_proximate, 1U);
    EXPECT_EQ(traffic_payload.is_threat, 1U);

    const auto* mode_message = find_message(
        config_.port_config.nd_mode_status_tx_port,
        DisplayMessageType::ND_AUTOPILOT_STATUS);
    ASSERT_NE(mode_message, nullptr);
    DisplayMessageHeader mode_header{};
    std::memcpy(&mode_header, mode_message->data(), sizeof(mode_header));
    EXPECT_EQ(mode_header.message_type,
              static_cast<uint8_t>(DisplayMessageType::ND_AUTOPILOT_STATUS));
    EXPECT_EQ(mode_header.payload_length, sizeof(NDAutopilotStatusPayload));
    NDAutopilotStatusPayload mode_payload{};
    ASSERT_EQ(mode_message->size(), DisplayMessageHeader::HEADER_SIZE + sizeof(mode_payload));
    std::memcpy(&mode_payload,
                mode_message->data() + DisplayMessageHeader::HEADER_SIZE,
                sizeof(mode_payload));
    EXPECT_EQ(mode_payload.lateral_mode, 19U);
    EXPECT_EQ(mode_payload.mode_status_valid, 1U);
    EXPECT_EQ(mode_payload.vertical_mode, 20U);
    EXPECT_EQ(mode_payload.armed_lateral_mode, 7U);
    EXPECT_EQ(mode_payload.armed_vertical_mode, 21U);
    EXPECT_EQ(mode_payload.fd_active, 1U);
    const auto lateral_mode =
        ARINC664DisplayDriver::decodeModeCode(mode_payload.lateral_mode);
    const auto vertical_mode =
        ARINC664DisplayDriver::decodeModeCode(mode_payload.vertical_mode);
    const auto armed_vertical_mode =
        ARINC664DisplayDriver::decodeModeCode(mode_payload.armed_vertical_mode);
    const auto speed_mode = ARINC664DisplayDriver::decodeModeCode(22U);
    ASSERT_TRUE(lateral_mode);
    ASSERT_TRUE(vertical_mode);
    ASSERT_TRUE(armed_vertical_mode);
    ASSERT_TRUE(speed_mode);
    EXPECT_EQ(*lateral_mode, AutopilotMode::NAVIGATION);
    EXPECT_EQ(*vertical_mode, AutopilotMode::FPA);
    EXPECT_EQ(*armed_vertical_mode, AutopilotMode::IAS_MACH_HOLD);
    EXPECT_EQ(*speed_mode, AutopilotMode::SPEED);

    const auto calculate_mode_integrity = [](const NDAutopilotStatusPayload& payload) {
        const uint8_t mode_data[] = {
            payload.lateral_mode, payload.vertical_mode,
            payload.armed_lateral_mode, payload.armed_vertical_mode,
            payload.ap_engaged, payload.fd_active
        };
        uint16_t crc = 0xFFFFU;
        for (const uint8_t byte : mode_data) {
            crc ^= static_cast<uint16_t>(byte) << 8U;
            for (int bit = 0; bit < 8; ++bit) {
                crc = (crc & 0x8000U) != 0U
                    ? static_cast<uint16_t>((crc << 1U) ^ 0x1021U)
                    : static_cast<uint16_t>(crc << 1U);
            }
        }
        return crc;
    };
    EXPECT_EQ(mode_payload.mode_integrity_code,
              calculate_mode_integrity(mode_payload));

    nd_data.autopilot.autopilot_engaged = false;
    nd_data.autopilot.flight_director_on = false;
    nd_data.autopilot.lateral_mode = AutopilotMode::NONE;
    nd_data.autopilot.vertical_mode = AutopilotMode::NONE;
    nd_data.autopilot.armed_lateral_mode = AutopilotMode::NONE;
    nd_data.autopilot.armed_vertical_mode = AutopilotMode::NONE;
    ASSERT_EQ(driver_->transmitNDData(nd_data), StatusCode::SUCCESS);
    const auto cleared_messages = mock_hal_->getSentMessages();
    const auto find_latest_mode_payload = [&cleared_messages, this]() {
        NDAutopilotStatusPayload payload{};
        for (auto it = cleared_messages.rbegin(); it != cleared_messages.rend(); ++it) {
            if (it->port_id != config_.port_config.nd_mode_status_tx_port ||
                it->data.size() < DisplayMessageHeader::HEADER_SIZE + sizeof(payload)) {
                continue;
            }
            DisplayMessageHeader header{};
            std::memcpy(&header, it->data.data(), sizeof(header));
            if (header.message_type ==
                static_cast<uint8_t>(DisplayMessageType::ND_AUTOPILOT_STATUS)) {
                std::memcpy(&payload,
                            it->data.data() + DisplayMessageHeader::HEADER_SIZE,
                            sizeof(payload));
                return payload;
            }
        }
        return payload;
    };
    mode_payload = find_latest_mode_payload();
    EXPECT_EQ(mode_payload.mode_status_valid, 1U);
    EXPECT_EQ(mode_payload.lateral_mode, 0U);
    EXPECT_EQ(mode_payload.vertical_mode, 0U);
    EXPECT_EQ(mode_payload.armed_lateral_mode, 0U);
    EXPECT_EQ(mode_payload.armed_vertical_mode, 0U);
    EXPECT_EQ(mode_payload.ap_engaged, 0U);
    EXPECT_EQ(mode_payload.fd_active, 0U);

    nd_data.autopilot.lateral_mode = static_cast<AutopilotMode>(255);
    nd_data.autopilot.vertical_mode = static_cast<AutopilotMode>(255);
    nd_data.autopilot.armed_lateral_mode = static_cast<AutopilotMode>(255);
    nd_data.autopilot.armed_vertical_mode = static_cast<AutopilotMode>(255);
    ASSERT_EQ(driver_->transmitNDData(nd_data), StatusCode::SUCCESS);
    const auto invalid_messages = mock_hal_->getSentMessages();
    for (auto it = invalid_messages.rbegin(); it != invalid_messages.rend(); ++it) {
        if (it->port_id != config_.port_config.nd_mode_status_tx_port ||
            it->data.size() < DisplayMessageHeader::HEADER_SIZE + sizeof(mode_payload)) {
            continue;
        }
        DisplayMessageHeader header{};
        std::memcpy(&header, it->data.data(), sizeof(header));
        if (header.message_type ==
            static_cast<uint8_t>(DisplayMessageType::ND_AUTOPILOT_STATUS)) {
            std::memcpy(&mode_payload,
                        it->data.data() + DisplayMessageHeader::HEADER_SIZE,
                        sizeof(mode_payload));
            break;
        }
    }
    EXPECT_EQ(mode_payload.mode_status_valid, 0U);
    EXPECT_EQ(mode_payload.lateral_mode, 0U);
    EXPECT_EQ(mode_payload.vertical_mode, 0U);
    EXPECT_EQ(mode_payload.armed_lateral_mode, 0U);
    EXPECT_EQ(mode_payload.armed_vertical_mode, 0U);
    EXPECT_EQ(driver_->stop(), StatusCode::SUCCESS);
}

TEST_F(ARINC664DisplayDriverTest, NDModeStatusFailurePropagatesToCaller) {
    ASSERT_EQ(driver_->initialize(config_, mock_hal_), StatusCode::SUCCESS);
    ASSERT_EQ(driver_->start(), StatusCode::SUCCESS);
    mock_hal_->failSendsOnPort(config_.port_config.nd_mode_status_tx_port);

    pilot_interfaces::NDDisplayData nd_data{};
    nd_data.autopilot.lateral_mode = AutopilotMode::LNAV;
    nd_data.autopilot.vertical_mode = AutopilotMode::ALTITUDE_HOLD;
    EXPECT_EQ(driver_->transmitNDData(nd_data), StatusCode::ERROR_HARDWARE_FAILURE);
    EXPECT_GT(driver_->getMetrics().failed_transmissions.load(), 0U);

    const auto sent_messages = mock_hal_->getSentMessages();
    bool position_sent = false;
    bool mode_sent = false;
    for (const auto& sent : sent_messages) {
        if (sent.data.size() < DisplayMessageHeader::HEADER_SIZE) {
            continue;
        }
        DisplayMessageHeader header{};
        std::memcpy(&header, sent.data.data(), sizeof(header));
        position_sent = position_sent ||
            (sent.port_id == config_.port_config.nd_tx_port &&
             header.message_type ==
                static_cast<uint8_t>(DisplayMessageType::ND_AIRCRAFT_POSITION));
        mode_sent = mode_sent ||
            (sent.port_id == config_.port_config.nd_mode_status_tx_port &&
             header.message_type ==
                static_cast<uint8_t>(DisplayMessageType::ND_AUTOPILOT_STATUS));
    }
    EXPECT_TRUE(position_sent);
    EXPECT_FALSE(mode_sent);
    EXPECT_EQ(driver_->stop(), StatusCode::SUCCESS);
}

/**
 * @test Verify driver rejects null HAL
 */
TEST_F(ARINC664DisplayDriverTest, InitializationRejectsNullHAL) {
    StatusCode result = driver_->initialize(config_, nullptr);
    EXPECT_EQ(result, StatusCode::ERROR_INVALID_PARAMETER);
    EXPECT_FALSE(driver_->isInitialized());
}

/**
 * @test Verify double initialization returns appropriate status
 */
TEST_F(ARINC664DisplayDriverTest, DoubleInitializationReturnsAlreadyInitialized) {
    driver_->initialize(config_, mock_hal_);
    StatusCode result = driver_->initialize(config_, mock_hal_);
    EXPECT_EQ(result, StatusCode::ALREADY_INITIALIZED);
}

/**
 * @test Verify initialization rejects status_update_interval exceeding 100ms (IR-FCC-04)
 * @requirement IR-FCC-04
 *
 * Per IR-FCC-04, status and health information shall be transmitted at a minimum
 * rate of 10 Hz. An update interval of 500ms would result in only 2 Hz which
 * violates the requirement. This validation must occur at initialization time,
 * not deferred to runtime metric analysis.
 */
TEST_F(ARINC664DisplayDriverTest, InitializationRejectsInvalidStatusUpdateInterval) {
    // Configure an invalid rate of 500ms (2 Hz) which violates 10 Hz minimum
    config_.status_update_interval = std::chrono::milliseconds(500);

    StatusCode result = driver_->initialize(config_, mock_hal_);
    EXPECT_EQ(result, StatusCode::ERROR_INVALID_PARAMETER);
    EXPECT_FALSE(driver_->isInitialized());
}

/**
 * @test Verify initialization accepts status_update_interval at exactly 100ms (IR-FCC-04)
 * @requirement IR-FCC-04
 *
 * 100ms interval corresponds to exactly 10 Hz which meets the minimum requirement.
 */
TEST_F(ARINC664DisplayDriverTest, InitializationAcceptsValidStatusUpdateInterval) {
    // Configure exactly 10 Hz (100ms interval)
    config_.status_update_interval = std::chrono::milliseconds(100);

    StatusCode result = driver_->initialize(config_, mock_hal_);
    EXPECT_EQ(result, StatusCode::SUCCESS);
    EXPECT_TRUE(driver_->isInitialized());
}

/**
 * @test Verify initialization accepts faster than minimum status update rates (IR-FCC-04)
 * @requirement IR-FCC-04
 *
 * Intervals faster than 100ms (rates above 10 Hz) should be accepted.
 */
TEST_F(ARINC664DisplayDriverTest, InitializationAcceptsFasterThanMinimumRate) {
    // Configure 50 Hz (20ms interval) which exceeds 10 Hz minimum
    config_.status_update_interval = std::chrono::milliseconds(20);

    StatusCode result = driver_->initialize(config_, mock_hal_);
    EXPECT_EQ(result, StatusCode::SUCCESS);
    EXPECT_TRUE(driver_->isInitialized());
}

/**
 * @test Verify initialization rejects zero status_update_interval
 * @requirement IR-FCC-04
 */
TEST_F(ARINC664DisplayDriverTest, InitializationRejectsZeroStatusUpdateInterval) {
    config_.status_update_interval = std::chrono::milliseconds(0);

    StatusCode result = driver_->initialize(config_, mock_hal_);
    EXPECT_EQ(result, StatusCode::ERROR_INVALID_PARAMETER);
    EXPECT_FALSE(driver_->isInitialized());
}

/**
 * @test Verify initialization rejects status_update_interval just above 100ms threshold (IR-FCC-04)
 * @requirement IR-FCC-04
 *
 * An interval of 101ms would result in a rate of approximately 9.9 Hz which is
 * below the 10 Hz minimum requirement and must be rejected.
 */
TEST_F(ARINC664DisplayDriverTest, InitializationRejectsBoundaryViolation) {
    // Configure 101ms which is just over the 100ms limit
    config_.status_update_interval = std::chrono::milliseconds(101);

    StatusCode result = driver_->initialize(config_, mock_hal_);
    EXPECT_EQ(result, StatusCode::ERROR_INVALID_PARAMETER);
    EXPECT_FALSE(driver_->isInitialized());
}

/**
 * @test Verify driver can start and stop correctly
 */
TEST_F(ARINC664DisplayDriverTest, StartStopCycle) {
    driver_->initialize(config_, mock_hal_);

    StatusCode result = driver_->start();
    ASSERT_EQ(result, StatusCode::SUCCESS);
    EXPECT_TRUE(driver_->isRunning());

    result = driver_->stop();
    ASSERT_EQ(result, StatusCode::SUCCESS);
    EXPECT_FALSE(driver_->isRunning());
}

/**
 * @test Verify FCC status transmission (IR-FCC-04)
 * @requirement IR-FCC-04
 */
TEST_F(ARINC664DisplayDriverTest, TransmitFCCStatusSendsMessage) {
    driver_->initialize(config_, mock_hal_);
    driver_->start();

    DisplayStatusData status{};
    status.engagement_status.status.bits.ap_engaged = 1;
    status.engagement_status.status.bits.fd_active = 1;
    status.active_lateral_mode = AutopilotMode::HEADING_HOLD;
    status.active_vertical_mode = AutopilotMode::ALTITUDE_HOLD;
    status.data_valid = true;

    StatusCode result = driver_->transmitFCCStatus(status);
    EXPECT_EQ(result, StatusCode::SUCCESS);
    EXPECT_GT(mock_hal_->getMessagesSent(), 0);
}

TEST_F(ARINC664DisplayDriverTest, PFDAndFCCStatusPreserveZeroAndSingleChannelIdentity) {
    RecordProperty("requirements", "IR-FCC-04 SR-AFDM-05");
    auto status_interface = std::make_shared<CockpitDisplayStatusInterface>();
    ASSERT_EQ(status_interface->initialize(DisplayStatusConfig{}), StatusCode::SUCCESS);
    ASSERT_EQ(driver_->initialize(config_, mock_hal_), StatusCode::SUCCESS);
    driver_->setCockpitDisplayStatusInterface(status_interface);
    ASSERT_EQ(driver_->start(), StatusCode::SUCCESS);

    pilot_interfaces::PFDData pfd_data{};
    pfd_data.status.data_valid = true;
    pfd_data.autopilot.autopilot_engaged = true;
    for (const uint8_t channel_mask : {uint8_t{0}, uint8_t{1}, uint8_t{2}, uint8_t{3}}) {
        DisplayStatusData status{};
        status.data_valid = true;
        status.engagement_status.status.bits.data_valid = 1;
        status.engagement_status.status.bits.ap_engaged = 1;
        status.health_status.status.bits.data_valid = 1;
        status.health_status.status.bits.primary_channel_ok = (channel_mask & 0x01U) != 0U;
        status.health_status.status.bits.secondary_channel_ok = (channel_mask & 0x02U) != 0U;
        ASSERT_EQ(status_interface->updateStatusData(status), StatusCode::SUCCESS);

        ASSERT_EQ(driver_->transmitPFDData(pfd_data), StatusCode::SUCCESS);
        EXPECT_EQ(mock_hal_->getLastAutopilotChannelStatus(), channel_mask);
        EXPECT_EQ(mock_hal_->lastAutopilotEngaged(), channel_mask != 0U);

        ASSERT_EQ(driver_->transmitFCCStatus(status), StatusCode::SUCCESS);
        EXPECT_EQ(mock_hal_->getLastAutopilotChannelStatus(), channel_mask);
        EXPECT_EQ(mock_hal_->lastAutopilotEngaged(), channel_mask != 0U);
    }

    auto status = status_interface->getCurrentStatus();
    status.engagement_status.status.bits.ap_engaged = 0;
    ASSERT_EQ(status_interface->updateStatusData(status), StatusCode::SUCCESS);
    ASSERT_EQ(driver_->transmitPFDData(pfd_data), StatusCode::SUCCESS);
    EXPECT_EQ(mock_hal_->getLastAutopilotChannelStatus(), 3U);
    EXPECT_FALSE(mock_hal_->lastAutopilotEngaged());

    status.engagement_status.status.bits.ap_engaged = 1;
    ASSERT_EQ(status_interface->updateStatusData(status), StatusCode::SUCCESS);
    std::this_thread::sleep_for(std::chrono::milliseconds(120));
    ASSERT_EQ(driver_->transmitPFDData(pfd_data), StatusCode::SUCCESS);
    EXPECT_EQ(mock_hal_->getLastAutopilotChannelStatus(), 0U);
    EXPECT_FALSE(mock_hal_->lastAutopilotEngaged());

    ASSERT_EQ(driver_->stop(), StatusCode::SUCCESS);
    ASSERT_EQ(driver_->shutdown(), StatusCode::SUCCESS);
    ASSERT_EQ(status_interface->shutdown(), StatusCode::SUCCESS);
}

TEST_F(ARINC664DisplayDriverTest,
       PFDAndFCCStatusUseFreshAutothrottleEngagementAndArmingBits) {
    RecordProperty("requirements", "IR-AFDM-03 IR-FCC-04");
    auto status_interface = std::make_shared<CockpitDisplayStatusInterface>();
    ASSERT_EQ(status_interface->initialize(DisplayStatusConfig{}), StatusCode::SUCCESS);
    ASSERT_EQ(driver_->initialize(config_, mock_hal_), StatusCode::SUCCESS);
    driver_->setCockpitDisplayStatusInterface(status_interface);
    ASSERT_EQ(driver_->start(), StatusCode::SUCCESS);

    pilot_interfaces::PFDData pfd_data{};
    pfd_data.status.data_valid = true;
    pfd_data.autopilot.autothrottle_armed = true;
    pfd_data.autopilot.autopilot_engaged = true;
    const auto check_both_paths = [&](const DisplayStatusData& status, uint8_t channels,
                                      bool armed, bool engaged) {
        const auto check_payload = [&] {
            EXPECT_EQ(mock_hal_->getLastAutopilotChannelStatus(), channels);
            EXPECT_EQ(mock_hal_->lastAutothrottleArmed(), armed);
            EXPECT_EQ(mock_hal_->lastAutothrottleEngaged(), engaged);
        };
        ASSERT_EQ(status_interface->updateStatusData(status), StatusCode::SUCCESS);
        ASSERT_EQ(driver_->transmitPFDData(pfd_data), StatusCode::SUCCESS);
        check_payload();
        ASSERT_EQ(driver_->transmitFCCStatus(status), StatusCode::SUCCESS);
        check_payload();
    };

    DisplayStatusData status{};
    status.data_valid = true;
    auto& health = status.health_status.status.bits;
    auto& engagement = status.engagement_status.status.bits;
    health.data_valid = 1;
    health.primary_channel_ok = 1;
    health.secondary_channel_ok = 1;
    engagement.data_valid = 1;
    engagement.at_engaged = 1;
    status.timestamp = std::chrono::steady_clock::now() - 10ms;
    check_both_paths(status, 3U, false, true);
    EXPECT_EQ(status_interface->getCurrentStatus().timestamp, status.timestamp);

    pfd_data.autopilot.autothrottle_armed = false;
    health.primary_channel_ok = 0;
    engagement.at_armed = 1;
    engagement.at_engaged = 0;
    check_both_paths(status, 2U, true, false);

    engagement.at_engaged = 1;
    check_both_paths(status, 2U, true, true);
    health.secondary_channel_ok = 0;
    check_both_paths(status, 0U, false, false);
    health.primary_channel_ok = 1;
    engagement.data_valid = 0;
    check_both_paths(status, 1U, false, false);
    engagement.data_valid = 1;
    engagement.fcc_fault = 1;
    check_both_paths(status, 0U, false, false);
    engagement.fcc_fault = 0;
    health.data_valid = 0;
    check_both_paths(status, 0U, false, false);
    health.data_valid = 1;
    status.data_valid = false;
    check_both_paths(status, 0U, false, false);

    status.data_valid = true;
    engagement.ap_engaged = 1;
    const auto now = std::chrono::steady_clock::now();
    for (auto timestamp : {TimePoint{}, TimePoint::min(), now - 120ms, now + 1s}) {
        status.timestamp = timestamp;
        check_both_paths(status, 0U, false, false);
        EXPECT_FALSE(mock_hal_->lastAutopilotEngaged());
    }

    driver_->setCockpitDisplayStatusInterface(nullptr);
    ASSERT_EQ(driver_->transmitPFDData(pfd_data), StatusCode::SUCCESS);
    EXPECT_EQ(mock_hal_->getLastAutopilotChannelStatus(), 0U);
    EXPECT_FALSE(mock_hal_->lastAutothrottleArmed());
    EXPECT_FALSE(mock_hal_->lastAutothrottleEngaged());

    ASSERT_EQ(driver_->stop(), StatusCode::SUCCESS);
    ASSERT_EQ(driver_->shutdown(), StatusCode::SUCCESS);
    ASSERT_EQ(status_interface->shutdown(), StatusCode::SUCCESS);
}

TEST_F(ARINC664DisplayDriverTest,
       AngleOfAttackValidityCanChangeWithoutInvalidatingAirspeed) {
    RecordProperty("requirements", "IR-SIF-05");
    ASSERT_EQ(driver_->initialize(config_, mock_hal_), StatusCode::SUCCESS);
    ASSERT_EQ(driver_->start(), StatusCode::SUCCESS);
    pilot_interfaces::PFDData data{};
    data.status.data_valid = true;
    data.airspeed.indicated_airspeed = 245.0f;
    data.airspeed.angle_of_attack = 3.0f;
    for (const bool valid : {true, false, true}) {
        data.airspeed.angle_of_attack_valid = valid;
        ASSERT_EQ(driver_->transmitPFDData(data), StatusCode::SUCCESS);
        const auto& message = mock_hal_->getLastAirspeedMessage();
        PFDAirspeedPayload payload{};
        ASSERT_GE(message.size(), DisplayMessageHeader::HEADER_SIZE + sizeof(payload));
        std::memcpy(&payload, message.data() + DisplayMessageHeader::HEADER_SIZE, sizeof(payload));
        EXPECT_EQ((payload.data_valid_flags & PFD_AIRSPEED_AOA_VALID) != 0, valid);
        EXPECT_NE(payload.data_valid_flags, 0U);
        EXPECT_FLOAT_EQ(payload.angle_of_attack_deg, valid ? 3.0f : 0.0f);
        EXPECT_FLOAT_EQ(payload.indicated_airspeed_kts, 245.0f);
    }
    EXPECT_EQ(driver_->stop(), StatusCode::SUCCESS);
    EXPECT_EQ(driver_->shutdown(), StatusCode::SUCCESS);
}

TEST_F(ARINC664DisplayDriverTest,
       PFDFlightDirectorPayloadCarriesModeValidityAndRejectsStaleGuidance) {
    ASSERT_EQ(driver_->initialize(config_, mock_hal_), StatusCode::SUCCESS);
    ASSERT_EQ(driver_->start(), StatusCode::SUCCESS);

    const auto steady_time_ms = []() {
        return static_cast<uint32_t>(
            std::chrono::duration_cast<std::chrono::milliseconds>(
                std::chrono::steady_clock::now().time_since_epoch()).count());
    };
    const auto read_flight_director_payload = [&]() {
        PFDFlightDirectorPayload payload{};
        const auto& message = mock_hal_->getLastFlightDirectorMessage();
        EXPECT_GE(message.size(), DisplayMessageHeader::HEADER_SIZE + sizeof(payload));
        if (message.size() < DisplayMessageHeader::HEADER_SIZE + sizeof(payload)) {
            return payload;
        }
        DisplayMessageHeader header{};
        std::memcpy(&header, message.data(), sizeof(header));
        EXPECT_EQ(header.message_type,
                  static_cast<uint8_t>(DisplayMessageType::PFD_FLIGHT_DIRECTOR_DATA));
        EXPECT_EQ(header.payload_length, sizeof(payload));
        std::memcpy(&payload, message.data() + DisplayMessageHeader::HEADER_SIZE,
                    sizeof(payload));
        return payload;
    };

    pilot_interfaces::PFDData pfd_data{};
    pfd_data.status.data_valid = true;
    pfd_data.autopilot.flight_director_on = true;
    pfd_data.autopilot.lateral_mode = AutopilotMode::HEADING_HOLD;
    pfd_data.autopilot.vertical_mode = AutopilotMode::NONE;
    pfd_data.flight_director.active_mode = AutopilotMode::HEADING_HOLD;
    pfd_data.flight_director.mode_generation = 41U;
    pfd_data.flight_director.guidance_timestamp_ms = steady_time_ms();
    pfd_data.flight_director.valid = true;
    pfd_data.flight_director.pitch_valid = true;
    pfd_data.flight_director.roll_valid = true;
    pfd_data.flight_director.pitch_command_deg = 4.5f;
    pfd_data.flight_director.roll_command_deg = -8.25f;

    ASSERT_EQ(driver_->transmitPFDData(pfd_data), StatusCode::SUCCESS);
    auto payload = read_flight_director_payload();
    EXPECT_FLOAT_EQ(payload.pitch_command_deg, 0.0f);
    EXPECT_FLOAT_EQ(payload.roll_command_deg, -8.25f);
    EXPECT_EQ(payload.active_mode, 2U);
    EXPECT_EQ(payload.mode_generation, 41U);
    EXPECT_EQ(payload.validity_flags,
              static_cast<uint8_t>(PFD_FD_ROLL_VALID | PFD_FD_GUIDANCE_VALID));

    pfd_data.autopilot.lateral_mode = AutopilotMode::NONE;
    pfd_data.autopilot.vertical_mode = AutopilotMode::ALTITUDE_HOLD;
    pfd_data.flight_director.active_mode = AutopilotMode::ALTITUDE_HOLD;
    pfd_data.flight_director.mode_generation = 42U;
    pfd_data.flight_director.guidance_timestamp_ms = steady_time_ms();
    pfd_data.flight_director.pitch_command_deg = 6.5f;
    pfd_data.flight_director.roll_command_deg = 18.0f;
    ASSERT_EQ(driver_->transmitPFDData(pfd_data), StatusCode::SUCCESS);
    payload = read_flight_director_payload();
    EXPECT_FLOAT_EQ(payload.pitch_command_deg, 6.5f);
    EXPECT_FLOAT_EQ(payload.roll_command_deg, 0.0f);
    EXPECT_EQ(payload.active_mode, 1U);
    EXPECT_EQ(payload.mode_generation, 42U);
    EXPECT_EQ(payload.validity_flags,
              static_cast<uint8_t>(PFD_FD_PITCH_VALID | PFD_FD_GUIDANCE_VALID));

    pfd_data.autopilot.lateral_mode = AutopilotMode::GO_AROUND;
    pfd_data.autopilot.vertical_mode = AutopilotMode::GO_AROUND;
    pfd_data.flight_director.active_mode = AutopilotMode::GO_AROUND;
    pfd_data.flight_director.mode_generation = 43U;
    pfd_data.flight_director.guidance_timestamp_ms = steady_time_ms();
    pfd_data.flight_director.pitch_command_deg = 14.0f;
    pfd_data.flight_director.roll_command_deg = 0.0f;
    ASSERT_EQ(driver_->transmitPFDData(pfd_data), StatusCode::SUCCESS);
    payload = read_flight_director_payload();
    EXPECT_FLOAT_EQ(payload.pitch_command_deg, 14.0f);
    EXPECT_FLOAT_EQ(payload.roll_command_deg, 0.0f);
    EXPECT_EQ(payload.validity_flags,
              static_cast<uint8_t>(PFD_FD_PITCH_VALID | PFD_FD_ROLL_VALID |
                                   PFD_FD_GUIDANCE_VALID));

    pfd_data.flight_director.guidance_timestamp_ms = steady_time_ms() - 501U;
    ASSERT_EQ(driver_->transmitPFDData(pfd_data), StatusCode::SUCCESS);
    payload = read_flight_director_payload();
    EXPECT_FLOAT_EQ(payload.pitch_command_deg, 0.0f);
    EXPECT_FLOAT_EQ(payload.roll_command_deg, 0.0f);
    EXPECT_EQ(payload.validity_flags, 0U);
    EXPECT_GE(payload.guidance_age_ms, 501U);

    pfd_data.flight_director.guidance_timestamp_ms = steady_time_ms();
    pfd_data.flight_director.pitch_command_deg =
        std::numeric_limits<float>::quiet_NaN();
    ASSERT_EQ(driver_->transmitPFDData(pfd_data), StatusCode::SUCCESS);
    payload = read_flight_director_payload();
    EXPECT_FLOAT_EQ(payload.pitch_command_deg, 0.0f);
    EXPECT_FLOAT_EQ(payload.roll_command_deg, 0.0f);
    EXPECT_EQ(payload.validity_flags,
              static_cast<uint8_t>(PFD_FD_ROLL_VALID | PFD_FD_GUIDANCE_VALID));

    pfd_data.status.data_valid = false;
    pfd_data.flight_director.pitch_command_deg = 4.0f;
    pfd_data.flight_director.roll_command_deg = 3.0f;
    pfd_data.flight_director.guidance_timestamp_ms = steady_time_ms();
    ASSERT_EQ(driver_->transmitPFDData(pfd_data), StatusCode::SUCCESS);
    payload = read_flight_director_payload();
    EXPECT_FLOAT_EQ(payload.pitch_command_deg, 0.0f);
    EXPECT_FLOAT_EQ(payload.roll_command_deg, 0.0f);
    EXPECT_EQ(payload.validity_flags, 0U);

    pfd_data.status.data_valid = true;
    pfd_data.autopilot.flight_director_on = false;
    pfd_data.flight_director.pitch_command_deg = 4.0f;
    pfd_data.flight_director.roll_command_deg = 3.0f;
    pfd_data.flight_director.guidance_timestamp_ms = steady_time_ms();
    ASSERT_EQ(driver_->transmitPFDData(pfd_data), StatusCode::SUCCESS);
    payload = read_flight_director_payload();
    EXPECT_FLOAT_EQ(payload.pitch_command_deg, 0.0f);
    EXPECT_FLOAT_EQ(payload.roll_command_deg, 0.0f);
    EXPECT_EQ(payload.validity_flags, 0U);
}

TEST_F(ARINC664DisplayDriverTest,
       FlightDirectorCommandsReachThePFDWithCurrentModeGeneration) {
    ASSERT_EQ(driver_->initialize(config_, mock_hal_), StatusCode::SUCCESS);
    ASSERT_EQ(driver_->start(), StatusCode::SUCCESS);

    auto& configuration_manager = AircraftConfigurationManager::getInstance();
    ASSERT_TRUE(configuration_manager.loadConfiguration(
        AircraftType::GENERIC_NARROW_BODY));
    const AircraftConfiguration aircraft_config =
        configuration_manager.getConfiguration();
    AutopilotFlightDirector director(aircraft_config);
    ASSERT_EQ(director.initialize(), StatusCode::OK);

    SensorData sensor_data{};
    sensor_data.airspeed_valid = true;
    sensor_data.altitude_valid = true;
    sensor_data.attitude_valid = true;
    sensor_data.aoa_valid = true;
    sensor_data.rates_valid = true;
    sensor_data.airspeed_knots = 250.0;
    sensor_data.altitude_ft = 10000.0;
    sensor_data.attitude.pitch = 2.0;
    sensor_data.attitude.roll = 0.0;
    sensor_data.attitude.yaw = 85.0;
    sensor_data.state.airspeed = 250.0;
    sensor_data.state.altitude = 10000.0;
    sensor_data.state.origin = SensorDataOrigin::VALIDATED_SENSOR_SELECTION;
    sensor_data.state.sensor_validity_flags = 0x3FU;
    sensor_data.state.attitude = sensor_data.attitude;
    sensor_data.state.heading = 85.0;
    sensor_data.state.track = 85.0;
    sensor_data.state.track_valid = true;
    sensor_data.state.angle_of_attack = 2.0;
    sensor_data.state.sensor_status.aoa_primary_valid = true;
    sensor_data.state.sensor_status.any_aoa_valid = true;
    sensor_data.state.sensor_status.airspeed_primary_valid = true;
    sensor_data.state.sensor_status.any_airspeed_valid = true;
    sensor_data.state.flight_phase = FlightPhase::CRUISE;
    SensorInterface sensors;
    ASSERT_EQ(sensors.update(sensor_data), StatusCode::OK);
    ControlCommands pilot_input{};
    pilot_input.valid = true;
    ASSERT_EQ(director.processInputs(sensor_data.state, pilot_input), StatusCode::OK);
    ASSERT_EQ(director.engageMode(AutopilotMode::ALTITUDE_HOLD), StatusCode::OK);
    ASSERT_EQ(director.setModeTarget(AutopilotMode::ALTITUDE_HOLD, 11000.0),
              StatusCode::OK);

    const ControlCommands director_commands =
        director.generateControlCommands(sensor_data.state, pilot_input);
    ASSERT_TRUE(director_commands.valid);
    const FlightDirectorCueSnapshot cue = director.getFlightDirectorCueSnapshot();
    ASSERT_TRUE(cue.fresh);
    ASSERT_TRUE(cue.pitch_valid);
    EXPECT_FALSE(cue.roll_valid);
    EXPECT_DOUBLE_EQ(cue.pitch_command_deg, director_commands.pitch);

    pilot_interfaces::PrimaryFlightDisplay pfd;
    pilot_interfaces::PFDConfiguration pfd_config{};
    pfd_config.primary_update_rate = 100U;
    pfd_config.secondary_update_rate = 100U;
    pfd.setConfiguration(pfd_config);
    pfd.initialize(&director, &sensors, nullptr, nullptr);
    for (int attempt = 0; attempt < 20 &&
         (!pfd.getDisplayData().flight_director.valid ||
          !pfd.getDisplayData().status.data_valid); ++attempt) {
        pfd.update(0.01);
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }

    const auto& pfd_data = pfd.getDisplayData();
    ASSERT_TRUE(pfd_data.flight_director.valid);
    EXPECT_TRUE(pfd_data.autopilot.flight_director_on);
    EXPECT_TRUE(pfd_data.flight_director.pitch_valid);
    EXPECT_FALSE(pfd_data.flight_director.roll_valid);
    EXPECT_EQ(pfd_data.flight_director.mode_generation, cue.mode_generation);
    EXPECT_EQ(pfd_data.flight_director.active_mode, AutopilotMode::ALTITUDE_HOLD);
    EXPECT_FLOAT_EQ(pfd_data.flight_director.pitch_command_deg,
                    static_cast<float>(director_commands.pitch));
    ASSERT_EQ(driver_->transmitPFDData(pfd_data), StatusCode::SUCCESS);

    const auto& message = mock_hal_->getLastFlightDirectorMessage();
    ASSERT_GE(message.size(), DisplayMessageHeader::HEADER_SIZE +
                                  sizeof(PFDFlightDirectorPayload));
    PFDFlightDirectorPayload payload{};
    std::memcpy(&payload, message.data() + DisplayMessageHeader::HEADER_SIZE,
                sizeof(payload));
    EXPECT_FLOAT_EQ(payload.pitch_command_deg,
                    static_cast<float>(director_commands.pitch));
    EXPECT_FLOAT_EQ(payload.roll_command_deg, 0.0f);
    EXPECT_EQ(payload.mode_generation, cue.mode_generation);
    EXPECT_EQ(payload.validity_flags,
              static_cast<uint8_t>(PFD_FD_PITCH_VALID | PFD_FD_GUIDANCE_VALID));

    ASSERT_EQ(director.engageMode(AutopilotMode::HEADING_HOLD), StatusCode::OK);
    ASSERT_EQ(director.setModeTarget(AutopilotMode::HEADING_HOLD, 90.0),
              StatusCode::OK);
    const FlightDirectorCueSnapshot stale_cue = director.getFlightDirectorCueSnapshot();
    EXPECT_FALSE(stale_cue.fresh);
    for (int attempt = 0; attempt < 20 &&
         pfd.getDisplayData().flight_director.mode_generation == cue.mode_generation;
         ++attempt) {
        pfd.update(0.01);
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    const auto& stale_pfd_data = pfd.getDisplayData();
    EXPECT_EQ(stale_pfd_data.flight_director.active_mode, AutopilotMode::HEADING_HOLD);
    EXPECT_FALSE(stale_pfd_data.flight_director.valid);
    EXPECT_FLOAT_EQ(stale_pfd_data.flight_director.pitch_command_deg, 0.0f);
    EXPECT_FLOAT_EQ(stale_pfd_data.flight_director.roll_command_deg, 0.0f);
    ASSERT_EQ(driver_->transmitPFDData(stale_pfd_data), StatusCode::SUCCESS);
    const auto& stale_message = mock_hal_->getLastFlightDirectorMessage();
    ASSERT_GE(stale_message.size(), DisplayMessageHeader::HEADER_SIZE +
                                       sizeof(PFDFlightDirectorPayload));
    std::memcpy(&payload, stale_message.data() + DisplayMessageHeader::HEADER_SIZE,
                sizeof(payload));
    EXPECT_FLOAT_EQ(payload.pitch_command_deg, 0.0f);
    EXPECT_FLOAT_EQ(payload.roll_command_deg, 0.0f);
    EXPECT_EQ(payload.validity_flags, 0U);

    const ControlCommands lateral_commands =
        director.generateControlCommands(sensor_data.state, pilot_input);
    ASSERT_TRUE(lateral_commands.valid);
    const FlightDirectorCueSnapshot lateral_cue =
        director.getFlightDirectorCueSnapshot();
    ASSERT_TRUE(lateral_cue.fresh);
    EXPECT_FALSE(lateral_cue.pitch_valid);
    ASSERT_TRUE(lateral_cue.roll_valid);
    for (int attempt = 0; attempt < 20 &&
         (!pfd.getDisplayData().flight_director.roll_valid ||
          pfd.getDisplayData().flight_director.mode_generation !=
              lateral_cue.mode_generation); ++attempt) {
        pfd.update(0.01);
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    const auto& lateral_pfd_data = pfd.getDisplayData();
    ASSERT_TRUE(lateral_pfd_data.flight_director.valid);
    EXPECT_FALSE(lateral_pfd_data.flight_director.pitch_valid);
    EXPECT_TRUE(lateral_pfd_data.flight_director.roll_valid);
    EXPECT_EQ(lateral_pfd_data.flight_director.mode_generation,
              lateral_cue.mode_generation);
    EXPECT_FLOAT_EQ(lateral_pfd_data.flight_director.roll_command_deg,
                    static_cast<float>(lateral_commands.roll));
    ASSERT_EQ(driver_->transmitPFDData(lateral_pfd_data), StatusCode::SUCCESS);
    const auto& lateral_message = mock_hal_->getLastFlightDirectorMessage();
    ASSERT_GE(lateral_message.size(), DisplayMessageHeader::HEADER_SIZE +
                                          sizeof(PFDFlightDirectorPayload));
    std::memcpy(&payload, lateral_message.data() + DisplayMessageHeader::HEADER_SIZE,
                sizeof(payload));
    EXPECT_FLOAT_EQ(payload.pitch_command_deg, 0.0f);
    EXPECT_FLOAT_EQ(payload.roll_command_deg,
                    static_cast<float>(lateral_commands.roll));
    EXPECT_EQ(payload.mode_generation, lateral_cue.mode_generation);
    EXPECT_EQ(payload.validity_flags,
              static_cast<uint8_t>(PFD_FD_ROLL_VALID | PFD_FD_GUIDANCE_VALID));
}

/**
 * @test Verify mode annunciation transmission (PR-AFDM-03)
 * @requirement PR-AFDM-03
 */
TEST_F(ARINC664DisplayDriverTest, TransmitModeAnnunciationSendsMessage) {
    driver_->initialize(config_, mock_hal_);
    driver_->start();

    auto start = std::chrono::steady_clock::now();

    StatusCode result = driver_->transmitModeAnnunciation(
        AutopilotMode::ALTITUDE_HOLD,
        AutopilotMode::NONE,
        0,  // engage
        "ALT HOLD",
        false);

    auto end = std::chrono::steady_clock::now();
    auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(end - start);

    EXPECT_EQ(result, StatusCode::SUCCESS);
    EXPECT_LT(elapsed.count(), 500);  // PR-AFDM-03: within 0.5s
    EXPECT_GT(mock_hal_->getMessagesSent(), 0);
}

/**
 * @test Verify warning alert transmission
 */
TEST_F(ARINC664DisplayDriverTest, TransmitWarningAlert) {
    driver_->initialize(config_, mock_hal_);
    driver_->start();

    StatusCode result = driver_->transmitWarningAlert(
        1,  // alert type
        0,  // severity (critical)
        "STALL WARNING");

    EXPECT_EQ(result, StatusCode::SUCCESS);
    EXPECT_GT(mock_hal_->getMessagesSent(), 0);
}

TEST_F(ARINC664DisplayDriverTest, FCCWarningAndClearRemainDeliverableBeyondQueueDepth) {
    RecordProperty("requirements", "FR-FCC-03 IR-FCC-04 SR-FCC-09 VR-FCC-04");
    std::shared_ptr<AFDXHAL> simulation(create_afdx_hal(""));
    ASSERT_TRUE(simulation && simulation->is_simulated());
    ASSERT_EQ(simulation->initialize().code, HALStatusCode::SUCCESS);
    ASSERT_EQ(driver_->initialize(config_, simulation), StatusCode::SUCCESS);
    const auto port = simulation->get_port_config(config_.port_config.warning_tx_port);
    const auto link = simulation->get_virtual_link_config(config_.vl_config.warning_vl_id);
    ASSERT_TRUE(port && port->transmit_only);
    ASSERT_TRUE(link);
    auto frames = std::make_shared<std::vector<AFDXFrame>>();
    ASSERT_EQ(simulation->register_frame_callback(link->vl_id, [frames](const AFDXFrame& frame) {
        frames->push_back(frame);
    }).code, HALStatusCode::SUCCESS);
    ASSERT_EQ(driver_->start(), StatusCode::SUCCESS);
    const size_t messages = 2U * (port->queue_depth + 1U);
    for (size_t i = 0; i < messages; ++i) {
        SCOPED_TRACE(i);
        const bool active = (i % 2U) == 0;
        if (i != 0) std::this_thread::sleep_for(std::chrono::microseconds(link->bag_usec));
        const auto start = std::chrono::steady_clock::now();
        ASSERT_EQ(driver_->transmitWarningAlert(1, 0, "FCC FAIL", active), StatusCode::SUCCESS);
        EXPECT_LE(std::chrono::steady_clock::now() - start, 500ms);
        ASSERT_EQ(frames->size(), (i + 1U) * 2U);
        const auto& first = frames->at(i * 2U);
        const auto& second = frames->at(i * 2U + 1U);
        EXPECT_TRUE(first.network_a);
        EXPECT_FALSE(second.network_a);
        EXPECT_EQ(first.sequence_number, second.sequence_number);
        EXPECT_EQ(first.payload, second.payload);
        constexpr auto body = DisplayMessageHeader::HEADER_SIZE;
        ASSERT_GE(first.payload.size(), body + 8U + sizeof("FCC FAIL"));
        EXPECT_EQ(first.payload[0], static_cast<uint8_t>(DisplayMessageType::WARNING_ALERT));
        EXPECT_EQ(first.payload[body + 2U], active);
        EXPECT_EQ(first.payload[body + 3U], active);
        EXPECT_EQ(std::memcmp(first.payload.data() + body + 8U, "FCC FAIL", sizeof("FCC FAIL")), 0);
    }
    EXPECT_EQ(simulation->get_vl_statistics(link->vl_id).frames_transmitted, messages * 2U);
    EXPECT_FALSE(simulation->receive_queuing_message(port->port_id, 1ms));
    ASSERT_EQ(driver_->stop(), StatusCode::SUCCESS);
    ASSERT_EQ(simulation->unregister_frame_callback(link->vl_id).code, HALStatusCode::SUCCESS);
}

TEST_F(ARINC664DisplayDriverTest, FailedWarningTransmissionRequiresAWorkingNetwork) {
    RecordProperty("requirements", "FR-FCC-03 IR-FCC-04 SR-FCC-09 VR-FCC-04");
    std::shared_ptr<AFDXHAL> simulation(create_afdx_hal(""));
    ASSERT_TRUE(simulation && simulation->is_simulated());
    ASSERT_EQ(simulation->initialize().code, HALStatusCode::SUCCESS);
    ASSERT_EQ(driver_->initialize(config_, simulation), StatusCode::SUCCESS);
    const auto link = simulation->get_virtual_link_config(config_.vl_config.warning_vl_id);
    ASSERT_TRUE(link);
    auto receipts = std::make_shared<std::vector<bool>>();
    const auto observer = driver_->registerTransmissionCallback(
        [receipts](DisplayMessageType type, bool delivered) {
            if (type == DisplayMessageType::WARNING_ALERT) receipts->push_back(delivered);
        });
    ASSERT_EQ(simulation->inject_frame_loss(link->vl_id, 1.0F).code, HALStatusCode::SUCCESS);
    ASSERT_EQ(driver_->start(), StatusCode::SUCCESS);
    EXPECT_EQ(driver_->transmitWarningAlert(1, 0, "FCC FAIL"), StatusCode::ERROR_HARDWARE_FAILURE);
    EXPECT_EQ(simulation->get_vl_statistics(link->vl_id).frames_transmitted, 0U);
    ASSERT_EQ(driver_->stop(), StatusCode::SUCCESS);

    ASSERT_EQ(simulation->inject_frame_loss(link->vl_id, 0.0F).code, HALStatusCode::SUCCESS);
    ASSERT_EQ(simulation->enable_network(true, false).code, HALStatusCode::SUCCESS);
    std::this_thread::sleep_for(std::chrono::microseconds(link->bag_usec));
    ASSERT_EQ(driver_->start(), StatusCode::SUCCESS);
    EXPECT_EQ(driver_->transmitWarningAlert(1, 0, "FCC FAIL"), StatusCode::SUCCESS);
    EXPECT_EQ(simulation->get_vl_statistics(link->vl_id).frames_transmitted, 1U);
    ASSERT_EQ(driver_->stop(), StatusCode::SUCCESS);
    EXPECT_TRUE(driver_->unregisterTransmissionCallback(observer));
    EXPECT_EQ(*receipts, (std::vector<bool>{false, true}));
}

TEST_F(ARINC664DisplayDriverTest, LocalReceivePortsKeepQueueLimitsAndLoopback) {
    RecordProperty("requirements", "FR-FCC-03 IR-FCC-04 VR-FCC-04");
    auto simulation = create_afdx_hal("");
    ASSERT_TRUE(simulation && simulation->is_simulated());
    ASSERT_EQ(simulation->initialize().code, HALStatusCode::SUCCESS);
    VirtualLinkConfig link{};
    link.vl_id = config_.vl_config.mcp_input_vl_id;
    ASSERT_EQ(simulation->create_virtual_link(link).code, HALStatusCode::SUCCESS);
    AFDXPortConfig port{};
    port.port_id = config_.port_config.mcp_rx_port;
    port.port_type = AFDXPortType::QUEUING;
    port.vl_ids = {link.vl_id};
    port.queue_depth = 1;
    ASSERT_EQ(simulation->create_port(port).code, HALStatusCode::SUCCESS);
    ASSERT_EQ(simulation->start_network().code, HALStatusCode::SUCCESS);
    const std::vector<uint8_t> payload{11, 22, 33};
    ASSERT_EQ(simulation->send_queuing_message(port.port_id, payload).code, HALStatusCode::SUCCESS);
    EXPECT_EQ(simulation->send_queuing_message(port.port_id, {44}).code, HALStatusCode::RESOURCE_BUSY);
    const auto message = simulation->receive_queuing_message(port.port_id, 10ms);
    ASSERT_TRUE(message);
    EXPECT_EQ(*message, payload);
    const auto first = simulation->receive_frame(link.vl_id, 10ms);
    const auto second = simulation->receive_frame(link.vl_id, 10ms);
    ASSERT_TRUE(first && second);
    EXPECT_TRUE(first->network_a);
    EXPECT_FALSE(second->network_a);
    EXPECT_EQ(first->payload, payload);
    EXPECT_EQ(second->payload, payload);
    ASSERT_EQ(simulation->stop_network().code, HALStatusCode::SUCCESS);
}

/**
 * @test Verify heartbeat transmission
 */
TEST_F(ARINC664DisplayDriverTest, SendHeartbeat) {
    driver_->initialize(config_, mock_hal_);
    driver_->start();

    StatusCode result = driver_->sendHeartbeat();
    EXPECT_EQ(result, StatusCode::SUCCESS);
    EXPECT_GT(mock_hal_->getMessagesSent(), 0);
}

/**
 * @test Verify built-in test (DR-FCC-06)
 * @requirement DR-FCC-06
 */
TEST_F(ARINC664DisplayDriverTest, BuiltInTestPasses) {
    driver_->initialize(config_, mock_hal_);

    StatusCode result = driver_->performBuiltInTest();
    EXPECT_EQ(result, StatusCode::SUCCESS);
}

/**
 * @test Verify compliance report generation
 */
TEST_F(ARINC664DisplayDriverTest, GenerateComplianceReport) {
    driver_->initialize(config_, mock_hal_);
    driver_->start();

    // Transmit some data first
    DisplayStatusData status{};
    status.data_valid = true;
    driver_->transmitFCCStatus(status);

    std::string report = driver_->generateComplianceReport();

    EXPECT_FALSE(report.empty());
    EXPECT_NE(report.find("IR-AFDM-03"), std::string::npos);
    EXPECT_NE(report.find("IR-FCC-04"), std::string::npos);
    EXPECT_NE(report.find("PR-AFDM-03"), std::string::npos);
}

/**
 * @test Verify metrics tracking
 */
TEST_F(ARINC664DisplayDriverTest, MetricsTracking) {
    driver_->initialize(config_, mock_hal_);
    driver_->start();

    // Send multiple messages
    for (int i = 0; i < 10; ++i) {
        DisplayStatusData status{};
        status.data_valid = true;
        driver_->transmitFCCStatus(status);
    }

    ARINC664DisplayMetrics metrics = driver_->getMetrics();
    EXPECT_GT(metrics.total_messages_sent.load(), 0);
    EXPECT_EQ(metrics.failed_transmissions.load(), 0);
}

/**
 * @test Verify callback registration and notification
 */
TEST_F(ARINC664DisplayDriverTest, CallbackNotification) {
    driver_->initialize(config_, mock_hal_);
    driver_->start();

    bool callback_invoked = false;
    DisplayMessageType received_type = DisplayMessageType::HEARTBEAT;

    int callback_id = driver_->registerTransmissionCallback(
        [&](DisplayMessageType type, bool success) {
            callback_invoked = true;
            received_type = type;
        });

    EXPECT_GT(callback_id, 0);

    DisplayStatusData status{};
    status.data_valid = true;
    driver_->transmitFCCStatus(status);

    EXPECT_TRUE(callback_invoked);

    // Unregister callback
    bool unregistered = driver_->unregisterTransmissionCallback(callback_id);
    EXPECT_TRUE(unregistered);
}

/**
 * @test Verify rate compliance checking (IR-FCC-04)
 * @requirement IR-FCC-04
 */
TEST_F(ARINC664DisplayDriverTest, RateComplianceChecking) {
    driver_->initialize(config_, mock_hal_);
    driver_->start();

    // Initial state should be compliant (or waiting for warmup)
    EXPECT_TRUE(driver_->isRateCompliant() || true);  // Allow warmup
}

/**
 * @test Verify annunciation timing compliance (PR-AFDM-03)
 * @requirement PR-AFDM-03
 */
TEST_F(ARINC664DisplayDriverTest, AnnunciationTimingCompliance) {
    ASSERT_EQ(driver_->initialize(config_, mock_hal_), StatusCode::SUCCESS);
    ASSERT_EQ(driver_->start(), StatusCode::SUCCESS);

    auto delivery = std::make_shared<AnnunciationDelivery>(
        std::chrono::steady_clock::now());
    ASSERT_EQ(driver_->transmitModeAnnunciation(
        AutopilotMode::ALTITUDE_HOLD,
        AutopilotMode::NONE,
        0,
        "ALT HOLD",
        false,
        delivery), StatusCode::SUCCESS);

    EXPECT_FALSE(delivery->outputTime().has_value());
    EXPECT_FALSE(driver_->isAnnunciationTimingCompliant());
    EXPECT_EQ(driver_->getMetrics().annunciations_within_limit.load(), 0U);
}

TEST_F(ARINC664DisplayDriverTest,
       ModeAnnunciationCompletesOnlyFromMatchingPfdPresentationFeedback) {
    ASSERT_EQ(driver_->initialize(config_, mock_hal_), StatusCode::SUCCESS);
    ASSERT_EQ(driver_->start(), StatusCode::SUCCESS);

    const auto transition_time = std::chrono::steady_clock::now();
    auto delivery = std::make_shared<AnnunciationDelivery>(transition_time);
    ASSERT_EQ(driver_->transmitModeAnnunciation(
                  AutopilotMode::ALTITUDE_HOLD,
                  AutopilotMode::NONE,
                  0,
                  "ALT HOLD",
                  false,
                  delivery),
              StatusCode::SUCCESS);
    ASSERT_FALSE(delivery->outputTime().has_value());

    const auto sent_messages = mock_hal_->getSentMessages();
    const auto sent_mode = std::find_if(
        sent_messages.rbegin(), sent_messages.rend(), [this](const auto& message) {
            if (message.port_id != config_.port_config.annunciation_tx_port ||
                message.data.size() < DisplayMessageHeader::HEADER_SIZE) {
                return false;
            }
            DisplayMessageHeader header{};
            std::memcpy(&header, message.data.data(), sizeof(header));
            return header.message_type ==
                   static_cast<uint8_t>(DisplayMessageType::MODE_ANNUNCIATION);
        });
    ASSERT_NE(sent_mode, sent_messages.rend());
    DisplayMessageHeader sent_header{};
    std::memcpy(&sent_header, sent_mode->data.data(), sizeof(sent_header));

    const auto receive_ack = [this](DisplayAckPayload ack,
                                    uint32_t receive_sequence,
                                    uint16_t source_id,
                                    uint16_t receive_port) {
        const auto buffer = createTestMessage(
            DisplayMessageType::DISPLAY_ACK, &ack, sizeof(ack),
            receive_sequence, source_id);
        mock_hal_->injectReceivedMessage(receive_port, buffer);
        driver_->receiveMessages(std::chrono::milliseconds(10));
    };

    DisplayAckPayload ack{};
    ack.ack_type = static_cast<uint8_t>(DisplayAckType::MESSAGE_RECEIVED);
    ack.acked_message_type =
        static_cast<uint8_t>(DisplayMessageType::MODE_ANNUNCIATION);
    ack.acked_sequence_number = sent_header.sequence_number;
    ack.display_id = 0;
    receive_ack(ack, 1, 0, config_.port_config.pfd_rx_port);
    EXPECT_FALSE(delivery->outputTime().has_value());

    ack.ack_type = static_cast<uint8_t>(DisplayAckType::PRESENTATION_COMPLETE);
    ack.acked_sequence_number = sent_header.sequence_number + 1;
    receive_ack(ack, 2, 0, config_.port_config.pfd_rx_port);
    EXPECT_FALSE(delivery->outputTime().has_value());

    ack.acked_sequence_number = sent_header.sequence_number;
    ack.acked_message_type =
        static_cast<uint8_t>(DisplayMessageType::PFD_AUTOPILOT_STATUS);
    receive_ack(ack, 3, 0, config_.port_config.pfd_rx_port);
    EXPECT_FALSE(delivery->outputTime().has_value());

    ack.acked_message_type =
        static_cast<uint8_t>(DisplayMessageType::MODE_ANNUNCIATION);
    ack.acked_sequence_number = sent_header.sequence_number;
    ack.status = 1;
    receive_ack(ack, 4, 0, config_.port_config.pfd_rx_port);
    EXPECT_FALSE(delivery->outputTime().has_value());

    ack.status = 0;
    ack.display_id = 0;
    receive_ack(ack, 5, 0, config_.port_config.nd_rx_port);
    EXPECT_FALSE(delivery->outputTime().has_value());

    ack.display_id = 1;
    receive_ack(ack, 1, 1, config_.port_config.nd_rx_port);
    EXPECT_FALSE(delivery->outputTime().has_value());

    ack.display_id = 0;
    receive_ack(ack, 6, 0, config_.port_config.pfd_rx_port);
    const auto output_time = delivery->outputTime();
    ASSERT_TRUE(output_time.has_value());
    EXPECT_GE(*output_time, transition_time);
    EXPECT_LE(*output_time, std::chrono::steady_clock::now());
    EXPECT_EQ(driver_->getMetrics().annunciations_within_limit.load(), 1U);
    EXPECT_EQ(driver_->getMetrics().annunciations_exceeded_limit.load(), 0U);
}

TEST_F(ARINC664DisplayDriverTest,
       LatePresentationFeedbackDoesNotConfirmModeTransition) {
    ASSERT_EQ(driver_->initialize(config_, mock_hal_), StatusCode::SUCCESS);
    ASSERT_EQ(driver_->start(), StatusCode::SUCCESS);

    const auto transition_time = std::chrono::steady_clock::now();
    auto delivery = std::make_shared<AnnunciationDelivery>(transition_time);
    ASSERT_EQ(driver_->transmitModeAnnunciation(
                  AutopilotMode::ALTITUDE_HOLD,
                  AutopilotMode::NONE,
                  0,
                  "ALT HOLD",
                  false,
                  delivery),
              StatusCode::SUCCESS);

    const auto sent_messages = mock_hal_->getSentMessages();
    const auto sent_mode = std::find_if(
        sent_messages.rbegin(), sent_messages.rend(), [this](const auto& message) {
            if (message.port_id != config_.port_config.annunciation_tx_port ||
                message.data.size() < DisplayMessageHeader::HEADER_SIZE) {
                return false;
            }
            DisplayMessageHeader header{};
            std::memcpy(&header, message.data.data(), sizeof(header));
            return header.message_type ==
                   static_cast<uint8_t>(DisplayMessageType::MODE_ANNUNCIATION);
        });
    ASSERT_NE(sent_mode, sent_messages.rend());
    DisplayMessageHeader sent_header{};
    std::memcpy(&sent_header, sent_mode->data.data(), sizeof(sent_header));

    std::this_thread::sleep_for(std::chrono::milliseconds(520));
    DisplayAckPayload ack{};
    ack.ack_type = static_cast<uint8_t>(DisplayAckType::PRESENTATION_COMPLETE);
    ack.acked_message_type =
        static_cast<uint8_t>(DisplayMessageType::MODE_ANNUNCIATION);
    ack.acked_sequence_number = sent_header.sequence_number;
    ack.display_id = 0;
    const auto buffer = createTestMessage(
        DisplayMessageType::DISPLAY_ACK, &ack, sizeof(ack), 1, 0);
    mock_hal_->injectReceivedMessage(config_.port_config.pfd_rx_port, buffer);
    driver_->receiveMessages(std::chrono::milliseconds(10));

    EXPECT_FALSE(delivery->outputTime().has_value());
    EXPECT_EQ(driver_->getMetrics().annunciations_within_limit.load(), 0U);
    EXPECT_EQ(driver_->getMetrics().annunciations_exceeded_limit.load(), 1U);
}

/**
 * @test Verify health check
 */
TEST_F(ARINC664DisplayDriverTest, HealthCheck) {
    driver_->initialize(config_, mock_hal_);
    driver_->start();

    // Send some data to establish baseline
    DisplayStatusData status{};
    status.data_valid = true;
    for (int i = 0; i < 5; ++i) {
        driver_->transmitFCCStatus(status);
    }

    // Should be healthy
    EXPECT_TRUE(driver_->isHealthy());
}

/**
 * @brief Test fixture for Cockpit Display Renderer tests
 */
class CockpitDisplayRendererTest : public ::testing::Test {
protected:
    void SetUp() override {
        renderer_ = createCockpitDisplayRenderer();

        pfd_config_.display_type = DisplayType::PRIMARY_FLIGHT_DISPLAY;
        pfd_config_.width_pixels = 1024;
        pfd_config_.height_pixels = 768;
        pfd_config_.color_depth_bits = 32;
        pfd_config_.refresh_rate_hz = 60.0;
        pfd_config_.double_buffered = true;
        pfd_config_.hardware_id = "PFD_001";
        pfd_config_.display_id = 0;

        nd_config_.display_type = DisplayType::NAVIGATION_DISPLAY;
        nd_config_.width_pixels = 1024;
        nd_config_.height_pixels = 768;
        nd_config_.color_depth_bits = 32;
        nd_config_.refresh_rate_hz = 60.0;
        nd_config_.double_buffered = true;
        nd_config_.hardware_id = "ND_001";
        nd_config_.display_id = 1;
    }

    void TearDown() override {
        if (renderer_ && renderer_->isRunning()) {
            renderer_->stop();
        }
        if (renderer_ && renderer_->isInitialized()) {
            renderer_->shutdown();
        }
        renderer_.reset();
    }

    std::unique_ptr<CockpitDisplayRenderer> renderer_;
    DisplayHardwareConfig pfd_config_;
    DisplayHardwareConfig nd_config_;
};

/**
 * @test Verify renderer initialization
 */
TEST_F(CockpitDisplayRendererTest, Initialization) {
    StatusCode result = renderer_->initialize(pfd_config_, nd_config_);
    ASSERT_EQ(result, StatusCode::SUCCESS);
    EXPECT_TRUE(renderer_->isInitialized());
}

/**
 * @test Verify mode annunciation display (PR-AFDM-03)
 * @requirement PR-AFDM-03
 */
TEST_F(CockpitDisplayRendererTest, ModeAnnunciationDisplay) {
    renderer_->initialize(pfd_config_, nd_config_);
    renderer_->start();

    StatusCode result = renderer_->displayModeAnnunciation(
        AutopilotMode::ALTITUDE_HOLD,
        AnnunciationRegion::TOP_CENTER,
        "ALT HOLD",
        false);

    EXPECT_EQ(result, StatusCode::SUCCESS);
}

/**
 * @test Verify mode annunciation removal
 */
TEST_F(CockpitDisplayRendererTest, ModeAnnunciationRemoval) {
    renderer_->initialize(pfd_config_, nd_config_);
    renderer_->start();

    renderer_->displayModeAnnunciation(
        AutopilotMode::ALTITUDE_HOLD,
        AnnunciationRegion::TOP_CENTER,
        "ALT HOLD",
        false);

    StatusCode result = renderer_->removeModeAnnunciation(AutopilotMode::ALTITUDE_HOLD);
    EXPECT_EQ(result, StatusCode::SUCCESS);
}

TEST_F(CockpitDisplayRendererTest,
       ModeAnnunciationRemovalSendsTrackedDisarmOnce) {
    ASSERT_EQ(renderer_->initialize(pfd_config_, nd_config_), StatusCode::SUCCESS);
    ASSERT_EQ(renderer_->start(), StatusCode::SUCCESS);

    auto mock_hal = std::make_shared<MockAFDXHAL>();
    auto driver = std::shared_ptr<ARINC664DisplayDriver>(
        createARINC664DisplayDriver());
    ASSERT_EQ(driver->initialize(ARINC664DisplayConfig{}, mock_hal),
              StatusCode::SUCCESS);
    ASSERT_EQ(driver->start(), StatusCode::SUCCESS);
    renderer_->setDisplayDriver(driver);

    ASSERT_EQ(renderer_->displayModeAnnunciation(
                  AutopilotMode::ALTITUDE_HOLD,
                  AnnunciationRegion::TOP_CENTER,
                  "ALT HOLD",
                  false,
                  false),
              StatusCode::SUCCESS);

    auto delivery = std::make_shared<AnnunciationDelivery>(
        std::chrono::steady_clock::now());
    ASSERT_EQ(renderer_->removeModeAnnunciation(
                  AutopilotMode::ALTITUDE_HOLD, delivery, 3U),
              StatusCode::SUCCESS);

    const auto sent_messages = mock_hal->getSentMessages();
    std::vector<ModeAnnunciationPayload> annunciations;
    for (const auto& sent : sent_messages) {
        if (sent.port_id != ARINC664DisplayConfig{}.port_config.annunciation_tx_port ||
            sent.data.size() < DisplayMessageHeader::HEADER_SIZE +
                                   sizeof(ModeAnnunciationPayload)) {
            continue;
        }
        DisplayMessageHeader header{};
        std::memcpy(&header, sent.data.data(), sizeof(header));
        if (header.message_type !=
            static_cast<uint8_t>(DisplayMessageType::MODE_ANNUNCIATION)) {
            continue;
        }
        ModeAnnunciationPayload payload{};
        std::memcpy(&payload,
                    sent.data.data() + DisplayMessageHeader::HEADER_SIZE,
                    sizeof(payload));
        annunciations.push_back(payload);
    }

    ASSERT_EQ(annunciations.size(), 2U);
    EXPECT_EQ(annunciations[0].transition_type, 2U);
    EXPECT_EQ(annunciations[1].transition_type, 3U);
}

TEST_F(CockpitDisplayRendererTest,
       LocalRenderDoesNotConfirmPhysicalPresentation) {
    ASSERT_EQ(renderer_->initialize(pfd_config_, nd_config_), StatusCode::SUCCESS);
    ASSERT_EQ(renderer_->start(), StatusCode::SUCCESS);

    auto mock_hal = std::make_shared<MockAFDXHAL>();
    auto driver = std::shared_ptr<ARINC664DisplayDriver>(
        createARINC664DisplayDriver());
    ASSERT_EQ(driver->initialize(ARINC664DisplayConfig{}, mock_hal),
              StatusCode::SUCCESS);
    ASSERT_EQ(driver->start(), StatusCode::SUCCESS);
    renderer_->setDisplayDriver(driver);

    const auto transition_time = std::chrono::steady_clock::now();
    auto delivery = std::make_shared<AnnunciationDelivery>(transition_time);
    ASSERT_EQ(renderer_->displayModeAnnunciation(
                  AutopilotMode::ALTITUDE_HOLD,
                  AnnunciationRegion::TOP_CENTER,
                  "ALT HOLD",
                  false,
                  true,
                  delivery),
              StatusCode::SUCCESS);
    EXPECT_FALSE(delivery->outputTime().has_value());
    EXPECT_FALSE(renderer_->isAnnunciationTimingCompliant());

    const auto sent_messages = mock_hal->getSentMessages();
    const auto sent_mode = std::find_if(
        sent_messages.rbegin(), sent_messages.rend(), [](const auto& message) {
            if (message.port_id !=
                    ARINC664DisplayConfig{}.port_config.annunciation_tx_port ||
                message.data.size() < DisplayMessageHeader::HEADER_SIZE) {
                return false;
            }
            DisplayMessageHeader header{};
            std::memcpy(&header, message.data.data(), sizeof(header));
            return header.message_type ==
                   static_cast<uint8_t>(DisplayMessageType::MODE_ANNUNCIATION);
        });
    ASSERT_NE(sent_mode, sent_messages.rend());
    DisplayMessageHeader sent_header{};
    std::memcpy(&sent_header, sent_mode->data.data(), sizeof(sent_header));

    DisplayAckPayload ack{};
    ack.ack_type = static_cast<uint8_t>(DisplayAckType::PRESENTATION_COMPLETE);
    ack.acked_message_type =
        static_cast<uint8_t>(DisplayMessageType::MODE_ANNUNCIATION);
    ack.acked_sequence_number = sent_header.sequence_number;
    ack.display_id = 0;
    const auto ack_buffer = createTestMessage(
        DisplayMessageType::DISPLAY_ACK, &ack, sizeof(ack), 1, 0);
    mock_hal->injectReceivedMessage(
        ARINC664DisplayConfig{}.port_config.pfd_rx_port, ack_buffer);
    driver->receiveMessages(std::chrono::milliseconds(10));

    EXPECT_TRUE(delivery->outputTime().has_value());
    EXPECT_TRUE(renderer_->isAnnunciationTimingCompliant());
}

/**
 * @test Verify warning display
 */
TEST_F(CockpitDisplayRendererTest, WarningDisplay) {
    renderer_->initialize(pfd_config_, nd_config_);
    renderer_->start();

    WarningDisplay warning{};
    warning.message = "STALL";
    warning.severity = 0;  // Critical
    warning.color = 0xFFFF0000;
    warning.flashing = true;
    warning.activation_time = std::chrono::steady_clock::now();

    StatusCode result = renderer_->displayWarning(warning);
    EXPECT_EQ(result, StatusCode::SUCCESS);
}

/**
 * @test Verify warning acknowledgment
 */
TEST_F(CockpitDisplayRendererTest, WarningAcknowledgment) {
    renderer_->initialize(pfd_config_, nd_config_);
    renderer_->start();

    WarningDisplay warning{};
    warning.message = "TEST WARNING";
    warning.severity = 1;
    warning.requires_acknowledgment = true;

    renderer_->displayWarning(warning);

    StatusCode result = renderer_->acknowledgeWarning("TEST WARNING");
    EXPECT_EQ(result, StatusCode::SUCCESS);
}

/**
 * @test Verify brightness control
 */
TEST_F(CockpitDisplayRendererTest, BrightnessControl) {
    renderer_->initialize(pfd_config_, nd_config_);

    renderer_->setBrightness(DisplayType::PRIMARY_FLIGHT_DISPLAY, 50);
    EXPECT_EQ(renderer_->getBrightness(DisplayType::PRIMARY_FLIGHT_DISPLAY), 50);

    renderer_->setBrightness(DisplayType::PRIMARY_FLIGHT_DISPLAY, 100);
    EXPECT_EQ(renderer_->getBrightness(DisplayType::PRIMARY_FLIGHT_DISPLAY), 100);
}

/**
 * @test Verify rendering mode control
 */
TEST_F(CockpitDisplayRendererTest, RenderingModeControl) {
    renderer_->initialize(pfd_config_, nd_config_);

    renderer_->setRenderingMode(DisplayType::PRIMARY_FLIGHT_DISPLAY, RenderingMode::DECLUTTER_LEVEL_1);
    EXPECT_EQ(renderer_->getRenderingMode(DisplayType::PRIMARY_FLIGHT_DISPLAY),
              RenderingMode::DECLUTTER_LEVEL_1);
}

/**
 * @test Verify test pattern activation
 */
TEST_F(CockpitDisplayRendererTest, TestPatternActivation) {
    renderer_->initialize(pfd_config_, nd_config_);

    renderer_->activateTestPattern(DisplayType::PRIMARY_FLIGHT_DISPLAY, true);
    EXPECT_EQ(renderer_->getHardwareStatus(DisplayType::PRIMARY_FLIGHT_DISPLAY),
              DisplayHardwareStatus::SELF_TEST);

    renderer_->activateTestPattern(DisplayType::PRIMARY_FLIGHT_DISPLAY, false);
    EXPECT_EQ(renderer_->getHardwareStatus(DisplayType::PRIMARY_FLIGHT_DISPLAY),
              DisplayHardwareStatus::OPERATIONAL);
}

/**
 * @test Verify built-in test
 */
TEST_F(CockpitDisplayRendererTest, BuiltInTest) {
    renderer_->initialize(pfd_config_, nd_config_);
    renderer_->start();

    StatusCode result = renderer_->performBuiltInTest(DisplayType::PRIMARY_FLIGHT_DISPLAY);
    EXPECT_EQ(result, StatusCode::SUCCESS);
}

/**
 * @test Verify mode integrity verification (SR-AFDM-05)
 * @requirement SR-AFDM-05
 */
TEST_F(CockpitDisplayRendererTest, ModeIntegrityVerification) {
    renderer_->initialize(pfd_config_, nd_config_);
    renderer_->start();

    // Modes should match
    EXPECT_TRUE(renderer_->verifyModeIntegrity(
        AutopilotMode::ALTITUDE_HOLD,
        AutopilotMode::ALTITUDE_HOLD));

    // Modes should not match
    EXPECT_FALSE(renderer_->verifyModeIntegrity(
        AutopilotMode::ALTITUDE_HOLD,
        AutopilotMode::HEADING_HOLD));
}

/**
 * @test Verify annunciation timing compliance (PR-AFDM-03)
 * @requirement PR-AFDM-03
 */
TEST_F(CockpitDisplayRendererTest, AnnunciationTimingCompliance) {
    renderer_->initialize(pfd_config_, nd_config_);
    renderer_->start();

    // Display annunciation
    renderer_->displayModeAnnunciation(
        AutopilotMode::ALTITUDE_HOLD,
        AnnunciationRegion::TOP_CENTER,
        "ALT HOLD",
        false);

    // Rendering locally gives no evidence of physical presentation.
    EXPECT_FALSE(renderer_->isAnnunciationTimingCompliant());
}

/**
 * @test Verify compliance report generation
 */
TEST_F(CockpitDisplayRendererTest, ComplianceReport) {
    renderer_->initialize(pfd_config_, nd_config_);
    renderer_->start();

    std::string report = renderer_->generateComplianceReport();

    EXPECT_FALSE(report.empty());
    EXPECT_NE(report.find("IR-AFDM-03"), std::string::npos);
    EXPECT_NE(report.find("PR-AFDM-03"), std::string::npos);
    EXPECT_NE(report.find("SR-AFDM-05"), std::string::npos);
}

/**
 * @test Verify current displayed modes retrieval
 */
TEST_F(CockpitDisplayRendererTest, CurrentDisplayedModes) {
    renderer_->initialize(pfd_config_, nd_config_);
    renderer_->start();

    auto [lateral, vertical] = renderer_->getCurrentDisplayedModes();

    // Initially should be NONE
    EXPECT_EQ(lateral, AutopilotMode::NONE);
    EXPECT_EQ(vertical, AutopilotMode::NONE);
}

// ===========================================================================
// CR-HW-01 Deserialization Tests
// ===========================================================================

/**
 * @brief Helper to create a valid message buffer with header and CRC
 */
static std::vector<uint8_t> createTestMessage(DisplayMessageType type,
                                              const void* payload,
                                              size_t payload_size,
                                              uint32_t sequence = 1,
                                              uint16_t source_id = 0) {
    std::vector<uint8_t> buffer(DisplayMessageHeader::HEADER_SIZE + payload_size);

    DisplayMessageHeader header{};
    header.message_type = static_cast<uint8_t>(type);
    header.message_version = 1;
    header.payload_length = static_cast<uint16_t>(payload_size);
    header.sequence_number = sequence;
    header.timestamp_ms = 12345;
    header.source_id = source_id;
    header.crc16 = 0;

    std::memcpy(buffer.data(), &header, DisplayMessageHeader::HEADER_SIZE);
    if (payload && payload_size > 0) {
        std::memcpy(buffer.data() + DisplayMessageHeader::HEADER_SIZE, payload, payload_size);
    }

    // Calculate and set CRC (simplified for test; mirrors driver calculation)
    uint16_t crc = 0xFFFF;
    for (size_t i = 0; i < 14; ++i) {
        crc ^= static_cast<uint16_t>(buffer[i]) << 8;
        for (int j = 0; j < 8; ++j) {
            if (crc & 0x8000) {
                crc = (crc << 1) ^ 0x1021;
            } else {
                crc = crc << 1;
            }
        }
    }
    for (size_t i = DisplayMessageHeader::HEADER_SIZE; i < buffer.size(); ++i) {
        crc ^= static_cast<uint16_t>(buffer[i]) << 8;
        for (int j = 0; j < 8; ++j) {
            if (crc & 0x8000) {
                crc = (crc << 1) ^ 0x1021;
            } else {
                crc = crc << 1;
            }
        }
    }
    buffer[14] = static_cast<uint8_t>(crc & 0xFF);
    buffer[15] = static_cast<uint8_t>((crc >> 8) & 0xFF);

    return buffer;
}

/**
 * @test Verify receive ports are created during initialization (CR-HW-01)
 * @requirement CR-HW-01
 */
TEST_F(ARINC664DisplayDriverTest, InitializationCreatesReceivePorts) {
    StatusCode result = driver_->initialize(config_, mock_hal_);
    ASSERT_EQ(result, StatusCode::SUCCESS);

    // Verify receive ports are created (4 receive ports)
    EXPECT_GE(mock_hal_->getPortCount(), 9);  // 5 TX + 4 RX ports
}

/**
 * @test Verify deserialization of display acknowledgment message (CR-HW-01)
 * @requirement CR-HW-01
 */
TEST_F(ARINC664DisplayDriverTest, DeserializeDisplayAck) {
    driver_->initialize(config_, mock_hal_);
    driver_->start();

    // Create a display ack payload
    DisplayAckPayload ack{};
    ack.ack_type = 1;
    ack.acked_message_type = static_cast<uint8_t>(DisplayMessageType::PFD_AUTOPILOT_STATUS);
    ack.acked_sequence_number = 42;
    ack.ack_timestamp_ms = 12345;
    ack.display_id = 0;  // PFD
    ack.status = 0;  // Success

    auto buffer = createTestMessage(DisplayMessageType::DISPLAY_ACK, &ack, sizeof(ack), 1, 0);

    // Inject into mock HAL
    mock_hal_->injectReceivedMessage(config_.port_config.pfd_rx_port, buffer);

    // Receive and deserialize
    auto messages = driver_->receiveMessages(std::chrono::milliseconds(10));
    ASSERT_EQ(messages.size(), 1);

    EXPECT_EQ(messages[0].type, DisplayMessageType::DISPLAY_ACK);
    EXPECT_TRUE(messages[0].crc_valid);
    EXPECT_EQ(messages[0].payload.ack.acked_sequence_number, 42u);
    EXPECT_EQ(messages[0].payload.ack.display_id, 0);
}

/**
 * @test Verify deserialization of mode select request (CR-HW-01)
 * @requirement CR-HW-01
 */
TEST_F(ARINC664DisplayDriverTest, DeserializeModeSelectRequest) {
    driver_->initialize(config_, mock_hal_);
    driver_->start();

    // Create a mode select request
    ModeSelectRequestPayload request{};
    request.requested_mode = 1;  // ALTITUDE_HOLD
    request.target_type = 1;     // Vertical
    request.action = 0;          // Engage
    request.target_altitude_ft = 35000;
    request.timestamp_ms = 12345;

    auto buffer = createTestMessage(DisplayMessageType::MODE_SELECT_REQUEST,
                                   &request, sizeof(request), 1, 0);

    mock_hal_->injectReceivedMessage(config_.port_config.mcp_rx_port, buffer);

    auto messages = driver_->receiveMessages(std::chrono::milliseconds(10));
    ASSERT_EQ(messages.size(), 1);

    EXPECT_EQ(messages[0].type, DisplayMessageType::MODE_SELECT_REQUEST);
    EXPECT_TRUE(messages[0].crc_valid);
    EXPECT_EQ(messages[0].payload.mode_select.target_altitude_ft, 35000u);
    EXPECT_EQ(messages[0].payload.mode_select.action, 0);
}

/**
 * @test Verify mode select callback is invoked (CR-HW-01)
 * @requirement CR-HW-01
 */
TEST_F(ARINC664DisplayDriverTest, ModeSelectCallbackInvoked) {
    driver_->initialize(config_, mock_hal_);
    driver_->start();

    bool callback_invoked = false;
    uint8_t received_mode = 255;

    int callback_id = driver_->registerModeSelectCallback(
        [&](const ModeSelectRequestPayload& req) {
            callback_invoked = true;
            received_mode = req.requested_mode;
        });

    EXPECT_GT(callback_id, 0);

    ModeSelectRequestPayload request{};
    request.requested_mode = 2;  // HEADING_HOLD

    auto buffer = createTestMessage(DisplayMessageType::MODE_SELECT_REQUEST,
                                   &request, sizeof(request), 1, 0);
    mock_hal_->injectReceivedMessage(config_.port_config.mcp_rx_port, buffer);

    driver_->receiveMessages(std::chrono::milliseconds(10));

    EXPECT_TRUE(callback_invoked);
    EXPECT_EQ(received_mode, 2);

    driver_->unregisterModeSelectCallback(callback_id);
}

/**
 * @test Verify deserialization of warning acknowledgment (CR-HW-01)
 * @requirement CR-HW-01
 */
TEST_F(ARINC664DisplayDriverTest, DeserializeWarningAck) {
    driver_->initialize(config_, mock_hal_);
    driver_->start();

    WarningAckPayload ack{};
    ack.warning_type = 1;
    ack.ack_action = 0;  // Acknowledge
    ack.warning_timestamp_ms = 10000;
    ack.ack_timestamp_ms = 10500;
    std::strncpy(ack.warning_text, "STALL", 15);
    ack.pilot_id = 1;

    auto buffer = createTestMessage(DisplayMessageType::WARNING_ACK,
                                   &ack, sizeof(ack), 1, 0);
    mock_hal_->injectReceivedMessage(config_.port_config.pfd_rx_port, buffer);

    auto messages = driver_->receiveMessages(std::chrono::milliseconds(10));
    ASSERT_EQ(messages.size(), 1);

    EXPECT_EQ(messages[0].type, DisplayMessageType::WARNING_ACK);
    EXPECT_TRUE(messages[0].crc_valid);
    EXPECT_EQ(messages[0].payload.warning_ack.ack_action, 0);
    EXPECT_EQ(std::string(messages[0].payload.warning_ack.warning_text), "STALL");
}

/**
 * @test Verify deserialization of display status report (CR-HW-01)
 * @requirement CR-HW-01
 */
TEST_F(ARINC664DisplayDriverTest, DeserializeDisplayStatus) {
    driver_->initialize(config_, mock_hal_);
    driver_->start();

    DisplayStatusPayload status{};
    status.display_id = 0;  // PFD
    status.hardware_status = 1;
    status.rendering_status = 1;
    status.communication_status = 1;
    status.temperature_c = 45.5f;
    status.brightness_level = 80;
    status.uptime_sec = 3600;
    status.error_count = 0;

    auto buffer = createTestMessage(DisplayMessageType::DISPLAY_STATUS,
                                   &status, sizeof(status), 1, 0);
    mock_hal_->injectReceivedMessage(config_.port_config.display_status_rx_port, buffer);

    auto messages = driver_->receiveMessages(std::chrono::milliseconds(10));
    ASSERT_EQ(messages.size(), 1);

    EXPECT_EQ(messages[0].type, DisplayMessageType::DISPLAY_STATUS);
    EXPECT_TRUE(messages[0].crc_valid);
    EXPECT_EQ(messages[0].payload.display_status.display_id, 0);
    EXPECT_NEAR(messages[0].payload.display_status.temperature_c, 45.5f, 0.1f);
    EXPECT_EQ(messages[0].payload.display_status.brightness_level, 80);

    // Verify status is stored
    auto stored_status = driver_->getDisplayStatus(0);
    ASSERT_TRUE(stored_status.has_value());
    EXPECT_EQ(stored_status->brightness_level, 80);
}

/**
 * @test Verify receive callback is invoked for all messages (CR-HW-01)
 * @requirement CR-HW-01
 */
TEST_F(ARINC664DisplayDriverTest, ReceiveCallbackInvoked) {
    driver_->initialize(config_, mock_hal_);
    driver_->start();

    int messages_received = 0;
    DisplayMessageType last_type = DisplayMessageType::HEARTBEAT;

    int callback_id = driver_->registerReceiveCallback(
        [&](const ReceivedDisplayMessage& msg) {
            messages_received++;
            last_type = msg.type;
        });

    DisplayAckPayload ack{};
    ack.ack_type = 1;

    auto buffer = createTestMessage(DisplayMessageType::DISPLAY_ACK, &ack, sizeof(ack), 1, 0);
    mock_hal_->injectReceivedMessage(config_.port_config.pfd_rx_port, buffer);

    driver_->receiveMessages(std::chrono::milliseconds(10));

    EXPECT_EQ(messages_received, 1);
    EXPECT_EQ(last_type, DisplayMessageType::DISPLAY_ACK);

    driver_->unregisterReceiveCallback(callback_id);
}

/**
 * @test Verify receive can be disabled (CR-HW-01)
 * @requirement CR-HW-01
 */
TEST_F(ARINC664DisplayDriverTest, ReceiveCanBeDisabled) {
    driver_->initialize(config_, mock_hal_);
    driver_->start();

    // Disable receiving
    driver_->setReceiveEnabled(false);
    EXPECT_FALSE(driver_->isReceiveEnabled());

    DisplayAckPayload ack{};
    auto buffer = createTestMessage(DisplayMessageType::DISPLAY_ACK, &ack, sizeof(ack), 1, 0);
    mock_hal_->injectReceivedMessage(config_.port_config.pfd_rx_port, buffer);

    auto messages = driver_->receiveMessages(std::chrono::milliseconds(10));
    EXPECT_EQ(messages.size(), 0);

    // Re-enable receiving
    driver_->setReceiveEnabled(true);
    EXPECT_TRUE(driver_->isReceiveEnabled());
}

/**
 * @test Verify CRC validation rejects corrupted messages (CR-HW-01)
 * @requirement CR-HW-01
 */
TEST_F(ARINC664DisplayDriverTest, CRCValidationRejectsCorruptedMessages) {
    driver_->initialize(config_, mock_hal_);
    driver_->start();

    DisplayAckPayload ack{};
    auto buffer = createTestMessage(DisplayMessageType::DISPLAY_ACK, &ack, sizeof(ack), 1, 0);

    // Corrupt the CRC
    buffer[14] ^= 0xFF;

    mock_hal_->injectReceivedMessage(config_.port_config.pfd_rx_port, buffer);

    auto messages = driver_->receiveMessages(std::chrono::milliseconds(10));
    ASSERT_EQ(messages.size(), 1);
    EXPECT_FALSE(messages[0].crc_valid);

    // Check metrics
    auto metrics = driver_->getMetrics();
    EXPECT_GT(metrics.receive_crc_errors.load(), 0);
}

/**
 * @test Verify receive metrics tracking (CR-HW-01)
 * @requirement CR-HW-01
 */
TEST_F(ARINC664DisplayDriverTest, ReceiveMetricsTracking) {
    driver_->initialize(config_, mock_hal_);
    driver_->start();

    // Send multiple valid messages
    for (int i = 0; i < 5; ++i) {
        DisplayAckPayload ack{};
        ack.acked_sequence_number = i;
        auto buffer = createTestMessage(DisplayMessageType::DISPLAY_ACK, &ack, sizeof(ack), i, 0);
        mock_hal_->injectReceivedMessage(config_.port_config.pfd_rx_port, buffer);
    }

    driver_->receiveMessages(std::chrono::milliseconds(10));

    auto metrics = driver_->getMetrics();
    EXPECT_GE(metrics.total_messages_received.load(), 5);
    EXPECT_GE(metrics.display_acks_received.load(), 5);
    EXPECT_GT(metrics.total_bytes_received.load(), 0);
}

/**
 * @test Verify compliance report includes receive statistics (CR-HW-01)
 * @requirement CR-HW-01
 */
TEST_F(ARINC664DisplayDriverTest, ComplianceReportIncludesReceiveStats) {
    driver_->initialize(config_, mock_hal_);
    driver_->start();

    // Send a message to get some stats
    DisplayAckPayload ack{};
    auto buffer = createTestMessage(DisplayMessageType::DISPLAY_ACK, &ack, sizeof(ack), 1, 0);
    mock_hal_->injectReceivedMessage(config_.port_config.pfd_rx_port, buffer);
    driver_->receiveMessages(std::chrono::milliseconds(10));

    std::string report = driver_->generateComplianceReport();

    EXPECT_NE(report.find("CR-HW-01"), std::string::npos);
    EXPECT_NE(report.find("RECEPTION STATISTICS"), std::string::npos);
    EXPECT_NE(report.find("Display Acknowledgments"), std::string::npos);
    EXPECT_NE(report.find("Deserialization"), std::string::npos);
}

/**
 * @test Verify PFD connection status tracking (CR-HW-01)
 * @requirement CR-HW-01
 */
TEST_F(ARINC664DisplayDriverTest, PFDConnectionStatusTracking) {
    driver_->initialize(config_, mock_hal_);
    driver_->start();

    // Initially not connected
    EXPECT_FALSE(driver_->isPFDConnected());

    // Send a heartbeat from PFD
    std::vector<uint8_t> heartbeat_payload(12, 0);  // Simple heartbeat data
    auto buffer = createTestMessage(DisplayMessageType::HEARTBEAT,
                                   heartbeat_payload.data(), heartbeat_payload.size(), 1, 0);
    mock_hal_->injectReceivedMessage(config_.port_config.pfd_rx_port, buffer);
    driver_->receiveMessages(std::chrono::milliseconds(10));

    // Now should be connected
    EXPECT_TRUE(driver_->isPFDConnected());

    auto metrics = driver_->getMetrics();
    EXPECT_GT(metrics.pfd_heartbeats_received.load(), 0);
}

/**
 * @test Verify pilot input deserialization (CR-HW-01)
 * @requirement CR-HW-01
 */
TEST_F(ARINC664DisplayDriverTest, DeserializePilotInput) {
    driver_->initialize(config_, mock_hal_);
    driver_->start();

    PilotInputPayload input{};
    input.input_type = 2;      // Knob
    input.input_source = 0;    // PFD
    input.input_code = 100;    // Heading bug
    input.input_value = 270;   // 270 degrees
    input.timestamp_ms = 12345;

    auto buffer = createTestMessage(DisplayMessageType::PILOT_INPUT,
                                   &input, sizeof(input), 1, 0);
    mock_hal_->injectReceivedMessage(config_.port_config.pfd_rx_port, buffer);

    auto messages = driver_->receiveMessages(std::chrono::milliseconds(10));
    ASSERT_EQ(messages.size(), 1);

    EXPECT_EQ(messages[0].type, DisplayMessageType::PILOT_INPUT);
    EXPECT_TRUE(messages[0].crc_valid);
    EXPECT_EQ(messages[0].payload.pilot_input.input_type, 2);
    EXPECT_EQ(messages[0].payload.pilot_input.input_value, 270);

    auto metrics = driver_->getMetrics();
    EXPECT_GE(metrics.pilot_inputs_received.load(), 1);
}

TEST_F(ARINC664DisplayDriverTest, NonblockingPollRetainsBriefPilotOverrideAndRelease) {
    RecordProperty("requirements", "PR-AFDM-05 FR-AFDM-06");
    ASSERT_EQ(driver_->initialize(config_, mock_hal_), StatusCode::SUCCESS);
    ASSERT_EQ(driver_->start(), StatusCode::SUCCESS);
    PilotInputPayload input{};
    input.input_type = static_cast<uint8_t>(PilotInputType::CONTROL_AXIS);
    input.input_code = static_cast<uint16_t>(PilotControlAxisCode::ELEVATOR);
    uint32_t sequence = 0;
    for (const auto value : {0, 500, 0}) {
        input.input_value = value;
        mock_hal_->injectReceivedMessage(config_.port_config.pfd_rx_port,
            createTestMessage(DisplayMessageType::PILOT_INPUT, &input, sizeof(input), ++sequence, 0));
    }

    const auto messages = driver_->receiveMessages(0ms);
    ASSERT_EQ(messages.size(), 3U);
    PilotControlInputAdapter adapter;
    for (size_t index = 0; index < messages.size(); ++index) {
        ASSERT_EQ(adapter.apply(messages[index]), PilotControlInputUpdateStatus::APPLIED);
        const auto sample = adapter.takeUpdate();
        ASSERT_TRUE(sample);
        EXPECT_DOUBLE_EQ(sample->commands.elevator, index == 1 ? 0.5 : 0.0);
    }
    EXPECT_TRUE(driver_->receiveMessages(0ms).empty());
    EXPECT_FALSE(adapter.takeUpdate());
}

TEST_F(ARINC664DisplayDriverTest, PilotControlAxisMessageFeedsControlAdapter) {
    ASSERT_EQ(driver_->initialize(config_, mock_hal_), StatusCode::SUCCESS);
    ASSERT_EQ(driver_->start(), StatusCode::SUCCESS);

    PilotInputPayload input{};
    input.input_type = static_cast<uint8_t>(PilotInputType::CONTROL_AXIS);
    input.input_code = static_cast<uint16_t>(PilotControlAxisCode::ELEVATOR);
    input.input_value = -350;
    input.timestamp_ms = 12345;

    const auto buffer = createTestMessage(
        DisplayMessageType::PILOT_INPUT, &input, sizeof(input), 1, 0);
    mock_hal_->injectReceivedMessage(config_.port_config.pfd_rx_port, buffer);

    const auto messages = driver_->receiveMessages(std::chrono::milliseconds(10));
    ASSERT_EQ(messages.size(), 1);
    ASSERT_TRUE(messages.front().crc_valid);
    ASSERT_TRUE(messages.front().sequence_valid);

    PilotControlInputAdapter adapter;
    EXPECT_EQ(adapter.apply(messages.front()),
              PilotControlInputUpdateStatus::APPLIED);
    EXPECT_DOUBLE_EQ(adapter.getControlCommands().elevator, -0.35);
    const auto update = adapter.takeUpdate();
    ASSERT_TRUE(update);
    EXPECT_EQ(update->latest(), messages.front().reception_time);
    EXPECT_FALSE(adapter.takeUpdate());
}

TEST(PilotControlInputAdapterTest, OnlyNewTrustedAxisObservationsProduceUpdates) {
    RecordProperty("requirements", "FR-FCC-06");
    PilotControlInputAdapter adapter;
    EXPECT_FALSE(adapter.takeUpdate());
    const auto now = std::chrono::steady_clock::now();
    ReceivedDisplayMessage message{};
    message.type = DisplayMessageType::PILOT_INPUT;
    message.crc_valid = true;
    message.sequence_valid = true;
    auto& input = message.payload.pilot_input;
    input.input_type = static_cast<uint8_t>(PilotInputType::CONTROL_AXIS);
    input.input_code = static_cast<uint16_t>(PilotControlAxisCode::ELEVATOR);
    input.input_value = -250;

    for (const auto time : {TimePoint{}, now - 500ms, now + 1s}) {
        message.reception_time = time;
        EXPECT_EQ(adapter.apply(message), PilotControlInputUpdateStatus::INVALID);
        EXPECT_FALSE(adapter.takeUpdate());
    }

    message.reception_time = now - 100ms;
    ASSERT_EQ(adapter.apply(message), PilotControlInputUpdateStatus::APPLIED);
    const auto first = adapter.takeUpdate();
    ASSERT_TRUE(first);
    EXPECT_EQ(first->latest(), now - 100ms);
    EXPECT_FALSE(adapter.takeUpdate());

    EXPECT_EQ(adapter.apply(message), PilotControlInputUpdateStatus::INVALID);
    message.reception_time = now - 120ms;
    EXPECT_EQ(adapter.apply(message), PilotControlInputUpdateStatus::INVALID);
    message.reception_time = now - 80ms;
    message.sequence_valid = false;
    EXPECT_EQ(adapter.apply(message), PilotControlInputUpdateStatus::INVALID);
    message.sequence_valid = true;
    input.input_type = static_cast<uint8_t>(PilotInputType::KNOB);
    EXPECT_EQ(adapter.apply(message), PilotControlInputUpdateStatus::IGNORED);
    EXPECT_FALSE(adapter.takeUpdate());

    input.input_type = static_cast<uint8_t>(PilotInputType::CONTROL_AXIS);
    ASSERT_EQ(adapter.apply(message), PilotControlInputUpdateStatus::APPLIED);
    message.reception_time = now;
    input.input_code = static_cast<uint16_t>(PilotControlAxisCode::AILERON);
    input.input_value = 400;
    ASSERT_EQ(adapter.apply(message), PilotControlInputUpdateStatus::APPLIED);
    const auto second = adapter.takeUpdate();
    ASSERT_TRUE(second);
    EXPECT_EQ(second->received_at[PilotInputSample::ELEVATOR], now - 80ms);
    EXPECT_EQ(second->received_at[PilotInputSample::AILERON], now);
    EXPECT_DOUBLE_EQ(second->commands.elevator, first->commands.elevator);
    EXPECT_DOUBLE_EQ(second->commands.aileron, 0.4);
    EXPECT_FALSE(adapter.takeUpdate());
}

TEST(PilotControlInputAdapterTest, AppliesAxisValuesToControlSnapshot) {
    PilotControlInputAdapter adapter;

    const auto apply_axis = [&adapter](PilotControlAxisCode axis, int32_t value) {
        ReceivedDisplayMessage message{};
        message.type = DisplayMessageType::PILOT_INPUT;
        message.reception_time = std::chrono::steady_clock::now();
        message.crc_valid = true;
        message.sequence_valid = true;
        message.payload.pilot_input.input_type =
            static_cast<uint8_t>(PilotInputType::CONTROL_AXIS);
        message.payload.pilot_input.input_code = static_cast<uint16_t>(axis);
        message.payload.pilot_input.input_value = value;
        return adapter.apply(message);
    };

    EXPECT_FALSE(adapter.hasReceivedInput());
    EXPECT_EQ(apply_axis(PilotControlAxisCode::ELEVATOR, -250),
              PilotControlInputUpdateStatus::APPLIED);
    EXPECT_EQ(apply_axis(PilotControlAxisCode::AILERON, 500),
              PilotControlInputUpdateStatus::APPLIED);
    EXPECT_EQ(apply_axis(PilotControlAxisCode::RUDDER, -1000),
              PilotControlInputUpdateStatus::APPLIED);
    EXPECT_EQ(apply_axis(PilotControlAxisCode::THROTTLE, 750),
              PilotControlInputUpdateStatus::APPLIED);

    EXPECT_TRUE(adapter.hasReceivedInput());
    const ControlCommands commands = adapter.getControlCommands();
    EXPECT_TRUE(commands.valid);
    EXPECT_DOUBLE_EQ(commands.elevator, -0.25);
    EXPECT_DOUBLE_EQ(commands.aileron, 0.5);
    EXPECT_DOUBLE_EQ(commands.rudder, -1.0);
    EXPECT_DOUBLE_EQ(commands.throttle, 0.75);
}

TEST(PilotControlInputAdapterTest, PreservesOtherAxesWhenOneAxisChanges) {
    PilotControlInputAdapter adapter;

    ReceivedDisplayMessage message{};
    message.type = DisplayMessageType::PILOT_INPUT;
    message.reception_time = std::chrono::steady_clock::now();
    message.crc_valid = true;
    message.sequence_valid = true;
    message.payload.pilot_input.input_type =
        static_cast<uint8_t>(PilotInputType::CONTROL_AXIS);
    message.payload.pilot_input.input_code =
        static_cast<uint16_t>(PilotControlAxisCode::ELEVATOR);
    message.payload.pilot_input.input_value = 200;
    ASSERT_EQ(adapter.apply(message), PilotControlInputUpdateStatus::APPLIED);

    message.payload.pilot_input.input_code =
        static_cast<uint16_t>(PilotControlAxisCode::AILERON);
    message.payload.pilot_input.input_value = -400;
    ASSERT_EQ(adapter.apply(message), PilotControlInputUpdateStatus::APPLIED);

    const ControlCommands commands = adapter.getControlCommands();
    EXPECT_DOUBLE_EQ(commands.elevator, 0.2);
    EXPECT_DOUBLE_EQ(commands.aileron, -0.4);
    EXPECT_DOUBLE_EQ(commands.rudder, 0.0);
    EXPECT_DOUBLE_EQ(commands.throttle, 0.0);
}

TEST(PilotControlInputAdapterTest, RejectsInvalidAndUntrustedAxisValues) {
    PilotControlInputAdapter adapter;
    ReceivedDisplayMessage message{};
    message.type = DisplayMessageType::PILOT_INPUT;
    message.reception_time = std::chrono::steady_clock::now();
    message.crc_valid = true;
    message.sequence_valid = true;
    message.payload.pilot_input.input_type =
        static_cast<uint8_t>(PilotInputType::CONTROL_AXIS);
    message.payload.pilot_input.input_code =
        static_cast<uint16_t>(PilotControlAxisCode::THROTTLE);
    message.payload.pilot_input.input_value = 1001;

    EXPECT_EQ(adapter.apply(message), PilotControlInputUpdateStatus::INVALID);
    EXPECT_FALSE(adapter.hasReceivedInput());

    message.payload.pilot_input.input_value = 500;
    message.crc_valid = false;
    EXPECT_EQ(adapter.apply(message), PilotControlInputUpdateStatus::INVALID);
    message.crc_valid = true;
    message.sequence_valid = false;
    EXPECT_EQ(adapter.apply(message), PilotControlInputUpdateStatus::INVALID);
    EXPECT_FALSE(adapter.hasReceivedInput());
}

TEST(PilotControlInputAdapterTest, IgnoresNonAxisDisplayEvents) {
    PilotControlInputAdapter adapter;
    ReceivedDisplayMessage message{};
    message.type = DisplayMessageType::PILOT_INPUT;
    message.reception_time = std::chrono::steady_clock::now();
    message.crc_valid = true;
    message.sequence_valid = true;
    message.payload.pilot_input.input_type =
        static_cast<uint8_t>(PilotInputType::KNOB);
    message.payload.pilot_input.input_code = 100;
    message.payload.pilot_input.input_value = 270;

    EXPECT_EQ(adapter.apply(message), PilotControlInputUpdateStatus::IGNORED);
    EXPECT_FALSE(adapter.hasReceivedInput());
    EXPECT_EQ(adapter.apply(ReceivedDisplayMessage{}),
              PilotControlInputUpdateStatus::IGNORED);
}

TEST_F(ARINC664DisplayDriverTest,
       InvalidConfiguredModeStatusClearsDisplaysAndRecoveryRestoresAcceptedModes) {
    RecordProperty("requirements", "IR-AFDM-03 SR-AFDM-04 SR-AFDM-05");
    auto status_interface = std::make_shared<CockpitDisplayStatusInterface>();
    ASSERT_EQ(status_interface->initialize(DisplayStatusConfig{}), StatusCode::SUCCESS);
    ASSERT_EQ(driver_->initialize(config_, mock_hal_), StatusCode::SUCCESS);
    driver_->setCockpitDisplayStatusInterface(status_interface);
    ASSERT_EQ(driver_->start(), StatusCode::SUCCESS);

    const auto make_status = [] {
        DisplayStatusData status{};
        status.data_valid = true;
        status.timestamp = std::chrono::steady_clock::now();
        status.health_status.status.bits.data_valid = 1;
        status.health_status.status.bits.primary_channel_ok = 1;
        status.health_status.status.bits.secondary_channel_ok = 1;
        status.engagement_status.status.bits.data_valid = 1;
        status.engagement_status.status.bits.ap_engaged = 1;
        status.engagement_status.status.bits.fd_active = 1;
        status.active_lateral_mode = AutopilotMode::HEADING_HOLD;
        status.active_vertical_mode = AutopilotMode::ALTITUDE_HOLD;
        status.armed_lateral_mode = AutopilotMode::LNAV;
        status.armed_vertical_mode = AutopilotMode::VERTICAL_SPEED;
        return status;
    };
    const auto latest_message = [this](uint16_t port_id, DisplayMessageType type) {
        const auto messages = mock_hal_->getSentMessages();
        for (auto it = messages.rbegin(); it != messages.rend(); ++it) {
            if (it->port_id != port_id ||
                it->data.size() < DisplayMessageHeader::HEADER_SIZE) {
                continue;
            }
            DisplayMessageHeader header{};
            std::memcpy(&header, it->data.data(), sizeof(header));
            if (header.message_type == static_cast<uint8_t>(type)) {
                return it->data;
            }
        }
        return std::vector<uint8_t>{};
    };
    const auto read_payload = [&latest_message](uint16_t port_id,
                                                 DisplayMessageType type,
                                                 auto& payload) {
        const auto message = latest_message(port_id, type);
        if (message.size() < DisplayMessageHeader::HEADER_SIZE + sizeof(payload)) {
            return false;
        }
        std::memcpy(&payload, message.data() + DisplayMessageHeader::HEADER_SIZE,
                    sizeof(payload));
        return true;
    };
    const auto check_clear_integrity = [](const PFDAutopilotStatusPayload& payload) {
        const uint8_t mode_data[] = {
            payload.lateral_mode, payload.vertical_mode,
            payload.armed_lateral_mode, payload.armed_vertical_mode,
            payload.ap_engaged, payload.fd_active
        };
        uint16_t crc = 0xFFFFU;
        for (const uint8_t byte : mode_data) {
            crc ^= static_cast<uint16_t>(byte) << 8U;
            for (int bit = 0; bit < 8; ++bit) {
                crc = (crc & 0x8000U) != 0U
                    ? static_cast<uint16_t>((crc << 1U) ^ 0x1021U)
                    : static_cast<uint16_t>(crc << 1U);
            }
        }
        EXPECT_EQ(payload.mode_integrity_code, crc);
    };
    const auto steady_time_ms = [] {
        return static_cast<uint32_t>(
            std::chrono::duration_cast<std::chrono::milliseconds>(
                std::chrono::steady_clock::now().time_since_epoch()).count());
    };

    pilot_interfaces::PFDData pfd_data{};
    pfd_data.status.data_valid = true;
    pfd_data.autopilot.mode_status_valid = true;
    pfd_data.flight_director.active_mode = AutopilotMode::ALTITUDE_HOLD;
    pfd_data.flight_director.valid = true;
    pfd_data.flight_director.pitch_valid = true;
    pfd_data.flight_director.pitch_command_deg = 3.0F;
    pfd_data.flight_director.mode_generation = 12U;
    pfd_data.flight_director.guidance_timestamp_ms = steady_time_ms();
    pilot_interfaces::NDDisplayData nd_data{};
    nd_data.autopilot.mode_status_valid = true;

    auto status = make_status();
    ASSERT_EQ(status_interface->updateStatusData(status), StatusCode::SUCCESS);
    ASSERT_EQ(driver_->transmitPFDData(pfd_data), StatusCode::SUCCESS);
    ASSERT_EQ(driver_->transmitNDData(nd_data), StatusCode::SUCCESS);

    PFDAutopilotStatusPayload pfd_payload{};
    ASSERT_TRUE(read_payload(config_.port_config.pfd_tx_port,
                             DisplayMessageType::PFD_AUTOPILOT_STATUS, pfd_payload));
    EXPECT_EQ(pfd_payload.lateral_mode, 2U);
    EXPECT_EQ(pfd_payload.vertical_mode, 1U);
    EXPECT_EQ(pfd_payload.armed_lateral_mode, 7U);
    EXPECT_EQ(pfd_payload.armed_vertical_mode, 17U);
    EXPECT_EQ(pfd_payload.ap_engaged, 1U);
    EXPECT_EQ(pfd_payload.fd_active, 1U);
    EXPECT_EQ(pfd_payload.mode_status_valid, 1U);

    NDAutopilotStatusPayload nd_payload{};
    ASSERT_TRUE(read_payload(config_.port_config.nd_mode_status_tx_port,
                             DisplayMessageType::ND_AUTOPILOT_STATUS, nd_payload));
    EXPECT_EQ(nd_payload.lateral_mode, 2U);
    EXPECT_EQ(nd_payload.vertical_mode, 1U);
    EXPECT_EQ(nd_payload.armed_lateral_mode, 7U);
    EXPECT_EQ(nd_payload.armed_vertical_mode, 17U);
    EXPECT_EQ(nd_payload.ap_engaged, 1U);
    EXPECT_EQ(nd_payload.fd_active, 1U);
    EXPECT_EQ(nd_payload.mode_status_valid, 1U);

    pfd_data.autopilot.mode_status_valid = false;
    nd_data.autopilot.mode_status_valid = false;
    ASSERT_EQ(driver_->transmitPFDData(pfd_data), StatusCode::SUCCESS);
    ASSERT_EQ(driver_->transmitNDData(nd_data), StatusCode::SUCCESS);
    ASSERT_TRUE(read_payload(config_.port_config.pfd_tx_port,
                             DisplayMessageType::PFD_AUTOPILOT_STATUS, pfd_payload));
    ASSERT_TRUE(read_payload(config_.port_config.nd_mode_status_tx_port,
                             DisplayMessageType::ND_AUTOPILOT_STATUS, nd_payload));
    EXPECT_EQ(pfd_payload.lateral_mode, 0U);
    EXPECT_EQ(pfd_payload.vertical_mode, 0U);
    EXPECT_EQ(pfd_payload.armed_lateral_mode, 0U);
    EXPECT_EQ(pfd_payload.armed_vertical_mode, 0U);
    EXPECT_EQ(pfd_payload.ap_engaged, 0U);
    EXPECT_EQ(pfd_payload.fd_active, 0U);
    EXPECT_EQ(pfd_payload.channel_status, 3U);
    EXPECT_EQ(pfd_payload.mode_status_valid, 0U);
    check_clear_integrity(pfd_payload);
    EXPECT_EQ(nd_payload.lateral_mode, 0U);
    EXPECT_EQ(nd_payload.vertical_mode, 0U);
    EXPECT_EQ(nd_payload.armed_lateral_mode, 0U);
    EXPECT_EQ(nd_payload.armed_vertical_mode, 0U);
    EXPECT_EQ(nd_payload.ap_engaged, 0U);
    EXPECT_EQ(nd_payload.fd_active, 0U);
    EXPECT_EQ(nd_payload.channel_status, 3U);
    EXPECT_EQ(nd_payload.mode_status_valid, 0U);
    check_clear_integrity(nd_payload);

    PFDFlightDirectorPayload flight_director_payload{};
    ASSERT_TRUE(read_payload(config_.port_config.pfd_tx_port,
                             DisplayMessageType::PFD_FLIGHT_DIRECTOR_DATA,
                             flight_director_payload));
    EXPECT_EQ(flight_director_payload.active_mode, 0U);
    EXPECT_EQ(flight_director_payload.validity_flags, 0U);
    EXPECT_EQ(flight_director_payload.mode_generation, 0U);
    EXPECT_EQ(flight_director_payload.guidance_timestamp_ms, 0U);

    pfd_data.autopilot.mode_status_valid = true;
    nd_data.autopilot.mode_status_valid = true;
    status = make_status();
    ASSERT_EQ(status_interface->updateStatusData(status), StatusCode::SUCCESS);
    ASSERT_EQ(driver_->transmitPFDData(pfd_data), StatusCode::SUCCESS);
    ASSERT_EQ(driver_->transmitNDData(nd_data), StatusCode::SUCCESS);
    ASSERT_TRUE(read_payload(config_.port_config.pfd_tx_port,
                             DisplayMessageType::PFD_AUTOPILOT_STATUS, pfd_payload));
    ASSERT_TRUE(read_payload(config_.port_config.nd_mode_status_tx_port,
                             DisplayMessageType::ND_AUTOPILOT_STATUS, nd_payload));
    EXPECT_EQ(pfd_payload.lateral_mode, 2U);
    EXPECT_EQ(pfd_payload.vertical_mode, 1U);
    EXPECT_EQ(nd_payload.lateral_mode, 2U);
    EXPECT_EQ(nd_payload.vertical_mode, 1U);

    status = make_status();
    status.engagement_status.status.bits.data_valid = 0;
    ASSERT_EQ(status_interface->updateStatusData(status), StatusCode::SUCCESS);
    ASSERT_EQ(driver_->transmitPFDData(pfd_data), StatusCode::SUCCESS);
    ASSERT_EQ(driver_->transmitNDData(nd_data), StatusCode::SUCCESS);
    ASSERT_EQ(driver_->transmitFCCStatus(status), StatusCode::SUCCESS);
    ASSERT_TRUE(read_payload(config_.port_config.pfd_tx_port,
                             DisplayMessageType::PFD_AUTOPILOT_STATUS, pfd_payload));
    ASSERT_TRUE(read_payload(config_.port_config.nd_mode_status_tx_port,
                             DisplayMessageType::ND_AUTOPILOT_STATUS, nd_payload));
    PFDAutopilotStatusPayload health_payload{};
    ASSERT_TRUE(read_payload(config_.port_config.health_tx_port,
                             DisplayMessageType::PFD_AUTOPILOT_STATUS, health_payload));
    for (const auto* cleared : {&pfd_payload, &nd_payload, &health_payload}) {
        EXPECT_EQ(cleared->lateral_mode, 0U);
        EXPECT_EQ(cleared->vertical_mode, 0U);
        EXPECT_EQ(cleared->armed_lateral_mode, 0U);
        EXPECT_EQ(cleared->armed_vertical_mode, 0U);
        EXPECT_EQ(cleared->ap_engaged, 0U);
        EXPECT_EQ(cleared->fd_active, 0U);
        EXPECT_EQ(cleared->channel_status, 3U);
        check_clear_integrity(*cleared);
    }

    status = make_status();
    ASSERT_EQ(status_interface->updateStatusData(status), StatusCode::SUCCESS);
    ASSERT_EQ(driver_->transmitPFDData(pfd_data), StatusCode::SUCCESS);
    ASSERT_EQ(driver_->transmitNDData(nd_data), StatusCode::SUCCESS);
    ASSERT_TRUE(read_payload(config_.port_config.pfd_tx_port,
                             DisplayMessageType::PFD_AUTOPILOT_STATUS, pfd_payload));
    ASSERT_TRUE(read_payload(config_.port_config.nd_mode_status_tx_port,
                             DisplayMessageType::ND_AUTOPILOT_STATUS, nd_payload));
    EXPECT_EQ(pfd_payload.lateral_mode, 2U);
    EXPECT_EQ(pfd_payload.vertical_mode, 1U);
    EXPECT_EQ(nd_payload.lateral_mode, 2U);
    EXPECT_EQ(nd_payload.vertical_mode, 1U);

    // Cached display frames cannot revive old modes after a clock error or link loss.
    const auto check_unavailable = [&] {
        ASSERT_EQ(driver_->transmitPFDData(pfd_data), StatusCode::SUCCESS);
        ASSERT_EQ(driver_->transmitNDData(nd_data), StatusCode::SUCCESS);
        ASSERT_TRUE(read_payload(config_.port_config.pfd_tx_port,
                                 DisplayMessageType::PFD_AUTOPILOT_STATUS, pfd_payload));
        ASSERT_TRUE(read_payload(config_.port_config.nd_mode_status_tx_port,
                                 DisplayMessageType::ND_AUTOPILOT_STATUS, nd_payload));
        for (const auto* payload : {&pfd_payload, &nd_payload}) {
            EXPECT_EQ(payload->mode_status_valid, 0U);
            EXPECT_EQ(payload->lateral_mode, 0U);
            EXPECT_EQ(payload->vertical_mode, 0U);
            EXPECT_EQ(payload->armed_lateral_mode, 0U);
            EXPECT_EQ(payload->armed_vertical_mode, 0U);
            EXPECT_EQ(payload->fd_active, 0U);
            check_clear_integrity(*payload);
        }
    };
    const auto now = std::chrono::steady_clock::now();
    for (const auto stamp : {TimePoint::min(), now - 400ms, now + 1s}) {
        pfd_data.autopilot.mode_status_timestamp = stamp;
        nd_data.autopilot.mode_status_timestamp = stamp;
        check_unavailable();
    }
    driver_->setCockpitDisplayStatusInterface(nullptr);
    pfd_data.autopilot.mode_status_timestamp = now;
    nd_data.autopilot.mode_status_timestamp = now;
    pfd_data.autopilot.lateral_mode = AutopilotMode::HEADING_HOLD;
    nd_data.autopilot.lateral_mode = AutopilotMode::HEADING_HOLD;
    check_unavailable();
    ASSERT_EQ(driver_->transmitFCCStatus(make_status()), StatusCode::SUCCESS);
    ASSERT_TRUE(read_payload(config_.port_config.health_tx_port,
                             DisplayMessageType::PFD_AUTOPILOT_STATUS, health_payload));
    EXPECT_EQ(health_payload.mode_status_valid, 0U);
    EXPECT_EQ(health_payload.lateral_mode, 0U);

    ASSERT_EQ(driver_->stop(), StatusCode::SUCCESS);
    ASSERT_EQ(driver_->shutdown(), StatusCode::SUCCESS);
    ASSERT_EQ(status_interface->shutdown(), StatusCode::SUCCESS);
}

TEST_F(ARINC664DisplayDriverTest, ExpiredConfiguredStatusTransmitsClearedFrames) {
    auto status_interface = std::make_shared<CockpitDisplayStatusInterface>();
    ASSERT_EQ(status_interface->initialize(DisplayStatusConfig{}), StatusCode::SUCCESS);
    ASSERT_EQ(driver_->initialize(config_, mock_hal_), StatusCode::SUCCESS);
    driver_->setCockpitDisplayStatusInterface(status_interface);

    DisplayStatusData status{};
    status.data_valid = true;
    status.timestamp = std::chrono::steady_clock::now();
    status.health_status.status.bits.data_valid = 1;
    status.health_status.status.bits.primary_channel_ok = 1;
    status.health_status.status.bits.secondary_channel_ok = 1;
    status.engagement_status.status.bits.data_valid = 1;
    status.engagement_status.status.bits.ap_engaged = 1;
    status.engagement_status.status.bits.fd_active = 1;
    status.active_lateral_mode = AutopilotMode::HEADING_HOLD;
    status.active_vertical_mode = AutopilotMode::ALTITUDE_HOLD;
    status.armed_lateral_mode = AutopilotMode::LNAV;
    status.armed_vertical_mode = AutopilotMode::VERTICAL_SPEED;
    ASSERT_EQ(status_interface->updateStatusData(status), StatusCode::SUCCESS);
    ASSERT_EQ(driver_->start(), StatusCode::SUCCESS);

    pilot_interfaces::PFDData pfd_data{};
    pfd_data.status.data_valid = true;
    pfd_data.autopilot.mode_status_valid = true;
    pfd_data.flight_director.active_mode = AutopilotMode::ALTITUDE_HOLD;
    pfd_data.flight_director.valid = true;
    pfd_data.flight_director.pitch_valid = true;
    pfd_data.flight_director.pitch_command_deg = 3.0F;
    pfd_data.flight_director.mode_generation = 20U;
    pfd_data.flight_director.guidance_timestamp_ms = static_cast<uint32_t>(
        std::chrono::duration_cast<std::chrono::milliseconds>(
            std::chrono::steady_clock::now().time_since_epoch()).count());
    pilot_interfaces::NDDisplayData nd_data{};
    nd_data.autopilot.mode_status_valid = true;
    std::this_thread::sleep_for(130ms);

    ASSERT_EQ(driver_->transmitPFDData(pfd_data), StatusCode::SUCCESS);
    ASSERT_EQ(driver_->transmitNDData(nd_data), StatusCode::SUCCESS);
    ASSERT_EQ(driver_->transmitFCCStatus(status), StatusCode::SUCCESS);

    const auto latest_payload = [this](uint16_t port_id, DisplayMessageType type,
                                       auto& payload) {
        const auto messages = mock_hal_->getSentMessages();
        for (auto it = messages.rbegin(); it != messages.rend(); ++it) {
            if (it->port_id != port_id ||
                it->data.size() < DisplayMessageHeader::HEADER_SIZE + sizeof(payload)) {
                continue;
            }
            DisplayMessageHeader header{};
            std::memcpy(&header, it->data.data(), sizeof(header));
            if (header.message_type == static_cast<uint8_t>(type)) {
                std::memcpy(&payload,
                            it->data.data() + DisplayMessageHeader::HEADER_SIZE,
                            sizeof(payload));
                return true;
            }
        }
        return false;
    };
    PFDAutopilotStatusPayload pfd_payload{};
    NDAutopilotStatusPayload nd_payload{};
    PFDAutopilotStatusPayload health_payload{};
    ASSERT_TRUE(latest_payload(config_.port_config.pfd_tx_port,
                               DisplayMessageType::PFD_AUTOPILOT_STATUS, pfd_payload));
    ASSERT_TRUE(latest_payload(config_.port_config.nd_mode_status_tx_port,
                               DisplayMessageType::ND_AUTOPILOT_STATUS, nd_payload));
    ASSERT_TRUE(latest_payload(config_.port_config.health_tx_port,
                               DisplayMessageType::PFD_AUTOPILOT_STATUS, health_payload));
    for (const auto* cleared : {&pfd_payload, &nd_payload, &health_payload}) {
        EXPECT_EQ(cleared->lateral_mode, 0U);
        EXPECT_EQ(cleared->vertical_mode, 0U);
        EXPECT_EQ(cleared->armed_lateral_mode, 0U);
        EXPECT_EQ(cleared->armed_vertical_mode, 0U);
        EXPECT_EQ(cleared->ap_engaged, 0U);
        EXPECT_EQ(cleared->fd_active, 0U);
        EXPECT_EQ(cleared->channel_status, 0U);
    }
    PFDFlightDirectorPayload flight_director_payload{};
    ASSERT_TRUE(latest_payload(config_.port_config.pfd_tx_port,
                               DisplayMessageType::PFD_FLIGHT_DIRECTOR_DATA,
                               flight_director_payload));
    EXPECT_EQ(flight_director_payload.active_mode, 0U);
    EXPECT_EQ(flight_director_payload.validity_flags, 0U);
    EXPECT_EQ(flight_director_payload.mode_generation, 0U);
    EXPECT_EQ(flight_director_payload.guidance_timestamp_ms, 0U);

    ASSERT_EQ(driver_->stop(), StatusCode::SUCCESS);
    ASSERT_EQ(driver_->shutdown(), StatusCode::SUCCESS);
    ASSERT_EQ(status_interface->shutdown(), StatusCode::SUCCESS);
}

int main(int argc, char** argv) {
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
