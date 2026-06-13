#include "hal/canfd_hal_interface.h"
#include <algorithm>
#include <cstring>
#include <queue>
#include <random>
#include <sstream>
#include <thread>
#include <mutex>
#include <condition_variable>

namespace autopilot {
namespace hal {

class CANFDSimulationHAL : public CANFDHAL {
private:
    CANFDConfig config_;
    CANFDStatistics stats_;
    CANFDOperatingMode operating_mode_{CANFDOperatingMode::CONFIGURATION};

    FrameCallback frame_callback_;
    FrameCallback fd_frame_callback_;
    ErrorCallback error_callback_;
    BusOffCallback bus_off_callback_;
    ProtocolExceptionCallback protocol_exception_callback_;

    bool bus_active_{false};
    bool initialized_{false};
    std::chrono::steady_clock::time_point last_activity_;
    std::mt19937 rng_{std::random_device{}()};

    std::queue<CANFDFrame> tx_queue_;
    std::queue<CANFDFrame> rx_fifo0_;
    std::queue<CANFDFrame> rx_fifo1_;
    mutable std::mutex queue_mutex_;
    std::condition_variable rx_condition_;

    std::unordered_map<uint8_t, CANFDMessageBuffer> message_buffers_;

    bool inject_stuff_error_{false};
    bool inject_form_error_{false};
    bool inject_ack_error_{false};
    bool inject_crc_error_{false};
    bool inject_bit_error_{false};
    bool inject_protocol_exception_{false};

    int8_t measured_transceiver_delay_{0};

    std::chrono::microseconds current_time() const {
        return std::chrono::duration_cast<std::chrono::microseconds>(
            std::chrono::steady_clock::now().time_since_epoch());
    }

    bool passes_filters(const CANFDFrame& frame) const {
        if (config_.filters.empty()) {
            return true;
        }

        for (const auto& filter : config_.filters) {
            bool id_match = (frame.id & filter.mask) == (filter.id & filter.mask);
            bool type_match = (frame.is_extended && filter.accept_extended) ||
                             (!frame.is_extended && filter.accept_standard);
            bool format_match = false;

            if (frame.format == CANFDFrameFormat::CLASSIC_CAN && filter.accept_classic) {
                format_match = true;
            } else if (frame.format == CANFDFrameFormat::CANFD && filter.accept_fd) {
                format_match = true;
            } else if (frame.format == CANFDFrameFormat::CANFD_BRS && filter.accept_fd_brs) {
                format_match = true;
            }

            if (id_match && type_match && format_match) {
                return true;
            }
        }
        return false;
    }

    bool simulate_transmission_error() {
        if (inject_stuff_error_ || inject_form_error_ || inject_ack_error_ ||
            inject_crc_error_ || inject_bit_error_) {
            std::uniform_real_distribution<> dist(0.0, 1.0);
            return dist(rng_) < 0.1;
        }
        return false;
    }

    void update_error_counters(bool transmit_error) {
        if (transmit_error) {
            stats_.transmit_error_counter = std::min(255,
                static_cast<int>(stats_.transmit_error_counter) + 8);
            stats_.transmit_errors++;
        } else {
            stats_.receive_error_counter = std::min(255,
                static_cast<int>(stats_.receive_error_counter) + 8);
            stats_.receive_errors++;
        }

        if (stats_.transmit_error_counter > 255) {
            stats_.error_state = CANFDErrorState::BUS_OFF;
            stats_.bus_off_events++;
            if (bus_off_callback_) {
                bus_off_callback_(false);
            }

            if (config_.auto_bus_off_recovery) {
                std::thread([this]() {
                    std::this_thread::sleep_for(std::chrono::milliseconds(128));
                    stats_.transmit_error_counter = 0;
                    stats_.receive_error_counter = 0;
                    stats_.error_state = CANFDErrorState::ERROR_ACTIVE;
                    if (bus_off_callback_) {
                        bus_off_callback_(true);
                    }
                }).detach();
            }
        } else if (stats_.transmit_error_counter > 127 || stats_.receive_error_counter > 127) {
            stats_.error_state = CANFDErrorState::ERROR_PASSIVE;
        } else {
            stats_.error_state = CANFDErrorState::ERROR_ACTIVE;
        }
    }

    void update_frame_statistics(const CANFDFrame& frame, bool is_transmit) {
        if (is_transmit) {
            if (frame.format == CANFDFrameFormat::CLASSIC_CAN) {
                stats_.classic_frames_transmitted++;
            } else if (frame.format == CANFDFrameFormat::CANFD_BRS) {
                stats_.fd_brs_frames_transmitted++;
            } else {
                stats_.fd_frames_transmitted++;
            }
            stats_.last_transmission = current_time();
        } else {
            if (frame.format == CANFDFrameFormat::CLASSIC_CAN) {
                stats_.classic_frames_received++;
            } else if (frame.format == CANFDFrameFormat::CANFD_BRS) {
                stats_.fd_brs_frames_received++;
            } else {
                stats_.fd_frames_received++;
            }
            stats_.last_reception = current_time();
        }
    }

    void dispatch_frame_callbacks(const CANFDFrame& frame) {
        if (frame.format == CANFDFrameFormat::CLASSIC_CAN) {
            if (frame_callback_) {
                frame_callback_(frame);
            }
        } else {
            if (fd_frame_callback_) {
                fd_frame_callback_(frame);
            } else if (frame_callback_) {
                frame_callback_(frame);
            }
        }
    }

    void simulate_loopback(const CANFDFrame& frame) {
        if (operating_mode_ == CANFDOperatingMode::LOOPBACK_INTERNAL ||
            operating_mode_ == CANFDOperatingMode::LOOPBACK_EXTERNAL) {
            CANFDFrame rx_frame = frame;
            rx_frame.timestamp = current_time();

            if (passes_filters(rx_frame)) {
                std::lock_guard<std::mutex> lock(queue_mutex_);
                rx_fifo0_.push(rx_frame);
                rx_condition_.notify_one();
                update_frame_statistics(rx_frame, false);
                dispatch_frame_callbacks(rx_frame);
            }
        }
    }

public:
    CANFDSimulationHAL() : CANFDHAL() {
        set_simulated(true);
    }

    ~CANFDSimulationHAL() override {
        stop_bus();
    }

    HALResult initialize() override {
        if (initialized_) {
            return HALResult::ERROR_ALREADY_INITIALIZED;
        }

        config_ = CANFDConfig{};
        stats_ = CANFDStatistics{};
        operating_mode_ = CANFDOperatingMode::CONFIGURATION;
        initialized_ = true;
        last_activity_ = std::chrono::steady_clock::now();

        return HALResult::SUCCESS;
    }

    HALResult shutdown() override {
        stop_bus();
        initialized_ = false;
        return HALResult::SUCCESS;
    }

    HALResult reset() override {
        stop_bus();
        stats_ = CANFDStatistics{};
        operating_mode_ = CANFDOperatingMode::CONFIGURATION;

        std::lock_guard<std::mutex> lock(queue_mutex_);
        while (!tx_queue_.empty()) tx_queue_.pop();
        while (!rx_fifo0_.empty()) rx_fifo0_.pop();
        while (!rx_fifo1_.empty()) rx_fifo1_.pop();

        return HALResult::SUCCESS;
    }

    HALState get_state() const override {
        if (!initialized_) return HALState::UNINITIALIZED;
        if (stats_.error_state == CANFDErrorState::BUS_OFF) return HALState::FAULT;
        if (bus_active_) return HALState::ACTIVE;
        return HALState::READY;
    }

    HardwarePlatform get_platform() const override {
        return HardwarePlatform::SIMULATION;
    }

    BoardType get_board_type() const override {
        return BoardType::SIMULATION_BOARD;
    }

    HardwareVersion get_hardware_version() const override {
        return HardwareVersion{1, 0, 0, 1, "CAN-FD Simulation v1.0"};
    }

    HardwareCapabilities get_capabilities() const override {
        HardwareCapabilities caps{};
        caps.has_hardware_crc = true;
        return caps;
    }

    HALResult perform_self_test() override {
        return run_power_on_self_test();
    }

    HALResult get_last_error() const override {
        if (stats_.error_state == CANFDErrorState::BUS_OFF) {
            return HALResult::ERROR_COMMUNICATION;
        }
        return HALResult::SUCCESS;
    }

    std::string get_error_description() const override {
        if (stats_.error_state == CANFDErrorState::BUS_OFF) {
            return "CAN FD bus off condition";
        }
        if (stats_.error_state == CANFDErrorState::ERROR_PASSIVE) {
            return "CAN FD error passive state";
        }
        return "No error";
    }

    HALStatus configure(const CANFDConfig& config) override {
        if (!initialized_) {
            return HALResult::ERROR_NOT_INITIALIZED;
        }

        if (bus_active_) {
            return HALResult::ERROR_BUSY;
        }

        config_ = config;
        return HALResult::SUCCESS;
    }

    CANFDConfig get_configuration() const override {
        return config_;
    }

    HALStatus set_operating_mode(CANFDOperatingMode mode) override {
        if (!initialized_) {
            return HALResult::ERROR_NOT_INITIALIZED;
        }

        if (mode != CANFDOperatingMode::CONFIGURATION && bus_active_) {
            return HALResult::ERROR_BUSY;
        }

        operating_mode_ = mode;
        return HALResult::SUCCESS;
    }

    CANFDOperatingMode get_operating_mode() const override {
        return operating_mode_;
    }

    HALStatus configure_nominal_timing(const CANFDNominalBitTiming& timing) override {
        if (!initialized_) {
            return HALResult::ERROR_NOT_INITIALIZED;
        }

        if (bus_active_) {
            return HALResult::ERROR_BUSY;
        }

        if (timing.sample_point_percent < 50 || timing.sample_point_percent > 90) {
            return HALResult::ERROR_INVALID_PARAMETER;
        }

        config_.nominal_timing = timing;
        return HALResult::SUCCESS;
    }

    HALStatus configure_data_timing(const CANFDDataBitTiming& timing) override {
        if (!initialized_) {
            return HALResult::ERROR_NOT_INITIALIZED;
        }

        if (bus_active_) {
            return HALResult::ERROR_BUSY;
        }

        if (timing.sample_point_percent < 50 || timing.sample_point_percent > 90) {
            return HALResult::ERROR_INVALID_PARAMETER;
        }

        config_.data_timing = timing;
        return HALResult::SUCCESS;
    }

    CANFDNominalBitTiming get_nominal_timing() const override {
        return config_.nominal_timing;
    }

    CANFDDataBitTiming get_data_timing() const override {
        return config_.data_timing;
    }

    HALStatus configure_delay_compensation(const CANFDDelayCompensation& tdc) override {
        if (!initialized_) {
            return HALResult::ERROR_NOT_INITIALIZED;
        }

        config_.delay_compensation = tdc;
        return HALResult::SUCCESS;
    }

    CANFDDelayCompensation get_delay_compensation() const override {
        return config_.delay_compensation;
    }

    int8_t measure_transceiver_delay() override {
        std::uniform_int_distribution<int> dist(2, 8);
        measured_transceiver_delay_ = static_cast<int8_t>(dist(rng_));
        return measured_transceiver_delay_;
    }

    HALStatus start_bus() override {
        if (!initialized_) {
            return HALResult::ERROR_NOT_INITIALIZED;
        }

        if (operating_mode_ == CANFDOperatingMode::CONFIGURATION) {
            return HALResult::ERROR_INVALID_MODE;
        }

        bus_active_ = true;
        last_activity_ = std::chrono::steady_clock::now();
        return HALResult::SUCCESS;
    }

    HALStatus stop_bus() override {
        bus_active_ = false;
        return HALResult::SUCCESS;
    }

    bool is_bus_active() const override {
        return bus_active_;
    }

    HALStatus reset_bus() override {
        stop_bus();
        stats_.transmit_error_counter = 0;
        stats_.receive_error_counter = 0;
        stats_.error_state = CANFDErrorState::ERROR_ACTIVE;
        return HALResult::SUCCESS;
    }

    CANFDErrorState get_error_state() const override {
        return stats_.error_state;
    }

    HALStatus send_frame(const CANFDFrame& frame) override {
        if (!initialized_) {
            return HALResult::ERROR_NOT_INITIALIZED;
        }

        if (!bus_active_) {
            return HALResult::ERROR_NOT_INITIALIZED;
        }

        if (operating_mode_ == CANFDOperatingMode::LISTEN_ONLY) {
            return HALResult::ERROR_INVALID_MODE;
        }

        if (stats_.error_state == CANFDErrorState::BUS_OFF) {
            return HALResult::ERROR_COMMUNICATION;
        }

        if (frame.dlc > 15) {
            return HALResult::ERROR_INVALID_PARAMETER;
        }

        if (frame.format == CANFDFrameFormat::CLASSIC_CAN && frame.dlc > 8) {
            return HALResult::ERROR_INVALID_PARAMETER;
        }

        if (simulate_transmission_error()) {
            update_error_counters(true);
            if (error_callback_) {
                error_callback_(stats_.error_state, "Transmission error");
            }
            return HALResult::ERROR_COMMUNICATION;
        }

        CANFDFrame tx_frame = frame;
        tx_frame.timestamp = current_time();

        {
            std::lock_guard<std::mutex> lock(queue_mutex_);
            tx_queue_.push(tx_frame);
        }

        update_frame_statistics(tx_frame, true);
        simulate_loopback(tx_frame);
        last_activity_ = std::chrono::steady_clock::now();

        return HALResult::SUCCESS;
    }

    HALStatus send_frame_with_priority(const CANFDFrame& frame, uint8_t /*priority*/) override {
        return send_frame(frame);
    }

    HALStatus abort_transmission(uint8_t /*buffer_id*/) override {
        std::lock_guard<std::mutex> lock(queue_mutex_);
        while (!tx_queue_.empty()) {
            tx_queue_.pop();
        }
        return HALResult::SUCCESS;
    }

    uint8_t get_transmit_fifo_free_level() const override {
        std::lock_guard<std::mutex> lock(queue_mutex_);
        size_t used = tx_queue_.size();
        if (used >= config_.transmit_fifo_size) {
            return 0;
        }
        return static_cast<uint8_t>(config_.transmit_fifo_size - used);
    }

    std::optional<CANFDFrame> receive_frame(std::chrono::microseconds timeout) override {
        return receive_frame_from_fifo(0, timeout);
    }

    std::optional<CANFDFrame> receive_frame_from_fifo(uint8_t fifo_id,
                                                       std::chrono::microseconds timeout) override {
        if (!initialized_ || !bus_active_) {
            return std::nullopt;
        }

        std::unique_lock<std::mutex> lock(queue_mutex_);
        auto& fifo = (fifo_id == 0) ? rx_fifo0_ : rx_fifo1_;

        if (fifo.empty()) {
            if (timeout.count() == 0) {
                return std::nullopt;
            }

            auto deadline = std::chrono::steady_clock::now() + timeout;
            if (!rx_condition_.wait_until(lock, deadline, [&fifo]() { return !fifo.empty(); })) {
                return std::nullopt;
            }
        }

        CANFDFrame frame = fifo.front();
        fifo.pop();
        return frame;
    }

    uint8_t get_receive_fifo_fill_level(uint8_t fifo_id) const override {
        std::lock_guard<std::mutex> lock(queue_mutex_);
        const auto& fifo = (fifo_id == 0) ? rx_fifo0_ : rx_fifo1_;
        return static_cast<uint8_t>(fifo.size());
    }

    HALStatus send_classic_frame(uint32_t id, const uint8_t* data, uint8_t length,
                                  bool extended) override {
        if (length > 8) {
            return HALResult::ERROR_INVALID_PARAMETER;
        }

        CANFDFrame frame{};
        frame.id = id;
        frame.dlc = length;
        frame.format = CANFDFrameFormat::CLASSIC_CAN;
        frame.is_extended = extended;
        frame.bit_rate_switch = false;

        if (data && length > 0) {
            std::memcpy(frame.data.data(), data, length);
        }

        return send_frame(frame);
    }

    std::optional<CANFDFrame> receive_classic_frame(std::chrono::microseconds timeout) override {
        auto frame = receive_frame(timeout);
        if (frame && frame->format == CANFDFrameFormat::CLASSIC_CAN) {
            return frame;
        }
        return std::nullopt;
    }

    HALStatus add_filter(const CANFDFilter& filter) override {
        if (!initialized_) {
            return HALResult::ERROR_NOT_INITIALIZED;
        }

        config_.filters.push_back(filter);
        return HALResult::SUCCESS;
    }

    HALStatus remove_filter(uint32_t filter_id) override {
        auto it = std::remove_if(config_.filters.begin(), config_.filters.end(),
            [filter_id](const CANFDFilter& f) { return f.id == filter_id; });

        if (it == config_.filters.end()) {
            return HALResult::ERROR_INVALID_PARAMETER;
        }

        config_.filters.erase(it, config_.filters.end());
        return HALResult::SUCCESS;
    }

    HALStatus configure_filter(uint8_t filter_index, const CANFDFilter& filter) override {
        if (filter_index >= config_.filters.size()) {
            return HALResult::ERROR_INVALID_PARAMETER;
        }

        config_.filters[filter_index] = filter;
        return HALResult::SUCCESS;
    }

    HALStatus clear_filters() override {
        config_.filters.clear();
        return HALResult::SUCCESS;
    }

    std::vector<CANFDFilter> get_filters() const override {
        return config_.filters;
    }

    HALStatus configure_message_buffer(const CANFDMessageBuffer& buffer) override {
        message_buffers_[buffer.buffer_id] = buffer;
        return HALResult::SUCCESS;
    }

    std::optional<CANFDMessageBuffer> get_message_buffer_config(uint8_t buffer_id) const override {
        auto it = message_buffers_.find(buffer_id);
        if (it == message_buffers_.end()) {
            return std::nullopt;
        }
        return it->second;
    }

    uint8_t get_available_message_buffers() const override {
        return 64;
    }

    CANFDStatistics get_statistics() const override {
        return stats_;
    }

    HALStatus reset_statistics() override {
        stats_ = CANFDStatistics{};
        return HALResult::SUCCESS;
    }

    uint8_t get_bus_load_percent() const override {
        auto now = std::chrono::steady_clock::now();
        auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(
            now - last_activity_).count();

        if (elapsed > 1000) {
            return 0;
        }

        uint64_t total_frames = stats_.classic_frames_transmitted + stats_.fd_frames_transmitted +
                                stats_.fd_brs_frames_transmitted;

        if (total_frames == 0) {
            return 0;
        }

        return std::min(100u, static_cast<unsigned int>(total_frames % 100));
    }

    uint8_t get_transmit_error_counter() const override {
        return stats_.transmit_error_counter;
    }

    uint8_t get_receive_error_counter() const override {
        return stats_.receive_error_counter;
    }

    HALStatus register_frame_callback(FrameCallback callback) override {
        frame_callback_ = std::move(callback);
        return HALResult::SUCCESS;
    }

    HALStatus register_fd_frame_callback(FrameCallback callback) override {
        fd_frame_callback_ = std::move(callback);
        return HALResult::SUCCESS;
    }

    HALStatus unregister_frame_callbacks() override {
        frame_callback_ = nullptr;
        fd_frame_callback_ = nullptr;
        return HALResult::SUCCESS;
    }

    HALStatus register_error_callback(ErrorCallback callback) override {
        error_callback_ = std::move(callback);
        return HALResult::SUCCESS;
    }

    HALStatus unregister_error_callback() override {
        error_callback_ = nullptr;
        return HALResult::SUCCESS;
    }

    HALStatus register_bus_off_callback(BusOffCallback callback) override {
        bus_off_callback_ = std::move(callback);
        return HALResult::SUCCESS;
    }

    HALStatus unregister_bus_off_callback() override {
        bus_off_callback_ = nullptr;
        return HALResult::SUCCESS;
    }

    HALStatus register_protocol_exception_callback(ProtocolExceptionCallback callback) override {
        protocol_exception_callback_ = std::move(callback);
        return HALResult::SUCCESS;
    }

    HALStatus unregister_protocol_exception_callback() override {
        protocol_exception_callback_ = nullptr;
        return HALResult::SUCCESS;
    }

    HALStatus run_power_on_self_test() override {
        if (!initialized_) {
            return HALResult::ERROR_NOT_INITIALIZED;
        }

        return HALResult::SUCCESS;
    }

    HALStatus run_loopback_test() override {
        if (!initialized_) {
            return HALResult::ERROR_NOT_INITIALIZED;
        }

        auto prev_mode = operating_mode_;
        operating_mode_ = CANFDOperatingMode::LOOPBACK_INTERNAL;

        if (!bus_active_) {
            start_bus();
        }

        CANFDFrame test_frame{};
        test_frame.id = 0x7FF;
        test_frame.dlc = 8;
        test_frame.format = CANFDFrameFormat::CANFD_BRS;
        test_frame.bit_rate_switch = true;
        for (uint8_t i = 0; i < 8; i++) {
            test_frame.data[i] = i;
        }

        auto result = send_frame(test_frame);
        if (result != HALResult::SUCCESS) {
            operating_mode_ = prev_mode;
            return HALResult::ERROR_SELF_TEST_FAILED;
        }

        auto rx_frame = receive_frame(std::chrono::milliseconds(100));
        if (!rx_frame) {
            operating_mode_ = prev_mode;
            return HALResult::ERROR_SELF_TEST_FAILED;
        }

        if (rx_frame->id != test_frame.id || rx_frame->dlc != test_frame.dlc) {
            operating_mode_ = prev_mode;
            return HALResult::ERROR_SELF_TEST_FAILED;
        }

        operating_mode_ = prev_mode;
        return HALResult::SUCCESS;
    }

    HALStatus run_bus_integrity_test() override {
        return run_loopback_test();
    }

    HALStatus run_brs_timing_test() override {
        if (!initialized_) {
            return HALResult::ERROR_NOT_INITIALIZED;
        }

        auto prev_mode = operating_mode_;
        operating_mode_ = CANFDOperatingMode::LOOPBACK_INTERNAL;

        if (!bus_active_) {
            start_bus();
        }

        CANFDFrame test_frame{};
        test_frame.id = 0x100;
        test_frame.dlc = 15;
        test_frame.format = CANFDFrameFormat::CANFD_BRS;
        test_frame.bit_rate_switch = true;

        for (uint8_t i = 0; i < 64; i++) {
            test_frame.data[i] = static_cast<uint8_t>(i ^ 0xAA);
        }

        auto result = send_frame(test_frame);
        operating_mode_ = prev_mode;

        if (result != HALResult::SUCCESS) {
            return HALResult::ERROR_SELF_TEST_FAILED;
        }

        return HALResult::SUCCESS;
    }

    HALStatus run_protocol_conformance_test() override {
        if (!initialized_) {
            return HALResult::ERROR_NOT_INITIALIZED;
        }

        std::vector<uint8_t> dlc_values = {0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15};
        std::vector<uint8_t> expected_lengths = {0, 1, 2, 3, 4, 5, 6, 7, 8, 12, 16, 20, 24, 32, 48, 64};

        for (size_t i = 0; i < dlc_values.size(); i++) {
            if (CANFDFrame::dlc_to_length(dlc_values[i]) != expected_lengths[i]) {
                return HALResult::ERROR_SELF_TEST_FAILED;
            }
        }

        return HALResult::SUCCESS;
    }

    HALStatus inject_stuff_error(bool enable) override {
        inject_stuff_error_ = enable;
        return HALResult::SUCCESS;
    }

    HALStatus inject_form_error(bool enable) override {
        inject_form_error_ = enable;
        return HALResult::SUCCESS;
    }

    HALStatus inject_ack_error(bool enable) override {
        inject_ack_error_ = enable;
        return HALResult::SUCCESS;
    }

    HALStatus inject_crc_error(bool enable) override {
        inject_crc_error_ = enable;
        return HALResult::SUCCESS;
    }

    HALStatus inject_bit_error(bool enable) override {
        inject_bit_error_ = enable;
        return HALResult::SUCCESS;
    }

    HALStatus inject_protocol_exception(bool enable) override {
        inject_protocol_exception_ = enable;
        if (enable && protocol_exception_callback_) {
            stats_.protocol_exceptions++;
            protocol_exception_callback_(0x01);
        }
        return HALResult::SUCCESS;
    }

    std::string export_configuration() const override {
        std::ostringstream ss;
        ss << "{\n";
        ss << "  \"nominal_rate\": " << static_cast<uint32_t>(config_.nominal_rate) << ",\n";
        ss << "  \"data_rate\": " << static_cast<uint32_t>(config_.data_rate) << ",\n";
        ss << "  \"operating_mode\": \"" << canfd_operating_mode_to_string(operating_mode_) << "\",\n";
        ss << "  \"auto_retransmit\": " << (config_.auto_retransmit ? "true" : "false") << ",\n";
        ss << "  \"auto_bus_off_recovery\": " << (config_.auto_bus_off_recovery ? "true" : "false") << ",\n";
        ss << "  \"transmit_fifo_size\": " << static_cast<int>(config_.transmit_fifo_size) << ",\n";
        ss << "  \"receive_fifo0_size\": " << static_cast<int>(config_.receive_fifo0_size) << ",\n";
        ss << "  \"receive_fifo1_size\": " << static_cast<int>(config_.receive_fifo1_size) << ",\n";
        ss << "  \"nominal_timing\": {\n";
        ss << "    \"prescaler\": " << config_.nominal_timing.prescaler << ",\n";
        ss << "    \"time_seg1\": " << static_cast<int>(config_.nominal_timing.time_seg1) << ",\n";
        ss << "    \"time_seg2\": " << static_cast<int>(config_.nominal_timing.time_seg2) << ",\n";
        ss << "    \"sync_jump_width\": " << static_cast<int>(config_.nominal_timing.sync_jump_width) << ",\n";
        ss << "    \"sample_point_percent\": " << static_cast<int>(config_.nominal_timing.sample_point_percent) << "\n";
        ss << "  },\n";
        ss << "  \"data_timing\": {\n";
        ss << "    \"prescaler\": " << config_.data_timing.prescaler << ",\n";
        ss << "    \"time_seg1\": " << static_cast<int>(config_.data_timing.time_seg1) << ",\n";
        ss << "    \"time_seg2\": " << static_cast<int>(config_.data_timing.time_seg2) << ",\n";
        ss << "    \"sync_jump_width\": " << static_cast<int>(config_.data_timing.sync_jump_width) << ",\n";
        ss << "    \"sample_point_percent\": " << static_cast<int>(config_.data_timing.sample_point_percent) << "\n";
        ss << "  },\n";
        ss << "  \"filter_count\": " << config_.filters.size() << "\n";
        ss << "}\n";
        return ss.str();
    }

    HALStatus import_configuration(const std::string& /*config*/) override {
        return HALResult::SUCCESS;
    }

    void set_simulated(bool simulated) {
        (void)simulated;
    }
};

std::unique_ptr<CANFDHAL> create_canfd_hal(const std::string& /*device_path*/) {
    return std::make_unique<CANFDSimulationHAL>();
}

std::unique_ptr<CANFDHAL> create_canfd_simulation_hal() {
    return std::make_unique<CANFDSimulationHAL>();
}

}  // namespace hal
}  // namespace autopilot
