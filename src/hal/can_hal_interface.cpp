#include "hal/can_hal_interface.h"
#include <algorithm>
#include <cstring>
#include <queue>
#include <random>
#include <thread>

namespace autopilot {
namespace hal {

class CANSimulationHAL : public CANHAL {
private:
    CANConfig config_;
    CANStatistics stats_;
    FrameCallback frame_callback_;
    ErrorCallback error_callback_;
    CANopenEventCallback canopen_event_callback_;
    
    // Bus state
    bool bus_active_{false};
    std::chrono::steady_clock::time_point last_activity_;
    std::mt19937 rng_{std::random_device{}()};
    
    // CANopen state
    uint8_t node_id_{0};
    CANopenNodeState canopen_state_{CANopenNodeState::DISCONNECTED};
    std::unordered_map<uint32_t, CANopenODEntry> object_dictionary_;
    std::unordered_map<uint8_t, CANopenPDO> tpdo_config_;
    std::unordered_map<uint8_t, CANopenPDO> rpdo_config_;
    uint16_t heartbeat_period_ms_{0};
    std::thread heartbeat_thread_;
    bool heartbeat_active_{false};
    
    // Frame queues
    std::queue<CANFrame> tx_queue_;
    std::queue<CANFrame> rx_queue_;
    mutable std::mutex queue_mutex_;
    
    // Error injection
    bool inject_bus_error_{false};
    bool inject_stuff_error_{false};
    bool inject_crc_error_{false};
    bool inject_ack_error_{false};
    
    // Helper functions
    bool passes_filters(const CANFrame& frame) const {
        if (config_.filters.empty()) {
            return true;  // No filters = accept all
        }
        
        for (const auto& filter : config_.filters) {
            bool id_match = (frame.id & filter.mask) == (filter.id & filter.mask);
            bool type_match = (frame.is_extended && filter.accept_extended) ||
                             (!frame.is_extended && filter.accept_standard);
            
            if (id_match && type_match) {
                return true;
            }
        }
        return false;
    }
    
    bool simulate_transmission_error() {
        if (inject_bus_error_ || inject_stuff_error_ || 
            inject_crc_error_ || inject_ack_error_) {
            std::uniform_real_distribution<> dist(0.0, 1.0);
            return dist(rng_) < 0.1;  // 10% error rate
        }
        return false;
    }
    
    void update_error_counters(bool transmit_error) {
        if (transmit_error) {
            stats_.transmit_error_counter = std::min(255u, 
                stats_.transmit_error_counter + 8u);
            stats_.transmit_errors++;
        } else {
            stats_.receive_error_counter = std::min(255u,
                stats_.receive_error_counter + 8u);
            stats_.receive_errors++;
        }
        
        // Update error states
        stats_.error_warning = (stats_.transmit_error_counter > 96) ||
                              (stats_.receive_error_counter > 96);
        stats_.error_passive = (stats_.transmit_error_counter > 127) ||
                              (stats_.receive_error_counter > 127);
        stats_.bus_off = (stats_.transmit_error_counter > 255);
        
        if (stats_.bus_off && config_.auto_bus_off_recovery) {
            // Auto recovery after delay
            std::thread([this]() {
                std::this_thread::sleep_for(std::chrono::milliseconds(100));
                stats_.transmit_error_counter = 0;
                stats_.receive_error_counter = 0;
                stats_.bus_off = false;
            }).detach();
        }
    }
    
    std::chrono::microseconds current_time() const {
        return std::chrono::duration_cast<std::chrono::microseconds>(
            std::chrono::steady_clock::now().time_since_epoch());
    }
    
    void init_default_object_dictionary() {
        // Device type
        CANopenODEntry device_type;
        device_type.index = 0x1000;
        device_type.subindex = 0;
        device_type.name = "Device Type";
        device_type.data_type = 0x07;  // UNSIGNED32
        device_type.access_type = 0x07;  // RO
        device_type.default_value = {0x00, 0x00, 0x00, 0x00};
        device_type.current_value = device_type.default_value;
        object_dictionary_[0x10000000] = device_type;
        
        // Error register
        CANopenODEntry error_reg;
        error_reg.index = 0x1001;
        error_reg.subindex = 0;
        error_reg.name = "Error Register";
        error_reg.data_type = 0x05;  // UNSIGNED8
        error_reg.access_type = 0x07;  // RO
        error_reg.default_value = {0x00};
        error_reg.current_value = error_reg.default_value;
        object_dictionary_[0x10010000] = error_reg;
        
        // Manufacturer status register
        CANopenODEntry status_reg;
        status_reg.index = 0x1002;
        status_reg.subindex = 0;
        status_reg.name = "Manufacturer Status Register";
        status_reg.data_type = 0x07;  // UNSIGNED32
        status_reg.access_type = 0x07;  // RO
        status_reg.default_value = {0x00, 0x00, 0x00, 0x00};
        status_reg.current_value = status_reg.default_value;
        object_dictionary_[0x10020000] = status_reg;
    }
    
    void heartbeat_thread_func() {
        while (heartbeat_active_ && heartbeat_period_ms_ > 0) {
            if (bus_active_ && canopen_state_ == CANopenNodeState::OPERATIONAL) {
                // Send heartbeat message
                CANFrame heartbeat;
                heartbeat.id = 0x700 + node_id_;
                heartbeat.dlc = 1;
                heartbeat.data[0] = static_cast<uint8_t>(canopen_state_);
                heartbeat.timestamp = current_time();
                
                {
                    std::lock_guard<std::mutex> lock(queue_mutex_);
                    tx_queue_.push(heartbeat);
                }
            }
            
            std::this_thread::sleep_for(
                std::chrono::milliseconds(heartbeat_period_ms_));
        }
    }

public:
    CANSimulationHAL() : CANHAL() {
        set_simulated(true);
        init_default_object_dictionary();
    }
    
    ~CANSimulationHAL() override {
        stop_bus();
        if (heartbeat_thread_.joinable()) {
            heartbeat_active_ = false;
            heartbeat_thread_.join();
        }
    }
    
    HALStatus initialize() override {
        set_initialized(true);
        last_activity_ = std::chrono::steady_clock::now();
        return HALStatus{HALStatusCode::SUCCESS, "CAN HAL initialized"};
    }
    
    HALStatus deinitialize() override {
        stop_bus();
        set_initialized(false);
        return HALStatus{HALStatusCode::SUCCESS, "CAN HAL deinitialized"};
    }
    
    HALStatus configure(const CANConfig& config) override {
        if (!is_initialized()) {
            return HALStatus{HALStatusCode::NOT_INITIALIZED, 
                           "HAL not initialized"};
        }
        
        if (bus_active_) {
            return HALStatus{HALStatusCode::INVALID_STATE, 
                           "Cannot configure while bus is active"};
        }
        
        config_ = config;
        return HALStatus{HALStatusCode::SUCCESS, "Configuration updated"};
    }
    
    CANConfig get_configuration() const override {
        return config_;
    }
    
    HALStatus start_bus() override {
        if (bus_active_) {
            return HALStatus{HALStatusCode::INVALID_STATE, "Bus already active"};
        }
        
        bus_active_ = true;
        stats_ = CANStatistics{};  // Reset statistics
        last_activity_ = std::chrono::steady_clock::now();
        
        return HALStatus{HALStatusCode::SUCCESS, "CAN bus started"};
    }
    
    HALStatus stop_bus() override {
        bus_active_ = false;
        
        // Clear queues
        {
            std::lock_guard<std::mutex> lock(queue_mutex_);
            while (!tx_queue_.empty()) tx_queue_.pop();
            while (!rx_queue_.empty()) rx_queue_.pop();
        }
        
        return HALStatus{HALStatusCode::SUCCESS, "CAN bus stopped"};
    }
    
    bool is_bus_active() const override {
        return bus_active_ && !stats_.bus_off;
    }
    
    HALStatus reset_bus() override {
        stop_bus();
        stats_ = CANStatistics{};
        return start_bus();
    }
    
    HALStatus send_frame(const CANFrame& frame) override {
        if (!bus_active_) {
            return HALStatus{HALStatusCode::NOT_READY, "Bus not active"};
        }
        
        if (stats_.bus_off) {
            return HALStatus{HALStatusCode::INVALID_STATE, "Bus is in bus-off state"};
        }
        
        if (frame.dlc > 8) {
            return HALStatus{HALStatusCode::INVALID_PARAMETER, "DLC exceeds 8 bytes"};
        }
        
        // Check for transmission errors
        if (simulate_transmission_error()) {
            update_error_counters(true);
            
            if (inject_ack_error_) {
                stats_.transmit_errors++;
                if (error_callback_) {
                    error_callback_("ACK error on frame transmission");
                }
            }
            
            if (config_.auto_retransmit) {
                // Retry after delay
                std::this_thread::sleep_for(std::chrono::microseconds(100));
            } else {
                return HALStatus{HALStatusCode::COMMUNICATION_ERROR, 
                               "Transmission error"};
            }
        }
        
        // Simulate arbitration (random delay based on ID priority)
        if (!config_.silent_mode) {
            uint32_t priority_delay = (frame.id & 0x7FF) / 100;
            std::this_thread::sleep_for(std::chrono::microseconds(priority_delay));
        }
        
        // Add to transmit queue
        {
            std::lock_guard<std::mutex> lock(queue_mutex_);
            tx_queue_.push(frame);
            
            // In loopback mode, also add to receive queue
            if (config_.loopback_mode && passes_filters(frame)) {
                rx_queue_.push(frame);
            }
        }
        
        // Update statistics
        stats_.frames_transmitted++;
        last_activity_ = std::chrono::steady_clock::now();
        
        // Trigger callback
        if (frame_callback_) {
            frame_callback_(frame);
        }
        
        return HALStatus{HALStatusCode::SUCCESS, "Frame sent"};
    }
    
    std::optional<CANFrame> receive_frame(
        std::chrono::microseconds timeout) override {
        auto start = std::chrono::steady_clock::now();
        
        while (std::chrono::steady_clock::now() - start < timeout) {
            {
                std::lock_guard<std::mutex> lock(queue_mutex_);
                if (!rx_queue_.empty()) {
                    auto frame = rx_queue_.front();
                    rx_queue_.pop();
                    stats_.frames_received++;
                    return frame;
                }
            }
            
            std::this_thread::sleep_for(std::chrono::microseconds(10));
        }
        
        return std::nullopt;
    }
    
    HALStatus send_remote_request(uint32_t id, bool extended) override {
        CANFrame rtr_frame;
        rtr_frame.id = id;
        rtr_frame.dlc = 0;
        rtr_frame.type = CANFrameType::REMOTE;
        rtr_frame.is_extended = extended;
        rtr_frame.is_remote = true;
        rtr_frame.timestamp = current_time();
        
        return send_frame(rtr_frame);
    }
    
    HALStatus add_filter(const CANFilter& filter) override {
        config_.filters.push_back(filter);
        return HALStatus{HALStatusCode::SUCCESS, "Filter added"};
    }
    
    HALStatus remove_filter(uint32_t filter_id) override {
        auto it = std::remove_if(config_.filters.begin(), config_.filters.end(),
            [filter_id](const CANFilter& f) { return f.id == filter_id; });
        
        if (it != config_.filters.end()) {
            config_.filters.erase(it, config_.filters.end());
            return HALStatus{HALStatusCode::SUCCESS, "Filter removed"};
        }
        
        return HALStatus{HALStatusCode::NOT_FOUND, "Filter not found"};
    }
    
    HALStatus clear_filters() override {
        config_.filters.clear();
        return HALStatus{HALStatusCode::SUCCESS, "All filters cleared"};
    }
    
    HALStatus canopen_init(uint8_t node_id) override {
        if (!bus_active_) {
            return HALStatus{HALStatusCode::NOT_READY, "Bus not active"};
        }
        
        if (node_id == 0 || node_id > 127) {
            return HALStatus{HALStatusCode::INVALID_PARAMETER, 
                           "Invalid node ID (must be 1-127)"};
        }
        
        node_id_ = node_id;
        canopen_state_ = CANopenNodeState::PRE_OPERATIONAL;
        
        // Send boot-up message
        CANFrame bootup;
        bootup.id = 0x700 + node_id_;
        bootup.dlc = 1;
        bootup.data[0] = 0x00;  // Boot-up
        bootup.timestamp = current_time();
        
        send_frame(bootup);
        
        if (canopen_event_callback_) {
            canopen_event_callback_(node_id_, canopen_state_);
        }
        
        return HALStatus{HALStatusCode::SUCCESS, "CANopen initialized"};
    }
    
    HALStatus canopen_nmt_command(CANopenNMTCommand cmd, 
                                 uint8_t target_node) override {
        if (!bus_active_) {
            return HALStatus{HALStatusCode::NOT_READY, "Bus not active"};
        }
        
        CANFrame nmt_frame;
        nmt_frame.id = 0x000;  // NMT command COB-ID
        nmt_frame.dlc = 2;
        nmt_frame.data[0] = static_cast<uint8_t>(cmd);
        nmt_frame.data[1] = target_node;  // 0 = all nodes
        nmt_frame.timestamp = current_time();
        
        auto status = send_frame(nmt_frame);
        if (status.code != HALStatusCode::SUCCESS) {
            return status;
        }
        
        // Update local state if applicable
        if (target_node == 0 || target_node == node_id_) {
            switch (cmd) {
                case CANopenNMTCommand::START_REMOTE_NODE:
                    canopen_state_ = CANopenNodeState::OPERATIONAL;
                    break;
                case CANopenNMTCommand::STOP_REMOTE_NODE:
                    canopen_state_ = CANopenNodeState::STOPPED;
                    break;
                case CANopenNMTCommand::ENTER_PRE_OPERATIONAL:
                    canopen_state_ = CANopenNodeState::PRE_OPERATIONAL;
                    break;
                case CANopenNMTCommand::RESET_NODE:
                case CANopenNMTCommand::RESET_COMMUNICATION:
                    canopen_state_ = CANopenNodeState::INITIALIZING;
                    break;
            }
            
            if (canopen_event_callback_) {
                canopen_event_callback_(node_id_, canopen_state_);
            }
        }
        
        return HALStatus{HALStatusCode::SUCCESS, "NMT command sent"};
    }
    
    CANopenNodeState canopen_get_state() const override {
        return canopen_state_;
    }
    
    HALStatus canopen_sdo_write(const CANopenSDO& sdo) override {
        if (!bus_active_) {
            return HALStatus{HALStatusCode::NOT_READY, "Bus not active"};
        }
        
        if (canopen_state_ != CANopenNodeState::OPERATIONAL &&
            canopen_state_ != CANopenNodeState::PRE_OPERATIONAL) {
            return HALStatus{HALStatusCode::INVALID_STATE, 
                           "Node not in correct state for SDO"};
        }
        
        CANFrame sdo_frame;
        sdo_frame.id = 0x600 + sdo.node_id;  // SDO request COB-ID
        sdo_frame.dlc = 8;
        
        if (sdo.expedited && sdo.data.size() <= 4) {
            // Expedited transfer
            sdo_frame.data[0] = 0x23 | ((4 - sdo.data.size()) << 2);
            sdo_frame.data[1] = sdo.index & 0xFF;
            sdo_frame.data[2] = (sdo.index >> 8) & 0xFF;
            sdo_frame.data[3] = sdo.subindex;
            
            for (size_t i = 0; i < sdo.data.size(); ++i) {
                sdo_frame.data[4 + i] = sdo.data[i];
            }
        } else {
            // Initiate segmented transfer
            sdo_frame.data[0] = 0x21;
            sdo_frame.data[1] = sdo.index & 0xFF;
            sdo_frame.data[2] = (sdo.index >> 8) & 0xFF;
            sdo_frame.data[3] = sdo.subindex;
            // Data size in bytes 4-7
            uint32_t size = sdo.data.size();
            sdo_frame.data[4] = size & 0xFF;
            sdo_frame.data[5] = (size >> 8) & 0xFF;
            sdo_frame.data[6] = (size >> 16) & 0xFF;
            sdo_frame.data[7] = (size >> 24) & 0xFF;
        }
        
        sdo_frame.timestamp = current_time();
        return send_frame(sdo_frame);
    }
    
    std::optional<std::vector<uint8_t>> canopen_sdo_read(
        uint8_t node_id, uint16_t index, uint8_t subindex,
        std::chrono::microseconds timeout) override {
        if (!bus_active_) {
            return std::nullopt;
        }
        
        // Send SDO upload request
        CANFrame request;
        request.id = 0x600 + node_id;
        request.dlc = 8;
        request.data[0] = 0x40;  // Initiate upload
        request.data[1] = index & 0xFF;
        request.data[2] = (index >> 8) & 0xFF;
        request.data[3] = subindex;
        request.timestamp = current_time();
        
        auto status = send_frame(request);
        if (status.code != HALStatusCode::SUCCESS) {
            return std::nullopt;
        }
        
        // Simulate SDO response
        std::this_thread::sleep_for(std::chrono::microseconds(100));
        
        // For simulation, return data from object dictionary
        uint32_t od_key = (static_cast<uint32_t>(index) << 16) | 
                         (static_cast<uint32_t>(subindex) << 8);
        auto it = object_dictionary_.find(od_key);
        if (it != object_dictionary_.end()) {
            return it->second.current_value;
        }
        
        // Return dummy data
        return std::vector<uint8_t>{0x12, 0x34, 0x56, 0x78};
    }
    
    HALStatus canopen_configure_tpdo(uint8_t pdo_number,
                                    const CANopenPDO& config) override {
        if (pdo_number < 1 || pdo_number > 4) {
            return HALStatus{HALStatusCode::INVALID_PARAMETER, 
                           "Invalid PDO number (1-4)"};
        }
        
        tpdo_config_[pdo_number] = config;
        return HALStatus{HALStatusCode::SUCCESS, "TPDO configured"};
    }
    
    HALStatus canopen_configure_rpdo(uint8_t pdo_number,
                                    const CANopenPDO& config) override {
        if (pdo_number < 1 || pdo_number > 4) {
            return HALStatus{HALStatusCode::INVALID_PARAMETER, 
                           "Invalid PDO number (1-4)"};
        }
        
        rpdo_config_[pdo_number] = config;
        return HALStatus{HALStatusCode::SUCCESS, "RPDO configured"};
    }
    
    HALStatus canopen_send_pdo(uint8_t pdo_number,
                              const std::vector<uint8_t>& data) override {
        if (!bus_active_) {
            return HALStatus{HALStatusCode::NOT_READY, "Bus not active"};
        }
        
        if (canopen_state_ != CANopenNodeState::OPERATIONAL) {
            return HALStatus{HALStatusCode::INVALID_STATE, 
                           "Node must be operational to send PDO"};
        }
        
        auto it = tpdo_config_.find(pdo_number);
        if (it == tpdo_config_.end()) {
            return HALStatus{HALStatusCode::NOT_FOUND, "TPDO not configured"};
        }
        
        CANFrame pdo_frame;
        pdo_frame.id = it->second.cob_id;
        pdo_frame.dlc = std::min(static_cast<size_t>(8), data.size());
        
        for (size_t i = 0; i < pdo_frame.dlc; ++i) {
            pdo_frame.data[i] = data[i];
        }
        
        pdo_frame.timestamp = current_time();
        return send_frame(pdo_frame);
    }
    
    HALStatus canopen_od_write(uint16_t index, uint8_t subindex,
                              const std::vector<uint8_t>& data) override {
        uint32_t od_key = (static_cast<uint32_t>(index) << 16) | 
                         (static_cast<uint32_t>(subindex) << 8);
        
        auto it = object_dictionary_.find(od_key);
        if (it != object_dictionary_.end()) {
            // Check access rights
            if ((it->second.access_type & 0x02) == 0) {
                return HALStatus{HALStatusCode::ACCESS_DENIED, "Read-only object"};
            }
            
            it->second.current_value = data;
            return HALStatus{HALStatusCode::SUCCESS, "Object updated"};
        }
        
        // Create new entry
        CANopenODEntry new_entry;
        new_entry.index = index;
        new_entry.subindex = subindex;
        new_entry.current_value = data;
        new_entry.access_type = 0x03;  // RW
        object_dictionary_[od_key] = new_entry;
        
        return HALStatus{HALStatusCode::SUCCESS, "Object created"};
    }
    
    std::optional<std::vector<uint8_t>> canopen_od_read(
        uint16_t index, uint8_t subindex) const override {
        uint32_t od_key = (static_cast<uint32_t>(index) << 16) | 
                         (static_cast<uint32_t>(subindex) << 8);
        
        auto it = object_dictionary_.find(od_key);
        if (it != object_dictionary_.end()) {
            return it->second.current_value;
        }
        
        return std::nullopt;
    }
    
    std::vector<CANopenODEntry> canopen_od_list() const override {
        std::vector<CANopenODEntry> entries;
        for (const auto& [key, entry] : object_dictionary_) {
            entries.push_back(entry);
        }
        return entries;
    }
    
    HALStatus canopen_send_sync() override {
        if (!bus_active_) {
            return HALStatus{HALStatusCode::NOT_READY, "Bus not active"};
        }
        
        CANFrame sync_frame;
        sync_frame.id = 0x080;  // SYNC COB-ID
        sync_frame.dlc = 0;
        sync_frame.timestamp = current_time();
        
        return send_frame(sync_frame);
    }
    
    HALStatus canopen_start_heartbeat(uint16_t period_ms) override {
        if (heartbeat_active_) {
            return HALStatus{HALStatusCode::INVALID_STATE, 
                           "Heartbeat already active"};
        }
        
        heartbeat_period_ms_ = period_ms;
        heartbeat_active_ = true;
        heartbeat_thread_ = std::thread(&CANSimulationHAL::heartbeat_thread_func, this);
        
        return HALStatus{HALStatusCode::SUCCESS, "Heartbeat started"};
    }
    
    HALStatus canopen_stop_heartbeat() override {
        if (!heartbeat_active_) {
            return HALStatus{HALStatusCode::INVALID_STATE, 
                           "Heartbeat not active"};
        }
        
        heartbeat_active_ = false;
        if (heartbeat_thread_.joinable()) {
            heartbeat_thread_.join();
        }
        
        return HALStatus{HALStatusCode::SUCCESS, "Heartbeat stopped"};
    }
    
    HALStatus canopen_send_emergency(uint16_t error_code,
                                    const std::array<uint8_t, 5>& data) override {
        if (!bus_active_) {
            return HALStatus{HALStatusCode::NOT_READY, "Bus not active"};
        }
        
        CANFrame emcy_frame;
        emcy_frame.id = 0x080 + node_id_;  // Emergency COB-ID
        emcy_frame.dlc = 8;
        emcy_frame.data[0] = error_code & 0xFF;
        emcy_frame.data[1] = (error_code >> 8) & 0xFF;
        emcy_frame.data[2] = 0x00;  // Error register
        
        for (size_t i = 0; i < 5; ++i) {
            emcy_frame.data[3 + i] = data[i];
        }
        
        emcy_frame.timestamp = current_time();
        return send_frame(emcy_frame);
    }
    
    CANStatistics get_statistics() const override {
        return stats_;
    }
    
    HALStatus reset_statistics() override {
        stats_ = CANStatistics{};
        return HALStatus{HALStatusCode::SUCCESS, "Statistics reset"};
    }
    
    uint8_t get_bus_load_percent() const override {
        if (!bus_active_) return 0;
        
        // Simulate bus load based on frame rate
        auto now = std::chrono::steady_clock::now();
        auto elapsed = std::chrono::duration_cast<std::chrono::seconds>(
            now - last_activity_);
        
        if (elapsed.count() > 0) {
            uint64_t frames_per_sec = (stats_.frames_transmitted + 
                                      stats_.frames_received) / elapsed.count();
            // Assume max 10000 frames/sec at current bus speed
            return std::min(100u, static_cast<uint32_t>(frames_per_sec / 100));
        }
        
        return 0;
    }
    
    HALStatus register_frame_callback(FrameCallback callback) override {
        frame_callback_ = callback;
        return HALStatus{HALStatusCode::SUCCESS, "Frame callback registered"};
    }
    
    HALStatus unregister_frame_callback() override {
        frame_callback_ = nullptr;
        return HALStatus{HALStatusCode::SUCCESS, "Frame callback unregistered"};
    }
    
    HALStatus register_error_callback(ErrorCallback callback) override {
        error_callback_ = callback;
        return HALStatus{HALStatusCode::SUCCESS, "Error callback registered"};
    }
    
    HALStatus unregister_error_callback() override {
        error_callback_ = nullptr;
        return HALStatus{HALStatusCode::SUCCESS, "Error callback unregistered"};
    }
    
    HALStatus register_canopen_event_callback(
        CANopenEventCallback callback) override {
        canopen_event_callback_ = callback;
        return HALStatus{HALStatusCode::SUCCESS, 
                        "CANopen event callback registered"};
    }
    
    HALStatus unregister_canopen_event_callback() override {
        canopen_event_callback_ = nullptr;
        return HALStatus{HALStatusCode::SUCCESS, 
                        "CANopen event callback unregistered"};
    }
    
    HALStatus run_loopback_test() override {
        if (!config_.loopback_mode) {
            return HALStatus{HALStatusCode::INVALID_STATE, 
                           "Loopback mode not enabled"};
        }
        
        // Send test frame
        CANFrame test_frame;
        test_frame.id = 0x123;
        test_frame.dlc = 4;
        test_frame.data[0] = 0xDE;
        test_frame.data[1] = 0xAD;
        test_frame.data[2] = 0xBE;
        test_frame.data[3] = 0xEF;
        test_frame.timestamp = current_time();
        
        auto send_status = send_frame(test_frame);
        if (send_status.code != HALStatusCode::SUCCESS) {
            return send_status;
        }
        
        // Try to receive
        auto received = receive_frame(std::chrono::milliseconds(100));
        if (!received) {
            return HALStatus{HALStatusCode::TIMEOUT, "Loopback receive timeout"};
        }
        
        // Verify data
        if (received->id != test_frame.id ||
            received->dlc != test_frame.dlc ||
            std::memcmp(received->data.data(), test_frame.data.data(), 
                       test_frame.dlc) != 0) {
            return HALStatus{HALStatusCode::VERIFICATION_FAILED, 
                           "Loopback data mismatch"};
        }
        
        return HALStatus{HALStatusCode::SUCCESS, "Loopback test passed"};
    }
    
    HALStatus run_bus_test() override {
        if (!bus_active_) {
            return HALStatus{HALStatusCode::NOT_READY, "Bus not active"};
        }
        
        // Save current error counters
        auto saved_tec = stats_.transmit_error_counter;
        auto saved_rec = stats_.receive_error_counter;
        
        // Send multiple frames
        for (int i = 0; i < 10; ++i) {
            CANFrame frame;
            frame.id = 0x100 + i;
            frame.dlc = 8;
            for (int j = 0; j < 8; ++j) {
                frame.data[j] = i * 8 + j;
            }
            
            auto status = send_frame(frame);
            if (status.code != HALStatusCode::SUCCESS) {
                return HALStatus{HALStatusCode::SELF_TEST_FAILED, 
                               "Bus test transmission failed"};
            }
        }
        
        // Check error counters didn't increase significantly
        if (stats_.transmit_error_counter > saved_tec + 5 ||
            stats_.receive_error_counter > saved_rec + 5) {
            return HALStatus{HALStatusCode::SELF_TEST_FAILED, 
                           "Excessive errors during bus test"};
        }
        
        return HALStatus{HALStatusCode::SUCCESS, "Bus test passed"};
    }
    
    HALStatus inject_bus_error(bool enable) override {
        inject_bus_error_ = enable;
        return HALStatus{HALStatusCode::SUCCESS,
                        enable ? "Bus error injection enabled" : 
                                "Bus error injection disabled"};
    }
    
    HALStatus inject_stuff_error(bool enable) override {
        inject_stuff_error_ = enable;
        return HALStatus{HALStatusCode::SUCCESS,
                        enable ? "Stuff error injection enabled" : 
                                "Stuff error injection disabled"};
    }
    
    HALStatus inject_crc_error(bool enable) override {
        inject_crc_error_ = enable;
        return HALStatus{HALStatusCode::SUCCESS,
                        enable ? "CRC error injection enabled" : 
                                "CRC error injection disabled"};
    }
    
    HALStatus inject_ack_error(bool enable) override {
        inject_ack_error_ = enable;
        return HALStatus{HALStatusCode::SUCCESS,
                        enable ? "ACK error injection enabled" : 
                                "ACK error injection disabled"};
    }
    
    HALStatus run_self_test() override {
        // Test basic configuration
        CANConfig test_config;
        test_config.bus_speed = CANBusSpeed::CAN_500KBPS;
        test_config.loopback_mode = true;
        
        auto config_status = configure(test_config);
        if (config_status.code != HALStatusCode::SUCCESS) {
            return HALStatus{HALStatusCode::SELF_TEST_FAILED, 
                           "Configuration test failed"};
        }
        
        // Start bus
        auto start_status = start_bus();
        if (start_status.code != HALStatusCode::SUCCESS) {
            return HALStatus{HALStatusCode::SELF_TEST_FAILED, 
                           "Bus start failed"};
        }
        
        // Run loopback test
        auto loopback_status = run_loopback_test();
        if (loopback_status.code != HALStatusCode::SUCCESS) {
            stop_bus();
            return HALStatus{HALStatusCode::SELF_TEST_FAILED, 
                           "Loopback test failed"};
        }
        
        // Stop bus
        stop_bus();
        
        return HALStatus{HALStatusCode::SUCCESS, "Self test passed"};
    }
};

// Factory function implementation
std::unique_ptr<CANHAL> create_can_hal(const std::string& device_path) {
    // For now, always return simulation HAL
    // In production, check device_path and instantiate appropriate driver
    return std::make_unique<CANSimulationHAL>();
}

}  // namespace hal
}  // namespace autopilot