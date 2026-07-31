#include "hal/milstd1553_hal_interface.h"
#include <algorithm>
#include <cstring>
#include <queue>
#include <random>
#include <thread>

namespace autopilot {
namespace hal {

class MilStd1553SimulationHAL : public MilStd1553HAL {
private:
    MilStd1553Config config_;
    MilStd1553Statistics stats_;
    MessageCallback message_callback_;

    // State tracking
    bool initialized_{false};
    bool simulated_{false};

    // Simulation state
    bool bus_active_{false};
    std::chrono::steady_clock::time_point last_activity_;
    std::mt19937 rng_{std::random_device{}()};

    void set_initialized(bool v) { initialized_ = v; }
    void set_simulated(bool v) { simulated_ = v; }
    bool is_initialized() const { return initialized_; }
    
    // Error injection flags
    bool inject_parity_{false};
    bool inject_manchester_{false};
    bool inject_sync_{false};
    
    // RT mode data storage
    std::array<std::vector<uint16_t>, 32> rt_subaddress_data_;
    uint16_t rt_status_word_{0};
    uint16_t rt_vector_word_{0};
    
    // Message queues
    std::queue<MilStd1553Message> tx_queue_;
    std::queue<MilStd1553Message> rx_queue_;
    mutable std::mutex queue_mutex_;
    
    // Helper functions
    uint16_t calculate_parity(uint16_t word) const {
        uint16_t parity = word;
        parity ^= parity >> 8;
        parity ^= parity >> 4;
        parity ^= parity >> 2;
        parity ^= parity >> 1;
        return (parity & 1) ? (word | 0x8000) : (word & 0x7FFF);
    }
    
    bool validate_terminal_address(uint8_t address) const {
        return address <= 30;  // 0-30 valid, 31 reserved for broadcast
    }
    
    bool validate_subaddress(uint8_t subaddress) const {
        return subaddress <= 31;  // 0-31 valid, 0 and 31 are mode codes
    }
    
    bool simulate_transmission_error() {
        if (inject_parity_ || inject_manchester_ || inject_sync_) {
            std::uniform_real_distribution<> dist(0.0, 1.0);
            return dist(rng_) < 0.1;  // 10% error rate when injection enabled
        }
        return false;
    }
    
    std::chrono::microseconds current_time() const {
        return std::chrono::duration_cast<std::chrono::microseconds>(
            std::chrono::steady_clock::now().time_since_epoch());
    }

public:
    MilStd1553SimulationHAL() : MilStd1553HAL() {
        set_simulated(true);
        // Initialize RT data arrays
        for (auto& data : rt_subaddress_data_) {
            data.resize(32, 0);
        }
    }
    
    ~MilStd1553SimulationHAL() override {
        stop_bus();
    }
    
    HALStatus initialize() override {
        set_initialized(true);
        last_activity_ = std::chrono::steady_clock::now();
        return HALResult::SUCCESS;
    }
    
    void deinitialize() {
        stop_bus();
        set_initialized(false);
    }
    
    HALStatus configure(const MilStd1553Config& config) override {
        if (!is_initialized()) {
            return HALResult::ERROR_NOT_INITIALIZED;
        }
        
        if (!validate_terminal_address(config.terminal_address)) {
            return HALResult::ERROR_INVALID_PARAMETER;
        }
        
        config_ = config;
        return HALResult::SUCCESS;
    }
    
    MilStd1553Config get_configuration() const override {
        return config_;
    }
    
    HALStatus send_command(uint8_t rt_address, uint8_t subaddress,
                          bool transmit_receive, uint8_t word_count) override {
        if (!bus_active_) {
            return HALResult::ERROR_BUSY;
        }
        
        if (config_.mode != MilStd1553Mode::BUS_CONTROLLER) {
            return HALResult::ERROR_NOT_SUPPORTED;
        }
        
        // Build command word
        uint16_t cmd_word = (rt_address << 11) | 
                           (transmit_receive ? 0x0400 : 0) |
                           (subaddress << 5) |
                           (word_count & 0x1F);
        
        // Simulate command transmission
        if (simulate_transmission_error()) {
            stats_.manchester_errors++;
            return HALResult::ERROR_COMMUNICATION;
        }
        
        stats_.messages_transmitted++;
        last_activity_ = std::chrono::steady_clock::now();
        
        return HALResult::SUCCESS;
    }
    
    HALStatus send_data_words(const std::vector<uint16_t>& data) override {
        if (!bus_active_) {
            return HALResult::ERROR_BUSY;
        }
        
        if (data.size() > 32) {
            return HALResult::ERROR_INVALID_PARAMETER;
        }
        
        // Apply parity to each word if enabled
        std::vector<uint16_t> parity_data = data;
        if (config_.parity_checking) {
            for (auto& word : parity_data) {
                word = calculate_parity(word);
            }
        }
        
        // Simulate data transmission
        if (simulate_transmission_error()) {
            if (inject_parity_) stats_.parity_errors++;
            return HALResult::ERROR_COMMUNICATION;
        }
        
        stats_.messages_transmitted++;
        last_activity_ = std::chrono::steady_clock::now();
        
        return HALResult::SUCCESS;
    }
    
    std::optional<uint16_t> receive_status_word(
        std::chrono::microseconds timeout) override {
        auto start = std::chrono::steady_clock::now();
        
        // Simulate RT response time
        std::this_thread::sleep_for(config_.response_timeout);
        
        if (std::chrono::steady_clock::now() - start > timeout) {
            stats_.response_timeouts++;
            return std::nullopt;
        }
        
        // Simulate status word reception
        uint16_t status = rt_status_word_;
        if (config_.parity_checking) {
            status = calculate_parity(status);
        }
        
        stats_.messages_received++;
        return status;
    }
    
    std::optional<std::vector<uint16_t>> receive_data_words(
        uint8_t expected_count, std::chrono::microseconds timeout) override {
        auto start = std::chrono::steady_clock::now();
        
        // Simulate data reception time
        auto reception_time = std::chrono::microseconds(expected_count * 20);
        std::this_thread::sleep_for(reception_time);
        
        if (std::chrono::steady_clock::now() - start > timeout) {
            stats_.response_timeouts++;
            return std::nullopt;
        }
        
        // Generate simulated data
        std::vector<uint16_t> data(expected_count);
        std::uniform_int_distribution<uint16_t> dist(0, 0x7FFF);
        for (auto& word : data) {
            word = dist(rng_);
            if (config_.parity_checking) {
                word = calculate_parity(word);
            }
        }
        
        stats_.messages_received++;
        return data;
    }
    
    HALStatus set_rt_data(uint8_t subaddress, 
                         const std::vector<uint16_t>& data) override {
        if (!validate_subaddress(subaddress)) {
            return HALResult::ERROR_INVALID_PARAMETER;
        }
        
        if (data.size() > 32) {
            return HALResult::ERROR_INVALID_PARAMETER;
        }
        
        rt_subaddress_data_[subaddress] = data;
        return HALResult::SUCCESS;
    }
    
    std::optional<std::vector<uint16_t>> get_rt_data(
        uint8_t subaddress) const override {
        if (!validate_subaddress(subaddress)) {
            return std::nullopt;
        }
        
        return rt_subaddress_data_[subaddress];
    }
    
    HALStatus set_status_word(uint16_t status) override {
        rt_status_word_ = status & 0x7FFF;  // Clear parity bit
        return HALResult::SUCCESS;
    }
    
    HALStatus set_vector_word(uint16_t vector) override {
        rt_vector_word_ = vector & 0x7FFF;  // Clear parity bit
        return HALResult::SUCCESS;
    }
    
    std::optional<MilStd1553Message> monitor_bus(
        std::chrono::microseconds timeout) override {
        if (config_.mode != MilStd1553Mode::MONITOR) {
            return std::nullopt;
        }
        
        auto start = std::chrono::steady_clock::now();
        
        // Simulate monitoring delay
        std::this_thread::sleep_for(std::chrono::microseconds(100));
        
        if (std::chrono::steady_clock::now() - start > timeout) {
            return std::nullopt;
        }
        
        // Generate simulated message
        std::uniform_int_distribution<int> rt_dist(1, 30);
        std::uniform_int_distribution<int> sa_dist(1, 30);
        std::uniform_int_distribution<int> wc_dist(1, 32);
        
        MilStd1553Message msg;
        msg.remote_terminal_address = rt_dist(rng_);
        msg.subaddress = sa_dist(rng_);
        msg.word_count = wc_dist(rng_);
        msg.transmit_receive = (rng_() % 2) == 0;
        msg.timestamp = current_time();
        
        // Build command word
        msg.command_word = (msg.remote_terminal_address << 11) |
                          (msg.transmit_receive ? 0x0400 : 0) |
                          (msg.subaddress << 5) |
                          (msg.word_count & 0x1F);
        
        // Generate random data
        std::uniform_int_distribution<uint16_t> data_dist(0, 0x7FFF);
        for (uint8_t i = 0; i < msg.word_count; ++i) {
            msg.data[i] = data_dist(rng_);
        }
        
        stats_.messages_received++;
        return msg;
    }
    
    HALStatus start_bus() override {
        if (bus_active_) {
            return HALResult::ERROR_NOT_SUPPORTED;
        }
        
        bus_active_ = true;
        last_activity_ = std::chrono::steady_clock::now();
        return HALResult::SUCCESS;
    }
    
    HALStatus stop_bus() override {
        bus_active_ = false;
        
        // Clear message queues
        {
            std::lock_guard<std::mutex> lock(queue_mutex_);
            while (!tx_queue_.empty()) tx_queue_.pop();
            while (!rx_queue_.empty()) rx_queue_.pop();
        }
        
        return HALResult::SUCCESS;
    }
    
    bool is_bus_active() const override {
        return bus_active_;
    }
    
    HALStatus send_message(const MilStd1553Message& message) override {
        if (!bus_active_) {
            return HALResult::ERROR_BUSY;
        }
        
        // Simulate message transmission
        if (simulate_transmission_error()) {
            if (inject_sync_) stats_.sync_errors++;
            return HALResult::ERROR_COMMUNICATION;
        }
        
        {
            std::lock_guard<std::mutex> lock(queue_mutex_);
            tx_queue_.push(message);
        }
        
        // Notify callback if registered
        if (message_callback_) {
            message_callback_(message);
        }
        
        stats_.messages_transmitted++;
        last_activity_ = std::chrono::steady_clock::now();
        
        return HALResult::SUCCESS;
    }
    
    std::optional<MilStd1553Message> receive_message(
        std::chrono::microseconds timeout) override {
        auto start = std::chrono::steady_clock::now();
        
        while (std::chrono::steady_clock::now() - start < timeout) {
            {
                std::lock_guard<std::mutex> lock(queue_mutex_);
                if (!rx_queue_.empty()) {
                    auto msg = rx_queue_.front();
                    rx_queue_.pop();
                    stats_.messages_received++;
                    return msg;
                }
            }
            std::this_thread::sleep_for(std::chrono::microseconds(10));
        }
        
        return std::nullopt;
    }
    
    HALStatus send_mode_command(uint8_t rt_address, uint8_t mode_code,
                               bool transmit_receive) override {
        if (!bus_active_) {
            return HALResult::ERROR_BUSY;
        }
        
        if (config_.mode != MilStd1553Mode::BUS_CONTROLLER) {
            return HALResult::ERROR_NOT_SUPPORTED;
        }
        
        // Mode commands use subaddress 0 or 31
        uint8_t subaddress = (mode_code < 16) ? 31 : 0;
        
        // Build mode command word
        uint16_t cmd_word = (rt_address << 11) |
                           (transmit_receive ? 0x0400 : 0) |
                           (subaddress << 5) |
                           (mode_code & 0x1F);
        
        stats_.messages_transmitted++;
        last_activity_ = std::chrono::steady_clock::now();
        
        return HALResult::SUCCESS;
    }
    
    HALStatus run_loopback_test() override {
        if (!config_.loopback_test) {
            return HALResult::ERROR_NOT_SUPPORTED;
        }
        
        // Send test message
        MilStd1553Message test_msg;
        test_msg.command_word = 0x0823;  // RT 1, Receive, SA 1, WC 3
        test_msg.word_count = 3;
        test_msg.data[0] = 0x1234;
        test_msg.data[1] = 0x5678;
        test_msg.data[2] = 0x9ABC;
        
        auto status = send_message(test_msg);
        if (status != HALResult::SUCCESS) {
            return status;
        }
        
        // Loopback to receive queue
        {
            std::lock_guard<std::mutex> lock(queue_mutex_);
            rx_queue_.push(test_msg);
        }
        
        // Try to receive
        auto received = receive_message(std::chrono::milliseconds(100));
        if (!received) {
            return HALResult::ERROR_TIMEOUT;
        }
        
        // Verify data
        if (received->command_word != test_msg.command_word ||
            received->word_count != test_msg.word_count ||
            received->data[0] != test_msg.data[0] ||
            received->data[1] != test_msg.data[1] ||
            received->data[2] != test_msg.data[2]) {
            return HALResult::ERROR_HARDWARE_FAULT;
        }

        return HALResult::SUCCESS;
    }

    HALStatus run_memory_test() override {
        // Test RT data storage
        for (uint8_t sa = 1; sa < 31; ++sa) {
            std::vector<uint16_t> test_data;
            for (uint8_t i = 0; i < 32; ++i) {
                test_data.push_back((sa << 8) | i);
            }

            auto status = set_rt_data(sa, test_data);
            if (status != HALResult::SUCCESS) {
                return HALResult::ERROR_HARDWARE_FAULT;
            }

            auto read_data = get_rt_data(sa);
            if (!read_data || *read_data != test_data) {
                return HALResult::ERROR_HARDWARE_FAULT;
            }
        }
        
        return HALResult::SUCCESS;
    }
    
    MilStd1553Statistics get_statistics() const override {
        return stats_;
    }
    
    HALStatus reset_statistics() override {
        stats_ = MilStd1553Statistics{};
        stats_.last_message_time = current_time();
        return HALResult::SUCCESS;
    }
    
    HALStatus register_message_callback(MessageCallback callback) override {
        message_callback_ = callback;
        return HALResult::SUCCESS;
    }
    
    HALStatus unregister_message_callback() override {
        message_callback_ = nullptr;
        return HALResult::SUCCESS;
    }
    
    HALStatus inject_parity_error(bool enable) override {
        inject_parity_ = enable;
        return HALResult::SUCCESS;
    }

    HALStatus inject_manchester_error(bool enable) override {
        inject_manchester_ = enable;
        return HALResult::SUCCESS;
    }

    HALStatus inject_sync_error(bool enable) override {
        inject_sync_ = enable;
        return HALResult::SUCCESS;
    }
    
    bool is_bus_idle() const override {
        if (!bus_active_) return true;
        
        auto idle_time = std::chrono::steady_clock::now() - last_activity_;
        return idle_time > config_.intermessage_gap;
    }
    
    std::chrono::microseconds get_bus_idle_time() const override {
        if (!bus_active_) {
            return std::chrono::microseconds::max();
        }
        
        auto idle_time = std::chrono::steady_clock::now() - last_activity_;
        return std::chrono::duration_cast<std::chrono::microseconds>(idle_time);
    }
    
    uint32_t get_error_count() const override {
        return stats_.parity_errors + stats_.manchester_errors + 
               stats_.sync_errors + stats_.word_count_errors + 
               stats_.response_timeouts + stats_.bus_busy_errors;
    }
    
    HALStatus run_self_test() {
        // Run memory test
        auto mem_status = run_memory_test();
        if (mem_status != HALResult::SUCCESS) {
            return mem_status;
        }
        
        // Run loopback test if enabled
        if (config_.loopback_test) {
            return run_loopback_test();
        }
        
        return HALResult::SUCCESS;
    }

    // HALBase pure virtual method implementations
    HALResult shutdown() override { deinitialize(); return HALResult::SUCCESS; }
    HALResult reset() override { deinitialize(); return HALResult::SUCCESS; }
    HALState get_state() const override { return initialized_ ? HALState::READY : HALState::UNINITIALIZED; }
    HardwarePlatform get_platform() const override { return HardwarePlatform::SIMULATION; }
    BoardType get_board_type() const override { return BoardType::SIMULATION_BOARD; }
    HardwareVersion get_hardware_version() const override { return HardwareVersion{1, 0, 0, 0}; }
    HardwareCapabilities get_capabilities() const override { return HardwareCapabilities{}; }
    HALResult perform_self_test() override { return run_self_test(); }
    HALResult get_last_error() const override { return HALResult::SUCCESS; }
    std::string get_error_description() const override { return ""; }
};

// Factory function implementation
std::unique_ptr<MilStd1553HAL> create_milstd1553_hal(const std::string& device_path) {
    // For now, always return simulation HAL
    // In production, check device_path and instantiate appropriate driver
    return std::make_unique<MilStd1553SimulationHAL>();
}

}  // namespace hal
}  // namespace autopilot