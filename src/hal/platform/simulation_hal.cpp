#include "../../../include/hal/platform/platform_hal.h"
#include <chrono>
#include <thread>
#include <atomic>
#include <map>
#include <mutex>

namespace autopilot {
namespace hal {
namespace platform {

class SimulationTimer : public HardwareTimer {
public:
    SimulationTimer(TimerChannel channel) : channel_(channel), mode_(TimerMode::ONE_SHOT),
                                           running_(false), counter_(0), period_(1000) {}
    
    HALResult configure(const TimerConfig& config) override {
        mode_ = config.mode;
        period_ = config.period;
        counter_ = 0;
        return HALResult::SUCCESS;
    }
    
    HALResult start() override {
        running_ = true;
        if (callback_ && mode_ == TimerMode::PERIODIC) {
            timer_thread_ = std::thread([this]() {
                while (running_) {
                    std::this_thread::sleep_for(std::chrono::microseconds(period_));
                    if (callback_) callback_();
                    counter_++;
                }
            });
        }
        return HALResult::SUCCESS;
    }
    
    HALResult stop() override {
        running_ = false;
        if (timer_thread_.joinable()) {
            timer_thread_.join();
        }
        return HALResult::SUCCESS;
    }
    
    HALResult reset() override {
        counter_ = 0;
        return HALResult::SUCCESS;
    }
    
    HALResult set_period(std::chrono::microseconds period) override {
        period_ = period.count();
        return HALResult::SUCCESS;
    }
    
    std::chrono::microseconds get_period() const override {
        return std::chrono::microseconds(period_);
    }
    
    HALResult set_callback(TimerCallback callback) override {
        callback_ = callback;
        return HALResult::SUCCESS;
    }
    
    HALResult clear_callback() override {
        callback_ = nullptr;
        return HALResult::SUCCESS;
    }
    
    uint32_t get_counter_value() const override { return counter_; }
    HALResult set_counter_value(uint32_t value) override { counter_ = value; return HALResult::SUCCESS; }
    
    HALResult configure_pwm(const PWMConfig& config) override { return HALResult::SUCCESS; }
    HALResult set_duty_cycle(float duty_cycle_percent) override { duty_cycle_ = duty_cycle_percent; return HALResult::SUCCESS; }
    float get_duty_cycle() const override { return duty_cycle_; }
    
    HALResult configure_input_capture(const CaptureConfig& config) override { return HALResult::SUCCESS; }
    HALResult get_capture_value(uint32_t& value) const override { value = 0; return HALResult::SUCCESS; }
    bool is_capture_available() const override { return false; }
    
    HALResult enable_interrupt() override { interrupt_enabled_ = true; return HALResult::SUCCESS; }
    HALResult disable_interrupt() override { interrupt_enabled_ = false; return HALResult::SUCCESS; }
    bool is_interrupt_pending() const override { return false; }
    HALResult clear_interrupt_flag() override { return HALResult::SUCCESS; }
    
    TimerMode get_mode() const override { return mode_; }
    bool is_running() const override { return running_; }
    
private:
    TimerChannel channel_;
    TimerMode mode_;
    std::atomic<bool> running_;
    std::atomic<uint32_t> counter_;
    std::atomic<uint32_t> period_;
    std::atomic<float> duty_cycle_{0};
    std::atomic<bool> interrupt_enabled_{false};
    TimerCallback callback_;
    std::thread timer_thread_;
};

class SimulationSystemClock : public SystemClock {
public:
    std::chrono::microseconds get_system_time() const override {
        return std::chrono::duration_cast<std::chrono::microseconds>(
            std::chrono::system_clock::now().time_since_epoch());
    }
    
    std::chrono::microseconds get_monotonic_time() const override {
        return std::chrono::duration_cast<std::chrono::microseconds>(
            std::chrono::steady_clock::now().time_since_epoch());
    }
    
    HALResult set_system_time(std::chrono::microseconds time) override {
        return HALResult::ERROR_NOT_SUPPORTED;
    }
    
    uint32_t get_tick_count() const override {
        return static_cast<uint32_t>(get_monotonic_time().count() / 1000);
    }
    
    uint32_t get_tick_frequency() const override { return 1000; }
    
    HALResult delay_microseconds(uint32_t microseconds) override {
        std::this_thread::sleep_for(std::chrono::microseconds(microseconds));
        return HALResult::SUCCESS;
    }
    
    HALResult delay_milliseconds(uint32_t milliseconds) override {
        std::this_thread::sleep_for(std::chrono::milliseconds(milliseconds));
        return HALResult::SUCCESS;
    }
    
    std::chrono::nanoseconds get_clock_resolution() const override {
        return std::chrono::nanoseconds(1000);
    }
    
    float get_clock_accuracy_ppm() const override { return 0.1f; }
};

class SimulationHighResTimer : public HighResolutionTimer {
public:
    HALResult start() override {
        start_time_ = std::chrono::high_resolution_clock::now();
        running_ = true;
        return HALResult::SUCCESS;
    }
    
    HALResult stop() override {
        if (running_) {
            elapsed_time_ = std::chrono::high_resolution_clock::now() - start_time_;
            running_ = false;
        }
        return HALResult::SUCCESS;
    }
    
    std::chrono::nanoseconds elapsed() const override {
        if (running_) {
            return std::chrono::high_resolution_clock::now() - start_time_;
        }
        return elapsed_time_;
    }
    
    HALResult reset() override {
        elapsed_time_ = std::chrono::nanoseconds(0);
        running_ = false;
        return HALResult::SUCCESS;
    }
    
    std::chrono::nanoseconds get_resolution() const override {
        return std::chrono::nanoseconds(1);
    }
    
    bool is_running() const override { return running_; }
    
private:
    std::chrono::high_resolution_clock::time_point start_time_;
    std::chrono::nanoseconds elapsed_time_{0};
    bool running_{false};
};

class SimulationInterruptController : public InterruptController {
public:
    HALResult initialize() override { return HALResult::SUCCESS; }
    HALResult shutdown() override { return HALResult::SUCCESS; }
    
    HALResult register_handler(InterruptSource source, InterruptHandler handler,
                             const InterruptConfig& config) override {
        std::lock_guard<std::mutex> lock(mutex_);
        handlers_[source] = handler;
        configs_[source] = config;
        return HALResult::SUCCESS;
    }
    
    HALResult unregister_handler(InterruptSource source) override {
        std::lock_guard<std::mutex> lock(mutex_);
        handlers_.erase(source);
        configs_.erase(source);
        return HALResult::SUCCESS;
    }
    
    HALResult enable_interrupt(InterruptSource source) override {
        enabled_[source] = true;
        return HALResult::SUCCESS;
    }
    
    HALResult disable_interrupt(InterruptSource source) override {
        enabled_[source] = false;
        return HALResult::SUCCESS;
    }
    
    bool is_interrupt_enabled(InterruptSource source) const override {
        auto it = enabled_.find(source);
        return it != enabled_.end() && it->second;
    }
    
    HALResult set_priority(InterruptSource source, InterruptPriority priority) override {
        if (configs_.find(source) != configs_.end()) {
            configs_[source].priority = priority;
        }
        return HALResult::SUCCESS;
    }
    
    InterruptPriority get_priority(InterruptSource source) const override {
        auto it = configs_.find(source);
        return (it != configs_.end()) ? it->second.priority : InterruptPriority::LOW;
    }
    
    HALResult mask_interrupt(InterruptSource source) override {
        masked_[source] = true;
        return HALResult::SUCCESS;
    }
    
    HALResult unmask_interrupt(InterruptSource source) override {
        masked_[source] = false;
        return HALResult::SUCCESS;
    }
    
    bool is_interrupt_masked(InterruptSource source) const override {
        auto it = masked_.find(source);
        return it != masked_.end() && it->second;
    }
    
    bool is_interrupt_pending(InterruptSource source) const override {
        auto it = pending_.find(source);
        return it != pending_.end() && it->second;
    }
    
    HALResult clear_pending(InterruptSource source) override {
        pending_[source] = false;
        return HALResult::SUCCESS;
    }
    
    HALResult trigger_software_interrupt(InterruptSource source) override {
        std::lock_guard<std::mutex> lock(mutex_);
        if (handlers_.find(source) != handlers_.end() && is_interrupt_enabled(source) && !is_interrupt_masked(source)) {
            handlers_[source]();
            stats_[source].total_count++;
        }
        return HALResult::SUCCESS;
    }
    
    HALResult enable_global_interrupts() override {
        global_enabled_ = true;
        return HALResult::SUCCESS;
    }
    
    HALResult disable_global_interrupts() override {
        global_enabled_ = false;
        return HALResult::SUCCESS;
    }
    
    bool are_interrupts_enabled() const override {
        return global_enabled_;
    }
    
    InterruptStatistics get_statistics(InterruptSource source) const override {
        auto it = stats_.find(source);
        if (it != stats_.end()) {
            return it->second;
        }
        return InterruptStatistics{};
    }
    
    HALResult reset_statistics(InterruptSource source) override {
        stats_[source] = InterruptStatistics{};
        return HALResult::SUCCESS;
    }
    
    std::vector<InterruptSource> get_active_interrupts() const override {
        std::vector<InterruptSource> active;
        for (const auto& [source, enabled] : enabled_) {
            if (enabled && !is_interrupt_masked(source)) {
                active.push_back(source);
            }
        }
        return active;
    }
    
    uint32_t get_current_interrupt_level() const override { return 0; }
    
private:
    mutable std::mutex mutex_;
    std::map<InterruptSource, InterruptHandler> handlers_;
    std::map<InterruptSource, InterruptConfig> configs_;
    std::map<InterruptSource, bool> enabled_;
    std::map<InterruptSource, bool> masked_;
    std::map<InterruptSource, bool> pending_;
    std::map<InterruptSource, InterruptStatistics> stats_;
    std::atomic<bool> global_enabled_{true};
};

class SimulationDMAController : public DMAController {
public:
    HALResult initialize() override { return HALResult::SUCCESS; }
    HALResult shutdown() override { return HALResult::SUCCESS; }
    
    HALResult configure_channel(const TransferConfig& config) override {
        configs_[config.channel] = config;
        return HALResult::SUCCESS;
    }
    
    HALResult start_transfer(DMAChannel channel) override {
        if (configs_.find(channel) == configs_.end()) {
            return HALResult::ERROR_NOT_INITIALIZED;
        }
        
        status_[channel] = TransferStatus::IN_PROGRESS;
        
        std::thread([this, channel]() {
            auto& config = configs_[channel];
            
            if (config.mode == TransferMode::MEMORY_TO_MEMORY) {
                std::memcpy(config.destination_address, config.source_address, 
                          config.transfer_count * static_cast<size_t>(config.data_width));
            }
            
            status_[channel] = TransferStatus::COMPLETED;
            stats_[channel].successful_transfers++;
            stats_[channel].total_transfers++;
            
            if (config.completion_callback) {
                config.completion_callback(HALResult::SUCCESS);
            }
        }).detach();
        
        return HALResult::SUCCESS;
    }
    
    HALResult stop_transfer(DMAChannel channel) override {
        status_[channel] = TransferStatus::IDLE;
        return HALResult::SUCCESS;
    }
    
    HALResult abort_transfer(DMAChannel channel) override {
        status_[channel] = TransferStatus::ABORTED;
        return HALResult::SUCCESS;
    }
    
    TransferStatus get_transfer_status(DMAChannel channel) const override {
        auto it = status_.find(channel);
        return (it != status_.end()) ? it->second : TransferStatus::IDLE;
    }
    
    size_t get_remaining_transfers(DMAChannel channel) const override { return 0; }
    bool is_channel_busy(DMAChannel channel) const override {
        return get_transfer_status(channel) == TransferStatus::IN_PROGRESS;
    }
    
    HALResult pause_channel(DMAChannel channel) override { return HALResult::SUCCESS; }
    HALResult resume_channel(DMAChannel channel) override { return HALResult::SUCCESS; }
    
    HALResult chain_transfers(DMAChannel primary, DMAChannel secondary) override { return HALResult::SUCCESS; }
    HALResult unchain_transfers(DMAChannel channel) override { return HALResult::SUCCESS; }
    
    HALResult enable_channel_interrupt(DMAChannel channel) override { return HALResult::SUCCESS; }
    HALResult disable_channel_interrupt(DMAChannel channel) override { return HALResult::SUCCESS; }
    bool is_interrupt_pending(DMAChannel channel) const override { return false; }
    HALResult clear_interrupt_flag(DMAChannel channel) override { return HALResult::SUCCESS; }
    
    TransferStatistics get_channel_statistics(DMAChannel channel) const override {
        auto it = stats_.find(channel);
        return (it != stats_.end()) ? it->second : TransferStatistics{};
    }
    
    HALResult reset_channel_statistics(DMAChannel channel) override {
        stats_[channel] = TransferStatistics{};
        return HALResult::SUCCESS;
    }
    
    uint8_t get_available_channels() const override { return 8; }
    bool is_channel_available(DMAChannel channel) const override {
        return static_cast<uint8_t>(channel) < 8;
    }
    
    HALResult perform_memory_fill(void* destination, uint32_t pattern, size_t count, DataWidth width) override {
        size_t width_bytes = static_cast<size_t>(width);
        for (size_t i = 0; i < count; ++i) {
            std::memcpy(static_cast<uint8_t*>(destination) + i * width_bytes, &pattern, width_bytes);
        }
        return HALResult::SUCCESS;
    }
    
    HALResult perform_memory_copy(void* destination, const void* source, size_t size) override {
        std::memcpy(destination, source, size);
        return HALResult::SUCCESS;
    }
    
private:
    std::map<DMAChannel, TransferConfig> configs_;
    std::map<DMAChannel, TransferStatus> status_;
    std::map<DMAChannel, TransferStatistics> stats_;
};

class SimulationMPU : public MemoryProtectionUnit {
public:
    HALResult initialize() override { return HALResult::SUCCESS; }
    HALResult shutdown() override { return HALResult::SUCCESS; }
    HALResult reset() override { regions_.clear(); return HALResult::SUCCESS; }
    
    HALResult configure_region(const RegionConfig& config) override {
        if (config.region_number >= MAX_REGIONS) {
            return HALResult::ERROR_INVALID_PARAMETER;
        }
        regions_[config.region_number] = config;
        return HALResult::SUCCESS;
    }
    
    HALResult enable_region(uint32_t region_number) override {
        if (regions_.find(region_number) != regions_.end()) {
            regions_[region_number].enable = true;
            return HALResult::SUCCESS;
        }
        return HALResult::ERROR_INVALID_PARAMETER;
    }
    
    HALResult disable_region(uint32_t region_number) override {
        if (regions_.find(region_number) != regions_.end()) {
            regions_[region_number].enable = false;
            return HALResult::SUCCESS;
        }
        return HALResult::ERROR_INVALID_PARAMETER;
    }
    
    RegionConfig get_region_config(uint32_t region_number) const override {
        auto it = regions_.find(region_number);
        if (it != regions_.end()) {
            return it->second;
        }
        return RegionConfig{};
    }
    
    uint32_t get_number_of_regions() const override { return MAX_REGIONS; }
    bool is_region_enabled(uint32_t region_number) const override {
        auto it = regions_.find(region_number);
        return it != regions_.end() && it->second.enable;
    }
    
    HALResult set_violation_handler(ViolationHandler handler) override {
        violation_handler_ = handler;
        return HALResult::SUCCESS;
    }
    
    HALResult clear_violation_handler() override {
        violation_handler_ = nullptr;
        return HALResult::SUCCESS;
    }
    
    bool is_address_valid(uintptr_t address, AccessPermission permission) const override {
        for (const auto& [num, region] : regions_) {
            if (region.enable &&
                address >= region.base_address &&
                address < region.base_address + region.size) {
                const auto requested = static_cast<uint8_t>(permission);
                const auto granted = static_cast<uint8_t>(region.permission);
                return requested != 0 && (granted & requested) == requested;
            }
        }
        return false;
    }
    
    uint32_t get_region_for_address(uintptr_t address) const override {
        for (const auto& [num, region] : regions_) {
            if (region.enable &&
                address >= region.base_address &&
                address < region.base_address + region.size) {
                return num;
            }
        }
        return UINT32_MAX;
    }
    
    ViolationInfo get_last_violation() const override { return last_violation_; }
    uint32_t get_violation_count() const override { return violation_count_; }
    HALResult clear_violation_history() override {
        violation_count_ = 0;
        last_violation_ = ViolationInfo{};
        return HALResult::SUCCESS;
    }
    
    HALResult enable_mpu() override { mpu_enabled_ = true; return HALResult::SUCCESS; }
    HALResult disable_mpu() override { mpu_enabled_ = false; return HALResult::SUCCESS; }
    bool is_mpu_enabled() const override { return mpu_enabled_; }
    
private:
    static constexpr uint32_t MAX_REGIONS = 32;
    std::map<uint32_t, RegionConfig> regions_;
    ViolationHandler violation_handler_;
    ViolationInfo last_violation_{};
    uint32_t violation_count_{0};
    bool mpu_enabled_{false};
};

class SimulationHAL::Impl {
public:
    Impl() : state_(HALState::UNINITIALIZED),
             hardware_version_{1, 0, 0, 1000, "SIM-1.0"},
             system_clock_freq_(100000000),
             peripheral_clock_freq_(50000000),
             power_mode_(PowerMode::NORMAL),
             reset_reason_(ResetReason::POWER_ON),
             last_error_(HALResult::SUCCESS) {
        
        capabilities_ = {
            .max_spi_frequency_hz = 50000000,
            .max_i2c_frequency_hz = 1000000,
            .max_uart_baudrate = 921600,
            .adc_resolution_bits = 12,
            .dac_resolution_bits = 12,
            .dma_channels = 8,
            .timer_channels = 6,
            .interrupt_priorities = 5,
            .has_hardware_fpu = true,
            .has_cache = true,
            .has_mmu = true,
            .has_watchdog = true,
            .has_rtc = true,
            .has_hardware_crc = true,
            .has_hardware_encryption = false
        };
        
        for (int i = 0; i < 6; ++i) {
            timers_[static_cast<TimerChannel>(i)] = std::make_shared<SimulationTimer>(static_cast<TimerChannel>(i));
        }
        
        system_clock_ = std::make_shared<SimulationSystemClock>();
        high_res_timer_ = std::make_shared<SimulationHighResTimer>();
        interrupt_controller_ = std::make_shared<SimulationInterruptController>();
        dma_controller_ = std::make_shared<SimulationDMAController>();
        mpu_ = std::make_shared<SimulationMPU>();
    }
    
    HALState state_;
    HardwareVersion hardware_version_;
    HardwareCapabilities capabilities_;
    uint32_t system_clock_freq_;
    uint32_t peripheral_clock_freq_;
    PowerMode power_mode_;
    ResetReason reset_reason_;
    HALResult last_error_;
    std::string error_description_;
    
    std::map<TimerChannel, std::shared_ptr<HardwareTimer>> timers_;
    std::shared_ptr<SystemClock> system_clock_;
    std::shared_ptr<HighResolutionTimer> high_res_timer_;
    std::shared_ptr<InterruptController> interrupt_controller_;
    std::shared_ptr<DMAController> dma_controller_;
    std::shared_ptr<MemoryProtectionUnit> mpu_;

    alignas(4096) std::array<uint8_t, 4096> simulated_code_range_{};
    alignas(4096) std::array<uint8_t, 4096> simulated_stack_guard_range_{};
    alignas(4096) std::array<uint8_t, 4096> simulated_peripheral_range_{};
    alignas(4096) std::array<uint8_t, 4096> simulated_writable_payload_range_{};
    alignas(4096) std::array<uint8_t, 4096> simulated_read_only_payload_range_{};
    
    std::map<std::string, std::string> fault_injections_;
    float simulation_speed_{1.0f};
};

SimulationHAL::SimulationHAL() : pImpl(std::make_unique<Impl>()) {}
SimulationHAL::~SimulationHAL() = default;

HALResult SimulationHAL::initialize() {
    pImpl->state_ = HALState::INITIALIZING;
    
    pImpl->interrupt_controller_->initialize();
    pImpl->dma_controller_->initialize();
    pImpl->mpu_->initialize();
    
    pImpl->state_ = HALState::READY;
    return HALResult::SUCCESS;
}

HALResult SimulationHAL::shutdown() {
    pImpl->state_ = HALState::SHUTDOWN;
    
    pImpl->interrupt_controller_->shutdown();
    pImpl->dma_controller_->shutdown();
    pImpl->mpu_->shutdown();
    
    return HALResult::SUCCESS;
}

HALResult SimulationHAL::reset() {
    pImpl->reset_reason_ = ResetReason::SOFTWARE;
    return initialize();
}

HALState SimulationHAL::get_state() const {
    return pImpl->state_;
}

HardwareVersion SimulationHAL::get_hardware_version() const {
    return pImpl->hardware_version_;
}

HardwareCapabilities SimulationHAL::get_capabilities() const {
    return pImpl->capabilities_;
}

HALResult SimulationHAL::perform_self_test() {
    pImpl->state_ = HALState::ACTIVE;
    return HALResult::SUCCESS;
}

HALResult SimulationHAL::get_last_error() const {
    return pImpl->last_error_;
}

std::string SimulationHAL::get_error_description() const {
    return pImpl->error_description_;
}

std::shared_ptr<HardwareTimer> SimulationHAL::get_timer(TimerChannel channel) {
    auto it = pImpl->timers_.find(channel);
    return (it != pImpl->timers_.end()) ? it->second : nullptr;
}

std::shared_ptr<SystemClock> SimulationHAL::get_system_clock() {
    return pImpl->system_clock_;
}

std::shared_ptr<HighResolutionTimer> SimulationHAL::get_high_resolution_timer() {
    return pImpl->high_res_timer_;
}

std::shared_ptr<InterruptController> SimulationHAL::get_interrupt_controller() {
    return pImpl->interrupt_controller_;
}

std::shared_ptr<DMAController> SimulationHAL::get_dma_controller() {
    return pImpl->dma_controller_;
}

std::shared_ptr<MemoryProtectionUnit> SimulationHAL::get_mpu() {
    return pImpl->mpu_;
}

bool SimulationHAL::get_fcc_memory_protection_layout(
    FCCMemoryProtectionLayout& layout) const {
    layout.physical_hardware = false;
    layout.executable_code = {
        reinterpret_cast<uintptr_t>(pImpl->simulated_code_range_.data()),
        pImpl->simulated_code_range_.size()};
    layout.stack_guard = {
        reinterpret_cast<uintptr_t>(pImpl->simulated_stack_guard_range_.data()),
        pImpl->simulated_stack_guard_range_.size()};
    layout.peripheral_registers = {
        reinterpret_cast<uintptr_t>(pImpl->simulated_peripheral_range_.data()),
        pImpl->simulated_peripheral_range_.size()};
    layout.writable_fcc_payloads = {
        reinterpret_cast<uintptr_t>(pImpl->simulated_writable_payload_range_.data()),
        pImpl->simulated_writable_payload_range_.size()};
    layout.read_only_configuration_payloads = {
        reinterpret_cast<uintptr_t>(pImpl->simulated_read_only_payload_range_.data()),
        pImpl->simulated_read_only_payload_range_.size()};
    return true;
}

std::shared_ptr<StackProtection> SimulationHAL::get_stack_protection() {
    return nullptr;
}

std::shared_ptr<HeapProtection> SimulationHAL::get_heap_protection() {
    return nullptr;
}

HALResult SimulationHAL::configure_clock_tree(uint32_t system_clock_hz) {
    pImpl->system_clock_freq_ = system_clock_hz;
    pImpl->peripheral_clock_freq_ = system_clock_hz / 2;
    return HALResult::SUCCESS;
}

uint32_t SimulationHAL::get_system_clock_frequency() const {
    return pImpl->system_clock_freq_;
}

uint32_t SimulationHAL::get_peripheral_clock_frequency() const {
    return pImpl->peripheral_clock_freq_;
}

HALResult SimulationHAL::enable_cache() { return HALResult::SUCCESS; }
HALResult SimulationHAL::disable_cache() { return HALResult::SUCCESS; }
HALResult SimulationHAL::flush_cache() { return HALResult::SUCCESS; }
HALResult SimulationHAL::invalidate_cache() { return HALResult::SUCCESS; }

HALResult SimulationHAL::configure_power_mode(PowerMode mode) {
    pImpl->power_mode_ = mode;
    return HALResult::SUCCESS;
}

SimulationHAL::PowerMode SimulationHAL::get_current_power_mode() const {
    return pImpl->power_mode_;
}

HALResult SimulationHAL::trigger_system_reset() {
    pImpl->reset_reason_ = ResetReason::SOFTWARE;
    return reset();
}

SimulationHAL::ResetReason SimulationHAL::get_reset_reason() const {
    return pImpl->reset_reason_;
}

uint32_t SimulationHAL::get_unique_device_id() const {
    return 0x12345678;
}

uint32_t SimulationHAL::get_flash_size() const {
    return 2 * 1024 * 1024;
}

uint32_t SimulationHAL::get_ram_size() const {
    return 512 * 1024;
}

void SimulationHAL::inject_fault(const std::string& component, const std::string& fault_type) {
    pImpl->fault_injections_[component] = fault_type;
}

void SimulationHAL::clear_fault(const std::string& component) {
    pImpl->fault_injections_.erase(component);
}

void SimulationHAL::set_simulation_speed(float speed_multiplier) {
    pImpl->simulation_speed_ = speed_multiplier;
}

} // namespace platform
} // namespace hal
} // namespace autopilot
