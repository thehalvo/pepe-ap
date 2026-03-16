#pragma once

#include "hal_types.h"
#include <memory>
#include <vector>
#include <mutex>

namespace autopilot {
namespace hal {

class HALBase {
public:
    HALBase() = default;
    explicit HALBase(HardwareType type) : hardware_type_(type) {}
    virtual ~HALBase() = default;

    HALBase(const HALBase&) = delete;
    HALBase& operator=(const HALBase&) = delete;

    HardwareType get_hardware_type() const { return hardware_type_; }

protected:
    HardwareType hardware_type_ = HardwareType::GENERIC;
    
    virtual HALResult initialize() = 0;
    virtual HALResult shutdown() = 0;
    virtual HALResult reset() = 0;
    
    virtual HALState get_state() const = 0;
    virtual HardwarePlatform get_platform() const = 0;
    virtual BoardType get_board_type() const = 0;
    virtual HardwareVersion get_hardware_version() const = 0;
    virtual HardwareCapabilities get_capabilities() const = 0;
    
    virtual HALResult perform_self_test() = 0;
    virtual HALResult get_last_error() const = 0;
    virtual std::string get_error_description() const = 0;
    
    virtual bool is_initialized() const {
        return get_state() == HALState::READY || get_state() == HALState::ACTIVE;
    }
    
    virtual bool is_error() const {
        return get_state() == HALState::ERROR || get_state() == HALState::FAULT;
    }
};

class HALFactory {
public:
    static std::unique_ptr<HALBase> create_hal(HardwarePlatform platform, BoardType board);
    static std::vector<HardwarePlatform> get_supported_platforms();
    static std::vector<BoardType> get_supported_boards(HardwarePlatform platform);
};

class CriticalSection {
public:
    CriticalSection() { enter(); }
    ~CriticalSection() { exit(); }
    
    CriticalSection(const CriticalSection&) = delete;
    CriticalSection& operator=(const CriticalSection&) = delete;
    
    static void enter();
    static void exit();
    
private:
    static std::mutex critical_mutex_;
    static thread_local int nesting_level_;
};

template<typename T>
class HardwareRegister {
public:
    explicit HardwareRegister(volatile T* address) : address_(address) {}
    
    T read() const {
        return *address_;
    }
    
    void write(T value) {
        *address_ = value;
    }
    
    void set_bits(T mask) {
        *address_ |= mask;
    }
    
    void clear_bits(T mask) {
        *address_ &= ~mask;
    }
    
    void toggle_bits(T mask) {
        *address_ ^= mask;
    }
    
    void modify(T clear_mask, T set_mask) {
        T temp = *address_;
        temp &= ~clear_mask;
        temp |= set_mask;
        *address_ = temp;
    }
    
    bool test_bit(T mask) const {
        return (*address_ & mask) != 0;
    }
    
private:
    volatile T* address_;
};

using Register8 = HardwareRegister<uint8_t>;
using Register16 = HardwareRegister<uint16_t>;
using Register32 = HardwareRegister<uint32_t>;

} // namespace hal
} // namespace autopilot