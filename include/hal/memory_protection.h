#pragma once

#include "hal_types.h"
#include <vector>
#include <functional>

namespace autopilot {
namespace hal {

class MemoryProtectionUnit {
public:
    enum class AccessPermission {
        NO_ACCESS = 0,
        READ_ONLY = 1,
        WRITE_ONLY = 2,
        READ_WRITE = 3,
        EXECUTE_ONLY = 4,
        READ_EXECUTE = 5,
        FULL_ACCESS = 7
    };
    
    enum class MemoryAttribute {
        STRONGLY_ORDERED,
        DEVICE,
        NORMAL_NONCACHEABLE,
        NORMAL_CACHEABLE_WT,
        NORMAL_CACHEABLE_WB,
        NORMAL_CACHEABLE_WBWA
    };
    
    enum class ShareabilityDomain {
        NON_SHAREABLE,
        INNER_SHAREABLE,
        OUTER_SHAREABLE,
        FULL_SYSTEM
    };
    
    struct RegionConfig {
        uint32_t region_number;
        uintptr_t base_address;
        size_t size;
        AccessPermission permission;
        MemoryAttribute attribute;
        ShareabilityDomain shareability;
        bool enable;
        bool subregion_disable[8];
    };
    
    struct ViolationInfo {
        uintptr_t fault_address;
        AccessPermission attempted_access;
        uint32_t violating_region;
        std::chrono::system_clock::time_point timestamp;
        uint32_t cpu_id;
        uint32_t process_id;
    };
    
    using ViolationHandler = std::function<void(const ViolationInfo&)>;
    
    virtual ~MemoryProtectionUnit() = default;
    
    virtual HALResult initialize() = 0;
    virtual HALResult shutdown() = 0;
    virtual HALResult reset() = 0;
    
    virtual HALResult configure_region(const RegionConfig& config) = 0;
    virtual HALResult enable_region(uint32_t region_number) = 0;
    virtual HALResult disable_region(uint32_t region_number) = 0;
    virtual RegionConfig get_region_config(uint32_t region_number) const = 0;
    
    virtual uint32_t get_number_of_regions() const = 0;
    virtual bool is_region_enabled(uint32_t region_number) const = 0;
    
    virtual HALResult set_violation_handler(ViolationHandler handler) = 0;
    virtual HALResult clear_violation_handler() = 0;
    
    virtual bool is_address_valid(uintptr_t address, AccessPermission permission) const = 0;
    virtual uint32_t get_region_for_address(uintptr_t address) const = 0;
    
    virtual ViolationInfo get_last_violation() const = 0;
    virtual uint32_t get_violation_count() const = 0;
    virtual HALResult clear_violation_history() = 0;
    
    virtual HALResult enable_mpu() = 0;
    virtual HALResult disable_mpu() = 0;
    virtual bool is_mpu_enabled() const = 0;
};

class StackProtection {
public:
    struct StackConfig {
        uintptr_t stack_base;
        size_t stack_size;
        size_t guard_size;
        bool enable_overflow_detection;
        bool enable_underflow_detection;
        bool enable_canary;
        uint32_t canary_value;
    };
    
    struct StackUsageInfo {
        size_t current_usage;
        size_t peak_usage;
        size_t available;
        uint32_t overflow_count;
        uint32_t underflow_count;
        bool canary_intact;
    };
    
    virtual ~StackProtection() = default;
    
    virtual HALResult configure_stack_protection(const StackConfig& config) = 0;
    virtual HALResult enable_stack_monitoring() = 0;
    virtual HALResult disable_stack_monitoring() = 0;
    
    virtual StackUsageInfo get_stack_usage() const = 0;
    virtual HALResult reset_peak_usage() = 0;
    
    virtual bool check_stack_integrity() const = 0;
    virtual HALResult paint_stack_pattern() = 0;
    virtual size_t calculate_stack_usage() const = 0;
};

class HeapProtection {
public:
    struct HeapConfig {
        uintptr_t heap_base;
        size_t heap_size;
        bool enable_guard_blocks;
        size_t guard_block_size;
        bool enable_allocation_tracking;
        bool enable_corruption_detection;
        uint32_t fill_pattern;
    };
    
    struct HeapStatistics {
        size_t total_size;
        size_t used_size;
        size_t free_size;
        size_t largest_free_block;
        uint32_t allocation_count;
        uint32_t deallocation_count;
        uint32_t corruption_count;
        size_t peak_usage;
    };
    
    virtual ~HeapProtection() = default;
    
    virtual HALResult configure_heap_protection(const HeapConfig& config) = 0;
    virtual HALResult enable_heap_monitoring() = 0;
    virtual HALResult disable_heap_monitoring() = 0;
    
    virtual HeapStatistics get_heap_statistics() const = 0;
    virtual HALResult check_heap_integrity() = 0;
    virtual HALResult defragment_heap() = 0;
    
    virtual std::vector<MemoryRegion> get_allocated_blocks() const = 0;
    virtual bool is_valid_heap_pointer(void* ptr) const = 0;
};

} // namespace hal
} // namespace autopilot