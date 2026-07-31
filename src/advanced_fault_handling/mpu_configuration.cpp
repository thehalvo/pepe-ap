#include "mpu_configuration.h"
#include <algorithm>
#include <cstring>
#include <stdexcept>
#include <chrono>

// Platform-specific memory barrier macros
#if defined(__arm__) || defined(__ARM_ARCH)
    #define DSB_BARRIER() __asm__ __volatile__("dsb sy" ::: "memory")
    #define ISB_BARRIER() __asm__ __volatile__("isb sy" ::: "memory")
#elif defined(__aarch64__)
    #define DSB_BARRIER() __asm__ __volatile__("dsb sy" ::: "memory")
    #define ISB_BARRIER() ISB_BARRIER()
#else
    // For non-ARM platforms (x86, etc.), use compiler memory barriers
    #define DSB_BARRIER() __asm__ __volatile__("" ::: "memory")
    #define ISB_BARRIER() __asm__ __volatile__("" ::: "memory")
#endif

namespace autopilot {
namespace mpu {

void MPUViolationHandler::register_handler(ViolationCallback callback) {
    handlers_.push_back(callback);
}

void MPUViolationHandler::handle_violation(const ViolationInfo& info) {
    for (const auto& handler : handlers_) {
        handler(info);
    }
}

MPUConfiguration::MPUConfiguration()
    : active_partition_id_(UINT32_MAX)
    , mpu_enabled_(false) {
    
    std::fill(region_allocation_map_.begin(), region_allocation_map_.end(), false);
    std::memset(&statistics_, 0, sizeof(statistics_));
}

MPUConfiguration::~MPUConfiguration() {
    if (hardware_ && mpu_enabled_) {
        hardware_->disable_mpu();
    }
}

bool MPUConfiguration::initialize(std::unique_ptr<MPUHardwareInterface> hw_interface) {
    if (!hw_interface) {
        return false;
    }
    
    hardware_ = std::move(hw_interface);
    
    if (!hardware_->initialize()) {
        return false;
    }
    
    if (!hardware_->clear_all_regions()) {
        return false;
    }
    
    if (!hardware_->set_default_memory_map()) {
        return false;
    }
    
    return true;
}

bool MPUConfiguration::create_partition_memory_map(
    uint32_t partition_id,
    const PartitionMemoryMap& memory_map
) {
    if (partition_id >= MAX_PARTITIONS) {
        return false;
    }
    
    // Validate memory regions
    for (const auto& region : memory_map.regions) {
        if (!validate_region_alignment(region.base_address, region.size)) {
            return false;
        }
    }
    
    partition_maps_[partition_id] = memory_map;
    
    return true;
}

bool MPUConfiguration::activate_partition(uint32_t partition_id) {
    if (partition_id >= MAX_PARTITIONS || !hardware_) {
        return false;
    }
    
    // Deactivate current partition if any
    if (active_partition_id_ != UINT32_MAX) {
        deactivate_partition(active_partition_id_);
    }
    
    const auto& map = partition_maps_[partition_id];
    
    if (!configure_partition_regions(map)) {
        return false;
    }
    
    // Configure shared memory regions for this partition
    for (const auto& shared : shared_regions_) {
        auto it = std::find(
            shared.allowed_partitions.begin(),
            shared.allowed_partitions.end(),
            partition_id
        );
        
        if (it != shared.allowed_partitions.end()) {
            hardware_->configure_region(shared.region);
        }
    }
    
    if (!mpu_enabled_) {
        if (!hardware_->enable_mpu()) {
            return false;
        }
        mpu_enabled_ = true;
    }
    
    active_partition_id_ = partition_id;
    statistics_.context_switches++;
    statistics_.active_partition_id = partition_id;
    
    return true;
}

bool MPUConfiguration::deactivate_partition(uint32_t partition_id) {
    if (partition_id >= MAX_PARTITIONS || 
        partition_id != active_partition_id_ ||
        !hardware_) {
        return false;
    }
    
    if (!clear_partition_regions()) {
        return false;
    }
    
    active_partition_id_ = UINT32_MAX;
    
    return true;
}

bool MPUConfiguration::configure_shared_memory_region(
    uintptr_t base_address,
    size_t size,
    const std::vector<uint32_t>& allowed_partitions,
    MemoryPermission permission
) {
    if (!validate_region_alignment(base_address, size)) {
        return false;
    }
    
    SharedMemoryRegion shared;
    shared.region.base_address = base_address;
    shared.region.size = calculate_region_size(size);
    shared.region.permission = permission;
    shared.region.attribute = MemoryAttribute::NORMAL_CACHED;
    shared.region.cache_policy = CachePolicy::WRITE_BACK_WRITE_ALLOCATE;
    shared.region.shareability = ShareabilityDomain::INNER_SHAREABLE;
    shared.region.region_number = allocate_region_number();
    shared.region.enabled = true;
    shared.region.privileged_only = false;
    shared.region.executable_never = true;
    shared.allowed_partitions = allowed_partitions;
    
    if (shared.region.region_number == 0xFF) {
        return false;  // No free regions
    }
    
    shared_regions_.push_back(shared);
    
    return true;
}

bool MPUConfiguration::validate_memory_access(
    uint32_t partition_id,
    uintptr_t address,
    size_t size,
    MemoryPermission permission
) {
    if (partition_id >= MAX_PARTITIONS) {
        return false;
    }
    
    const auto& map = partition_maps_[partition_id];
    
    // Check partition's own regions
    for (const auto& region : map.regions) {
        if (address >= region.base_address &&
            (address + size) <= (region.base_address + region.size)) {
            
            // Check permission compatibility
            uint8_t required = static_cast<uint8_t>(permission);
            uint8_t available = static_cast<uint8_t>(region.permission);
            
            return (required & available) == required;
        }
    }
    
    // Check shared regions
    for (const auto& shared : shared_regions_) {
        auto it = std::find(
            shared.allowed_partitions.begin(),
            shared.allowed_partitions.end(),
            partition_id
        );
        
        if (it != shared.allowed_partitions.end()) {
            const auto& region = shared.region;
            if (address >= region.base_address &&
                (address + size) <= (region.base_address + region.size)) {
                
                uint8_t required = static_cast<uint8_t>(permission);
                uint8_t available = static_cast<uint8_t>(region.permission);
                
                return (required & available) == required;
            }
        }
    }
    
    return false;
}

void MPUConfiguration::register_violation_handler(
    MPUViolationHandler::ViolationCallback handler
) {
    violation_handler_.register_handler(handler);
}

bool MPUConfiguration::enforce_stack_protection(uint32_t partition_id, bool enable) {
    if (partition_id >= MAX_PARTITIONS || !hardware_) {
        return false;
    }
    
    auto& map = partition_maps_[partition_id];
    
    if (enable) {
        // Create guard region below stack
        MemoryRegion guard;
        guard.base_address = map.stack_base - 4096;  // 4KB guard
        guard.size = 4096;
        guard.permission = MemoryPermission::NO_ACCESS;
        guard.attribute = MemoryAttribute::STRONGLY_ORDERED;
        guard.region_number = allocate_region_number();
        guard.enabled = true;
        guard.privileged_only = false;
        guard.executable_never = true;
        
        if (guard.region_number == 0xFF) {
            return false;
        }
        
        map.regions.push_back(guard);
        
        if (partition_id == active_partition_id_) {
            hardware_->configure_region(guard);
        }
    } else {
        // Remove stack guard regions
        map.regions.erase(
            std::remove_if(map.regions.begin(), map.regions.end(),
                [&map](const MemoryRegion& r) {
                    return r.base_address == (map.stack_base - 4096);
                }
            ),
            map.regions.end()
        );
    }
    
    return true;
}

bool MPUConfiguration::enforce_heap_protection(uint32_t partition_id, bool enable) {
    if (partition_id >= MAX_PARTITIONS || !hardware_) {
        return false;
    }
    
    auto& map = partition_maps_[partition_id];
    
    if (enable) {
        // Protect heap boundaries
        MemoryRegion heap_region;
        heap_region.base_address = map.heap_base;
        heap_region.size = map.heap_size;
        heap_region.permission = MemoryPermission::READ_WRITE;
        heap_region.attribute = MemoryAttribute::NORMAL_CACHED;
        heap_region.cache_policy = CachePolicy::WRITE_BACK_WRITE_ALLOCATE;
        heap_region.region_number = allocate_region_number();
        heap_region.enabled = true;
        heap_region.privileged_only = false;
        heap_region.executable_never = true;
        
        if (heap_region.region_number == 0xFF) {
            return false;
        }
        
        map.regions.push_back(heap_region);
        
        if (partition_id == active_partition_id_) {
            hardware_->configure_region(heap_region);
        }
    }
    
    return true;
}

MPUConfiguration::MPUStatistics MPUConfiguration::get_statistics() const {
    MPUStatistics stats = statistics_;
    stats.active_regions_count = std::count(
        region_allocation_map_.begin(),
        region_allocation_map_.end(),
        true
    );
    return stats;
}

void MPUConfiguration::reset_statistics() {
    std::memset(&statistics_, 0, sizeof(statistics_));
    statistics_.active_partition_id = active_partition_id_;
}

bool MPUConfiguration::perform_self_test() {
    if (!hardware_) {
        return false;
    }
    
    // Save current state
    uint32_t saved_partition = active_partition_id_;
    
    // Test region configuration
    MemoryRegion test_region;
    test_region.base_address = 0x20000000;  // Typical RAM address
    test_region.size = 4096;
    test_region.permission = MemoryPermission::READ_WRITE;
    test_region.attribute = MemoryAttribute::NORMAL_CACHED;
    test_region.region_number = 0;
    test_region.enabled = true;
    
    if (!hardware_->configure_region(test_region)) {
        return false;
    }
    
    MemoryRegion readback;
    if (!hardware_->get_region_config(0, readback)) {
        return false;
    }
    
    if (readback.base_address != test_region.base_address ||
        readback.size != test_region.size) {
        return false;
    }
    
    // Restore state
    if (saved_partition != UINT32_MAX) {
        activate_partition(saved_partition);
    }
    
    return true;
}

bool MPUConfiguration::configure_partition_regions(const PartitionMemoryMap& map) {
    // Configure code region
    MemoryRegion code_region;
    code_region.base_address = map.code_base;
    code_region.size = map.code_size;
    code_region.permission = MemoryPermission::READ_EXECUTE;
    code_region.attribute = MemoryAttribute::NORMAL_CACHED;
    code_region.cache_policy = CachePolicy::WRITE_BACK_WRITE_ALLOCATE;
    code_region.region_number = allocate_region_number();
    code_region.enabled = true;
    code_region.privileged_only = false;
    code_region.executable_never = false;
    
    if (!hardware_->configure_region(code_region)) {
        release_region_number(code_region.region_number);
        return false;
    }
    
    // Configure data region
    MemoryRegion data_region;
    data_region.base_address = map.data_base;
    data_region.size = map.data_size;
    data_region.permission = MemoryPermission::READ_WRITE;
    data_region.attribute = MemoryAttribute::NORMAL_CACHED;
    data_region.cache_policy = CachePolicy::WRITE_BACK_WRITE_ALLOCATE;
    data_region.region_number = allocate_region_number();
    data_region.enabled = true;
    data_region.privileged_only = false;
    data_region.executable_never = true;
    
    if (!hardware_->configure_region(data_region)) {
        release_region_number(data_region.region_number);
        return false;
    }
    
    // Configure stack region
    MemoryRegion stack_region;
    stack_region.base_address = map.stack_base;
    stack_region.size = map.stack_size;
    stack_region.permission = MemoryPermission::READ_WRITE;
    stack_region.attribute = MemoryAttribute::NORMAL_CACHED;
    stack_region.cache_policy = CachePolicy::WRITE_BACK_WRITE_ALLOCATE;
    stack_region.region_number = allocate_region_number();
    stack_region.enabled = true;
    stack_region.privileged_only = false;
    stack_region.executable_never = true;
    
    if (!hardware_->configure_region(stack_region)) {
        release_region_number(stack_region.region_number);
        return false;
    }
    
    // Configure custom regions
    for (const auto& region : map.regions) {
        if (!hardware_->configure_region(region)) {
            return false;
        }
    }
    
    statistics_.region_reconfigurations++;
    
    return true;
}

bool MPUConfiguration::clear_partition_regions() {
    if (!hardware_) {
        return false;
    }
    
    for (size_t i = 0; i < MAX_MPU_REGIONS; ++i) {
        if (region_allocation_map_[i]) {
            hardware_->disable_region(i);
            region_allocation_map_[i] = false;
        }
    }
    
    return true;
}

uint8_t MPUConfiguration::allocate_region_number() {
    for (size_t i = 0; i < MAX_MPU_REGIONS; ++i) {
        if (!region_allocation_map_[i]) {
            region_allocation_map_[i] = true;
            return static_cast<uint8_t>(i);
        }
    }
    return 0xFF;  // No free region
}

void MPUConfiguration::release_region_number(uint8_t region_num) {
    if (region_num < MAX_MPU_REGIONS) {
        region_allocation_map_[region_num] = false;
    }
}

bool MPUConfiguration::validate_region_alignment(uintptr_t address, size_t size) {
    // MPU regions must be aligned to their size
    // Size must be power of 2, minimum 32 bytes
    if (size < 32 || (size & (size - 1)) != 0) {
        return false;
    }
    
    return (address & (size - 1)) == 0;
}

size_t MPUConfiguration::calculate_region_size(size_t requested_size) {
    // Round up to next power of 2
    size_t size = 32;  // Minimum MPU region size
    while (size < requested_size && size != 0) {
        size <<= 1;
    }
    return size;
}

// CortexM7MPU Implementation
CortexM7MPU::CortexM7MPU() {
}

CortexM7MPU::~CortexM7MPU() {
    disable_mpu();
}

bool CortexM7MPU::initialize() {
    // Read MPU type register to verify MPU is present
    volatile uint32_t* mpu_type = reinterpret_cast<volatile uint32_t*>(MPU_TYPE_REG);
    uint32_t type_value = *mpu_type;
    
    if ((type_value & 0xFF00) == 0) {
        return false;  // No MPU present
    }
    
    // Disable MPU during configuration
    disable_mpu();
    
    return true;
}

bool CortexM7MPU::configure_region(const MemoryRegion& region) {
    if (region.region_number >= get_number_of_regions()) {
        return false;
    }
    
    // Select region
    volatile uint32_t* rnr = reinterpret_cast<volatile uint32_t*>(MPU_RNR_REG);
    *rnr = region.region_number;
    
    // Configure base address
    volatile uint32_t* rbar = reinterpret_cast<volatile uint32_t*>(MPU_RBAR_REG);
    *rbar = region.base_address & 0xFFFFFFE0;  // Clear lower 5 bits
    
    // Configure size and attributes
    uint32_t rasr = encode_permissions(region);
    rasr |= encode_size(region.size) << 1;
    rasr |= region.enabled ? 1 : 0;
    
    volatile uint32_t* rasr_reg = reinterpret_cast<volatile uint32_t*>(MPU_RASR_REG);
    *rasr_reg = rasr;
    
    return true;
}

bool CortexM7MPU::enable_region(uint8_t region_number) {
    if (region_number >= get_number_of_regions()) {
        return false;
    }
    
    volatile uint32_t* rnr = reinterpret_cast<volatile uint32_t*>(MPU_RNR_REG);
    *rnr = region_number;
    
    volatile uint32_t* rasr = reinterpret_cast<volatile uint32_t*>(MPU_RASR_REG);
    *rasr |= 1;  // Set enable bit
    
    return true;
}

bool CortexM7MPU::disable_region(uint8_t region_number) {
    if (region_number >= get_number_of_regions()) {
        return false;
    }
    
    volatile uint32_t* rnr = reinterpret_cast<volatile uint32_t*>(MPU_RNR_REG);
    *rnr = region_number;
    
    volatile uint32_t* rasr = reinterpret_cast<volatile uint32_t*>(MPU_RASR_REG);
    *rasr &= ~1;  // Clear enable bit
    
    return true;
}

bool CortexM7MPU::enable_mpu() {
    volatile uint32_t* ctrl = reinterpret_cast<volatile uint32_t*>(MPU_CTRL_REG);
    *ctrl = 0x05;  // Enable MPU with default memory map for privileged access
    
    // Memory barrier to ensure MPU settings take effect
    DSB_BARRIER();
    ISB_BARRIER();
    
    return true;
}

bool CortexM7MPU::disable_mpu() {
    volatile uint32_t* ctrl = reinterpret_cast<volatile uint32_t*>(MPU_CTRL_REG);
    *ctrl = 0x00;  // Disable MPU
    
    // Memory barrier
    DSB_BARRIER();
    ISB_BARRIER();
    
    return true;
}

uint32_t CortexM7MPU::get_number_of_regions() const {
    volatile uint32_t* mpu_type = reinterpret_cast<volatile uint32_t*>(MPU_TYPE_REG);
    return (*mpu_type >> 8) & 0xFF;
}

bool CortexM7MPU::get_region_config(uint8_t region_number, MemoryRegion& region) {
    if (region_number >= get_number_of_regions()) {
        return false;
    }
    
    volatile uint32_t* rnr = reinterpret_cast<volatile uint32_t*>(MPU_RNR_REG);
    *rnr = region_number;
    
    volatile uint32_t* rbar = reinterpret_cast<volatile uint32_t*>(MPU_RBAR_REG);
    volatile uint32_t* rasr = reinterpret_cast<volatile uint32_t*>(MPU_RASR_REG);
    
    region.region_number = region_number;
    region.base_address = *rbar & 0xFFFFFFE0;
    region.enabled = (*rasr & 1) != 0;
    
    uint32_t size_bits = (*rasr >> 1) & 0x1F;
    region.size = 1UL << (size_bits + 1);
    
    decode_permissions(*rasr, region);
    
    return true;
}

bool CortexM7MPU::clear_all_regions() {
    for (uint32_t i = 0; i < get_number_of_regions(); ++i) {
        disable_region(i);
    }
    return true;
}

bool CortexM7MPU::set_default_memory_map() {
    // Configure default background region
    // This is typically done through MPU_CTRL register
    return true;
}

uint32_t CortexM7MPU::encode_size(size_t size) {
    // Size must be power of 2, minimum 32 bytes
    uint32_t size_bits = 4;  // 2^5 = 32 bytes minimum
    size_t test_size = 32;
    
    while (test_size < size && size_bits < 31) {
        test_size <<= 1;
        size_bits++;
    }
    
    return size_bits;
}

uint32_t CortexM7MPU::encode_permissions(const MemoryRegion& region) {
    uint32_t rasr = 0;
    
    // Access permissions (AP bits 24-26)
    switch (region.permission) {
        case MemoryPermission::NO_ACCESS:
            rasr |= (0x0 << 24);
            break;
        case MemoryPermission::READ_ONLY:
            rasr |= (0x6 << 24);
            break;
        case MemoryPermission::READ_WRITE:
        case MemoryPermission::READ_WRITE_EXECUTE:
            rasr |= (0x3 << 24);
            break;
        default:
            rasr |= (0x3 << 24);
            break;
    }
    
    // Execute never (XN bit 28)
    if (region.executable_never) {
        rasr |= (1 << 28);
    }
    
    // Memory attributes (TEX, C, B, S bits)
    switch (region.attribute) {
        case MemoryAttribute::NORMAL_CACHED:
            rasr |= (1 << 17) | (1 << 16);  // C=1, B=1
            break;
        case MemoryAttribute::NORMAL_UNCACHED:
            rasr |= (1 << 16);  // C=0, B=1
            break;
        case MemoryAttribute::DEVICE_SHAREABLE:
            rasr |= (2 << 19) | (1 << 18);  // TEX=010, S=1
            break;
        case MemoryAttribute::STRONGLY_ORDERED:
            rasr |= (0 << 19);  // TEX=000, C=0, B=0
            break;
        default:
            break;
    }
    
    // Shareability
    if (region.shareability != ShareabilityDomain::NON_SHAREABLE) {
        rasr |= (1 << 18);  // S bit
    }
    
    return rasr;
}

void CortexM7MPU::decode_permissions(uint32_t rasr, MemoryRegion& region) {
    // Decode access permissions
    uint32_t ap = (rasr >> 24) & 0x7;
    bool xn = (rasr >> 28) & 0x1;
    
    region.executable_never = xn;
    
    switch (ap) {
        case 0x0:
            region.permission = MemoryPermission::NO_ACCESS;
            break;
        case 0x6:
            region.permission = MemoryPermission::READ_ONLY;
            break;
        case 0x3:
            region.permission = xn ? MemoryPermission::READ_WRITE : 
                                   MemoryPermission::READ_WRITE_EXECUTE;
            break;
        default:
            region.permission = MemoryPermission::READ_WRITE;
            break;
    }
    
    // Decode memory attributes
    uint32_t tex = (rasr >> 19) & 0x7;
    bool c = (rasr >> 17) & 0x1;
    bool b = (rasr >> 16) & 0x1;
    bool s = (rasr >> 18) & 0x1;
    
    if (tex == 0 && !c && !b) {
        region.attribute = MemoryAttribute::STRONGLY_ORDERED;
    } else if (tex == 2) {
        region.attribute = MemoryAttribute::DEVICE_SHAREABLE;
    } else if (c && b) {
        region.attribute = MemoryAttribute::NORMAL_CACHED;
    } else {
        region.attribute = MemoryAttribute::NORMAL_UNCACHED;
    }
    
    region.shareability = s ? ShareabilityDomain::INNER_SHAREABLE : 
                             ShareabilityDomain::NON_SHAREABLE;
}

// MPUContextManager Implementation
bool MPUContextManager::save_context(uint32_t partition_id, MPUHardwareInterface* hardware) {
    if (partition_id >= MAX_PARTITIONS || !hardware) {
        return false;
    }
    
    auto& context = contexts_[partition_id];
    context.partition_id = partition_id;
    context.active_regions_mask = 0;
    
    for (uint32_t i = 0; i < hardware->get_number_of_regions(); ++i) {
        if (hardware->get_region_config(i, context.regions[i])) {
            if (context.regions[i].enabled) {
                context.active_regions_mask |= (1 << i);
            }
        }
    }
    
    return true;
}

bool MPUContextManager::restore_context(uint32_t partition_id, MPUHardwareInterface* hardware) {
    if (partition_id >= MAX_PARTITIONS || !hardware) {
        return false;
    }
    
    const auto& context = contexts_[partition_id];
    
    for (uint32_t i = 0; i < hardware->get_number_of_regions(); ++i) {
        if (context.active_regions_mask & (1 << i)) {
            hardware->configure_region(context.regions[i]);
        } else {
            hardware->disable_region(i);
        }
    }
    
    return true;
}

void MPUContextManager::clear_context(uint32_t partition_id) {
    if (partition_id < MAX_PARTITIONS) {
        contexts_[partition_id] = Context{};
    }
}

// MPUSafetyMonitor Implementation
void MPUSafetyMonitor::analyze_violation(const MPUViolationHandler::ViolationInfo& info) {
    if (info.partition_id < MAX_PARTITIONS) {
        violation_counts_[info.partition_id]++;
        
        // Check for repeated violations
        if (violation_counts_[info.partition_id] > 10) {
            quarantine_partition(info.partition_id);
        }
    }
    
    SafetyEvent event;
    event.type = classify_violation(info);
    event.partition_id = info.partition_id;
    event.address = info.fault_address;
    event.timestamp = info.timestamp;
    event.violation_count = violation_counts_[info.partition_id];
    
    // Add to history
    if (event_history_.size() >= MAX_EVENTS) {
        event_history_.erase(event_history_.begin());
    }
    event_history_.push_back(event);
    
    // Call registered handlers
    auto it = safety_handlers_.find(event.type);
    if (it != safety_handlers_.end()) {
        it->second(event);
    }
}

std::vector<MPUSafetyMonitor::SafetyEvent> MPUSafetyMonitor::get_recent_events(
    size_t count
) const {
    size_t start = event_history_.size() > count ? 
                   event_history_.size() - count : 0;
    
    return std::vector<SafetyEvent>(
        event_history_.begin() + start,
        event_history_.end()
    );
}

void MPUSafetyMonitor::register_safety_handler(
    ViolationType type,
    std::function<void(const SafetyEvent&)> handler
) {
    safety_handlers_[type] = handler;
}

bool MPUSafetyMonitor::is_partition_quarantined(uint32_t partition_id) const {
    if (partition_id < MAX_PARTITIONS) {
        return quarantined_partitions_[partition_id];
    }
    return false;
}

void MPUSafetyMonitor::quarantine_partition(uint32_t partition_id) {
    if (partition_id < MAX_PARTITIONS) {
        quarantined_partitions_[partition_id] = true;
    }
}

void MPUSafetyMonitor::release_quarantine(uint32_t partition_id) {
    if (partition_id < MAX_PARTITIONS) {
        quarantined_partitions_[partition_id] = false;
        violation_counts_[partition_id] = 0;
    }
}

MPUSafetyMonitor::ViolationType MPUSafetyMonitor::classify_violation(
    const MPUViolationHandler::ViolationInfo& info
) {
    // Null pointer access
    if (info.fault_address < 0x1000) {
        return ViolationType::NULL_POINTER_ACCESS;
    }
    
    // Stack-related addresses (would need actual stack bounds)
    if (info.fault_address >= 0x20000000 && info.fault_address < 0x20100000) {
        return ViolationType::STACK_OVERFLOW;
    }
    
    // Code injection attempt
    if (info.instruction_fetch && 
        static_cast<uint8_t>(info.attempted_access) & 
        static_cast<uint8_t>(MemoryPermission::EXECUTE_ONLY)) {
        return ViolationType::CODE_INJECTION;
    }
    
    // Privilege escalation
    if (!info.privileged_mode && info.fault_address >= 0xE0000000) {
        return ViolationType::PRIVILEGE_ESCALATION;
    }
    
    // Alignment fault
    if ((info.fault_address & 0x3) != 0) {
        return ViolationType::ALIGNMENT_FAULT;
    }
    
    // Default to shared memory violation
    return ViolationType::SHARED_MEMORY_VIOLATION;
}

}  // namespace mpu
}  // namespace autopilot