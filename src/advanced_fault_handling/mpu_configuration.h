#ifndef MPU_CONFIGURATION_H
#define MPU_CONFIGURATION_H

#include <cstdint>
#include <array>
#include <vector>
#include <functional>
#include <memory>
#include <atomic>
#include <map>

namespace autopilot {
namespace mpu {

constexpr uint32_t MAX_MPU_REGIONS = 16;
constexpr uint32_t MAX_PARTITIONS = 32;

enum class MemoryPermission : uint8_t {
    NO_ACCESS = 0x00,
    READ_ONLY = 0x01,
    WRITE_ONLY = 0x02,
    READ_WRITE = 0x03,
    EXECUTE_ONLY = 0x04,
    READ_EXECUTE = 0x05,
    WRITE_EXECUTE = 0x06,
    READ_WRITE_EXECUTE = 0x07
};

enum class MemoryAttribute : uint8_t {
    NORMAL_CACHED = 0x00,
    NORMAL_UNCACHED = 0x01,
    DEVICE_SHAREABLE = 0x02,
    DEVICE_NON_SHAREABLE = 0x03,
    STRONGLY_ORDERED = 0x04
};

enum class CachePolicy : uint8_t {
    WRITE_BACK_WRITE_ALLOCATE = 0x00,
    WRITE_THROUGH_NO_WRITE_ALLOCATE = 0x01,
    WRITE_BACK_NO_WRITE_ALLOCATE = 0x02,
    NON_CACHEABLE = 0x03
};

enum class ShareabilityDomain : uint8_t {
    NON_SHAREABLE = 0x00,
    INNER_SHAREABLE = 0x01,
    OUTER_SHAREABLE = 0x02,
    FULL_SYSTEM = 0x03
};

struct MemoryRegion {
    uintptr_t base_address;
    size_t size;
    MemoryPermission permission;
    MemoryAttribute attribute;
    CachePolicy cache_policy;
    ShareabilityDomain shareability;
    uint8_t region_number;
    bool enabled;
    bool privileged_only;
    bool executable_never;
    
    MemoryRegion()
        : base_address(0)
        , size(0)
        , permission(MemoryPermission::NO_ACCESS)
        , attribute(MemoryAttribute::NORMAL_CACHED)
        , cache_policy(CachePolicy::WRITE_BACK_WRITE_ALLOCATE)
        , shareability(ShareabilityDomain::NON_SHAREABLE)
        , region_number(0)
        , enabled(false)
        , privileged_only(false)
        , executable_never(false) {}
};

struct PartitionMemoryMap {
    uint32_t partition_id;
    std::vector<MemoryRegion> regions;
    uintptr_t code_base;
    size_t code_size;
    uintptr_t data_base;
    size_t data_size;
    uintptr_t stack_base;
    size_t stack_size;
    uintptr_t heap_base;
    size_t heap_size;
    uint32_t protection_key;
};

class MPUViolationHandler {
public:
    struct ViolationInfo {
        uintptr_t fault_address;
        uint32_t partition_id;
        MemoryPermission attempted_access;
        bool instruction_fetch;
        bool privileged_mode;
        uint64_t timestamp;
    };
    
    using ViolationCallback = std::function<void(const ViolationInfo&)>;
    
    void register_handler(ViolationCallback callback);
    void handle_violation(const ViolationInfo& info);
    
private:
    std::vector<ViolationCallback> handlers_;
};

class MPUHardwareInterface {
public:
    virtual ~MPUHardwareInterface() = default;
    
    virtual bool initialize() = 0;
    virtual bool configure_region(const MemoryRegion& region) = 0;
    virtual bool enable_region(uint8_t region_number) = 0;
    virtual bool disable_region(uint8_t region_number) = 0;
    virtual bool enable_mpu() = 0;
    virtual bool disable_mpu() = 0;
    virtual uint32_t get_number_of_regions() const = 0;
    virtual bool get_region_config(uint8_t region_number, MemoryRegion& region) = 0;
    virtual bool clear_all_regions() = 0;
    virtual bool set_default_memory_map() = 0;
};

class MPUConfiguration {
public:
    MPUConfiguration();
    ~MPUConfiguration();
    
    bool initialize(std::unique_ptr<MPUHardwareInterface> hw_interface);
    
    bool create_partition_memory_map(
        uint32_t partition_id,
        const PartitionMemoryMap& memory_map
    );
    
    bool activate_partition(uint32_t partition_id);
    bool deactivate_partition(uint32_t partition_id);
    
    bool configure_shared_memory_region(
        uintptr_t base_address,
        size_t size,
        const std::vector<uint32_t>& allowed_partitions,
        MemoryPermission permission
    );
    
    bool validate_memory_access(
        uint32_t partition_id,
        uintptr_t address,
        size_t size,
        MemoryPermission permission
    );
    
    void register_violation_handler(MPUViolationHandler::ViolationCallback handler);
    
    bool enforce_stack_protection(uint32_t partition_id, bool enable);
    bool enforce_heap_protection(uint32_t partition_id, bool enable);
    
    struct MPUStatistics {
        uint64_t total_violations;
        uint64_t violations_per_partition[MAX_PARTITIONS];
        uint64_t context_switches;
        uint64_t region_reconfigurations;
        uint32_t active_partition_id;
        uint32_t active_regions_count;
    };
    
    MPUStatistics get_statistics() const;
    void reset_statistics();
    
    bool perform_self_test();
    
private:
    struct SharedMemoryRegion {
        MemoryRegion region;
        std::vector<uint32_t> allowed_partitions;
    };
    
    std::unique_ptr<MPUHardwareInterface> hardware_;
    std::array<PartitionMemoryMap, MAX_PARTITIONS> partition_maps_;
    std::vector<SharedMemoryRegion> shared_regions_;
    MPUViolationHandler violation_handler_;
    
    uint32_t active_partition_id_;
    std::atomic<bool> mpu_enabled_;
    MPUStatistics statistics_;
    
    bool configure_partition_regions(const PartitionMemoryMap& map);
    bool clear_partition_regions();
    uint8_t allocate_region_number();
    void release_region_number(uint8_t region_num);
    
    std::array<bool, MAX_MPU_REGIONS> region_allocation_map_;
    
    bool validate_region_alignment(uintptr_t address, size_t size);
    size_t calculate_region_size(size_t requested_size);
};

class CortexM7MPU : public MPUHardwareInterface {
public:
    CortexM7MPU();
    ~CortexM7MPU() override;
    
    bool initialize() override;
    bool configure_region(const MemoryRegion& region) override;
    bool enable_region(uint8_t region_number) override;
    bool disable_region(uint8_t region_number) override;
    bool enable_mpu() override;
    bool disable_mpu() override;
    uint32_t get_number_of_regions() const override;
    bool get_region_config(uint8_t region_number, MemoryRegion& region) override;
    bool clear_all_regions() override;
    bool set_default_memory_map() override;
    
private:
    static constexpr uint32_t MPU_TYPE_REG = 0xE000ED90;
    static constexpr uint32_t MPU_CTRL_REG = 0xE000ED94;
    static constexpr uint32_t MPU_RNR_REG = 0xE000ED98;
    static constexpr uint32_t MPU_RBAR_REG = 0xE000ED9C;
    static constexpr uint32_t MPU_RASR_REG = 0xE000EDA0;
    
    uint32_t encode_size(size_t size);
    uint32_t encode_permissions(const MemoryRegion& region);
    void decode_permissions(uint32_t rasr, MemoryRegion& region);
};

class MPUContextManager {
public:
    struct Context {
        uint32_t partition_id;
        std::array<MemoryRegion, MAX_MPU_REGIONS> regions;
        uint32_t active_regions_mask;
    };
    
    bool save_context(uint32_t partition_id, MPUHardwareInterface* hardware);
    bool restore_context(uint32_t partition_id, MPUHardwareInterface* hardware);
    void clear_context(uint32_t partition_id);
    
private:
    std::array<Context, MAX_PARTITIONS> contexts_;
};

class MPUSafetyMonitor {
public:
    enum class ViolationType {
        STACK_OVERFLOW,
        HEAP_CORRUPTION,
        CODE_INJECTION,
        PRIVILEGE_ESCALATION,
        SHARED_MEMORY_VIOLATION,
        NULL_POINTER_ACCESS,
        ALIGNMENT_FAULT
    };
    
    struct SafetyEvent {
        ViolationType type;
        uint32_t partition_id;
        uintptr_t address;
        uint64_t timestamp;
        uint32_t violation_count;
    };
    
    void analyze_violation(const MPUViolationHandler::ViolationInfo& info);
    std::vector<SafetyEvent> get_recent_events(size_t count) const;
    void register_safety_handler(
        ViolationType type,
        std::function<void(const SafetyEvent&)> handler
    );
    
    bool is_partition_quarantined(uint32_t partition_id) const;
    void quarantine_partition(uint32_t partition_id);
    void release_quarantine(uint32_t partition_id);
    
private:
    static constexpr size_t MAX_EVENTS = 1000;
    std::vector<SafetyEvent> event_history_;
    std::map<ViolationType, std::function<void(const SafetyEvent&)>> safety_handlers_;
    std::array<bool, MAX_PARTITIONS> quarantined_partitions_;
    std::array<uint32_t, MAX_PARTITIONS> violation_counts_;
    
    ViolationType classify_violation(const MPUViolationHandler::ViolationInfo& info);
};

}  // namespace mpu
}  // namespace autopilot

#endif  // MPU_CONFIGURATION_H