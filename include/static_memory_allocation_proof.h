#pragma once

#include <string>
#include <vector>
#include <map>
#include <set>
#include <memory>
#include <chrono>
#include <optional>
#include "certification.h"
#include "hal/memory_protection.h"
#include "memory_fragmentation_analysis.h"

namespace ap {

/**
 * @brief Static Memory Allocation Proof System for DO-178C certification
 *
 * Provides formal verification that all memory allocations are static and bounded,
 * ensuring no dynamic allocation occurs during runtime for safety-critical systems
 */
class StaticMemoryAllocationProof {
public:
    /**
     * @brief Memory allocation type
     */
    enum class AllocationType {
        STATIC_GLOBAL,      // Global static allocation
        STATIC_LOCAL,       // Function-local static allocation
        STACK_AUTOMATIC,    // Stack-based automatic allocation
        COMPILE_TIME_CONST, // Compile-time constant allocation
        FIXED_POOL,         // Fixed-size memory pool allocation
        PROHIBITED_DYNAMIC  // Dynamic allocation (prohibited)
    };

    /**
     * @brief Memory region classification
     */
    enum class MemoryRegion {
        CODE,           // Code segment (text)
        RODATA,         // Read-only data
        DATA,           // Initialized data
        BSS,            // Uninitialized data
        STACK,          // Stack region
        HEAP,           // Heap region (should be unused)
        MMIO,           // Memory-mapped I/O
        RESERVED        // Reserved regions
    };

    /**
     * @brief Static allocation entry
     */
    struct StaticAllocation {
        std::string symbol_name;        // Symbol/variable name
        std::string source_file;        // Source file location
        size_t line_number;             // Line number
        AllocationType type;            // Allocation type
        MemoryRegion region;            // Memory region
        size_t size_bytes;              // Size in bytes
        size_t alignment;               // Alignment requirement
        uintptr_t address;              // Absolute address (if known)
        bool is_array;                  // Array allocation
        size_t array_elements;          // Number of array elements
        std::string data_type;          // C++ data type
        bool is_const;                  // Const qualified
        bool is_volatile;               // Volatile qualified
    };

    /**
     * @brief Memory usage proof
     */
    struct MemoryUsageProof {
        size_t total_static_allocation;     // Total static memory allocated
        size_t code_size;                   // Code segment size
        size_t rodata_size;                 // Read-only data size
        size_t data_size;                   // Initialized data size
        size_t bss_size;                    // Uninitialized data size
        size_t max_stack_usage;             // Maximum stack usage
        size_t heap_usage;                  // Heap usage (should be 0)
        std::map<MemoryRegion, size_t> region_usage; // Usage by region
        std::vector<StaticAllocation> allocations;   // All allocations
        bool no_dynamic_allocation;         // Proof of no dynamic allocation
        bool all_bounds_verified;           // All allocation bounds verified
        std::string proof_method;           // Method used for proof
    };

    /**
     * @brief Allocation constraint
     */
    struct AllocationConstraint {
        std::string id;
        std::string description;
        MemoryRegion region;
        size_t max_size_bytes;          // Maximum allowed size
        size_t current_usage_bytes;     // Current usage
        bool is_satisfied;              // Constraint satisfied
        DevelopmentAssuranceLevel dal;  // DAL level
    };

    /**
     * @brief Static analysis result
     */
    struct StaticAnalysisResult {
        std::string component_name;
        std::vector<StaticAllocation> static_allocations;
        std::vector<std::string> dynamic_allocation_sites; // Prohibited
        std::map<std::string, size_t> function_frame_sizes;
        size_t worst_case_stack_depth;
        bool contains_dynamic_allocation;
        bool contains_recursion;
        bool contains_function_pointers;
        std::vector<std::string> violations;
        std::vector<AllocationConstraint> constraints;
    };

    /**
     * @brief Linker script analysis
     */
    struct LinkerScriptAnalysis {
        std::map<MemoryRegion, std::pair<uintptr_t, size_t>> memory_map;
        std::map<std::string, std::pair<uintptr_t, size_t>> sections;
        size_t total_memory_size;
        size_t used_memory_size;
        double memory_utilization_percent;
        std::vector<std::string> unmapped_symbols;
        bool memory_layout_valid;
    };

    /**
     * @brief Static memory certification evidence
     */
    struct CertificationEvidence {
        MemoryUsageProof usage_proof;
        StaticAnalysisResult analysis_result;
        LinkerScriptAnalysis linker_analysis;
        std::map<std::string, bool> requirement_compliance;
        std::vector<std::string> tool_versions;
        std::chrono::system_clock::time_point analysis_timestamp;
        std::string analyst_signature;
        bool ready_for_certification;
    };

    /**
     * @brief Analysis options
     */
    struct AnalysisOptions {
        bool analyze_stack_usage;           // Analyze stack usage
        bool analyze_recursion;             // Check for recursion
        bool analyze_function_pointers;     // Check function pointers
        bool verify_linker_script;          // Verify linker script
        bool generate_memory_map;           // Generate memory map
        bool check_alignment;               // Check alignment requirements
        size_t max_stack_size;              // Maximum allowed stack size
        size_t max_static_size;             // Maximum allowed static size
        std::set<std::string> excluded_files; // Files to exclude
        DevelopmentAssuranceLevel dal_level;  // Target DAL level
    };

public:
    /**
     * @brief Get singleton instance
     */
    static StaticMemoryAllocationProof& getInstance();

    /**
     * @brief Configure analysis options
     */
    void configure(const AnalysisOptions& options);

    /**
     * @brief Add allocation constraint
     */
    void addConstraint(const AllocationConstraint& constraint);

    /**
     * @brief Analyze source file for static allocations
     * @param source_file Source file path
     * @return Static analysis result
     */
    StaticAnalysisResult analyzeSourceFile(const std::string& source_file);

    /**
     * @brief Analyze component for static allocations
     * @param component_name Component name
     * @return Static analysis result
     */
    StaticAnalysisResult analyzeComponent(const std::string& component_name);

    /**
     * @brief Analyze entire system for static allocations
     * @return Memory usage proof
     */
    MemoryUsageProof analyzeSystem();

    /**
     * @brief Verify no dynamic allocation
     * @return true if no dynamic allocation found
     */
    bool verifyNoDynamicAllocation();

    /**
     * @brief Verify all memory bounds
     * @return true if all bounds verified
     */
    bool verifyMemoryBounds();

    /**
     * @brief Analyze linker script
     * @param linker_script_path Path to linker script
     * @return Linker script analysis
     */
    LinkerScriptAnalysis analyzeLinkerScript(const std::string& linker_script_path);

    /**
     * @brief Generate memory map
     * @param output_file Output file path
     */
    void generateMemoryMap(const std::string& output_file);

    /**
     * @brief Calculate worst-case memory usage
     * @return Worst-case memory usage in bytes
     */
    size_t calculateWorstCaseMemoryUsage();

    /**
     * @brief Check if allocation is within bounds
     * @param allocation Allocation to check
     * @return true if within bounds
     */
    bool isWithinBounds(const StaticAllocation& allocation);

    /**
     * @brief Generate certification evidence
     * @return Certification evidence
     */
    CertificationEvidence generateCertificationEvidence();

    /**
     * @brief Generate DO-178C memory allocation report
     * @param output_path Output file path
     */
    void generateDO178CReport(const std::string& output_path);

    /**
     * @brief Verify autopilot memory allocation
     * @return true if all autopilot components pass
     */
    bool verifyAutopilotMemoryAllocation();

    /**
     * @brief Get memory usage by component
     * @return Map of component name to memory usage
     */
    std::map<std::string, size_t> getMemoryUsageByComponent();

    /**
     * @brief Check for memory leaks statically
     * @return Vector of potential leak locations
     */
    std::vector<std::string> checkForMemoryLeaks();

    /**
     * @brief Verify stack usage bounds
     * @param max_stack_bytes Maximum allowed stack usage
     * @return true if within bounds
     */
    bool verifyStackUsage(size_t max_stack_bytes);

    /**
     * @brief Get static allocation for symbol
     * @param symbol_name Symbol name
     * @return Optional static allocation
     */
    std::optional<StaticAllocation> getAllocationForSymbol(
        const std::string& symbol_name);

private:
    StaticMemoryAllocationProof();
    ~StaticMemoryAllocationProof() = default;
    StaticMemoryAllocationProof(const StaticMemoryAllocationProof&) = delete;
    StaticMemoryAllocationProof& operator=(const StaticMemoryAllocationProof&) = delete;

    // Implementation methods
    std::vector<StaticAllocation> parseStaticAllocations(const std::string& file);
    std::vector<std::string> findDynamicAllocations(const std::string& file);
    size_t calculateStackFrameSize(const std::string& function_name);
    bool detectRecursion(const std::string& component);
    bool detectFunctionPointers(const std::string& component);
    void analyzeSymbolTable(const std::string& binary_path);
    void analyzeBuildArtifacts();
    
    // Helper methods
    bool isProhibitedAllocation(const std::string& function_name);
    MemoryRegion classifyAddress(uintptr_t address);
    size_t getTypeSize(const std::string& type_name);
    bool validateAlignment(const StaticAllocation& allocation);
    
    // Data members
    mutable std::mutex mutex_;
    AnalysisOptions options_;
    std::vector<AllocationConstraint> constraints_;
    std::map<std::string, StaticAnalysisResult> analysis_results_;
    std::vector<StaticAllocation> all_allocations_;
    LinkerScriptAnalysis linker_analysis_;
    MemoryUsageProof system_proof_;
    
    // Prohibited function list
    static const std::set<std::string> prohibited_functions_;
};

/**
 * @brief Autopilot static memory verification
 */
class AutopilotStaticMemory {
public:
    /**
     * @brief Define memory constraints for FCC
     */
    static void defineFCCMemoryConstraints(StaticMemoryAllocationProof& proof_system);
    
    /**
     * @brief Define memory constraints for sensor fusion
     */
    static void defineSensorFusionConstraints(StaticMemoryAllocationProof& proof_system);
    
    /**
     * @brief Define memory constraints for flight envelope protection
     */
    static void defineFEPConstraints(StaticMemoryAllocationProof& proof_system);
    
    /**
     * @brief Verify all autopilot memory constraints
     * @return true if all constraints satisfied
     */
    static bool verifyAllConstraints();
    
    /**
     * @brief Generate memory allocation certification package
     * @param output_dir Output directory
     */
    static void generateCertificationPackage(const std::string& output_dir);
};

/**
 * @brief Compile-time memory allocation verifier
 */
template<size_t Size, size_t Alignment = alignof(std::max_align_t)>
class StaticMemoryPool {
public:
    static_assert(Size > 0, "Pool size must be greater than zero");
    static_assert(Alignment > 0, "Alignment must be greater than zero");
    static_assert((Alignment & (Alignment - 1)) == 0, "Alignment must be power of two");
    
    /**
     * @brief Allocate memory from pool
     * @param n Number of bytes
     * @return Pointer to allocated memory or nullptr
     */
    void* allocate(size_t n) {
        if (n == 0) return nullptr;
        
        // Align the allocation
        size_t aligned_n = (n + Alignment - 1) & ~(Alignment - 1);
        
        if (offset_ + aligned_n > Size) {
            return nullptr; // Out of memory
        }
        
        void* ptr = &buffer_[offset_];
        offset_ += aligned_n;
        return ptr;
    }
    
    /**
     * @brief Get remaining space
     * @return Bytes remaining in pool
     */
    constexpr size_t remaining() const {
        return Size - offset_;
    }
    
    /**
     * @brief Get total size
     * @return Total pool size
     */
    constexpr size_t total_size() const {
        return Size;
    }
    
    /**
     * @brief Reset pool (deallocate all)
     */
    void reset() {
        offset_ = 0;
    }
    
private:
    alignas(Alignment) uint8_t buffer_[Size];
    size_t offset_ = 0;
};

/**
 * @brief Static assertion for memory bounds
 */
template<typename T, size_t MaxCount>
class BoundedArray {
public:
    static_assert(MaxCount > 0, "Array must have at least one element");
    
    using value_type = T;
    static constexpr size_t max_size = MaxCount;
    static constexpr size_t memory_usage = sizeof(T) * MaxCount;
    
    T& operator[](size_t index) {
        assert(index < MaxCount);
        return data_[index];
    }
    
    const T& operator[](size_t index) const {
        assert(index < MaxCount);
        return data_[index];
    }
    
private:
    T data_[MaxCount];
};

} // namespace ap