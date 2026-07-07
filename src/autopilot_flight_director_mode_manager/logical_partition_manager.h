#ifndef LOGICAL_PARTITION_MANAGER_H
#define LOGICAL_PARTITION_MANAGER_H

/**
 * @file logical_partition_manager.h
 * @brief Flight control partition types and logical partition management interface
 *
 * Provides the flight_control namespace definitions required for partition
 * integration between AFD and ARINC 653 partition infrastructure.
 */

#include <cstdint>
#include <memory>
#include <map>
#include "certification.h"

namespace flight_control {

/**
 * @brief Partition types for flight control system components
 *
 * Maps to DAL criticality levels per DO-178C
 */
enum class PartitionType : uint32_t {
    FLIGHT_CRITICAL_CONTROL = 1,    // DAL A - Flight control laws
    ENVELOPE_PROTECTION = 2,         // DAL A - FEP and stall protection
    MODE_MANAGEMENT = 3,             // DAL B - Autopilot mode management
    ANNUNCIATION = 4,                // DAL C - Display and alerts
    PERFORMANCE_MONITORING = 5,      // DAL D - System health monitoring
    USER_INTERFACE = 6               // DAL E - Non-critical UI
};

/**
 * @brief Statistics for logical partition operations
 */
struct Statistics {
    uint64_t total_activations;
    uint64_t total_deactivations;
    uint64_t partition_switches;
    uint64_t deadline_misses;
    uint64_t budget_overruns;
    uint32_t active_partition_count;
};

/**
 * @brief DAL criticality levels
 */
enum class DAL : uint8_t {
    A = 0,  // Catastrophic
    B = 1,  // Hazardous
    C = 2,  // Major
    D = 3,  // Minor
    E = 4   // No effect
};

/**
 * @brief Partition criticality configuration
 */
struct PartitionConfig {
    DAL dal;
    uint32_t criticality;
};

/**
 * @brief Logical partition interface for flight control components
 */
class LogicalPartition {
public:
    virtual ~LogicalPartition() = default;

    virtual bool activate() = 0;
    virtual bool deactivate() = 0;
    virtual bool is_active() const = 0;
    virtual PartitionType get_type() const = 0;
};

/**
 * @brief Logical partition manager for flight control system
 *
 * Provides partition management that can be integrated with
 * ARINC 653 partition infrastructure
 */
class LogicalPartitionManager {
public:
    LogicalPartitionManager() = default;
    virtual ~LogicalPartitionManager() = default;

    /**
     * @brief Initialize partition manager
     * @return True if initialization successful
     */
    virtual bool initialize() { return true; }

    /**
     * @brief Create a logical partition
     * @param type Partition type
     * @return Pointer to created partition
     */
    virtual std::unique_ptr<LogicalPartition> create_partition(PartitionType type) {
        return nullptr;
    }

    /**
     * @brief Get partition configuration
     * @param type Partition type
     * @return Pair of DAL and criticality values
     */
    virtual std::pair<DAL, uint32_t> get_partition_config(PartitionType type) const {
        switch (type) {
            case PartitionType::FLIGHT_CRITICAL_CONTROL:
            case PartitionType::ENVELOPE_PROTECTION:
                return {DAL::A, 0};
            case PartitionType::MODE_MANAGEMENT:
                return {DAL::B, 1};
            case PartitionType::ANNUNCIATION:
                return {DAL::C, 2};
            case PartitionType::PERFORMANCE_MONITORING:
                return {DAL::D, 3};
            case PartitionType::USER_INTERFACE:
            default:
                return {DAL::E, 4};
        }
    }

    /**
     * @brief Get partition manager statistics
     * @return Statistics structure
     */
    virtual Statistics get_statistics() const {
        return statistics_;
    }

protected:
    Statistics statistics_{};
    std::map<PartitionType, std::unique_ptr<LogicalPartition>> partitions_;
};

} // namespace flight_control

// DO-178C requirement traceability annotations for SR-AFDM-02
AP_REQUIREMENT_TRACE("SR-AFDM-02", "Logical partition manager implements DAL based criticality isolation mapping partition types to DO-178C development assurance levels to prevent interference from lower criticality functions");

#endif // LOGICAL_PARTITION_MANAGER_H
