#ifndef HIL_HARDWARE_INTERFACES_H
#define HIL_HARDWARE_INTERFACES_H

#include <memory>
#include <vector>
#include <map>
#include <functional>
#include <chrono>
#include <atomic>
#include <mutex>
#include <thread>
#include <queue>

#include "ap_types.h"
#include "hal/board_support_package.h"
#include "hal/arinc_hal_interface.h"
#include "sensor_interface.h"
#include "actuator_interface.h"
#include "advanced_fault_handling/arinc653_partition_manager.h"
#include "advanced_fault_handling/time_partition_scheduler.h"
#include "aircraft_dynamics_model.h"

namespace ap {
namespace hil {

using namespace autopilot::hal;
using namespace autopilot::arinc653;
using namespace autopilot::scheduler;
using ap::test::AirData;
using ap::test::InertialData;
using ap::test::GPSData;

/**
 * @brief HIL Hardware Configuration for target avionics systems
 * 
 * Defines the hardware architecture, interfaces, and timing constraints
 * for certification-compliant HIL testing per DO-178C DAL A/B requirements
 */
struct HILHardwareConfig {
    // Target Hardware Platform
    enum class TargetPlatform {
        COLLINS_FCC,         // Collins Flight Control Computer
        HONEYWELL_APEX,      // Honeywell APEX Platform
        THALES_IMA,          // Thales Integrated Modular Avionics
        CUSTOM_PLATFORM      // Custom avionics platform
    };
    
    TargetPlatform platform = TargetPlatform::CUSTOM_PLATFORM;
    
    // Processor Configuration
    struct ProcessorConfig {
        uint32_t num_cores = 2;
        uint32_t frequency_mhz = 800;
        std::string architecture = "PowerPC e500mc";
        bool hardware_floating_point = true;
        bool memory_protection_unit = true;
        uint32_t cache_size_kb = 512;
    } processor;
    
    // Memory Configuration
    struct MemoryConfig {
        size_t flash_size_mb = 32;
        size_t ram_size_mb = 256;
        size_t nvram_size_kb = 64;
        bool ecc_enabled = true;
        uint32_t memory_scrubbing_rate_hz = 100;
    } memory;
    
    // Bus Architecture
    struct BusConfig {
        bool arinc429_enabled = true;
        uint32_t arinc429_channels = 16;
        bool arinc664_enabled = true;
        uint32_t arinc664_ports = 8;
        bool mil_std_1553_enabled = true;
        uint32_t mil_std_1553_buses = 2;
        bool can_aerospace_enabled = true;
        uint32_t can_channels = 4;
        bool discrete_io_channels = 32;
        bool analog_channels = 16;
    } bus_architecture;
    
    // Timing Requirements (per DO-178C)
    struct TimingRequirements {
        std::chrono::microseconds major_frame_period{100000};      // 100ms major frame
        std::chrono::microseconds minor_frame_period{10000};       // 10ms minor frame
        std::chrono::microseconds sensor_sampling_period{20000};   // 20ms (50Hz)
        std::chrono::microseconds actuator_update_period{20000};   // 20ms (50Hz)
        std::chrono::microseconds max_jitter{1000};               // 1ms max jitter
        std::chrono::microseconds max_interrupt_latency{100};      // 100us max ISR latency
        std::chrono::microseconds context_switch_time{50};         // 50us context switch
    } timing;
    
    // Redundancy Configuration
    struct RedundancyConfig {
        bool dual_channel_fcc = true;
        bool triple_redundant_sensors = true;
        bool dual_redundant_actuators = true;
        bool cross_channel_data_link = true;
        uint32_t voting_period_ms = 10;
    } redundancy;
};

/**
 * @brief Real-time sensor data interface for HIL testing
 * 
 * Provides hardware-accurate sensor data injection with proper timing,
 * bus protocols, and fault injection capabilities
 */
class HILSensorInterface {
public:
    struct SensorChannelConfig {
        std::string sensor_id;
        SensorType sensor_type;
        BusType bus_type;
        uint32_t channel_number;
        uint32_t sample_rate_hz;
        bool redundant_channel;
        uint32_t redundant_channel_number;
        
        // ARINC 429 specific
        struct ARINC429Config {
            uint32_t label;
            uint32_t sdi;
            bool parity_enabled;
            uint32_t data_rate_bps;  // 12.5k or 100k
        } arinc429;
        
        // ARINC 664 specific
        struct ARINC664Config {
            uint32_t virtual_link_id;
            uint32_t sub_virtual_link_id;
            uint32_t bag_ms;  // Bandwidth Allocation Gap
            uint32_t max_frame_size;
        } arinc664;
        
        // MIL-STD-1553 specific
        struct MILSTD1553Config {
            uint32_t remote_terminal_address;
            uint32_t subaddress;
            bool bus_controller_mode;
        } mil1553;
    };
    
    HILSensorInterface();
    ~HILSensorInterface();
    
    // Initialize with hardware configuration
    bool initialize(const HILHardwareConfig& hw_config, 
                   std::shared_ptr<BoardSupportPackage> bsp);
    
    // Configure sensor channels
    bool configureSensorChannel(const SensorChannelConfig& config);
    
    // Real-time sensor data injection
    bool injectSensorData(const std::string& sensor_id, const SensorData& data);
    bool injectAirData(const std::string& sensor_id, const AirData& data);
    bool injectInertialData(const std::string& sensor_id, const InertialData& data);
    bool injectGPSData(const std::string& sensor_id, const GPSData& data);
    
    // Batch sensor updates for synchronized injection
    void beginSensorUpdate();
    void endSensorUpdate();
    
    // Bus-specific data injection
    bool injectARINC429Word(uint32_t channel, uint32_t label, uint32_t data);
    bool injectARINC664Frame(uint32_t vl_id, const uint8_t* data, size_t length);
    bool injectMILSTD1553Message(uint32_t bus, uint32_t rt_addr, uint32_t subaddr,
                                const uint16_t* data, size_t word_count);
    
    // Fault injection
    enum class SensorFaultType {
        NO_FAULT,
        SIGNAL_LOSS,
        DATA_FREEZE,
        DATA_DRIFT,
        NOISE_INCREASE,
        INTERMITTENT,
        INVALID_DATA,
        BUS_ERROR
    };
    
    bool injectSensorFault(const std::string& sensor_id, SensorFaultType fault_type,
                          double magnitude = 1.0, std::chrono::milliseconds duration = std::chrono::milliseconds(0));
    bool clearSensorFault(const std::string& sensor_id);
    
    // Timing analysis
    struct SensorTimingMetrics {
        std::chrono::microseconds avg_latency;
        std::chrono::microseconds max_latency;
        std::chrono::microseconds min_latency;
        double jitter_ms;
        uint32_t missed_deadlines;
        uint32_t total_updates;
    };
    
    SensorTimingMetrics getSensorTimingMetrics(const std::string& sensor_id) const;
    
    // Synchronization with scheduler
    void registerSchedulerCallback(std::function<void()> callback);
    
private:
    class Implementation;
    std::unique_ptr<Implementation> impl_;
};

/**
 * @brief Real-time actuator command interface for HIL testing
 * 
 * Captures and validates actuator commands with hardware-accurate
 * timing and protocol compliance
 */
class HILActuatorInterface {
public:
    struct ActuatorChannelConfig {
        std::string actuator_id;
        ActuatorType actuator_type;
        BusType bus_type;
        uint32_t channel_number;
        uint32_t update_rate_hz;
        bool redundant_channel;
        uint32_t redundant_channel_number;
        
        // Actuator limits
        struct ActuatorLimits {
            double min_position;
            double max_position;
            double max_rate;           // degrees/second or units/second
            double max_acceleration;   // degrees/second^2
            double deadband;          // minimum command change
        } limits;
        
        // Bus-specific configuration (similar to sensor)
        HILSensorInterface::SensorChannelConfig::ARINC429Config arinc429;
        HILSensorInterface::SensorChannelConfig::ARINC664Config arinc664;
        HILSensorInterface::SensorChannelConfig::MILSTD1553Config mil1553;
    };
    
    HILActuatorInterface();
    ~HILActuatorInterface();
    
    // Initialize with hardware configuration
    bool initialize(const HILHardwareConfig& hw_config,
                   std::shared_ptr<BoardSupportPackage> bsp);
    
    // Configure actuator channels
    bool configureActuatorChannel(const ActuatorChannelConfig& config);
    
    // Command capture and monitoring
    bool captureActuatorCommand(const std::string& actuator_id, 
                               ActuatorCommand& command);
    
    // Get latest commands for all actuators
    std::map<std::string, ActuatorCommand> getAllActuatorCommands() const;
    
    // Bus-specific command capture
    bool captureARINC429Command(uint32_t channel, uint32_t& label, uint32_t& data);
    bool captureARINC664Command(uint32_t vl_id, uint8_t* data, size_t& length);
    bool captureMILSTD1553Command(uint32_t bus, uint32_t rt_addr, uint32_t subaddr,
                                 uint16_t* data, size_t& word_count);
    
    // Actuator feedback simulation
    bool setActuatorPosition(const std::string& actuator_id, double position);
    bool setActuatorStatus(const std::string& actuator_id, 
                          const ActuatorStatus& status);
    
    // Fault injection
    enum class ActuatorFaultType {
        NO_FAULT,
        STUCK_AT_POSITION,
        RUNAWAY,
        OSCILLATION,
        SLOW_RESPONSE,
        NO_RESPONSE,
        PARTIAL_RESPONSE,
        COMMUNICATION_LOSS
    };
    
    bool injectActuatorFault(const std::string& actuator_id, 
                            ActuatorFaultType fault_type,
                            double magnitude = 1.0,
                            std::chrono::milliseconds duration = std::chrono::milliseconds(0));
    bool clearActuatorFault(const std::string& actuator_id);
    
    // Performance monitoring
    struct ActuatorTimingMetrics {
        std::chrono::microseconds avg_response_time;
        std::chrono::microseconds max_response_time;
        std::chrono::microseconds min_response_time;
        uint32_t missed_commands;
        uint32_t total_commands;
        double command_rate_hz;
    };
    
    ActuatorTimingMetrics getActuatorTimingMetrics(const std::string& actuator_id) const;
    
    // Command validation
    bool validateActuatorCommand(const std::string& actuator_id,
                                const ActuatorCommand& command,
                                std::string& validation_error) const;
    
    // Synchronization
    void registerSchedulerCallback(std::function<void()> callback);
    
private:
    class Implementation;
    std::unique_ptr<Implementation> impl_;
};

/**
 * @brief ARINC 653 compliant partition interface for HIL testing
 * 
 * Provides partition-aware HIL testing with proper time and space
 * partitioning per ARINC 653 requirements
 */
class HILPartitionInterface {
public:
    struct PartitionConfig {
        std::string partition_name;
        PartitionId partition_id;
        SystemTime period;
        SystemTime duration;
        size_t memory_size_mb;
        
        // Partition I/O channels
        std::vector<std::string> sensor_channels;
        std::vector<std::string> actuator_channels;
        std::vector<uint32_t> sampling_ports;
        std::vector<uint32_t> queuing_ports;
    };
    
    HILPartitionInterface();
    ~HILPartitionInterface();
    
    // Initialize with partition manager
    bool initialize(std::shared_ptr<PartitionManager> partition_mgr,
                   std::shared_ptr<TimePartitionScheduler> scheduler);
    
    // Configure partitions for HIL testing
    bool configurePartition(const PartitionConfig& config);
    
    // Partition-specific sensor/actuator access
    bool injectSensorDataToPartition(PartitionId partition_id,
                                    const std::string& sensor_id,
                                    const SensorData& data);
    
    bool captureActuatorCommandFromPartition(PartitionId partition_id,
                                            const std::string& actuator_id,
                                            ActuatorCommand& command);
    
    // Inter-partition communication monitoring
    bool monitorSamplingPort(uint32_t port_id, 
                            std::function<void(const void*, size_t)> callback);
    bool monitorQueuingPort(uint32_t port_id,
                           std::function<void(const void*, size_t)> callback);
    
    // Partition health monitoring
    struct PartitionHealthStatus {
        PartitionOperatingMode mode;
        SystemTime execution_time_used;
        SystemTime execution_time_allocated;
        uint32_t deadline_misses;
        uint32_t budget_overruns;
        size_t memory_used_mb;
        size_t memory_allocated_mb;
    };
    
    PartitionHealthStatus getPartitionHealth(PartitionId partition_id) const;
    
    // Fault injection at partition level
    bool injectPartitionFault(PartitionId partition_id,
                             const std::string& fault_type,
                             std::chrono::milliseconds duration = std::chrono::milliseconds(0));
    
    // Certification evidence collection
    struct CertificationEvidence {
        std::map<PartitionId, PartitionMetrics> partition_metrics;
        std::map<PartitionId, std::vector<std::chrono::microseconds>> wcet_measurements;
        std::map<PartitionId, uint32_t> context_switch_counts;
        std::vector<std::pair<std::chrono::system_clock::time_point, std::string>> violations;
    };
    
    CertificationEvidence collectCertificationEvidence() const;
    
private:
    class Implementation;
    std::unique_ptr<Implementation> impl_;
};

/**
 * @brief Target hardware abstraction for HIL testing
 * 
 * Provides BSP abstraction layer for different target avionics platforms
 */
class HILTargetBSP : public BoardSupportPackage {
public:
    HILTargetBSP(const HILHardwareConfig& config);
    ~HILTargetBSP() override;
    
    // BoardSupportPackage interface implementation
    HALResult initialize() override;
    HALResult shutdown() override;
    HALResult reset() override;
    
    BoardConfiguration get_configuration() const override;
    HALResult perform_power_on_self_test() override;
    HALResult perform_continuous_built_in_test() override;
    
    std::shared_ptr<SensorConnector> get_sensor_connector(uint32_t channel_id) override;
    std::shared_ptr<PowerSupply> get_power_supply() override;
    std::shared_ptr<TemperatureMonitor> get_temperature_monitor() override;
    
    HALResult configure_redundancy(uint32_t primary_channel, uint32_t backup_channel) override;
    HALResult switch_to_backup_channel(uint32_t channel_id) override;
    
    HALResult enable_hardware_watchdog(uint32_t timeout_ms) override;
    HALResult kick_hardware_watchdog() override;
    HALResult disable_hardware_watchdog() override;
    
    HALResult get_unique_id(uint8_t* id_buffer, size_t buffer_size) const override;
    HALResult get_boot_reason() const override;
    uint32_t get_reset_count() const override;
    uint32_t get_operating_hours() const override;
    
    // HIL-specific extensions
    void enableHardwareEmulation(bool enable);
    void setTimingAccuracy(std::chrono::microseconds accuracy);
    void enableProtocolValidation(bool enable);
    
    // Certification compliance monitoring
    struct ComplianceStatus {
        bool timing_requirements_met;
        bool memory_protection_active;
        bool redundancy_configured;
        uint32_t certification_test_count;
        std::vector<std::string> compliance_violations;
    };
    
    ComplianceStatus getComplianceStatus() const;
    
private:
    class Implementation;
    std::unique_ptr<Implementation> impl_;
};

/**
 * @brief HIL certification evidence generator
 * 
 * Generates DO-178C and ARP4754A compliant evidence from HIL test execution
 */
class HILCertificationEvidence {
public:
    struct TestEvidence {
        std::string test_id;
        std::string requirement_id;
        std::chrono::system_clock::time_point execution_time;
        bool passed;
        
        // Timing evidence
        struct TimingEvidence {
            std::chrono::microseconds measured_wcet;
            std::chrono::microseconds required_wcet;
            std::chrono::microseconds max_jitter;
            uint32_t deadline_misses;
        } timing;
        
        // Coverage evidence
        struct CoverageEvidence {
            double statement_coverage;
            double decision_coverage;
            double mcdc_coverage;
            std::vector<std::string> uncovered_requirements;
        } coverage;
        
        // Performance evidence
        struct PerformanceEvidence {
            double cpu_utilization_percent;
            double memory_utilization_percent;
            uint32_t context_switches;
            std::chrono::microseconds max_interrupt_latency;
        } performance;
        
        // Fault handling evidence
        struct FaultEvidence {
            uint32_t faults_injected;
            uint32_t faults_detected;
            uint32_t faults_recovered;
            std::chrono::microseconds max_recovery_time;
        } fault_handling;
    };
    
    HILCertificationEvidence();
    ~HILCertificationEvidence();
    
    // Evidence collection
    void recordTestExecution(const TestEvidence& evidence);
    void recordTimingViolation(const std::string& component, 
                              std::chrono::microseconds measured,
                              std::chrono::microseconds required);
    void recordPartitionViolation(PartitionId partition_id,
                                 const std::string& violation_type);
    
    // Report generation
    bool generateDO178CReport(const std::string& output_path);
    bool generateARP4754AReport(const std::string& output_path);
    bool generateTimingAnalysisReport(const std::string& output_path);
    bool generateTraceabilityMatrix(const std::string& output_path);
    
    // Compliance checking
    struct ComplianceResult {
        bool do178c_compliant;
        bool arp4754a_compliant;
        std::vector<std::string> non_compliance_items;
        std::map<std::string, double> coverage_metrics;
    };
    
    ComplianceResult checkCompliance() const;
    
private:
    class Implementation;
    std::unique_ptr<Implementation> impl_;
};

} // namespace hil
} // namespace ap

#endif // HIL_HARDWARE_INTERFACES_H