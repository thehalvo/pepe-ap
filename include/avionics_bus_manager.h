#pragma once

#include <memory>
#include <vector>
#include <unordered_map>
#include <mutex>
#include <thread>
#include <atomic>
#include <chrono>
#include <functional>
#include "arinc_429_interface.h"
#include "arinc_629_interface.h"
#include "sensor_interface.h"
#include "ap_types.h"
#include "flight_control_computer.h"

namespace avionics {

using ap::AircraftState;
using ap::SensorData;
using ap::StatusCode;

class AvionicsBusManager {
public:
    struct Config {
        // ARINC 429 Configuration
        std::vector<ARINC429Interface::Config> arinc429_configs;
        
        // ARINC 629 Configuration
        std::vector<ARINC629Interface::Config> arinc629_configs;
        
        // DO-178C DAL B Compliance Requirements
        bool enable_cross_channel_monitoring{true};
        bool enable_fault_tolerance{true};
        bool enable_performance_monitoring{true};
        std::chrono::milliseconds health_check_interval{100};
        std::chrono::milliseconds fault_detection_timeout{200};
        double max_system_error_rate{0.0001}; // 0.01% maximum system error rate
        
        // Integration with existing systems
        bool integrate_with_fcc{true};
        bool integrate_with_sensors{true};
        bool integrate_with_fms{true};
        uint32_t max_concurrent_interfaces{8};
    };
    
    explicit AvionicsBusManager(const Config& config);
    ~AvionicsBusManager();
    
    // Initialization and shutdown
    StatusCode initialize();
    StatusCode shutdown();
    bool isInitialized() const { return initialized_.load(); }
    
    // Bus interface management
    StatusCode addARINC429Interface(const std::string& name, const ARINC429Interface::Config& config);
    StatusCode addARINC629Interface(const std::string& name, const ARINC629Interface::Config& config);
    StatusCode removeInterface(const std::string& name);
    
    // Data distribution and aggregation
    StatusCode distributeFlightData(const AircraftState& state);
    StatusCode distributeAutopilotCommands(const AutopilotCommands& commands);
    StatusCode distributeSensorData(const SensorData& sensor_data);
    StatusCode distributeSystemStatus(const SystemStatus& status);
    StatusCode distributeWarningData(const WarningData& warnings);
    
    // Data aggregation from multiple sources
    StatusCode aggregateAircraftState(AircraftState& state);
    StatusCode aggregateAutopilotCommands(AutopilotCommands& commands);
    StatusCode aggregateSensorData(SensorData& sensor_data);
    
    // Cross-channel monitoring and validation
    StatusCode performCrossChannelValidation();
    StatusCode detectChannelDiscrepancies();
    StatusCode isolateFaultyChannels();
    
    // System health and monitoring
    bool isSystemHealthy() const;
    std::vector<std::string> getSystemFaults() const;
    void clearSystemFaults();
    
    // Performance monitoring (DO-178C DAL B requirement)
    struct SystemPerformanceMetrics {
        std::atomic<uint64_t> total_messages_processed{0};
        std::atomic<uint64_t> cross_channel_validations{0};
        std::atomic<uint64_t> channel_discrepancies{0};
        std::atomic<uint64_t> fault_isolations{0};
        std::atomic<uint64_t> data_fusion_operations{0};
        std::chrono::steady_clock::time_point last_reset;
        
        double getSystemErrorRate() const;
        double getChannelDiscrepancyRate() const;
        void reset();
    };
    
    const SystemPerformanceMetrics& getSystemMetrics() const { return system_metrics_; }
    
    // Integration with existing systems
    StatusCode integrateFCC(std::shared_ptr<ap::FlightControlComputer> fcc);
    StatusCode integrateSensorManager(std::shared_ptr<class SensorManager> sensor_manager);
    StatusCode integrateFMS(std::shared_ptr<class FlightManagementSystem> fms);
    
    // Certification and compliance
    StatusCode generateSystemComplianceReport() const;
    bool isWithinSystemConstraints() const;
    StatusCode runSystemBIT() const;
    
    // ARINC 429 data access for datalink systems
    StatusCode readARINC429(uint32_t channel, std::vector<ARINC429Word>& words, uint32_t timeout_ms);
    StatusCode transmitARINC429(uint32_t channel, const std::vector<ARINC429Word>& words);

    // Real-time data routing
    StatusCode routeData(const std::string& source_interface,
                        const std::string& destination_interface,
                        const std::vector<uint8_t>& data);
    
    // Message filtering and prioritization
    StatusCode setMessageFilter(const std::string& interface_name,
                               std::function<bool(const std::vector<uint8_t>&)> filter);
    StatusCode setPriorityHandler(const std::string& interface_name,
                                 std::function<int(const std::vector<uint8_t>&)> priority_func);

private:
    Config config_;
    std::atomic<bool> initialized_{false};
    std::atomic<bool> shutdown_requested_{false};
    
    // Bus interfaces
    std::unordered_map<std::string, std::unique_ptr<ARINC429Interface>> arinc429_interfaces_;
    std::unordered_map<std::string, std::unique_ptr<ARINC629Interface>> arinc629_interfaces_;
    
    // Integration with existing systems
    std::shared_ptr<ap::FlightControlComputer> fcc_;
    std::shared_ptr<class SensorManager> sensor_manager_;
    std::shared_ptr<class FlightManagementSystem> fms_;
    
    // Thread management
    std::thread monitor_thread_;
    std::thread data_fusion_thread_;
    std::thread cross_validation_thread_;
    
    // Synchronization
    mutable std::mutex interfaces_mutex_;
    mutable std::mutex data_mutex_;
    mutable std::mutex fault_mutex_;
    mutable std::mutex metrics_mutex_;
    
    // Data storage for aggregation
    struct AggregatedData {
        std::vector<AircraftState> aircraft_states;
        std::vector<AutopilotCommands> autopilot_commands;
        std::vector<SensorData> sensor_data;
        std::chrono::steady_clock::time_point last_update;
        
        void clear() {
            aircraft_states.clear();
            autopilot_commands.clear();
            sensor_data.clear();
            last_update = std::chrono::steady_clock::now();
        }
    };
    
    AggregatedData aggregated_data_;
    
    // System monitoring
    SystemPerformanceMetrics system_metrics_;
    std::vector<std::string> system_faults_;
    
    // Message routing and filtering
    std::unordered_map<std::string, std::function<bool(const std::vector<uint8_t>&)>> message_filters_;
    std::unordered_map<std::string, std::function<int(const std::vector<uint8_t>&)>> priority_handlers_;
    
    // Thread functions
    void monitorThreadFunction();
    void dataFusionThreadFunction();
    void crossValidationThreadFunction();
    
    // Internal methods
    void updateSystemMetrics();
    void checkSystemHealth();
    void performDataFusion();
    void validateCrossChannelData();
    
    // Data validation and fusion
    AircraftState fuseAircraftStates(const std::vector<AircraftState>& states);
    AutopilotCommands fuseAutopilotCommands(const std::vector<AutopilotCommands>& commands);
    SensorData fuseSensorData(const std::vector<SensorData>& sensor_data);
    
    // Fault detection and isolation
    bool detectStateFault(const AircraftState& state1, const AircraftState& state2);
    bool detectCommandFault(const AutopilotCommands& cmd1, const AutopilotCommands& cmd2);
    bool detectSensorFault(const SensorData& data1, const SensorData& data2);
    
    // DO-178C compliance helpers
    void logSystemEvent(const std::string& event) const;
    bool checkSystemTimingConstraints() const;
    bool checkSystemRedundancy() const;
    
    // Integration helpers
    void distributeToFCC(const AircraftState& state, const AutopilotCommands& commands);
    void distributeToSensorManager(const SensorData& sensor_data);
    void distributeToFMS(const AircraftState& state, const SensorData& sensor_data);
    
    // Utility methods
    template<typename T>
    T selectBestValue(const std::vector<T>& values, std::function<bool(const T&, const T&)> compare);
    
    double calculateDataConfidence(const std::vector<double>& values);
    bool isDataWithinTolerance(double value1, double value2, double tolerance);
};

// Data validation thresholds for cross-channel monitoring
struct ValidationThresholds {
    static constexpr double AIRSPEED_TOLERANCE = 5.0;      // 5 knots
    static constexpr double ALTITUDE_TOLERANCE = 100.0;    // 100 feet
    static constexpr double ATTITUDE_TOLERANCE = 2.0;      // 2 degrees
    static constexpr double ANGULAR_RATE_TOLERANCE = 1.0;  // 1 deg/sec
    static constexpr double AOA_TOLERANCE = 1.0;           // 1 degree
    static constexpr double COMMAND_TOLERANCE = 0.1;       // 10% for commands
    static constexpr std::chrono::milliseconds DATA_STALENESS_THRESHOLD{500}; // 500ms
};

// Factory function for creating avionics bus manager
std::unique_ptr<AvionicsBusManager> createAvionicsBusManager(const AvionicsBusManager::Config& config);

// Integration helper classes
class BusDataRouter {
public:
    explicit BusDataRouter(AvionicsBusManager* manager);
    ~BusDataRouter() = default;
    
    StatusCode addRoute(const std::string& source, const std::string& destination,
                       std::function<std::vector<uint8_t>(const std::vector<uint8_t>&)> transformer = nullptr);
    StatusCode removeRoute(const std::string& source, const std::string& destination);
    StatusCode routeMessage(const std::string& source, const std::vector<uint8_t>& data);
    
private:
    AvionicsBusManager* manager_;
    std::unordered_map<std::string, std::vector<std::string>> routing_table_;
    std::unordered_map<std::string, std::function<std::vector<uint8_t>(const std::vector<uint8_t>&)>> transformers_;
    std::mutex routing_mutex_;
};

class BusMessageFilter {
public:
    explicit BusMessageFilter(AvionicsBusManager* manager);
    ~BusMessageFilter() = default;
    
    StatusCode addFilter(const std::string& interface_name, const std::string& filter_name,
                        std::function<bool(const std::vector<uint8_t>&)> filter_func);
    StatusCode removeFilter(const std::string& interface_name, const std::string& filter_name);
    StatusCode enableFilter(const std::string& interface_name, const std::string& filter_name, bool enable);
    
private:
    AvionicsBusManager* manager_;
    std::unordered_map<std::string, std::unordered_map<std::string, std::function<bool(const std::vector<uint8_t>&)>>> filters_;
    std::unordered_map<std::string, std::unordered_map<std::string, bool>> filter_states_;
    std::mutex filter_mutex_;
};

} // namespace avionics