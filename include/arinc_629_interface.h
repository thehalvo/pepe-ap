#pragma once

#include <cstdint>
#include <chrono>
#include <array>
#include <memory>
#include <functional>
#include <unordered_map>
#include <mutex>
#include <atomic>
#include <thread>
#include <condition_variable>
#include <queue>
#include <vector>
#include <set>
#include "ap_types.h"
#include "sensor_interface.h"
#include "arinc_transport_timing.h"

namespace avionics {

using ap::StatusCode;
using ap::Feet;
using ap::Degrees;
using ap::Knots;
using ap::AircraftState;
using ap::SensorData;

struct AutopilotCommands;
struct SystemStatus;
struct WarningData;

struct ARINC629Message {
    static constexpr uint16_t MAX_DATA_LENGTH = 256;
    static constexpr uint16_t MIN_DATA_LENGTH = 1;
    // The storage has 256 bytes but zero is not a valid payload length.
    static constexpr uint16_t MAX_ENCODED_LENGTH = UINT8_MAX;
    static constexpr uint16_t HEADER_LENGTH = 4;
    static constexpr uint16_t CRC_LENGTH = 4;
    static constexpr uint16_t MAX_MESSAGE_LENGTH = HEADER_LENGTH + MAX_DATA_LENGTH + CRC_LENGTH;
    
    // Message Header Structure
    struct Header {
        uint16_t message_id;
        uint8_t data_length;
        uint8_t sequence_number;
        
        Header() : message_id(0), data_length(0), sequence_number(0) {}
        Header(uint16_t id, uint8_t length, uint8_t seq) 
            : message_id(id), data_length(length), sequence_number(seq) {}
    };
    
    Header header;
    std::array<uint8_t, MAX_DATA_LENGTH> data;
    uint32_t crc;
    std::chrono::steady_clock::time_point timestamp;
    
    ARINC629Message() : crc(0), timestamp(std::chrono::steady_clock::now()) {
        data.fill(0);
    }
    
    void calculateCRC();
    bool validateCRC() const;
    bool isValid() const;
    
    void setData(const std::vector<uint8_t>& input_data);
    std::vector<uint8_t> getData() const;
    
    size_t getTotalLength() const {
        return HEADER_LENGTH + header.data_length + CRC_LENGTH;
    }
    
    std::vector<uint8_t> serialize() const;
    static ARINC629Message deserialize(const std::vector<uint8_t>& raw_data);
};

enum class ARINC629MessageID : uint16_t {
    // Flight Control Messages (0x0100-0x01FF)
    FCC_CONTROL_LAWS = 0x0100,
    FCC_STATUS = 0x0101,
    FCC_ATTITUDE_COMMAND = 0x0102,
    FCC_THROTTLE_COMMAND = 0x0103,
    FCC_SURFACE_POSITION = 0x0104,
    FCC_TRIM_STATUS = 0x0105,
    
    // Autopilot Messages (0x0200-0x02FF)
    AUTOPILOT_MODE = 0x0200,
    AUTOPILOT_TARGETS = 0x0201,
    AUTOPILOT_STATUS = 0x0202,
    AUTOPILOT_ENGAGEMENT = 0x0203,
    FLIGHT_DIRECTOR_COMMANDS = 0x0204,
    
    // Sensor Data Messages (0x0300-0x03FF)
    AIR_DATA_COMPUTER = 0x0300,
    INERTIAL_REFERENCE = 0x0301,
    ATTITUDE_HEADING = 0x0302,
    NAVIGATION_DATA = 0x0303,
    WEATHER_RADAR = 0x0304,
    RADIO_ALTIMETER = 0x0305,
    WINDSHEAR_DETECTION = 0x0306,
    
    // Flight Management Messages (0x0400-0x04FF)
    FMS_FLIGHT_PLAN = 0x0400,
    FMS_NAVIGATION = 0x0401,
    FMS_GUIDANCE = 0x0402,
    FMS_PERFORMANCE = 0x0403,
    FMS_STATUS = 0x0404,
    
    // System Messages (0x0500-0x05FF)
    SYSTEM_STATUS = 0x0500,
    SYSTEM_HEALTH = 0x0501,
    SYSTEM_CONFIGURATION = 0x0502,
    SYSTEM_TIME_SYNC = 0x0503,
    SYSTEM_BIT_RESULTS = 0x0504,
    
    // Warning/Alert Messages (0x0600-0x06FF)
    WARNING_CAUTION = 0x0600,
    ENVELOPE_PROTECTION = 0x0601,
    STALL_WARNING = 0x0602,
    TERRAIN_WARNING = 0x0603,
    COLLISION_AVOIDANCE = 0x0604,
    
    // Maintenance Messages (0x0700-0x07FF)
    MAINTENANCE_DATA = 0x0700,
    FAULT_ISOLATION = 0x0701,
    BUILT_IN_TEST = 0x0702,
    CONFIGURATION_DATA = 0x0703,
    
    // Emergency Messages (0x0800-0x08FF)
    EMERGENCY_DESCENT = 0x0800,
    EMERGENCY_LANDING = 0x0801,
    FIRE_DETECTION = 0x0802,
    RAPID_DECOMPRESSION = 0x0803
};

enum class ARINC629Priority : uint8_t {
    EMERGENCY = 0,      // Highest priority for emergency messages
    CRITICAL = 1,       // Critical flight control messages
    HIGH = 2,           // Important operational messages
    NORMAL = 3,         // Standard operational messages
    LOW = 4,            // Non-critical monitoring messages
    BACKGROUND = 5      // Lowest priority for maintenance/diagnostic messages
};

struct ARINC629MessageHandler {
    std::function<void(const ARINC629Message&)> handler;
    ARINC629Priority priority{ARINC629Priority::NORMAL};
    std::chrono::milliseconds max_age{1000};
    std::chrono::steady_clock::time_point last_received;
    bool is_critical{false};

    ARINC629MessageHandler() = default;

    ARINC629MessageHandler(std::function<void(const ARINC629Message&)> h,
                          ARINC629Priority prio = ARINC629Priority::NORMAL,
                          std::chrono::milliseconds age = std::chrono::milliseconds{1000},
                          bool critical = false)
        : handler(std::move(h)), priority(prio), max_age(age), is_critical(critical) {}
    
    bool isDataStale() const {
        auto now = std::chrono::steady_clock::now();
        return last_received != std::chrono::steady_clock::time_point{} &&
               !transport_timing::isLatencyWithinBudget(
                   now - last_received,
                   std::chrono::duration_cast<std::chrono::steady_clock::duration>(max_age));
    }
};

struct ARINC629ScheduleEntry {
    ARINC629MessageID message_id;
    ARINC629Priority priority;
    std::chrono::microseconds period;
    std::chrono::steady_clock::time_point next_transmission;
    bool enabled{true};
    
    ARINC629ScheduleEntry(ARINC629MessageID id, ARINC629Priority prio, 
                         std::chrono::microseconds per)
        : message_id(id), priority(prio), period(per), 
          next_transmission(std::chrono::steady_clock::now() + period) {}
    
    bool isReady() const {
        return enabled && (std::chrono::steady_clock::now() >= next_transmission);
    }
    
    void updateNextTransmission() {
        next_transmission = std::chrono::steady_clock::now() + period;
    }
};

class ARINC629Interface {
public:
    static constexpr uint32_t DATA_RATE_BPS = 2000000; // 2 Mbps
    static constexpr size_t MAX_TERMINALS = 120;
    static constexpr size_t RX_BUFFER_SIZE = 2048;
    static constexpr size_t TX_BUFFER_SIZE = 2048;
    static constexpr std::chrono::microseconds BUS_CYCLE_TIME{20000}; // 20ms
    static constexpr std::chrono::microseconds MIN_MESSAGE_GAP{10}; // 10μs
    static constexpr std::chrono::microseconds MAX_MESSAGE_TRANSMISSION_TIME{1000}; // 1ms
    static constexpr std::chrono::milliseconds MESSAGE_TIMEOUT{100};
    static constexpr std::chrono::milliseconds MAX_FAULT_DETECTION_TIMEOUT{200};
    
    struct Config {
        uint8_t terminal_id{1};
        std::string port_name;
        bool enable_crc_check{true};
        bool enable_sequence_check{true};
        bool enable_collision_detection{true};
        std::chrono::microseconds bus_cycle_time{BUS_CYCLE_TIME};
        std::chrono::microseconds message_gap{MIN_MESSAGE_GAP};
        std::chrono::milliseconds message_timeout{MESSAGE_TIMEOUT};
        uint32_t rx_buffer_size{RX_BUFFER_SIZE};
        uint32_t tx_buffer_size{TX_BUFFER_SIZE};
        
        // DO-178C DAL B compliance requirements
        bool enable_bit_monitoring{true};
        bool enable_performance_monitoring{true};
        bool enable_redundancy_check{true};
        std::chrono::milliseconds fault_detection_timeout{200};
        double max_error_rate{0.001}; // 0.1% maximum error rate
        double max_bus_utilization{0.75}; // 75% maximum bus utilization
    };
    
    explicit ARINC629Interface(const Config& config);
    virtual ~ARINC629Interface();
    
    // Core interface methods
    StatusCode initialize();
    StatusCode shutdown();
    bool isInitialized() const { return initialized_.load(); }
    
    // Message operations
    StatusCode transmitMessage(const ARINC629Message& message);
    // Admit an entire sequence of complete words or leave the transmit queue unchanged.
    StatusCode transmitWords(ARINC629MessageID id, const uint32_t* words, size_t count);
    StatusCode receiveMessage(ARINC629Message& message, 
                            std::chrono::milliseconds timeout = MESSAGE_TIMEOUT);
    
    // Message ID based operations
    StatusCode registerMessageHandler(ARINC629MessageID message_id, 
                                    const ARINC629MessageHandler& handler);
    StatusCode unregisterMessageHandler(ARINC629MessageID message_id);
    StatusCode transmitMessageData(ARINC629MessageID message_id, 
                                 const std::vector<uint8_t>& data,
                                 ARINC629Priority priority = ARINC629Priority::NORMAL);
    
    // Bus scheduling and arbitration
    StatusCode addScheduledMessage(const ARINC629ScheduleEntry& entry);
    StatusCode removeScheduledMessage(ARINC629MessageID message_id);
    StatusCode enableScheduledMessage(ARINC629MessageID message_id, bool enable);
    StatusCode updateMessagePeriod(ARINC629MessageID message_id, 
                                 std::chrono::microseconds new_period);
    
    // High-level data transmission methods
    StatusCode transmitFlightControlData(const ap::AircraftState& state);
    StatusCode transmitAutopilotCommands(const AutopilotCommands& commands);
    StatusCode transmitSensorData(const ap::SensorData& sensor_data);
    StatusCode transmitSystemStatus(const SystemStatus& status);
    StatusCode transmitWarningData(const WarningData& warnings);
    
    // Performance monitoring (DO-178C DAL B requirement)
    struct PerformanceMetrics {
        std::atomic<uint64_t> messages_transmitted{0};
        std::atomic<uint64_t> messages_received{0};
        std::atomic<uint64_t> crc_errors{0};
        std::atomic<uint64_t> sequence_errors{0};
        std::atomic<uint64_t> collision_errors{0};
        std::atomic<uint64_t> timeout_errors{0};
        std::atomic<uint64_t> stale_data_warnings{0};
        std::atomic<uint64_t> bus_utilization_violations{0};
        std::atomic<uint64_t> timing_violations{0};
        std::atomic<int64_t> max_transport_latency_us{0};
        std::chrono::steady_clock::time_point last_reset;
        
        double getErrorRate() const;
        double getBusUtilization() const;
        void reset();
    };
    
    const PerformanceMetrics& getPerformanceMetrics() const { return metrics_; }
    
    // Bus monitoring and diagnostics
    double getCurrentBusUtilization() const;
    std::vector<uint8_t> getActiveTerminals() const;
    bool isBusHealthy() const;
    
    // Built-in test (BIT) functions
    StatusCode runBuiltInTest();
    StatusCode runCollisionDetectionTest();
    StatusCode runTimingValidationTest();
    bool isHealthy() const;
    
    // Fault detection and isolation
    StatusCode detectFaults();
    std::vector<std::string> getActiveFaults() const;
    void clearFaults();
    
    // DO-178C compliance monitoring
    bool isWithinPerformanceConstraints() const;
    StatusCode generateComplianceReport() const;

private:
    Config config_;
    std::atomic<bool> initialized_{false};
    std::atomic<bool> shutdown_requested_{false};
    std::mutex lifecycle_mutex_;
    std::atomic<StatusCode> delivery_status_{StatusCode::SUCCESS};
    std::chrono::steady_clock::time_point drain_deadline_{};
    void stopWorkers();
    
    // Hardware interface (platform-specific)
    std::unique_ptr<class ARINC629Hardware> hardware_;
    
    // Bus arbitration and scheduling
    std::unique_ptr<class ARINC629BusArbitrator> bus_arbitrator_;
    std::unique_ptr<class ARINC629MessageScheduler> message_scheduler_;
    
    // Threading
    std::thread rx_thread_;
    std::thread tx_thread_;
    std::thread schedule_thread_;
    std::thread monitor_thread_;
    
    // Synchronization
    mutable std::mutex rx_mutex_;
    mutable std::mutex tx_mutex_;
    mutable std::mutex handler_mutex_;
    mutable std::mutex schedule_mutex_;
    std::condition_variable rx_cv_;
    std::condition_variable tx_cv_;
    std::condition_variable schedule_cv_;
    
    // Buffers
    std::queue<ARINC629Message> rx_buffer_;
    struct QueuedMessage {
        ARINC629Message message;
        std::chrono::steady_clock::time_point enqueued_at;
    };
    std::queue<QueuedMessage> tx_buffer_;
    
    // Message handlers and scheduling
    std::unordered_map<uint16_t, ARINC629MessageHandler> message_handlers_;
    std::vector<ARINC629ScheduleEntry> scheduled_messages_;
    
    // Performance monitoring
    mutable PerformanceMetrics metrics_;
    std::atomic<bool> latest_timing_compliant_{true};
    std::atomic<std::chrono::steady_clock::time_point> critical_expiry_{
        std::chrono::steady_clock::time_point::max()};
    
    // Fault tracking
    mutable std::mutex fault_mutex_;
    std::vector<std::string> active_faults_;
    
    // Bus state tracking
    std::atomic<uint8_t> sequence_counter_{0};
    mutable std::mutex active_terminals_mutex_;
    std::set<uint8_t> active_terminals_;
    
    // Thread functions
    void receiveThreadFunction();
    void transmitThreadFunction();
    void scheduleThreadFunction();
    void monitorThreadFunction();
    
    // Internal methods
    void processReceivedMessage(const ARINC629Message& message);
    bool validateMessage(const ARINC629Message& message) const;
    void updatePerformanceMetrics(bool transmission_success, 
                                const std::string& error_type = "");
    void updateTransportLatency(std::chrono::steady_clock::duration latency,
                                bool transport_completed);
    void checkDataStaleness();
    void checkBusUtilization();
    
    // Bus arbitration helpers
    std::chrono::microseconds calculateTransmissionTime(const ARINC629Message& message) const;
    
    // DO-178C compliance helpers
    void logComplianceEvent(const std::string& event) const;
    bool checkTimingConstraints() const;
    bool checkRedundancyStatus() const;
    
    // Utility methods
    uint8_t getNextSequenceNumber() { return sequence_counter_.fetch_add(1) % 256; }
    void updateActiveTerminals(uint8_t terminal_id);
};

// Bus arbitration and scheduling classes
class ARINC629BusArbitrator {
public:
    explicit ARINC629BusArbitrator(const ARINC629Interface::Config& config);
    ~ARINC629BusArbitrator() = default;
    
    bool requestBusAccess(ARINC629Priority priority, 
                         std::chrono::microseconds transmission_time);
    void releaseBusAccess();
    bool isBusAvailable() const;
    double getCurrentUtilization() const;
    
private:
    ARINC629Interface::Config config_;
    mutable std::mutex bus_mutex_;
    std::chrono::steady_clock::time_point last_transmission_;
    std::chrono::microseconds total_transmission_time_{0};
    std::chrono::steady_clock::time_point cycle_start_;
    bool bus_busy_{false};
};

class ARINC629MessageScheduler {
public:
    explicit ARINC629MessageScheduler(const ARINC629Interface::Config& config);
    ~ARINC629MessageScheduler() = default;
    
    void addScheduledMessage(const ARINC629ScheduleEntry& entry);
    void removeScheduledMessage(ARINC629MessageID message_id);
    void enableMessage(ARINC629MessageID message_id, bool enable);
    void updateMessagePeriod(ARINC629MessageID message_id, 
                           std::chrono::microseconds new_period);
    
    std::vector<ARINC629MessageID> getReadyMessages();
    void markMessageTransmitted(ARINC629MessageID message_id);
    
private:
    ARINC629Interface::Config config_;
    std::mutex schedule_mutex_;
    std::vector<ARINC629ScheduleEntry> scheduled_messages_;
    
    std::vector<ARINC629ScheduleEntry>::iterator findScheduleEntry(ARINC629MessageID message_id);
};

// Factory functions
std::unique_ptr<ARINC629Interface> createARINC629Interface(const ARINC629Interface::Config& config);

// Utility functions for common message types
namespace arinc629_utils {
    ARINC629Message createFlightControlMessage(const ap::AircraftState& state);
    ARINC629Message createAutopilotMessage(const AutopilotCommands& commands);
    ARINC629Message createSensorDataMessage(const ap::SensorData& sensor_data);
    ARINC629Message createSystemStatusMessage(const SystemStatus& status);
    ARINC629Message createWarningMessage(const WarningData& warnings);
    
    ap::AircraftState parseFlightControlMessage(const ARINC629Message& message);
    AutopilotCommands parseAutopilotMessage(const ARINC629Message& message);
    ap::SensorData parseSensorDataMessage(const ARINC629Message& message);
    SystemStatus parseSystemStatusMessage(const ARINC629Message& message);
    WarningData parseWarningMessage(const ARINC629Message& message);
    
    ARINC629Priority getMessagePriority(ARINC629MessageID message_id);
    std::chrono::microseconds getRecommendedUpdatePeriod(ARINC629MessageID message_id);
    bool isMessageCritical(ARINC629MessageID message_id);
}

// Data structures for high-level message content
struct AutopilotCommands {
    double roll_command{0.0};
    double pitch_command{0.0};
    double yaw_command{0.0};
    double throttle_command{0.0};
    Feet selected_altitude{0.0};
    Degrees selected_heading{0.0};
    Knots selected_airspeed{0.0};
    uint32_t autopilot_mode{0};
    bool autopilot_engaged{false};
    std::chrono::steady_clock::time_point timestamp;
};

struct SystemStatus {
    uint32_t system_health{0};
    uint32_t configuration_status{0};
    uint32_t maintenance_flags{0};
    uint32_t bit_results{0};
    std::chrono::steady_clock::time_point system_time;
    std::chrono::steady_clock::time_point timestamp;
};

struct WarningData {
    uint32_t warning_flags{0};
    uint32_t caution_flags{0};
    uint32_t advisory_flags{0};
    float envelope_protection_status{0.0f};
    float stall_warning_margin{0.0f};
    float terrain_clearance{0.0f};
    std::chrono::steady_clock::time_point timestamp;
};

} // namespace avionics
