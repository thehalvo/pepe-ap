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
#include "ap_types.h"
#include "sensor_interface.h"
#include "arinc_transport_timing.h"

namespace avionics {

using ap::StatusCode;
using ap::Degrees;
using ap::Feet;
using ap::FeetPerMinute;
using ap::Knots;
using ap::MetersPerSecond;

struct ARINC429Word {
    static constexpr uint32_t LABEL_MASK = 0xFF;
    static constexpr uint32_t SDI_MASK = 0x300;
    static constexpr uint32_t DATA_MASK = 0x1FFFFC00;
    static constexpr uint32_t SSM_MASK = 0x60000000;
    static constexpr uint32_t PARITY_MASK = 0x80000000;
    
    static constexpr uint8_t SDI_SHIFT = 8;
    static constexpr uint8_t DATA_SHIFT = 10;
    static constexpr uint8_t SSM_SHIFT = 29;
    static constexpr uint8_t PARITY_SHIFT = 31;
    
    uint32_t raw_word{0};
    std::chrono::steady_clock::time_point timestamp;
    
    ARINC429Word() = default;
    explicit ARINC429Word(uint32_t word) : raw_word(word), timestamp(std::chrono::steady_clock::now()) {}
    
    uint8_t getLabel() const { return static_cast<uint8_t>(raw_word & LABEL_MASK); }
    uint8_t getSDI() const { return static_cast<uint8_t>((raw_word & SDI_MASK) >> SDI_SHIFT); }
    uint32_t getData() const { return (raw_word & DATA_MASK) >> DATA_SHIFT; }
    uint8_t getSSM() const { return static_cast<uint8_t>((raw_word & SSM_MASK) >> SSM_SHIFT); }
    bool getParity() const { return (raw_word & PARITY_MASK) != 0; }
    
    void setLabel(uint8_t label) { raw_word = (raw_word & ~LABEL_MASK) | (label & LABEL_MASK); }
    void setSDI(uint8_t sdi) { raw_word = (raw_word & ~SDI_MASK) | ((sdi << SDI_SHIFT) & SDI_MASK); }
    void setData(uint32_t data) { raw_word = (raw_word & ~DATA_MASK) | ((data << DATA_SHIFT) & DATA_MASK); }
    void setSSM(uint8_t ssm) { raw_word = (raw_word & ~SSM_MASK) | ((ssm << SSM_SHIFT) & SSM_MASK); }
    
    void calculateParity();
    bool validateParity() const;
    bool isValid() const;
};

enum class ARINC429DataRate {
    LOW_SPEED = 12500,   // 12.5 kbps
    HIGH_SPEED = 100000  // 100 kbps
};

enum class ARINC429SSM : uint8_t {
    FAILURE_WARNING = 0b00,
    NO_COMPUTED_DATA = 0b01,
    FUNCTIONAL_TEST = 0b10,
    NORMAL_OPERATION = 0b11
};

// NOTE: This enum uses DECIMAL values for simplified indexing within this interface.
// For proper ARINC 429 label definitions per ARINC 429 Parts 1/2 specification,
// use the centralized octal label definitions in arinc429_air_data_labels.h (IR-SIF-01)
// and arinc429_ins_gps_labels.h (IR-SIF-02). Those headers provide proper octal
// notation (e.g., 0203 for barometric altitude) as required by ARINC 429 specification.
enum class ARINC429Label : uint16_t {
    // Air Data Labels (SIMPLIFIED DECIMAL VALUES FOR INTERNAL INDEXING)
    // For proper ARINC 429 labels in octal, see arinc429_air_data_labels.h
    COMPUTED_AIRSPEED = 200,
    TRUE_AIRSPEED = 201,
    BAROMETRIC_ALTITUDE = 202,
    PRESSURE_ALTITUDE = 203,
    STATIC_AIR_TEMPERATURE = 204,
    TOTAL_AIR_TEMPERATURE = 205,
    ANGLE_OF_ATTACK = 206,
    MACH_NUMBER = 207,
    VERTICAL_SPEED = 208,
    BARO_CORRECTION = 209,
    
    // AHRS Labels (320-339)
    PITCH_ANGLE = 320,
    ROLL_ANGLE = 321,
    MAGNETIC_HEADING = 322,
    TRUE_HEADING = 323,
    TRACK_ANGLE = 324,
    GROUND_SPEED = 325,
    PITCH_RATE = 326,
    ROLL_RATE = 327,
    YAW_RATE = 328,
    BODY_LONGITUDINAL_ACCEL = 329,
    BODY_LATERAL_ACCEL = 330,
    BODY_NORMAL_ACCEL = 331,
    
    // Navigation Labels (100-119)
    PRESENT_POSITION_LATITUDE = 100,
    PRESENT_POSITION_LONGITUDE = 101,
    GROUND_TRACK = 102,
    MAGNETIC_VARIATION = 103,
    WIND_SPEED = 104,
    WIND_DIRECTION = 105,
    
    // Flight Management Labels (050-069)
    DESIRED_TRACK = 050,
    CROSS_TRACK_DEVIATION = 051,
    TRACK_ANGLE_ERROR = 052,
    ALONG_TRACK_DISTANCE = 053,
    WAYPOINT_BEARING = 054,
    WAYPOINT_DISTANCE = 055,
    
    // Autopilot Command Labels (070-089)
    ROLL_COMMAND = 070,
    PITCH_COMMAND = 071,
    YAW_COMMAND = 072,
    THROTTLE_COMMAND = 073,
    SELECTED_ALTITUDE = 074,
    SELECTED_HEADING = 075,
    SELECTED_AIRSPEED = 076,
    AUTOPILOT_STATUS = 077,
    
    // System Status Labels (270-289)
    SYSTEM_STATUS = 270,
    DISCRETE_WORD_1 = 271,
    DISCRETE_WORD_2 = 272,
    MAINTENANCE_DISCRETE = 273,
    FLIGHT_PHASE = 274,
    CONFIGURATION_STATUS = 275,

    FMS_PLAN_START = 106,
    FMS_PLAN_ID_0 = 107,
    FMS_PLAN_ID_1 = 108,
    FMS_PLAN_ID_2 = 109,
    FMS_PLAN_ID_3 = 110,
    FMS_PLAN_ID_4 = 111,
    FMS_PLAN_ID_5 = 112,
    FMS_PLAN_COUNT = 113,
    FMS_PLAN_DEPARTURE_0 = 114,
    FMS_PLAN_DEPARTURE_1 = 115,
    FMS_PLAN_ARRIVAL_0 = 116,
    FMS_PLAN_ARRIVAL_1 = 117,
    FMS_PLAN_ALTERNATE_0 = 118,
    FMS_PLAN_ALTERNATE_1 = 119,
    FMS_PLAN_WAYPOINT_START = 120,
    FMS_PLAN_WAYPOINT_ID_HIGH = 121,
    FMS_PLAN_WAYPOINT_ID_LOW = 122,
    FMS_PLAN_WAYPOINT_LATITUDE_HIGH = 123,
    FMS_PLAN_WAYPOINT_LATITUDE_LOW = 124,
    FMS_PLAN_WAYPOINT_LONGITUDE_HIGH = 125,
    FMS_PLAN_WAYPOINT_LONGITUDE_LOW = 126,
    FMS_PLAN_WAYPOINT_POSITION_ALTITUDE = 127,
    FMS_PLAN_WAYPOINT_TARGET_ALTITUDE = 128,
    FMS_PLAN_WAYPOINT_TARGET_SPEED = 129,
    FMS_PLAN_WAYPOINT_COURSE = 130,
    FMS_PLAN_WAYPOINT_DISTANCE = 131,
    FMS_PLAN_WAYPOINT_METADATA = 132,
    FMS_PLAN_WAYPOINT_PROCEDURE_0 = 133,
    FMS_PLAN_WAYPOINT_PROCEDURE_1 = 134,
    FMS_PLAN_WAYPOINT_PROCEDURE_2 = 135,
    FMS_PLAN_WAYPOINT_PROCEDURE_3 = 136,
    FMS_PLAN_WAYPOINT_PROCEDURE_4 = 137,
    FMS_PLAN_WAYPOINT_PROCEDURE_5 = 138,
    FMS_PLAN_COMMIT = 139,
    FMS_PLAN_ABORT = 140,

    FMS_GUIDANCE_START = 160,
    FMS_GUIDANCE_DESIRED_TRACK = 161,
    FMS_GUIDANCE_TARGET_HEADING = 162,
    FMS_GUIDANCE_CROSS_TRACK_ERROR = 163,
    FMS_GUIDANCE_TRACK_ANGLE_ERROR = 164,
    FMS_GUIDANCE_ROLL_STEERING = 165,
    FMS_GUIDANCE_WAYPOINT_BEARING = 166,
    FMS_GUIDANCE_WAYPOINT_DISTANCE = 167,
    FMS_GUIDANCE_TARGET_ALTITUDE = 168,
    FMS_GUIDANCE_TARGET_VERTICAL_SPEED = 169,
    FMS_GUIDANCE_VERTICAL_DEVIATION = 170,
    FMS_GUIDANCE_FLIGHT_PATH_ANGLE = 171,
    FMS_GUIDANCE_PITCH_STEERING = 172,
    FMS_GUIDANCE_DISTANCE_TO_TOD = 173,
    FMS_GUIDANCE_FLAGS = 174,
    FMS_GUIDANCE_COMMIT = 175,
    FMS_GUIDANCE_ABORT = 176,
    FMS_GUIDANCE_PLAN_REVISION = 177
};

struct ARINC429LabelHandler {
    std::function<void(const ARINC429Word&)> handler;
    std::chrono::milliseconds max_age{1000};
    std::chrono::steady_clock::time_point last_received;
    bool is_critical{false};
    bool receive_failure_status{false};

    ARINC429LabelHandler() = default;

    ARINC429LabelHandler(std::function<void(const ARINC429Word&)> h,
                        std::chrono::milliseconds age = std::chrono::milliseconds{1000},
                        bool critical = false)
        : handler(std::move(h)), max_age(age), is_critical(critical) {}
    
    bool isDataStale() const {
        auto now = std::chrono::steady_clock::now();
        return last_received != std::chrono::steady_clock::time_point{} &&
               !transport_timing::isLatencyWithinBudget(
                   now - last_received,
                   std::chrono::duration_cast<std::chrono::steady_clock::duration>(max_age));
    }
};

class ARINC429Interface {
public:
    static constexpr size_t MAX_LABELS = 256;
    static constexpr size_t RX_BUFFER_SIZE = 1024;
    static constexpr size_t TX_BUFFER_SIZE = 1024;
    static constexpr std::chrono::milliseconds WORD_TIMEOUT{100};
    static constexpr std::chrono::milliseconds STALE_DATA_TIMEOUT{1000};
    static constexpr std::chrono::milliseconds MAX_FAULT_DETECTION_TIMEOUT{200};
    
    struct Config {
        ARINC429DataRate data_rate{ARINC429DataRate::LOW_SPEED};
        std::string port_name;
        bool enable_parity_check{true};
        bool enable_loopback{false};
        std::chrono::milliseconds rx_timeout{WORD_TIMEOUT};
        std::chrono::milliseconds tx_timeout{WORD_TIMEOUT};
        uint32_t rx_buffer_size{RX_BUFFER_SIZE};
        uint32_t tx_buffer_size{TX_BUFFER_SIZE};
        
        // DO-178C DAL B compliance requirements
        bool enable_bit_monitoring{true};
        bool enable_performance_monitoring{true};
        std::chrono::milliseconds fault_detection_timeout{200};
        double max_error_rate{0.001}; // 0.1% maximum error rate
        bool synchronized_rx_timestamps{false};
    };
    
    explicit ARINC429Interface(const Config& config);
    virtual ~ARINC429Interface();
    
    // Core interface methods
    virtual StatusCode initialize();
    virtual StatusCode shutdown();
    bool isInitialized() const { return initialized_.load(); }
    bool usesSimulationBackend() const;
    
    // Transmit/Receive operations
    virtual StatusCode transmitWord(const ARINC429Word& word);
    virtual StatusCode receiveWord(ARINC429Word& word, std::chrono::milliseconds timeout = WORD_TIMEOUT);
    
    // Label-based operations
    virtual StatusCode registerLabelHandler(ARINC429Label label, const ARINC429LabelHandler& handler);
    virtual StatusCode unregisterLabelHandler(ARINC429Label label);
    StatusCode transmitLabel(ARINC429Label label, uint32_t data, ARINC429SSM ssm = ARINC429SSM::NORMAL_OPERATION);
    
    // High-level data transmission
    StatusCode transmitAirspeed(Knots airspeed);
    StatusCode transmitAltitude(Feet altitude);
    StatusCode transmitAttitude(Degrees pitch, Degrees roll, Degrees heading);
    StatusCode transmitVerticalSpeed(FeetPerMinute vertical_speed);
    StatusCode transmitAngleOfAttack(Degrees aoa);
    StatusCode transmitAutopilotCommand(ARINC429Label command_type, double value);
    
    // Performance monitoring (DO-178C DAL B requirement)
    struct PerformanceMetrics {
        std::atomic<uint64_t> words_transmitted{0};
        std::atomic<uint64_t> words_received{0};
        std::atomic<uint64_t> parity_errors{0};
        std::atomic<uint64_t> timeout_errors{0};
        std::atomic<uint64_t> stale_data_warnings{0};
        std::atomic<uint64_t> timing_violations{0};
        std::atomic<int64_t> max_transport_latency_us{0};
        std::chrono::steady_clock::time_point last_reset;
        
        double getErrorRate() const;
        void reset();
    };
    
    const PerformanceMetrics& getPerformanceMetrics() const { return metrics_; }
    
    // Built-in test (BIT) functions
    StatusCode runBuiltInTest();
    StatusCode runLoopbackTest();
    virtual bool isHealthy() const;
    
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
    bool stopping_{false};
    uint64_t receive_session_{0};
    
    // Hardware interface (platform-specific)
    std::unique_ptr<class ARINC429Hardware> hardware_;
    
    // Threading
    std::thread rx_thread_;
    std::thread tx_thread_;
    std::thread monitor_thread_;
    
    // Synchronization
    mutable std::mutex rx_mutex_;
    mutable std::mutex tx_mutex_;
    mutable std::mutex handler_mutex_;
    std::condition_variable rx_cv_;
    std::condition_variable tx_cv_;
    std::condition_variable monitor_cv_;
    
    // Buffers
    std::queue<ARINC429Word> rx_buffer_;
    struct QueuedWord {
        ARINC429Word word;
        std::chrono::steady_clock::time_point enqueued_at;
    };
    std::queue<QueuedWord> tx_buffer_;
    
    // Label handlers
    std::unordered_map<uint8_t, ARINC429LabelHandler> label_handlers_;
    
    // Performance monitoring
    mutable PerformanceMetrics metrics_;
    std::atomic<bool> latest_tx_timing_compliant_{true};
    std::atomic<bool> latest_rx_timing_compliant_{true};
    std::atomic<bool> latest_rx_acquisition_valid_{true};
    std::atomic<std::chrono::steady_clock::time_point> critical_expiry_{
        std::chrono::steady_clock::time_point::max()};
    
    // Fault tracking
    mutable std::mutex fault_mutex_;
    std::vector<std::string> active_faults_;
    
    // Thread functions
    void receiveThreadFunction();
    void transmitThreadFunction();
    void monitorThreadFunction();
    StatusCode finishShutdown();
    
    // Internal methods
    void processReceivedWord(const ARINC429Word& word);
    bool validateWord(const ARINC429Word& word) const;
    void updatePerformanceMetrics(bool transmission_success, bool parity_error = false);
    void checkDataStaleness();
    
    // DO-178C compliance helpers
    void logComplianceEvent(const std::string& event) const;
    bool checkTimingConstraints() const;

public:
    // Utility methods for ARINC 429 encoding/decoding
    static uint32_t encodeFloatToARINC429(float value, float scale = 1.0f);
    static float decodeARINC429ToFloat(uint32_t data, float scale = 1.0f);
    static uint32_t encodeIntToARINC429(int32_t value);
    static int32_t decodeARINC429ToInt(uint32_t data);
};

// Factory function for creating ARINC 429 interfaces
std::unique_ptr<ARINC429Interface> createARINC429Interface(const ARINC429Interface::Config& config);

// Helper functions for common conversions
namespace arinc429_utils {
    inline constexpr float AIRSPEED_COUNTS_PER_KNOT = 8.0F;
    ARINC429Word encodeAirspeed(Knots airspeed);
    ARINC429Word encodeAltitude(Feet altitude);
    ARINC429Word encodeAttitude(Degrees angle, ARINC429Label label);
    ARINC429Word encodeVerticalSpeed(FeetPerMinute vs);
    ARINC429Word encodeAngleOfAttack(Degrees aoa);
    
    Knots decodeAirspeed(const ARINC429Word& word);
    Feet decodeAltitude(const ARINC429Word& word);
    Degrees decodeAttitude(const ARINC429Word& word);
    FeetPerMinute decodeVerticalSpeed(const ARINC429Word& word);
    Degrees decodeAngleOfAttack(const ARINC429Word& word);
    
    bool isLabelCritical(ARINC429Label label);
    std::chrono::milliseconds getRecommendedUpdateRate(ARINC429Label label);
}

} // namespace avionics
