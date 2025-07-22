#ifndef FLIGHT_DATA_RECORDER_INTERFACE_H
#define FLIGHT_DATA_RECORDER_INTERFACE_H

#include "ap_types.h"
#include "error_management.h"
#include "arinc_429_interface.h"
#include "arinc_629_interface.h"
#include <chrono>
#include <memory>
#include <string>
#include <vector>
#include <array>
#include <mutex>
#include <functional>
#include <queue>

namespace ap {

/**
 * @brief FDR parameter types per ARINC 767
 */
enum class FDRParameterType {
    MANDATORY,      // Required by regulations (e.g., altitude, airspeed)
    SUPPLEMENTAL,   // Additional parameters for investigation
    ENHANCED,       // Enhanced parameters for advanced analysis
    CERTIFICATION   // Parameters required for DO-178C certification
};

/**
 * @brief FDR recording rate requirements
 */
enum class FDRRecordingRate {
    RATE_64HZ,      // High-rate parameters (attitude, control positions)
    RATE_16HZ,      // Medium-rate parameters (speeds, accelerations)
    RATE_4HZ,       // Standard rate parameters (navigation data)
    RATE_1HZ,       // Low-rate parameters (configuration, status)
    RATE_0_5HZ      // Very low rate (system status)
};

/**
 * @brief FDR parameter definition
 */
struct FDRParameter {
    uint16_t parameter_id;           // Unique parameter identifier
    std::string name;                // Parameter name
    std::string units;               // Engineering units
    FDRParameterType type;           // Parameter type
    FDRRecordingRate recording_rate; // Required recording rate
    float min_value;                 // Minimum valid value
    float max_value;                 // Maximum valid value
    float resolution;                // Measurement resolution
    uint8_t bits;                    // Number of bits for encoding
    bool signed_value;               // Whether value is signed
    
    // DO-178C certification metadata
    std::string requirement_id;      // Traceability to requirement
    std::string verification_method; // How parameter is verified
    bool safety_critical;            // Whether parameter is safety-critical
};

/**
 * @brief FDR frame structure per ARINC 767
 */
struct FDRFrame {
    static constexpr size_t FRAME_SIZE = 1024; // 1024 words per frame
    static constexpr size_t SUBFRAME_SIZE = 64; // 64 words per subframe
    static constexpr size_t NUM_SUBFRAMES = 16; // 16 subframes per frame
    
    uint32_t frame_counter;          // Frame sequence number
    TimePoint timestamp;             // Frame timestamp
    std::array<uint32_t, FRAME_SIZE> data; // Frame data
    bool sync_word_valid;            // Sync word validation status
    uint32_t checksum;               // Frame checksum
    
    FDRFrame() : frame_counter(0), sync_word_valid(false), checksum(0) {
        data.fill(0);
    }
};

/**
 * @brief FDR certification data packet
 */
struct FDRCertificationData {
    std::string test_id;             // Test identifier
    std::string test_phase;          // Test phase (ground, flight, HIL)
    TimePoint start_time;            // Test start time
    TimePoint end_time;              // Test end time
    std::vector<std::string> test_conditions; // Test conditions
    std::vector<std::string> pass_criteria;   // Pass/fail criteria
    std::map<std::string, double> results;    // Test results
    bool test_passed;                // Overall test status
    std::string certification_level; // DO-178C DAL level
    std::string approver;            // Test approver
};

/**
 * @brief FDR interface configuration
 */
struct FDRInterfaceConfig {
    // Recording configuration
    bool enable_mandatory_params = true;     // Record mandatory parameters
    bool enable_supplemental_params = true;  // Record supplemental parameters
    bool enable_certification_data = true;   // Record certification data
    
    // Interface configuration
    std::string fdr_bus_type = "ARINC_629"; // Bus type (ARINC_429 or ARINC_629)
    std::chrono::milliseconds frame_period{1000}; // Frame transmission period
    
    // Performance requirements
    std::chrono::microseconds max_latency{10000}; // Max latency (10ms)
    double max_data_loss_rate = 0.0001;    // Max acceptable data loss (0.01%)
    
    // Certification requirements
    bool enable_do178c_compliance = true;   // Enable DO-178C compliance features
    bool enable_performance_monitoring = true; // Monitor interface performance
    bool enable_fault_detection = true;     // Enable fault detection
};

/**
 * @brief Flight Data Recorder interface
 * 
 * Provides interface to aircraft Flight Data Recorder for storing
 * critical flight parameters and certification data per ARINC 767
 * and DO-178C requirements.
 * 
 * DAL: A (catastrophic failure condition)
 */
class FlightDataRecorderInterface {
public:
    virtual ~FlightDataRecorderInterface() = default;
    
    /**
     * @brief Initialize the FDR interface
     * @param config Configuration parameters
     * @return Status code indicating success or failure
     */
    virtual StatusCode initialize(const FDRInterfaceConfig& config) = 0;
    
    /**
     * @brief Shutdown the interface
     * @return Status code indicating success or failure
     */
    virtual StatusCode shutdown() = 0;
    
    /**
     * @brief Register a parameter for recording
     * @param parameter Parameter definition
     * @return Status code indicating success or failure
     */
    virtual StatusCode registerParameter(const FDRParameter& parameter) = 0;
    
    /**
     * @brief Record a parameter value
     * @param parameter_id Parameter identifier
     * @param value Parameter value
     * @param timestamp Optional timestamp (uses current time if not provided)
     * @return Status code indicating success or failure
     */
    virtual StatusCode recordParameter(uint16_t parameter_id, 
                                     double value,
                                     const TimePoint& timestamp = TimePoint()) = 0;
    
    /**
     * @brief Record multiple parameters atomically
     * @param values Map of parameter ID to value
     * @param timestamp Timestamp for all parameters
     * @return Status code indicating success or failure
     */
    virtual StatusCode recordParameters(const std::map<uint16_t, double>& values,
                                      const TimePoint& timestamp = TimePoint()) = 0;
    
    /**
     * @brief Record certification test data
     * @param cert_data Certification data packet
     * @return Status code indicating success or failure
     */
    virtual StatusCode recordCertificationData(const FDRCertificationData& cert_data) = 0;
    
    /**
     * @brief Record an event or anomaly
     * @param event_type Event type identifier
     * @param description Event description
     * @param severity Event severity (1-5)
     * @param metadata Additional metadata
     * @return Status code indicating success or failure
     */
    virtual StatusCode recordEvent(const std::string& event_type,
                                 const std::string& description,
                                 uint8_t severity,
                                 const std::map<std::string, std::string>& metadata = {}) = 0;
    
    /**
     * @brief Transmit current frame to FDR
     * @return Status code indicating success or failure
     */
    virtual StatusCode transmitFrame() = 0;
    
    /**
     * @brief Get current frame fill status
     * @return Percentage of frame filled (0.0 to 1.0)
     */
    virtual double getFrameFillStatus() const = 0;
    
    /**
     * @brief Perform built-in test
     * @return Status code indicating success or failure
     */
    virtual StatusCode performBuiltInTest() = 0;
    
    /**
     * @brief Check if interface is healthy
     * @return true if operating normally, false if faults detected
     */
    virtual bool isHealthy() const = 0;
    
    /**
     * @brief Get performance metrics
     */
    struct PerformanceMetrics {
        uint64_t frames_transmitted = 0;
        uint64_t parameters_recorded = 0;
        uint64_t events_recorded = 0;
        uint64_t transmission_errors = 0;
        uint64_t data_overruns = 0;
        double average_latency_us = 0.0;
        double max_latency_us = 0.0;
        double data_loss_rate = 0.0;
        bool timing_compliant = true;
        bool do178c_compliant = true;
    };
    virtual PerformanceMetrics getPerformanceMetrics() const = 0;
    
    /**
     * @brief Generate DO-178C compliance report
     * @param filepath Path to save report
     * @return Status code indicating success or failure
     */
    virtual StatusCode generateComplianceReport(const std::string& filepath) const = 0;
};

/**
 * @brief Standard implementation of FDR interface
 * 
 * Implements ARINC 767 compliant Flight Data Recorder interface
 * with DO-178C certification support.
 * 
 * DAL: A (catastrophic failure condition)
 */
class StandardFlightDataRecorderInterface : public FlightDataRecorderInterface {
public:
    StandardFlightDataRecorderInterface();
    ~StandardFlightDataRecorderInterface() override;
    
    StatusCode initialize(const FDRInterfaceConfig& config) override;
    StatusCode shutdown() override;
    
    StatusCode registerParameter(const FDRParameter& parameter) override;
    StatusCode recordParameter(uint16_t parameter_id, 
                             double value,
                             const TimePoint& timestamp = TimePoint()) override;
    StatusCode recordParameters(const std::map<uint16_t, double>& values,
                              const TimePoint& timestamp = TimePoint()) override;
    
    StatusCode recordCertificationData(const FDRCertificationData& cert_data) override;
    StatusCode recordEvent(const std::string& event_type,
                         const std::string& description,
                         uint8_t severity,
                         const std::map<std::string, std::string>& metadata = {}) override;
    
    StatusCode transmitFrame() override;
    double getFrameFillStatus() const override;
    
    StatusCode performBuiltInTest() override;
    bool isHealthy() const override;
    PerformanceMetrics getPerformanceMetrics() const override;
    StatusCode generateComplianceReport(const std::string& filepath) const override;

private:
    /**
     * @brief Encode parameter value for FDR frame
     * @param parameter Parameter definition
     * @param value Parameter value
     * @param encoded Encoded value output
     * @return Status code indicating success or failure
     */
    StatusCode encodeParameter(const FDRParameter& parameter, 
                             double value, 
                             uint32_t& encoded) const;
    
    /**
     * @brief Build FDR frame from recorded data
     * @return Status code indicating success or failure
     */
    StatusCode buildFrame();
    
    /**
     * @brief Calculate frame checksum
     * @param frame Frame to calculate checksum for
     * @return Calculated checksum
     */
    uint32_t calculateChecksum(const FDRFrame& frame) const;
    
    /**
     * @brief Validate frame integrity
     * @param frame Frame to validate
     * @return true if frame is valid
     */
    bool validateFrame(const FDRFrame& frame) const;
    
    /**
     * @brief Monitor recording performance
     */
    void monitorPerformance();
    
    /**
     * @brief Check DO-178C compliance
     * @return true if compliant
     */
    bool checkDO178CCompliance() const;
    
    /**
     * @brief Record autopilot-specific parameters
     */
    void recordAutopilotParameters();
    
    FDRInterfaceConfig config_;
    
    // Bus interfaces
    std::unique_ptr<avionics::ARINC429Interface> arinc429_;
    std::unique_ptr<avionics::ARINC629Interface> arinc629_;
    
    // Parameter management
    mutable std::mutex params_mutex_;
    std::map<uint16_t, FDRParameter> registered_params_;
    std::map<uint16_t, std::pair<double, TimePoint>> current_values_;
    
    // Frame management
    mutable std::mutex frame_mutex_;
    FDRFrame current_frame_;
    uint32_t frame_counter_;
    size_t current_subframe_;
    size_t current_word_;
    std::queue<FDRFrame> frame_queue_;
    
    // Event recording
    mutable std::mutex event_mutex_;
    std::queue<std::pair<TimePoint, std::string>> event_queue_;
    
    // Certification data
    mutable std::mutex cert_mutex_;
    std::vector<FDRCertificationData> certification_data_;
    
    // Performance tracking
    mutable std::mutex metrics_mutex_;
    PerformanceMetrics metrics_;
    std::chrono::steady_clock::time_point last_performance_check_;
    
    // State
    std::atomic<bool> initialized_{false};
    std::atomic<bool> healthy_{true};
    std::atomic<bool> recording_{false};
    
    // Timing
    std::chrono::steady_clock::time_point last_frame_time_;
    std::chrono::steady_clock::time_point initialization_time_;
};

/**
 * @brief Factory function to create FDR interface
 * @return Unique pointer to interface instance
 */
std::unique_ptr<FlightDataRecorderInterface> createFlightDataRecorderInterface();

/**
 * @brief Standard FDR parameter definitions for autopilot system
 */
namespace FDRStandardParameters {
    // Mandatory parameters per regulations
    extern const FDRParameter ALTITUDE;
    extern const FDRParameter AIRSPEED;
    extern const FDRParameter HEADING;
    extern const FDRParameter PITCH_ATTITUDE;
    extern const FDRParameter ROLL_ATTITUDE;
    extern const FDRParameter VERTICAL_ACCELERATION;
    extern const FDRParameter LONGITUDINAL_ACCELERATION;
    extern const FDRParameter LATERAL_ACCELERATION;
    extern const FDRParameter ANGLE_OF_ATTACK;
    extern const FDRParameter AUTOPILOT_ENGAGED;
    extern const FDRParameter CONTROL_COLUMN_POSITION;
    extern const FDRParameter CONTROL_WHEEL_POSITION;
    extern const FDRParameter RUDDER_PEDAL_POSITION;
    
    // Autopilot-specific parameters
    extern const FDRParameter AP_MODE;
    extern const FDRParameter AP_COMMAND_PITCH;
    extern const FDRParameter AP_COMMAND_ROLL;
    extern const FDRParameter AP_SELECTED_ALTITUDE;
    extern const FDRParameter AP_SELECTED_HEADING;
    extern const FDRParameter AP_SELECTED_SPEED;
    extern const FDRParameter FCC_STATUS;
    extern const FDRParameter ENVELOPE_PROTECTION_ACTIVE;
    extern const FDRParameter STALL_WARNING_ACTIVE;
    
    // Certification parameters
    extern const FDRParameter TIMING_MARGIN;
    extern const FDRParameter CPU_UTILIZATION;
    extern const FDRParameter MEMORY_UTILIZATION;
    extern const FDRParameter BUS_UTILIZATION;
    extern const FDRParameter FAULT_COUNT;
}

} // namespace ap

#endif // FLIGHT_DATA_RECORDER_INTERFACE_H