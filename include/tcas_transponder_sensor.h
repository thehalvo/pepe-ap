/**
 * @file tcas_transponder_sensor.h
 * @brief TCAS Mode S Transponder Sensor Interface
 * 
 * Provides Mode S transponder sensor interface for TCAS traffic detection
 * and collision avoidance systems, following DO-178C DAL B compliance.
 * 
 * This module interfaces with Mode S transponder hardware, processes
 * transponder replies, and provides traffic data to the TCAS system.
 * 
 * @author Autopilot System
 * @version 1.0
 * @date 2024
 */

#pragma once

#include <memory>
#include <vector>
#include <chrono>
#include <string>
#include <atomic>
#include <mutex>
#include <map>

#include "sensor_interface.h"
#include "avionics_bus_manager.h"

namespace ap {

using avionics::AvionicsBusManager;
using avionics::ARINC429Label;
using avionics::ARINC429SSM;

/**
 * @brief Mode S Transponder Operating Modes
 */
enum class TransponderMode : uint8_t {
    STANDBY = 0,        ///< Transponder in standby mode
    ON = 1,             ///< Transponder on, Mode A/C replies
    ALTITUDE = 2,       ///< Transponder on with altitude reporting
    TEST = 3            ///< Transponder in test mode
};

/**
 * @brief Mode S Message Types
 */
enum class ModeS_MessageType : uint8_t {
    SHORT_AIR_TO_AIR = 0,       ///< Short air-to-air surveillance
    LONG_AIR_TO_AIR = 1,        ///< Long air-to-air surveillance
    GROUND_TO_AIR = 2,          ///< Ground-to-air surveillance
    EXTENDED_SQUITTER = 3       ///< Extended squitter (ADS-B)
};

/**
 * @brief Mode S Reply Structure
 * 
 * Contains decoded Mode S transponder reply data
 */
struct ModeS_Reply {
    uint32_t transponder_address;   ///< 24-bit transponder address
    ModeS_MessageType message_type; ///< Message type
    uint16_t altitude_code;         ///< Altitude code (if available)
    uint16_t squawk_code;          ///< Squawk code (if available)
    double range_nm;               ///< Measured range in nautical miles
    double bearing_deg;            ///< Measured bearing in degrees
    int16_t altitude_ft;           ///< Decoded altitude in feet
    std::chrono::steady_clock::time_point timestamp; ///< Reply timestamp
    uint8_t signal_strength;       ///< Signal strength (0-255)
    bool parity_valid;             ///< Parity check result
    std::vector<uint8_t> raw_data; ///< Raw message data
    
    ModeS_Reply() :
        transponder_address(0),
        message_type(ModeS_MessageType::SHORT_AIR_TO_AIR),
        altitude_code(0),
        squawk_code(0),
        range_nm(0.0),
        bearing_deg(0.0),
        altitude_ft(0),
        timestamp(std::chrono::steady_clock::now()),
        signal_strength(0),
        parity_valid(false) {}
};

/**
 * @brief TCAS Transponder Sensor Class
 * 
 * Implements Mode S transponder sensor interface for TCAS traffic detection.
 * Provides DO-178C DAL B compliant transponder data processing and validation.
 */
class TCASTransponderSensor : public Sensor {
public:
    /**
     * @brief Constructor
     * 
     * Initializes TCAS transponder sensor with avionics bus interface
     * 
     * @param bus_manager Shared pointer to avionics bus manager
     * @param transponder_address Own aircraft transponder address
     */
    TCASTransponderSensor(std::shared_ptr<AvionicsBusManager> bus_manager,
                          uint32_t transponder_address);
    
    /**
     * @brief Destructor
     */
    virtual ~TCASTransponderSensor();
    
    /**
     * @brief Initialize transponder sensor
     * 
     * Performs sensor initialization including hardware setup and self-test
     * 
     * @return StatusCode indicating success or failure
     */
    virtual StatusCode initialize() override;
    
    /**
     * @brief Read transponder data
     * 
     * Reads and processes Mode S transponder replies
     * 
     * @return StatusCode indicating read result
     */
    virtual StatusCode read() override;
    
    /**
     * @brief Check sensor validity
     * 
     * @return True if sensor is valid and operational
     */
    virtual bool isValid() const override;
    
    /**
     * @brief Get sensor name
     * 
     * @return Sensor name string
     */
    virtual std::string getName() const override;
    
    /**
     * @brief Get last update time
     * 
     * @return Time of last successful data update
     */
    virtual std::chrono::steady_clock::time_point getLastUpdateTime() const override;
    
    /**
     * @brief Set transponder mode
     * 
     * Configures transponder operating mode
     * 
     * @param mode Transponder mode to set
     * @return StatusCode indicating success or failure
     */
    virtual StatusCode setTransponderMode(TransponderMode mode);
    
    /**
     * @brief Get transponder mode
     * 
     * @return Current transponder mode
     */
    virtual TransponderMode getTransponderMode() const;
    
    /**
     * @brief Get recent Mode S replies
     * 
     * Returns list of recent Mode S replies received
     * 
     * @return Vector of Mode S replies
     */
    virtual std::vector<ModeS_Reply> getRecentReplies() const;
    
    /**
     * @brief Set own aircraft parameters
     * 
     * Configures own aircraft transponder parameters
     * 
     * @param altitude_ft Current altitude in feet
     * @param squawk_code Squawk code
     * @return StatusCode indicating success or failure
     */
    virtual StatusCode setOwnAircraftParameters(int16_t altitude_ft, uint16_t squawk_code);
    
    /**
     * @brief Transmit Mode S interrogation
     * 
     * Sends Mode S interrogation to detect nearby aircraft
     * 
     * @param interrogation_type Type of interrogation
     * @return StatusCode indicating transmission result
     */
    virtual StatusCode transmitInterrogation(uint8_t interrogation_type);
    
    /**
     * @brief Get transponder health metrics
     * 
     * Returns current health and performance metrics
     * 
     * @return Map of health metrics
     */
    virtual std::map<std::string, double> getHealthMetrics() const;
    
    /**
     * @brief Perform built-in test
     * 
     * Executes transponder self-test procedures
     * 
     * @return StatusCode indicating test results
     */
    virtual StatusCode performBuiltInTest();

protected:
    /**
     * @brief Process Mode S reply
     * 
     * Processes incoming Mode S transponder reply
     * 
     * @param raw_data Raw reply data
     * @return Processed Mode S reply
     */
    virtual ModeS_Reply processModeS_Reply(const std::vector<uint8_t>& raw_data);
    
    /**
     * @brief Validate Mode S reply
     * 
     * Validates Mode S reply data for consistency and accuracy
     * 
     * @param reply Mode S reply to validate
     * @return True if reply is valid, false otherwise
     */
    virtual bool validateModeS_Reply(const ModeS_Reply& reply) const;
    
    /**
     * @brief Decode altitude
     * 
     * Decodes altitude from Mode S altitude code
     * 
     * @param altitude_code Raw altitude code
     * @return Decoded altitude in feet
     */
    virtual int16_t decodeAltitude(uint16_t altitude_code) const;
    
    /**
     * @brief Calculate range and bearing
     * 
     * Calculates range and bearing from transponder timing and antenna data
     * 
     * @param reply_time Reply timestamp
     * @param antenna_data Antenna direction data
     * @return Pair of range (nm) and bearing (deg)
     */
    virtual std::pair<double, double> calculateRangeAndBearing(
        std::chrono::steady_clock::time_point reply_time,
        const std::vector<uint8_t>& antenna_data) const;
    
    /**
     * @brief Check parity
     * 
     * Validates Mode S message parity
     * 
     * @param data Message data
     * @return True if parity is valid, false otherwise
     */
    virtual bool checkParity(const std::vector<uint8_t>& data) const;
    
    /**
     * @brief Update health metrics
     * 
     * Updates transponder health and performance metrics
     */
    virtual void updateHealthMetrics();
    
    /**
     * @brief Process ARINC 429 data
     * 
     * Processes ARINC 429 bus data for transponder interface
     * 
     * @param label ARINC 429 label
     * @param data Data word
     * @param ssm Source/Sign/Status Matrix
     * @return StatusCode indicating processing result
     */
    virtual StatusCode processARINC429Data(ARINC429Label label, 
                                          uint32_t data, 
                                          ARINC429SSM ssm);

private:
    // System components
    std::shared_ptr<AvionicsBusManager> bus_manager_;
    uint32_t own_transponder_address_;
    
    // Transponder state
    std::atomic<TransponderMode> transponder_mode_;
    std::atomic<bool> sensor_valid_;
    std::atomic<int16_t> own_altitude_ft_;
    std::atomic<uint16_t> own_squawk_code_;
    
    // Reply data
    mutable std::mutex reply_mutex_;
    std::vector<ModeS_Reply> recent_replies_;
    std::chrono::steady_clock::time_point last_update_time_;
    
    // Health metrics
    mutable std::mutex metrics_mutex_;
    std::map<std::string, double> health_metrics_;
    
    // Performance counters
    std::atomic<uint64_t> total_replies_received_;
    std::atomic<uint64_t> valid_replies_received_;
    std::atomic<uint64_t> parity_errors_;
    std::atomic<uint64_t> interrogations_sent_;
    
    // Timing constraints
    static constexpr std::chrono::milliseconds REPLY_TIMEOUT{1000}; // 1 second timeout
    static constexpr std::chrono::milliseconds MAX_REPLY_AGE{5000}; // 5 second max age
    static constexpr size_t MAX_REPLY_BUFFER_SIZE = 100; // Maximum replies to buffer
    
    // Mode S message parameters
    static constexpr uint8_t MODES_SHORT_MESSAGE_LENGTH = 7;  // 56 bits
    static constexpr uint8_t MODES_LONG_MESSAGE_LENGTH = 14;  // 112 bits
    static constexpr uint32_t MODES_PARITY_POLYNOMIAL = 0xFFF409; // CRC-24 polynomial
    
    // ARINC 429 labels for transponder interface
    static constexpr ARINC429Label TRANSPONDER_MODE_LABEL = ARINC429Label(0270);
    static constexpr ARINC429Label TRANSPONDER_REPLY_LABEL = ARINC429Label(0271);
    static constexpr ARINC429Label TRANSPONDER_INTERROGATION_LABEL = ARINC429Label(0272);
    static constexpr ARINC429Label TRANSPONDER_STATUS_LABEL = ARINC429Label(0273);
    
    /**
     * @brief Cleanup old replies
     * 
     * Removes old Mode S replies from buffer
     */
    void cleanupOldReplies();
    
    /**
     * @brief Initialize ARINC 429 handlers
     * 
     * Sets up ARINC 429 message handlers for transponder interface
     * 
     * @return StatusCode indicating initialization result
     */
    StatusCode initializeARINC429Handlers();
    
    /**
     * @brief Extract transponder address
     * 
     * Extracts 24-bit transponder address from Mode S message
     * 
     * @param data Message data
     * @return Transponder address
     */
    uint32_t extractTransponderAddress(const std::vector<uint8_t>& data) const;
    
    /**
     * @brief Extract message type
     * 
     * Extracts message type from Mode S message
     * 
     * @param data Message data
     * @return Message type
     */
    ModeS_MessageType extractMessageType(const std::vector<uint8_t>& data) const;
    
    /**
     * @brief Extract altitude code
     * 
     * Extracts altitude code from Mode S message
     * 
     * @param data Message data
     * @return Altitude code
     */
    uint16_t extractAltitudeCode(const std::vector<uint8_t>& data) const;
    
    /**
     * @brief Extract squawk code
     * 
     * Extracts squawk code from Mode S message
     * 
     * @param data Message data
     * @return Squawk code
     */
    uint16_t extractSquawkCode(const std::vector<uint8_t>& data) const;
};

} // namespace ap