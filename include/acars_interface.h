/*
 * ACARS (Aircraft Communications Addressing and Reporting System) Interface
 * 
 * DO-178C DAL B compliant interface for ACARS datalink communications
 * providing automated message exchange between aircraft and ground stations.
 * 
 * @file acars_interface.h
 * @date 2025-08-30
 * @version 1.0
 */

#pragma once

#include <memory>
#include <vector>
#include <string>
#include <chrono>
#include <functional>
#include <queue>
#include <map>
#include <optional>

#include "avionics_types.h"
#include "sensor_interface.h"

namespace autopilot {
namespace datalink {

using ap::Position;
using ap::Feet;
using ap::Knots;
using ap::Degrees;
using ap::StatusCode;

enum class ACARSSensorType : uint8_t {
    DATALINK = 0
};

struct ACARSHealthStatus {
    bool operational;
    double health_percentage;
    std::string status_message;
};

/**
 * @brief ACARS message types
 */
enum class ACARSMessageType : uint8_t {
    // Operational messages
    OOOI = 0x01,           // Out, Off, On, In times
    POSITION_REPORT = 0x02,
    WEATHER_REQUEST = 0x03,
    WEATHER_REPORT = 0x04,
    ENGINE_DATA = 0x05,
    FUEL_REPORT = 0x06,
    MAINTENANCE_DATA = 0x07,
    
    // ATC messages
    DEPARTURE_CLEARANCE = 0x10,
    OCEANIC_CLEARANCE = 0x11,
    ROUTE_REQUEST = 0x12,
    ALTITUDE_REQUEST = 0x13,
    SPEED_REQUEST = 0x14,
    
    // Company messages
    LOAD_SHEET = 0x20,
    FLIGHT_PLAN = 0x21,
    CREW_REPORT = 0x22,
    DELAY_REPORT = 0x23,
    
    // Emergency
    EMERGENCY_REPORT = 0x30,
    
    // System
    FREE_TEXT = 0x40,
    ACKNOWLEDGMENT = 0x41,
    REJECT = 0x42,
    TEST = 0x43
};

/**
 * @brief ACARS message priority levels
 */
enum class ACARSPriority : uint8_t {
    EMERGENCY = 0,
    HIGH = 1,
    NORMAL = 2,
    LOW = 3
};

/**
 * @brief ACARS link status
 */
enum class ACARSLinkStatus : uint8_t {
    DISCONNECTED = 0,
    CONNECTING = 1,
    CONNECTED = 2,
    TRANSMITTING = 3,
    RECEIVING = 4,
    ERROR = 5
};

/**
 * @brief ACARS transmission mode
 */
enum class ACARSMode : uint8_t {
    VHF = 0,      // VHF radio
    HF = 1,       // HF radio
    SATCOM = 2,   // Satellite communication
    AUTO = 3      // Automatic selection
};

/**
 * @brief ACARS message structure
 */
struct ACARSMessage {
    std::string message_id;
    ACARSMessageType type;
    ACARSPriority priority;
    std::string flight_id;
    std::string registration;
    std::string destination_address;
    std::string originator_address;
    std::chrono::system_clock::time_point timestamp;
    std::string content;
    std::vector<uint8_t> raw_data;
    bool requires_acknowledgment;
    uint8_t transmission_attempts;
    ACARSMode transmission_mode;
    
    ACARSMessage() : type(ACARSMessageType::FREE_TEXT),
                     priority(ACARSPriority::NORMAL),
                     requires_acknowledgment(true),
                     transmission_attempts(0),
                     transmission_mode(ACARSMode::AUTO) {}
};

/**
 * @brief ACARS downlink parameters
 */
struct ACARSDownlinkParams {
    // Aircraft data
    Position current_position;
    Feet altitude;
    Knots groundspeed;
    Degrees heading;
    
    // Engine data
    std::vector<double> engine_n1;
    std::vector<double> engine_n2;
    std::vector<double> engine_egt;
    std::vector<double> engine_fuel_flow;
    
    // Fuel data
    double total_fuel_remaining;
    double fuel_used;
    
    // Environmental
    double outside_air_temp;
    double total_air_temp;
    Knots wind_speed;
    Degrees wind_direction;
    
    // System status
    std::map<std::string, bool> system_status;
};

/**
 * @brief ACARS configuration
 */
struct ACARSConfiguration {
    // Communication parameters
    std::chrono::seconds message_timeout{30};
    uint8_t max_retransmissions{3};
    std::chrono::seconds position_report_interval{300}; // 5 minutes
    std::chrono::seconds engine_report_interval{600};   // 10 minutes
    
    // Ground station addresses
    std::string company_address;
    std::string atc_address;
    std::string maintenance_address;
    
    // Aircraft identification
    std::string aircraft_registration;
    std::string airline_code;
    std::string flight_number;
    
    // Link preferences
    ACARSMode preferred_mode{ACARSMode::AUTO};
    bool enable_automatic_reports{true};
    bool enable_position_reports{true};
    bool enable_engine_reports{true};
    
    // DO-178C compliance
    bool enable_message_validation{true};
    bool enable_redundancy_checking{true};
    std::chrono::milliseconds watchdog_timeout{5000};
};

/**
 * @brief ACARS status information
 */
struct ACARSStatus {
    ACARSLinkStatus link_status;
    ACARSMode active_mode;
    uint32_t messages_sent;
    uint32_t messages_received;
    uint32_t messages_failed;
    uint32_t messages_pending;
    std::chrono::system_clock::time_point last_successful_transmission;
    std::chrono::system_clock::time_point last_successful_reception;
    double link_quality; // 0.0 to 1.0
    std::string current_ground_station;
};

/**
 * @brief ACARS Interface
 * 
 * Main interface for ACARS datalink communications with
 * DO-178C DAL B compliance.
 */
class ACARSInterface {
public:
    virtual ~ACARSInterface() = default;
    
    /**
     * @brief Initialize ACARS system
     * 
     * @param config ACARS configuration
     * @return StatusCode indicating initialization result
     */
    virtual StatusCode initialize(const ACARSConfiguration& config) = 0;
    
    /**
     * @brief Send ACARS message
     * 
     * @param message Message to send
     * @return StatusCode indicating send result
     */
    virtual StatusCode sendMessage(const ACARSMessage& message) = 0;
    
    /**
     * @brief Receive pending messages
     * 
     * @param messages Vector to receive messages
     * @param max_messages Maximum messages to retrieve
     * @return StatusCode indicating receive result
     */
    virtual StatusCode receiveMessages(
        std::vector<ACARSMessage>& messages,
        size_t max_messages = 10
    ) = 0;
    
    /**
     * @brief Update downlink parameters
     * 
     * @param params Current aircraft parameters
     * @return StatusCode indicating update result
     */
    virtual StatusCode updateDownlinkParams(const ACARSDownlinkParams& params) = 0;
    
    /**
     * @brief Get ACARS status
     * 
     * @param status Status structure to populate
     * @return StatusCode indicating retrieval result
     */
    virtual StatusCode getStatus(ACARSStatus& status) const = 0;
    
    /**
     * @brief Set message receive callback
     * 
     * @param callback Function called when message received
     * @return StatusCode indicating callback registration
     */
    virtual StatusCode setMessageCallback(
        std::function<void(const ACARSMessage&)> callback
    ) = 0;
    
    /**
     * @brief Request specific report
     * 
     * @param type Type of report to generate
     * @return StatusCode indicating request result
     */
    virtual StatusCode requestReport(ACARSMessageType type) = 0;
    
    /**
     * @brief Set communication mode
     * 
     * @param mode Desired communication mode
     * @return StatusCode indicating mode change result
     */
    virtual StatusCode setMode(ACARSMode mode) = 0;
    
    /**
     * @brief Clear message queue
     * 
     * @param priority_threshold Clear messages below this priority
     * @return StatusCode indicating clear result
     */
    virtual StatusCode clearMessageQueue(
        ACARSPriority priority_threshold = ACARSPriority::LOW
    ) = 0;
    
    /**
     * @brief Enable/disable automatic reporting
     * 
     * @param enable true to enable, false to disable
     * @return StatusCode indicating configuration result
     */
    virtual StatusCode setAutomaticReporting(bool enable) = 0;
    
    virtual StatusCode performSelfTest() = 0;
    virtual StatusCode getHealthStatus(ACARSHealthStatus& status) const = 0;
    virtual ACARSSensorType getSensorType() const {
        return ACARSSensorType::DATALINK;
    }
};

/**
 * @brief ACARS message builder
 * 
 * Helper class for constructing ACARS messages
 */
class ACARSMessageBuilder {
public:
    ACARSMessageBuilder() = default;
    
    ACARSMessageBuilder& setType(ACARSMessageType type);
    ACARSMessageBuilder& setPriority(ACARSPriority priority);
    ACARSMessageBuilder& setFlightId(const std::string& flight_id);
    ACARSMessageBuilder& setRegistration(const std::string& registration);
    ACARSMessageBuilder& setDestination(const std::string& address);
    ACARSMessageBuilder& setContent(const std::string& content);
    ACARSMessageBuilder& addParameter(const std::string& key, const std::string& value);
    ACARSMessageBuilder& requireAcknowledgment(bool require);
    
    ACARSMessage build() const;
    
private:
    ACARSMessage message_;
    std::map<std::string, std::string> parameters_;
};

/**
 * @brief ACARS message parser
 * 
 * Helper class for parsing ACARS messages
 */
class ACARSMessageParser {
public:
    static StatusCode parse(
        const std::vector<uint8_t>& raw_data,
        ACARSMessage& message
    );
    
    static StatusCode parseContent(
        const ACARSMessage& message,
        std::map<std::string, std::string>& parameters
    );
    
    static bool validateMessage(const ACARSMessage& message);
    
    static std::string formatMessage(const ACARSMessage& message);
};

/**
 * @brief ACARS report generator
 * 
 * Generates standard ACARS reports
 */
class ACARSReportGenerator {
public:
    static ACARSMessage generatePositionReport(
        const ACARSDownlinkParams& params,
        const std::string& flight_id
    );
    
    static ACARSMessage generateEngineReport(
        const ACARSDownlinkParams& params,
        const std::string& flight_id
    );
    
    static ACARSMessage generateFuelReport(
        const ACARSDownlinkParams& params,
        const std::string& flight_id
    );
    
    static ACARSMessage generateOOOIReport(
        const std::string& event, // "OUT", "OFF", "ON", "IN"
        const std::chrono::system_clock::time_point& time,
        const std::string& flight_id
    );
    
    static ACARSMessage generateMaintenanceReport(
        const std::map<std::string, std::string>& fault_codes,
        const std::string& flight_id
    );
};

/**
 * @brief ACARS factory
 */
class ACARSFactory {
public:
    /**
     * @brief Create ACARS interface instance
     * 
     * @param interface_type Type of interface (e.g., "ARINC", "CUSTOM")
     * @return Unique pointer to ACARS interface
     */
    static std::unique_ptr<ACARSInterface> createInterface(
        const std::string& interface_type
    );
    
    /**
     * @brief Create message builder
     * 
     * @return Message builder instance
     */
    static ACARSMessageBuilder createMessageBuilder();
};

} // namespace datalink
} // namespace autopilot