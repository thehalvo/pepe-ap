/*
 * CPDLC (Controller-Pilot Data Link Communications) Interface
 * 
 * DO-178C DAL B compliant interface for CPDLC datalink communications
 * providing digital ATC clearance exchange and reduced voice communication.
 * 
 * @file cpdlc_interface.h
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

#include "avionics_bus_manager.h"
#include "sensor_interface.h"
#include "certification.h"
#include "ap_types.h"

namespace autopilot {
namespace datalink {

using ap::Feet;
using ap::Degrees;
using ap::Knots;
using ap::StatusCode;
using ap::SensorInterface;
using ap::AircraftState;
using avionics::AvionicsBusManager;
using avionics::AutopilotCommands;

struct CPDLCPosition {
    double latitude{0.0};
    double longitude{0.0};
    double altitude_ft{0.0};
};

enum class HealthLevel : uint8_t {
    HEALTHY = 0,
    DEGRADED = 1,
    FAILED = 2
};

enum class SensorType : uint8_t {
    CPDLC_DATALINK = 100,
    DATALINK = 100
};

struct HealthStatus {
    bool is_healthy{true};
    uint32_t status_flags{0};
    SensorType sensor_type{SensorType::CPDLC_DATALINK};
    std::chrono::steady_clock::time_point last_update{std::chrono::steady_clock::now()};
};

using AutopilotCommand = AutopilotCommands;

/**
 * @brief CPDLC message types
 */
enum class CPDLCMessageType : uint8_t {
    // Uplink messages (ATC to aircraft)
    ALTITUDE_ASSIGNMENT = 0x01,
    HEADING_ASSIGNMENT = 0x02,
    SPEED_ASSIGNMENT = 0x03,
    ROUTE_CLEARANCE = 0x04,
    DIRECT_TO_CLEARANCE = 0x05,
    CLIMB_INSTRUCTION = 0x06,
    DESCEND_INSTRUCTION = 0x07,
    CONTACT_INSTRUCTION = 0x08,
    FREQUENCY_CHANGE = 0x09,
    SQUAWK_ASSIGNMENT = 0x0A,
    POSITION_REPORT_REQUEST = 0x0B,
    
    // Downlink messages (aircraft to ATC)
    ALTITUDE_REQUEST = 0x20,
    HEADING_REQUEST = 0x21,
    SPEED_REQUEST = 0x22,
    ROUTE_REQUEST = 0x23,
    DIRECT_TO_REQUEST = 0x24,
    CLIMB_REQUEST = 0x25,
    DESCEND_REQUEST = 0x26,
    POSITION_REPORT = 0x27,
    DEVIATION_REQUEST = 0x28,
    
    // System messages
    LOGON_REQUEST = 0x30,
    LOGON_RESPONSE = 0x31,
    CONNECTION_CONFIRM = 0x32,
    HANDOVER_REQUEST = 0x33,
    HANDOVER_COMPLETE = 0x34,
    
    // Response messages
    WILCO = 0x40,
    UNABLE = 0x41,
    STANDBY = 0x42,
    ROGER = 0x43,
    AFFIRM = 0x44,
    NEGATIVE = 0x45,
    
    // Emergency
    EMERGENCY_DECLARATION = 0x50,
    URGENCY_DECLARATION = 0x51,
    
    // Free text
    FREE_TEXT = 0x60
};

/**
 * @brief CPDLC message urgency levels
 */
enum class CPDLCUrgency : uint8_t {
    DISTRESS = 0,    // Highest priority
    URGENT = 1,
    HIGH = 2,
    MEDIUM = 3,
    LOW = 4          // Lowest priority
};

/**
 * @brief CPDLC connection status
 */
enum class CPDLCConnectionStatus : uint8_t {
    NOT_LOGGED_ON = 0,
    LOGGING_ON = 1,
    LOGGED_ON = 2,
    ACTIVE = 3,
    HANDOVER_IN_PROGRESS = 4,
    TERMINATED = 5,
    ERROR = 6
};

/**
 * @brief CPDLC clearance structure
 */
struct CPDLCClearance {
    std::optional<Feet> assigned_altitude;
    std::optional<Degrees> assigned_heading;
    std::optional<Knots> assigned_speed;
    std::optional<double> assigned_mach;
    std::optional<std::string> route_clearance;
    std::optional<std::string> direct_to_waypoint;
    std::optional<std::string> contact_frequency;
    std::optional<uint16_t> squawk_code;
    std::chrono::system_clock::time_point clearance_time;
    std::chrono::seconds compliance_time;
    bool requires_readback;
    
    CPDLCClearance() : requires_readback(true),
                      compliance_time(0) {}
};

/**
 * @brief CPDLC message structure
 */
struct CPDLCMessage {
    uint32_t message_id;
    uint32_t reference_id; // For responses
    CPDLCMessageType type;
    CPDLCUrgency urgency;
    std::string atc_center;
    std::string aircraft_id;
    std::chrono::system_clock::time_point timestamp;
    CPDLCClearance clearance;
    std::string free_text;
    bool requires_response;
    std::chrono::seconds response_timeout;
    std::vector<uint8_t> raw_data;
    
    CPDLCMessage() : message_id(0),
                     reference_id(0),
                     type(CPDLCMessageType::FREE_TEXT),
                     urgency(CPDLCUrgency::MEDIUM),
                     requires_response(false),
                     response_timeout(120) {} // 2 minutes default
};

/**
 * @brief CPDLC configuration
 */
struct CPDLCConfiguration {
    // Connection parameters
    std::string aircraft_id;
    std::string airline_code;
    std::string flight_number;
    std::string aircraft_type;
    
    // Communication settings
    std::chrono::seconds message_timeout{120};
    std::chrono::seconds logon_retry_interval{30};
    uint8_t max_logon_attempts{3};
    
    // Response settings
    std::chrono::seconds pilot_response_time{60};
    bool auto_acknowledge_position_reports{true};
    bool require_pilot_confirmation{true};
    
    // Datalink preferences
    std::string preferred_datalink{"SATCOM"};
    std::vector<std::string> backup_datalinks{"VHF", "HF"};
    
    // DO-178C compliance
    bool enable_message_validation{true};
    bool enable_clearance_verification{true};
    std::chrono::milliseconds watchdog_timeout{5000};
};

/**
 * @brief CPDLC status information
 */
struct CPDLCStatus {
    CPDLCConnectionStatus connection_status;
    std::string current_atc_center;
    std::string next_atc_center;
    uint32_t messages_sent;
    uint32_t messages_received;
    uint32_t pending_clearances;
    std::chrono::system_clock::time_point logon_time;
    std::chrono::system_clock::time_point last_message_time;
    bool handover_pending;
    double link_quality; // 0.0 to 1.0
};

/**
 * @brief CPDLC Interface
 * 
 * Main interface for CPDLC communications with ATC
 * providing DO-178C DAL B compliance.
 */
class CPDLCInterface : public SensorInterface {
public:
    virtual ~CPDLCInterface() = default;
    
    /**
     * @brief Initialize CPDLC system
     * 
     * @param config CPDLC configuration
     * @return StatusCode indicating initialization result
     */
    virtual StatusCode initialize(const CPDLCConfiguration& config) = 0;
    
    /**
     * @brief Logon to ATC center
     * 
     * @param atc_center ATC center identifier
     * @return StatusCode indicating logon result
     */
    virtual StatusCode logon(const std::string& atc_center) = 0;
    
    /**
     * @brief Logoff from current ATC center
     * 
     * @return StatusCode indicating logoff result
     */
    virtual StatusCode logoff() = 0;
    
    /**
     * @brief Send CPDLC message
     * 
     * @param message Message to send
     * @return StatusCode indicating send result
     */
    virtual StatusCode sendMessage(const CPDLCMessage& message) = 0;
    
    /**
     * @brief Receive pending messages
     * 
     * @param messages Vector to receive messages
     * @param max_messages Maximum messages to retrieve
     * @return StatusCode indicating receive result
     */
    virtual StatusCode receiveMessages(
        std::vector<CPDLCMessage>& messages,
        size_t max_messages = 10
    ) = 0;
    
    /**
     * @brief Respond to clearance
     * 
     * @param message_id ID of clearance message
     * @param response Response type (WILCO, UNABLE, etc.)
     * @param reason Optional reason for UNABLE
     * @return StatusCode indicating response result
     */
    virtual StatusCode respondToClearance(
        uint32_t message_id,
        CPDLCMessageType response,
        const std::string& reason = ""
    ) = 0;
    
    /**
     * @brief Get active clearances
     * 
     * @param clearances Vector to receive active clearances
     * @return StatusCode indicating retrieval result
     */
    virtual StatusCode getActiveClearances(
        std::vector<CPDLCClearance>& clearances
    ) const = 0;
    
    /**
     * @brief Get CPDLC status
     * 
     * @param status Status structure to populate
     * @return StatusCode indicating retrieval result
     */
    virtual StatusCode getStatus(CPDLCStatus& status) const = 0;
    
    /**
     * @brief Set message receive callback
     * 
     * @param callback Function called when message received
     * @return StatusCode indicating callback registration
     */
    virtual StatusCode setMessageCallback(
        std::function<void(const CPDLCMessage&)> callback
    ) = 0;
    
    /**
     * @brief Request specific clearance
     * 
     * @param request_type Type of clearance to request
     * @param parameters Request parameters
     * @return StatusCode indicating request result
     */
    virtual StatusCode requestClearance(
        CPDLCMessageType request_type,
        const std::map<std::string, std::string>& parameters
    ) = 0;
    
    /**
     * @brief Initiate ATC handover
     * 
     * @param next_atc_center Next ATC center identifier
     * @return StatusCode indicating handover initiation
     */
    virtual StatusCode initiateHandover(const std::string& next_atc_center) = 0;
    
    /**
     * @brief Accept ATC handover
     * 
     * @return StatusCode indicating handover acceptance
     */
    virtual StatusCode acceptHandover() = 0;
    
    /**
     * @brief Send position report
     * 
     * @param position Current position
     * @param altitude Current altitude
     * @param next_waypoint Next waypoint
     * @param eta Estimated time of arrival
     * @return StatusCode indicating report result
     */
    virtual StatusCode sendPositionReport(
        const CPDLCPosition& position,
        Feet altitude,
        const std::string& next_waypoint,
        const std::chrono::system_clock::time_point& eta
    ) = 0;
    
    // Self test and health status
    virtual StatusCode performSelfTest() = 0;
    virtual StatusCode getHealthStatus(HealthStatus& status) const = 0;
    virtual SensorType getSensorType() const {
        return SensorType::CPDLC_DATALINK;
    }
};

/**
 * @brief CPDLC message builder
 */
class CPDLCMessageBuilder {
public:
    CPDLCMessageBuilder() = default;
    
    CPDLCMessageBuilder& setType(CPDLCMessageType type);
    CPDLCMessageBuilder& setUrgency(CPDLCUrgency urgency);
    CPDLCMessageBuilder& setATCCenter(const std::string& center);
    CPDLCMessageBuilder& setAircraftId(const std::string& id);
    CPDLCMessageBuilder& setAltitude(Feet altitude);
    CPDLCMessageBuilder& setHeading(Degrees heading);
    CPDLCMessageBuilder& setSpeed(Knots speed);
    CPDLCMessageBuilder& setMach(double mach);
    CPDLCMessageBuilder& setRoute(const std::string& route);
    CPDLCMessageBuilder& setDirectTo(const std::string& waypoint);
    CPDLCMessageBuilder& setFrequency(const std::string& frequency);
    CPDLCMessageBuilder& setSquawk(uint16_t code);
    CPDLCMessageBuilder& setFreeText(const std::string& text);
    CPDLCMessageBuilder& requireResponse(bool require, std::chrono::seconds timeout = std::chrono::seconds(120));
    
    CPDLCMessage build() const;
    
private:
    CPDLCMessage message_;
};

/**
 * @brief CPDLC clearance validator
 */
class CPDLCClearanceValidator {
public:
    /**
     * @brief Validate clearance against aircraft capabilities
     * 
     * @param clearance Clearance to validate
     * @param aircraft_state Current aircraft state
     * @return true if clearance is safe and achievable
     */
    static bool validateClearance(
        const CPDLCClearance& clearance,
        const AircraftState& aircraft_state
    );
    
    /**
     * @brief Check for clearance conflicts
     * 
     * @param new_clearance New clearance
     * @param active_clearances Currently active clearances
     * @return true if no conflicts detected
     */
    static bool checkForConflicts(
        const CPDLCClearance& new_clearance,
        const std::vector<CPDLCClearance>& active_clearances
    );
    
    /**
     * @brief Calculate compliance parameters
     * 
     * @param clearance Clearance to comply with
     * @param current_state Current aircraft state
     * @param compliance_params Output compliance parameters
     * @return StatusCode indicating calculation result
     */
    static StatusCode calculateCompliance(
        const CPDLCClearance& clearance,
        const AircraftState& current_state,
        std::map<std::string, double>& compliance_params
    );
};

/**
 * @brief CPDLC-Autopilot integration
 */
class CPDLCAutopilotIntegration {
public:
    /**
     * @brief Convert CPDLC clearance to autopilot commands
     * 
     * @param clearance CPDLC clearance
     * @param commands Output autopilot commands
     * @return StatusCode indicating conversion result
     */
    static StatusCode convertToAutopilotCommands(
        const CPDLCClearance& clearance,
        std::vector<AutopilotCommand>& commands
    );
    
    /**
     * @brief Monitor clearance compliance
     * 
     * @param clearance Active clearance
     * @param current_state Current aircraft state
     * @param compliance_status Output compliance status
     * @return StatusCode indicating monitoring result
     */
    static StatusCode monitorCompliance(
        const CPDLCClearance& clearance,
        const AircraftState& current_state,
        std::map<std::string, bool>& compliance_status
    );
};

/**
 * @brief CPDLC factory
 */
class CPDLCFactory {
public:
    /**
     * @brief Create CPDLC interface instance
     * 
     * @param interface_type Type of interface
     * @return Unique pointer to CPDLC interface
     */
    static std::unique_ptr<CPDLCInterface> createInterface(
        const std::string& interface_type
    );
    
    /**
     * @brief Create message builder
     * 
     * @return Message builder instance
     */
    static CPDLCMessageBuilder createMessageBuilder();
};

} // namespace datalink
} // namespace autopilot