/*
 * ADS-B (Automatic Dependent Surveillance Broadcast) Interface
 *
 * DO-178C DAL B compliant interface for ADS-B surveillance providing
 * position broadcasting (ADS-B Out) and traffic reception (ADS-B In)
 * capabilities for NextGen/SESAR airspace operations.
 *
 * Implements DO-260B and TSO-C166b compliant ADS-B functionality with
 * integration to TCAS, transponder systems, and cockpit displays.
 *
 * @file adsb_interface.h
 * @version 1.0
 *
 * Requirements Traceability:
 *   [IR-FCC-01] ARINC 429 avionics data bus interface
 *   [FR-SIF-08] Fused state estimates to flight control system
 *   [SR-SIF-06] Sensor voting logic for redundant inputs
 *   [DR-FCC-01] DO-178C DAL A/B compliance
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
#include <atomic>
#include <mutex>
#include <cstdint>

#include "ap_types.h"
#include "sensor_interface.h"

namespace autopilot {
namespace surveillance {

/**
 * @brief ADS-B message types per DO-260B
 */
enum class ADSBMessageType : uint8_t {
    // Position messages
    AIRBORNE_POSITION = 0,
    SURFACE_POSITION = 1,

    // Identification messages
    AIRCRAFT_IDENTIFICATION = 2,
    AIRCRAFT_OPERATIONAL_STATUS = 3,

    // Velocity messages
    AIRBORNE_VELOCITY = 4,

    // Emergency/Priority messages
    EMERGENCY_STATUS = 5,
    TCAS_RESOLUTION_ADVISORY = 6,

    // Target state and status
    TARGET_STATE_STATUS = 7,
    AIRCRAFT_STATUS = 8,

    // Extended squitter subtypes
    EXTENDED_SQUITTER_AC_ID = 9,
    EXTENDED_SQUITTER_SURFACE = 10,
    EXTENDED_SQUITTER_AIRBORNE_BARO = 11,
    EXTENDED_SQUITTER_AIRBORNE_GNSS = 12
};

/**
 * @brief ADS-B emitter categories per DO-260B
 */
enum class ADSBEmitterCategory : uint8_t {
    NO_CATEGORY_INFO = 0x00,

    // Category Set A (0xA0 to 0xA7)
    LIGHT_AIRCRAFT = 0xA1,       // Less than 15,500 lbs
    SMALL_AIRCRAFT = 0xA2,       // 15,500 to 75,000 lbs
    LARGE_AIRCRAFT = 0xA3,       // 75,000 to 300,000 lbs
    HIGH_VORTEX_LARGE = 0xA4,    // Boeing 757
    HEAVY_AIRCRAFT = 0xA5,       // Greater than 300,000 lbs
    HIGH_PERFORMANCE = 0xA6,     // Greater than 5g and 400 kts
    ROTORCRAFT = 0xA7,

    // Category Set B (0xB0 to 0xB7)
    GLIDER_SAILPLANE = 0xB1,
    LIGHTER_THAN_AIR = 0xB2,
    PARACHUTIST = 0xB3,
    ULTRALIGHT = 0xB4,
    UAV = 0xB6,
    SPACE_VEHICLE = 0xB7,

    // Category Set C (0xC0 to 0xC7)
    SURFACE_EMERGENCY = 0xC1,
    SURFACE_SERVICE = 0xC2,
    POINT_OBSTACLE = 0xC3,
    CLUSTER_OBSTACLE = 0xC4,
    LINE_OBSTACLE = 0xC5
};

/**
 * @brief Navigation Integrity Category (NIC) per DO-260B
 */
enum class NavigationIntegrityCategory : uint8_t {
    NIC_0 = 0,    // RC unknown
    NIC_1 = 1,    // RC < 37.04 km (20 NM)
    NIC_2 = 2,    // RC < 14.816 km (8 NM)
    NIC_3 = 3,    // RC < 7.408 km (4 NM)
    NIC_4 = 4,    // RC < 3.704 km (2 NM)
    NIC_5 = 5,    // RC < 1852 m (1 NM)
    NIC_6 = 6,    // RC < 1111.2 m (0.6 NM)
    NIC_7 = 7,    // RC < 370.4 m (0.2 NM)
    NIC_8 = 8,    // RC < 185.2 m (0.1 NM)
    NIC_9 = 9,    // RC < 75 m
    NIC_10 = 10,  // RC < 25 m
    NIC_11 = 11   // RC < 7.5 m
};

/**
 * @brief Navigation Accuracy Category for Position (NACp)
 */
enum class NavigationAccuracyCategoryPosition : uint8_t {
    NACP_0 = 0,   // EPU >= 18.52 km (10 NM)
    NACP_1 = 1,   // EPU < 18.52 km
    NACP_2 = 2,   // EPU < 7.408 km
    NACP_3 = 3,   // EPU < 3.704 km
    NACP_4 = 4,   // EPU < 1852 m
    NACP_5 = 5,   // EPU < 926 m
    NACP_6 = 6,   // EPU < 555.6 m
    NACP_7 = 7,   // EPU < 185.2 m
    NACP_8 = 8,   // EPU < 92.6 m
    NACP_9 = 9,   // EPU < 30 m
    NACP_10 = 10, // EPU < 10 m
    NACP_11 = 11  // EPU < 3 m
};

/**
 * @brief Navigation Accuracy Category for Velocity (NACv)
 */
enum class NavigationAccuracyCategoryVelocity : uint8_t {
    NACV_0 = 0,   // Unknown or >= 10 m/s
    NACV_1 = 1,   // < 10 m/s
    NACV_2 = 2,   // < 3 m/s
    NACV_3 = 3,   // < 1 m/s
    NACV_4 = 4    // < 0.3 m/s
};

/**
 * @brief Source Integrity Level (SIL)
 */
enum class SourceIntegrityLevel : uint8_t {
    SIL_0 = 0,   // Unknown
    SIL_1 = 1,   // Probability of exceeding NIC < 1e-3 per flight hour
    SIL_2 = 2,   // Probability < 1e-5 per flight hour
    SIL_3 = 3    // Probability < 1e-7 per flight hour
};

/**
 * @brief ADS-B version per DO-260B
 */
enum class ADSBVersion : uint8_t {
    VERSION_0 = 0,   // DO-260
    VERSION_1 = 1,   // DO-260A
    VERSION_2 = 2    // DO-260B (current standard)
};

/**
 * @brief Emergency and priority status codes
 */
enum class ADSBEmergencyStatus : uint8_t {
    NO_EMERGENCY = 0,
    GENERAL_EMERGENCY = 1,
    LIFEGUARD_MEDICAL = 2,
    MINIMUM_FUEL = 3,
    NO_COMMUNICATIONS = 4,
    UNLAWFUL_INTERFERENCE = 5,
    DOWNED_AIRCRAFT = 6,
    RESERVED = 7
};

/**
 * @brief ADS-B system status
 */
enum class ADSBSystemStatus : uint8_t {
    NOT_INITIALIZED = 0,
    INITIALIZING = 1,
    OPERATIONAL = 2,
    DEGRADED = 3,
    FAILED = 4,
    MAINTENANCE = 5,
    GPS_NOT_AVAILABLE = 6,
    ANTENNA_FAULT = 7
};

/**
 * @brief ADS-B target structure representing received traffic
 */
struct ADSBTarget {
    // Identification
    uint32_t icao_address;              // 24-bit ICAO aircraft address
    std::string callsign;               // 8-character flight identification
    ADSBEmitterCategory emitter_category;

    // Position
    double latitude_deg;                // Latitude in degrees
    double longitude_deg;               // Longitude in degrees
    ap::Feet altitude_ft;               // Altitude (barometric or GNSS)
    bool altitude_is_gnss;              // True if GNSS altitude
    ap::Feet geometric_vertical_accuracy; // GVA per DO-260B

    // Velocity
    ap::Knots ground_speed;             // Ground speed in knots
    ap::Degrees ground_track;           // Ground track in degrees
    ap::Feet vertical_rate;             // Vertical rate in feet/min
    bool vertical_rate_is_baro;         // True if from baro source

    // Quality indicators
    NavigationIntegrityCategory nic;
    NavigationAccuracyCategoryPosition nacp;
    NavigationAccuracyCategoryVelocity nacv;
    SourceIntegrityLevel sil;
    ADSBVersion adsb_version;

    // Status
    bool airborne;                      // True if airborne
    bool single_antenna;                // True if single antenna
    ADSBEmergencyStatus emergency_status;

    // Derived relative position (computed by ADS-B In processor)
    double relative_bearing_deg;        // Bearing from own aircraft
    double range_nm;                    // Range from own aircraft
    ap::Feet relative_altitude_ft;      // Altitude relative to own

    // Timing
    std::chrono::steady_clock::time_point last_position_update;
    std::chrono::steady_clock::time_point last_velocity_update;
    std::chrono::steady_clock::time_point last_identification_update;
    uint32_t message_count;

    // Validity
    bool position_valid;
    bool velocity_valid;
    bool identification_valid;
    bool is_tracked;                    // Currently being tracked

    ADSBTarget() :
        icao_address(0),
        emitter_category(ADSBEmitterCategory::NO_CATEGORY_INFO),
        latitude_deg(0.0),
        longitude_deg(0.0),
        altitude_ft(0.0),
        altitude_is_gnss(false),
        geometric_vertical_accuracy(0.0),
        ground_speed(0.0),
        ground_track(0.0),
        vertical_rate(0.0),
        vertical_rate_is_baro(true),
        nic(NavigationIntegrityCategory::NIC_0),
        nacp(NavigationAccuracyCategoryPosition::NACP_0),
        nacv(NavigationAccuracyCategoryVelocity::NACV_0),
        sil(SourceIntegrityLevel::SIL_0),
        adsb_version(ADSBVersion::VERSION_2),
        airborne(true),
        single_antenna(false),
        emergency_status(ADSBEmergencyStatus::NO_EMERGENCY),
        relative_bearing_deg(0.0),
        range_nm(0.0),
        relative_altitude_ft(0.0),
        message_count(0),
        position_valid(false),
        velocity_valid(false),
        identification_valid(false),
        is_tracked(false) {}
};

/**
 * @brief Own aircraft state for ADS-B Out transmission
 */
struct ADSBOwnAircraftState {
    // Identification
    uint32_t icao_address;
    std::string callsign;
    ADSBEmitterCategory emitter_category;
    uint16_t squawk_code;

    // Position from navigation system
    double latitude_deg;
    double longitude_deg;
    ap::Feet barometric_altitude_ft;
    ap::Feet gnss_altitude_ft;
    bool gnss_altitude_valid;

    // Velocity
    ap::Knots ground_speed;
    ap::Degrees ground_track;
    ap::Feet vertical_rate_fpm;
    ap::Degrees true_heading;
    ap::Degrees magnetic_heading;
    ap::Knots indicated_airspeed;
    ap::Knots true_airspeed;
    double mach_number;

    // Selected altitude and heading (from FCU/MCP)
    ap::Feet selected_altitude;
    ap::Degrees selected_heading;
    ap::Knots selected_airspeed;
    double selected_mach;
    bool altitude_hold_active;
    bool autopilot_engaged;
    bool vnav_active;
    bool lnav_active;
    bool approach_mode_active;

    // Quality indicators based on navigation source
    NavigationIntegrityCategory nic;
    NavigationAccuracyCategoryPosition nacp;
    NavigationAccuracyCategoryVelocity nacv;
    SourceIntegrityLevel sil;

    // Status
    bool on_ground;
    ADSBEmergencyStatus emergency_status;
    bool tcas_ra_active;

    // Navigation source status
    bool gps_primary;
    bool iru_valid;
    int num_gps_satellites;
    double horizontal_figure_of_merit;  // HFOM in meters
    double vertical_figure_of_merit;    // VFOM in meters

    std::chrono::steady_clock::time_point timestamp;

    ADSBOwnAircraftState() :
        icao_address(0),
        emitter_category(ADSBEmitterCategory::LARGE_AIRCRAFT),
        squawk_code(1200),
        latitude_deg(0.0),
        longitude_deg(0.0),
        barometric_altitude_ft(0.0),
        gnss_altitude_ft(0.0),
        gnss_altitude_valid(false),
        ground_speed(0.0),
        ground_track(0.0),
        vertical_rate_fpm(0.0),
        true_heading(0.0),
        magnetic_heading(0.0),
        indicated_airspeed(0.0),
        true_airspeed(0.0),
        mach_number(0.0),
        selected_altitude(0.0),
        selected_heading(0.0),
        selected_airspeed(0.0),
        selected_mach(0.0),
        altitude_hold_active(false),
        autopilot_engaged(false),
        vnav_active(false),
        lnav_active(false),
        approach_mode_active(false),
        nic(NavigationIntegrityCategory::NIC_8),
        nacp(NavigationAccuracyCategoryPosition::NACP_8),
        nacv(NavigationAccuracyCategoryVelocity::NACV_2),
        sil(SourceIntegrityLevel::SIL_3),
        on_ground(false),
        emergency_status(ADSBEmergencyStatus::NO_EMERGENCY),
        tcas_ra_active(false),
        gps_primary(true),
        iru_valid(true),
        num_gps_satellites(12),
        horizontal_figure_of_merit(15.0),
        vertical_figure_of_merit(25.0),
        timestamp(std::chrono::steady_clock::now()) {}
};

/**
 * @brief ADS-B configuration parameters
 */
struct ADSBConfiguration {
    // System identification
    uint32_t icao_address;
    std::string default_callsign;
    ADSBEmitterCategory emitter_category;
    ADSBVersion adsb_version;

    // Transmission intervals per DO-260B
    std::chrono::milliseconds position_squitter_interval{500};      // 0.5 sec nominal
    std::chrono::milliseconds velocity_squitter_interval{500};
    std::chrono::milliseconds identification_interval{5000};        // 5 sec nominal
    std::chrono::milliseconds operational_status_interval{2500};    // 2.5 sec nominal
    std::chrono::milliseconds target_state_interval{1200};          // 1.2 sec nominal

    // ADS-B In parameters
    std::chrono::milliseconds target_timeout{60000};                // 60 sec track timeout
    std::chrono::milliseconds stale_position_threshold{10000};      // 10 sec position stale
    size_t max_tracked_targets{300};
    double max_reception_range_nm{150.0};

    // Quality thresholds
    NavigationIntegrityCategory min_nic_for_transmission;
    NavigationAccuracyCategoryPosition min_nacp_for_transmission;

    // Integration settings
    bool enable_tcas_integration;
    bool enable_cdti_output;                // Cockpit Display of Traffic Information
    bool enable_tis_b_reception;            // Traffic Information Service Broadcast
    bool enable_fis_b_reception;            // Flight Information Service Broadcast

    // DO-178C compliance
    bool enable_message_validation;
    bool enable_position_validation;
    bool enable_velocity_validation;
    std::chrono::milliseconds watchdog_timeout{5000};

    // Antenna configuration
    bool dual_antenna;
    uint8_t antenna_diversity_mode;         // 0=single, 1=dual, 2=diversity

    ADSBConfiguration() :
        icao_address(0),
        emitter_category(ADSBEmitterCategory::LARGE_AIRCRAFT),
        adsb_version(ADSBVersion::VERSION_2),
        min_nic_for_transmission(NavigationIntegrityCategory::NIC_6),
        min_nacp_for_transmission(NavigationAccuracyCategoryPosition::NACP_6),
        enable_tcas_integration(true),
        enable_cdti_output(true),
        enable_tis_b_reception(true),
        enable_fis_b_reception(true),
        enable_message_validation(true),
        enable_position_validation(true),
        enable_velocity_validation(true),
        dual_antenna(true),
        antenna_diversity_mode(2) {}
};

/**
 * @brief ADS-B system status information
 */
struct ADSBStatus {
    ADSBSystemStatus system_status;

    // Transmission status
    uint64_t position_messages_transmitted;
    uint64_t velocity_messages_transmitted;
    uint64_t identification_messages_transmitted;
    std::chrono::system_clock::time_point last_transmission_time;

    // Reception status
    uint64_t messages_received;
    uint64_t valid_messages_received;
    uint64_t crc_errors;
    size_t currently_tracked_targets;
    std::chrono::system_clock::time_point last_reception_time;

    // Quality metrics
    double transmission_success_rate;
    double reception_quality;
    double antenna_1_rssi;
    double antenna_2_rssi;

    // GPS status affecting ADS-B Out
    bool gps_position_valid;
    NavigationIntegrityCategory current_nic;
    NavigationAccuracyCategoryPosition current_nacp;
    SourceIntegrityLevel current_sil;

    // Fault indicators
    bool transmitter_fault;
    bool receiver_fault;
    bool antenna_1_fault;
    bool antenna_2_fault;
    bool gps_fault;
    std::vector<std::string> active_faults;
};

/**
 * @brief ADS-B health status for sensor interface
 */
struct ADSBHealthStatus {
    bool is_healthy;
    uint32_t status_flags;
    std::chrono::steady_clock::time_point last_update;
    std::string description;
};

/**
 * @brief ADS-B Interface
 *
 * Main interface for ADS-B surveillance system providing both ADS-B Out
 * (transmission) and ADS-B In (reception) capabilities with DO-178C
 * DAL B compliance per TSO-C166b and DO-260B requirements.
 *
 * @requirement [IR-FCC-01] ARINC 429 avionics data bus interface
 * @requirement [DR-FCC-01] DO-178C DAL A/B compliance
 */
class ADSBInterface {
public:
    virtual ~ADSBInterface() = default;

    /**
     * @brief Initialize ADS-B system
     *
     * Performs system initialization including transmitter/receiver setup,
     * antenna configuration, and self-test procedures.
     *
     * @param config ADS-B configuration
     * @return StatusCode indicating initialization result
     */
    virtual ap::StatusCode initialize(const ADSBConfiguration& config) = 0;

    /**
     * @brief Shutdown ADS-B system
     *
     * Gracefully shuts down ADS-B transmitter and receiver.
     *
     * @return StatusCode indicating shutdown result
     */
    virtual ap::StatusCode shutdown() = 0;

    /**
     * @brief Start ADS-B Out transmission
     *
     * Begins broadcasting own aircraft position, velocity, and
     * identification per DO-260B squitter schedules.
     *
     * @return StatusCode indicating start result
     */
    virtual ap::StatusCode startTransmission() = 0;

    /**
     * @brief Stop ADS-B Out transmission
     *
     * Stops ADS-B Out broadcasts. Use during maintenance or
     * when GPS position quality is insufficient.
     *
     * @return StatusCode indicating stop result
     */
    virtual ap::StatusCode stopTransmission() = 0;

    /**
     * @brief Start ADS-B In reception
     *
     * Begins receiving and processing ADS-B messages from
     * other aircraft and ground stations.
     *
     * @return StatusCode indicating start result
     */
    virtual ap::StatusCode startReception() = 0;

    /**
     * @brief Stop ADS-B In reception
     *
     * Stops ADS-B In processing.
     *
     * @return StatusCode indicating stop result
     */
    virtual ap::StatusCode stopReception() = 0;

    /**
     * @brief Update own aircraft state for ADS-B Out
     *
     * Called by navigation and flight management systems to provide
     * current position, velocity, and status for transmission.
     * Should be called at minimum 5 Hz per DO-260B.
     *
     * @param state Current own aircraft state
     * @return StatusCode indicating update result
     */
    virtual ap::StatusCode updateOwnAircraftState(
        const ADSBOwnAircraftState& state
    ) = 0;

    /**
     * @brief Get tracked ADS-B targets
     *
     * Returns list of currently tracked ADS-B In targets with
     * position, velocity, and identification data.
     *
     * @param targets Vector to receive tracked targets
     * @return StatusCode indicating retrieval result
     */
    virtual ap::StatusCode getTrackedTargets(
        std::vector<ADSBTarget>& targets
    ) const = 0;

    /**
     * @brief Get specific target by ICAO address
     *
     * @param icao_address 24-bit ICAO aircraft address
     * @param target Target structure to populate
     * @return StatusCode indicating retrieval result
     */
    virtual ap::StatusCode getTargetByICAO(
        uint32_t icao_address,
        ADSBTarget& target
    ) const = 0;

    /**
     * @brief Get targets within range
     *
     * Returns targets within specified range of own aircraft.
     *
     * @param max_range_nm Maximum range in nautical miles
     * @param targets Vector to receive targets
     * @return StatusCode indicating retrieval result
     */
    virtual ap::StatusCode getTargetsWithinRange(
        double max_range_nm,
        std::vector<ADSBTarget>& targets
    ) const = 0;

    /**
     * @brief Get ADS-B system status
     *
     * @param status Status structure to populate
     * @return StatusCode indicating retrieval result
     */
    virtual ap::StatusCode getStatus(ADSBStatus& status) const = 0;

    /**
     * @brief Set emergency status
     *
     * Sets emergency status to be broadcast in ADS-B Out messages.
     *
     * @param emergency_status Emergency status code
     * @return StatusCode indicating setting result
     */
    virtual ap::StatusCode setEmergencyStatus(
        ADSBEmergencyStatus emergency_status
    ) = 0;

    /**
     * @brief Set squawk code
     *
     * Sets transponder squawk code for ADS-B Out messages.
     *
     * @param squawk_code 4-digit squawk code (0000-7777 octal)
     * @return StatusCode indicating setting result
     */
    virtual ap::StatusCode setSquawkCode(uint16_t squawk_code) = 0;

    /**
     * @brief Set callsign
     *
     * Sets flight identification for ADS-B Out messages.
     *
     * @param callsign 8-character callsign
     * @return StatusCode indicating setting result
     */
    virtual ap::StatusCode setCallsign(const std::string& callsign) = 0;

    /**
     * @brief Set target receive callback
     *
     * Registers callback for new or updated ADS-B In targets.
     *
     * @param callback Function called when target is updated
     * @return StatusCode indicating registration result
     */
    virtual ap::StatusCode setTargetCallback(
        std::function<void(const ADSBTarget&)> callback
    ) = 0;

    /**
     * @brief Set target lost callback
     *
     * Registers callback for lost ADS-B In targets.
     *
     * @param callback Function called when target is lost
     * @return StatusCode indicating registration result
     */
    virtual ap::StatusCode setTargetLostCallback(
        std::function<void(uint32_t icao_address)> callback
    ) = 0;

    /**
     * @brief Notify TCAS RA active
     *
     * Notifies ADS-B system of active TCAS resolution advisory
     * for inclusion in ADS-B Out messages per DO-260B.
     *
     * @param active True if TCAS RA is active
     * @return StatusCode indicating notification result
     */
    virtual ap::StatusCode notifyTCASResolutionAdvisory(bool active) = 0;

    /**
     * @brief Perform self test
     *
     * Executes transmitter and receiver self-test procedures.
     *
     * @return StatusCode indicating test result
     */
    virtual ap::StatusCode performSelfTest() = 0;

    /**
     * @brief Get health status
     *
     * @param status Health status structure to populate
     * @return StatusCode indicating retrieval result
     */
    virtual ap::StatusCode getHealthStatus(ADSBHealthStatus& status) const = 0;
};

/**
 * @brief Extended squitter message for ADS-B
 */
struct ExtendedSquitterMessage {
    uint8_t downlink_format;            // DF=17 for ADS-B, DF=18 for TIS-B
    uint8_t capability;                 // CA field
    uint32_t icao_address;              // 24-bit address
    uint8_t type_code;                  // Type code (0-31)
    std::vector<uint8_t> message_data;  // 56-bit message field
    uint32_t crc;                       // 24-bit CRC parity
    std::chrono::steady_clock::time_point receive_time;
    double signal_strength;
    uint8_t antenna_id;                 // Which antenna received

    ExtendedSquitterMessage() :
        downlink_format(17),
        capability(5),
        icao_address(0),
        type_code(0),
        crc(0),
        signal_strength(0.0),
        antenna_id(0) {}
};

/**
 * @brief ADS-B message encoder/decoder
 */
class ADSBMessageCodec {
public:
    /**
     * @brief Encode position message (TC 9-18)
     */
    static ap::StatusCode encodePositionMessage(
        const ADSBOwnAircraftState& state,
        bool odd_frame,
        ExtendedSquitterMessage& message
    );

    /**
     * @brief Encode velocity message (TC 19)
     */
    static ap::StatusCode encodeVelocityMessage(
        const ADSBOwnAircraftState& state,
        ExtendedSquitterMessage& message
    );

    /**
     * @brief Encode identification message (TC 1-4)
     */
    static ap::StatusCode encodeIdentificationMessage(
        const ADSBOwnAircraftState& state,
        ExtendedSquitterMessage& message
    );

    /**
     * @brief Encode aircraft operational status (TC 31)
     */
    static ap::StatusCode encodeOperationalStatusMessage(
        const ADSBOwnAircraftState& state,
        const ADSBConfiguration& config,
        ExtendedSquitterMessage& message
    );

    /**
     * @brief Encode target state and status (TC 29)
     */
    static ap::StatusCode encodeTargetStateMessage(
        const ADSBOwnAircraftState& state,
        ExtendedSquitterMessage& message
    );

    /**
     * @brief Decode position message
     */
    static ap::StatusCode decodePositionMessage(
        const ExtendedSquitterMessage& message,
        const ExtendedSquitterMessage* previous_message,  // For CPR decoding
        ADSBTarget& target
    );

    /**
     * @brief Decode velocity message
     */
    static ap::StatusCode decodeVelocityMessage(
        const ExtendedSquitterMessage& message,
        ADSBTarget& target
    );

    /**
     * @brief Decode identification message
     */
    static ap::StatusCode decodeIdentificationMessage(
        const ExtendedSquitterMessage& message,
        ADSBTarget& target
    );

    /**
     * @brief Calculate and verify CRC24
     */
    static uint32_t calculateCRC24(const std::vector<uint8_t>& data);
    static bool verifyCRC24(const ExtendedSquitterMessage& message);

    /**
     * @brief CPR (Compact Position Reporting) decode
     */
    static ap::StatusCode decodeCPRPosition(
        uint32_t lat_cpr_even, uint32_t lon_cpr_even,
        uint32_t lat_cpr_odd, uint32_t lon_cpr_odd,
        bool use_odd_reference,
        double& latitude, double& longitude
    );

    /**
     * @brief CPR encode
     */
    static ap::StatusCode encodeCPRPosition(
        double latitude, double longitude,
        bool odd_frame,
        uint32_t& lat_cpr, uint32_t& lon_cpr
    );
};

/**
 * @brief ADS-B target tracker
 */
class ADSBTargetTracker {
public:
    /**
     * @brief Constructor
     * @param config ADS-B configuration
     */
    explicit ADSBTargetTracker(const ADSBConfiguration& config);

    /**
     * @brief Process received message and update target
     */
    ap::StatusCode processMessage(const ExtendedSquitterMessage& message);

    /**
     * @brief Get all tracked targets
     */
    std::vector<ADSBTarget> getTrackedTargets() const;

    /**
     * @brief Get target by ICAO address
     */
    std::optional<ADSBTarget> getTarget(uint32_t icao_address) const;

    /**
     * @brief Update relative positions using own aircraft position
     */
    ap::StatusCode updateRelativePositions(const ADSBOwnAircraftState& own_state);

    /**
     * @brief Perform track maintenance (remove stale targets)
     */
    ap::StatusCode performTrackMaintenance();

    /**
     * @brief Get target count
     */
    size_t getTargetCount() const;

    /**
     * @brief Set target updated callback
     */
    void setTargetCallback(std::function<void(const ADSBTarget&)> callback);

    /**
     * @brief Set target lost callback
     */
    void setTargetLostCallback(std::function<void(uint32_t)> callback);

private:
    ADSBConfiguration config_;
    mutable std::mutex targets_mutex_;
    std::map<uint32_t, ADSBTarget> targets_;
    std::map<uint32_t, ExtendedSquitterMessage> last_even_position_;
    std::map<uint32_t, ExtendedSquitterMessage> last_odd_position_;
    std::function<void(const ADSBTarget&)> target_callback_;
    std::function<void(uint32_t)> target_lost_callback_;

    void updateTargetFromPosition(const ExtendedSquitterMessage& message);
    void updateTargetFromVelocity(const ExtendedSquitterMessage& message);
    void updateTargetFromIdentification(const ExtendedSquitterMessage& message);

    double calculateBearing(double lat1, double lon1, double lat2, double lon2) const;
    double calculateRange(double lat1, double lon1, double lat2, double lon2) const;
};

/**
 * @brief ADS-B factory for creating interface instances
 */
class ADSBFactory {
public:
    /**
     * @brief Create ADS-B interface instance
     *
     * @param interface_type Interface type (e.g., "STANDARD", "DO260B")
     * @return Unique pointer to ADS-B interface
     */
    static std::unique_ptr<ADSBInterface> createInterface(
        const std::string& interface_type
    );
};

/**
 * @brief ADS-B integration with TCAS
 */
class ADSBTCASIntegration {
public:
    /**
     * @brief Correlate ADS-B target with TCAS contact
     *
     * Attempts to correlate ADS-B In target with TCAS surveillance
     * for improved position accuracy and track confidence.
     *
     * @param adsb_target ADS-B target data
     * @param tcas_bearing TCAS measured bearing
     * @param tcas_range TCAS measured range
     * @param correlation_confidence Output correlation confidence
     * @return StatusCode indicating correlation result
     */
    static ap::StatusCode correlateWithTCAS(
        const ADSBTarget& adsb_target,
        double tcas_bearing,
        double tcas_range,
        double& correlation_confidence
    );

    /**
     * @brief Get fused target position
     *
     * Combines ADS-B and TCAS position data using weighted fusion.
     *
     * @param adsb_target ADS-B target data
     * @param tcas_bearing TCAS bearing
     * @param tcas_range TCAS range
     * @param tcas_altitude TCAS altitude
     * @param fused_target Output fused target
     * @return StatusCode indicating fusion result
     */
    static ap::StatusCode getFusedPosition(
        const ADSBTarget& adsb_target,
        double tcas_bearing,
        double tcas_range,
        double tcas_altitude,
        ADSBTarget& fused_target
    );
};

/**
 * @brief ADS-B CDTI (Cockpit Display of Traffic Information) interface
 */
class ADSBCDTIInterface {
public:
    /**
     * @brief Format targets for display
     *
     * Converts ADS-B targets to display format suitable for
     * navigation display traffic overlay.
     *
     * @param targets ADS-B targets
     * @param display_range Display range in nautical miles
     * @param display_data Output display data
     * @return StatusCode indicating formatting result
     */
    static ap::StatusCode formatForDisplay(
        const std::vector<ADSBTarget>& targets,
        double display_range,
        std::vector<std::map<std::string, double>>& display_data
    );

    /**
     * @brief Get threat level for target
     *
     * Calculates threat level based on closure rate, altitude
     * separation, and time to closest approach.
     *
     * @param target ADS-B target
     * @param own_state Own aircraft state
     * @return Threat level (0=none, 1=proximate, 2=TA, 3=RA)
     */
    static uint8_t calculateThreatLevel(
        const ADSBTarget& target,
        const ADSBOwnAircraftState& own_state
    );
};

} // namespace surveillance
} // namespace autopilot
