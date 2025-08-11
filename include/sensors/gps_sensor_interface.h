#ifndef GPS_SENSOR_INTERFACE_H
#define GPS_SENSOR_INTERFACE_H

#include "../sensor_interface.h"
#include <chrono>
#include <array>

namespace autopilot {
namespace sensors {

enum class GPSFixType {
    NO_FIX = 0,
    DEAD_RECKONING = 1,
    FIX_2D = 2,
    FIX_3D = 3,
    GNSS_DEAD_RECKONING = 4,
    TIME_ONLY = 5,
    RTK_FLOAT = 6,
    RTK_FIXED = 7,
    STATIC = 8,
    PPP = 9
};

enum class GPSQualityIndicator {
    INVALID = 0,
    GPS_FIX = 1,
    DGPS_FIX = 2,
    PPS_FIX = 3,
    RTK_FIXED = 4,
    RTK_FLOAT = 5,
    ESTIMATED = 6,
    MANUAL_INPUT = 7,
    SIMULATION = 8
};

enum class GPSIntegrityLevel {
    NO_INTEGRITY = 0,
    SAFE_NAVIGATION = 1,
    CAUTION = 2,
    UNSAFE = 3
};

struct GPSSatelliteInfo {
    uint8_t prn;                    // Satellite PRN number
    uint8_t elevation_deg;          // Elevation angle in degrees
    uint16_t azimuth_deg;           // Azimuth angle in degrees
    uint8_t snr_db;                 // Signal-to-noise ratio in dB
    bool used_in_solution;          // Whether satellite is used in position solution
    bool has_ephemeris;             // Ephemeris data available
    bool has_almanac;               // Almanac data available
    bool has_corrections;           // Differential corrections available
};

struct GPSReceiverStatus {
    // Receiver health and status
    bool receiver_ok;
    bool antenna_ok;
    bool antenna_short;
    bool antenna_open;
    bool cpu_overload;
    bool temperature_warning;
    bool voltage_warning;
    
    // Time synchronization
    bool time_synchronized;
    uint32_t time_since_last_fix_ms;
    
    // Solution statistics
    uint8_t satellites_visible;
    uint8_t satellites_tracked;
    uint8_t satellites_used;
    
    // RAIM (Receiver Autonomous Integrity Monitoring)
    bool raim_available;
    bool raim_active;
    float horizontal_protection_limit_m;
    float vertical_protection_limit_m;
    
    // Differential GPS status
    bool dgps_available;
    uint16_t dgps_station_id;
    uint32_t dgps_age_ms;
};

struct GPSData {
    // Position (WGS84)
    double latitude_deg;            // Latitude in degrees (-90 to +90)
    double longitude_deg;           // Longitude in degrees (-180 to +180)
    double altitude_msl_m;          // Altitude above mean sea level in meters
    double altitude_wgs84_m;        // Altitude above WGS84 ellipsoid in meters
    double geoid_separation_m;      // Geoid separation (MSL - WGS84)
    
    // Velocity (NED frame)
    double velocity_north_ms;       // North velocity in m/s
    double velocity_east_ms;        // East velocity in m/s
    double velocity_down_ms;        // Down velocity in m/s
    double ground_speed_ms;         // Ground speed in m/s
    double track_angle_deg;         // Track angle in degrees (0-360)
    
    // Accuracy estimates (1-sigma)
    double horizontal_accuracy_m;   // Horizontal position accuracy
    double vertical_accuracy_m;     // Vertical position accuracy
    double speed_accuracy_ms;       // Speed accuracy
    double heading_accuracy_deg;    // Heading accuracy
    double time_accuracy_ns;        // Time accuracy in nanoseconds
    
    // Dilution of Precision
    float hdop;                     // Horizontal DOP
    float vdop;                     // Vertical DOP
    float pdop;                     // Position DOP
    float tdop;                     // Time DOP
    float gdop;                     // Geometric DOP
    
    // Time information
    std::chrono::system_clock::time_point utc_time;  // UTC time
    uint32_t gps_week;              // GPS week number
    uint32_t gps_time_of_week_ms;   // GPS time of week in milliseconds
    bool leap_seconds_known;        // Leap seconds data available
    int8_t utc_offset_seconds;      // UTC offset (GPS - UTC)
    
    // Fix information
    GPSFixType fix_type;
    GPSQualityIndicator quality_indicator;
    GPSIntegrityLevel integrity_level;
    uint32_t fix_age_ms;            // Age of fix in milliseconds
    
    // Satellite information
    std::array<GPSSatelliteInfo, 32> satellites;  // Up to 32 satellites
    uint8_t satellite_count;
    
    // Receiver status
    GPSReceiverStatus receiver_status;
    
    // Raw measurements (for tight coupling)
    bool raw_measurements_available;
    // Note: Actual raw measurements would be in a separate structure
    // due to their complexity and size
};

class GPSSensor : public Sensor {
public:
    GPSSensor() : Sensor("GPS") {}
    virtual ~GPSSensor() = default;
    
    // GPS-specific configuration
    virtual bool configureConstellation(bool use_gps, bool use_glonass, 
                                       bool use_galileo, bool use_beidou) = 0;
    virtual bool setUpdateRate(uint8_t rate_hz) = 0;
    virtual bool setDifferentialMode(bool enable_sbas, bool enable_rtk) = 0;
    virtual bool setDynamicModel(uint8_t model) = 0;  // Aviation, automotive, etc.
    
    // GPS-specific data access
    virtual GPSData getGPSData() const = 0;
    virtual bool getRawMeasurements(void* raw_data) const = 0;  // For tight coupling
    virtual bool requestAssistanceData() = 0;  // A-GPS data request
    
    // Integrity monitoring
    virtual bool performRAIMCheck() = 0;
    virtual float getProtectionLevel() const = 0;
    virtual bool isIntegrityValid() const = 0;
    
    // Time synchronization
    virtual bool getUTCTime(std::chrono::system_clock::time_point& utc_time) const = 0;
    virtual bool getPPSStatus(bool& pps_locked, uint32_t& pps_accuracy_ns) const = 0;
};

// GPS sensor failure modes for enhanced detection
enum class GPSSensorFailureMode {
    NONE = 0,
    ANTENNA_FAULT = 1,
    RECEIVER_FAULT = 2,
    JAMMING_DETECTED = 3,
    SPOOFING_SUSPECTED = 4,
    MULTIPATH_EXCESSIVE = 5,
    IONOSPHERIC_STORM = 6,
    CLOCK_DRIFT_EXCESSIVE = 7,
    EPHEMERIS_OUTDATED = 8,
    POSITION_JUMP = 9,
    VELOCITY_UNREALISTIC = 10,
    SATELLITE_GEOMETRY_POOR = 11,
    RAIM_FAILURE = 12,
    DIFFERENTIAL_TIMEOUT = 13,
    TEMPERATURE_OUT_OF_RANGE = 14,
    POWER_SUPPLY_FAULT = 15
};

// GPS/INS coupling modes for tight integration
enum class GPSINSCouplingMode {
    UNCOUPLED = 0,              // GPS and INS operate independently
    LOOSE_COUPLING = 1,         // Position/velocity aiding
    TIGHT_COUPLING = 2,         // Raw GPS measurements integrated
    ULTRA_TIGHT_COUPLING = 3,   // GPS tracking loops aided by INS
    DEEP_INTEGRATION = 4        // Single integrated Kalman filter
};

} // namespace sensors
} // namespace autopilot

#endif // GPS_SENSOR_INTERFACE_H