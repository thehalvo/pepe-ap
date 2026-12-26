#pragma once

// ARINC 429 INS/GPS Specific Label Definitions
// IR-SIF-02 Compliance Implementation
//
// Provides explicit ARINC 429 label number definitions for INS and GPS data
// per ARINC 429 Specification Parts 1 and 2 (ARINC Characteristic 429P1/P2)
//
// Implements requirements:
//   IR-SIF-02: Receive INS/GPS data via ARINC 429 or equivalent high speed data bus
//   IR-SIF-01: Receive pitot static data via ARINC 429 data bus
//   FR-SIF-02: Accept real time data from INS/GPS systems
//   PR-SIF-01: Process sensor data inputs at minimum 40Hz
//   PR-SIF-03: Integrate GPS positional data with inertial data
//   PR-SIF-06: Maintain attitude estimation accuracy of plus or minus 0.5 degrees
//   PR-SIF-07: Maintain heading estimation accuracy of plus or minus 1 degree
//   SR-SIF-01: DAL B for safety critical sensor data reading and validation
//   SR-SIF-06: Sensor voting logic for redundant sensor inputs
//   DR-SIF-01: Input data validation including range checks and cross sensor comparisons
//
// DAL: B (Hazardous failure condition for navigation data)

#include <cstdint>
#include <chrono>
#include <array>
#include <string>
#include <functional>
#include "ap_types.h"
#include "arinc_429_interface.h"

namespace ap {

// ARINC 429 INS/GPS Label Definitions
// Labels are specified in octal per ARINC 429 specification
// SDI field identifies the source equipment (00=All systems, 01=System 1, 10=System 2, 11=System 3)
namespace arinc429_ins_labels {

    // INS Position Labels (ARINC 429 ATTACHMENT 2 to ARINC SPECIFICATION 429 PART 1)
    constexpr uint8_t INS_PRESENT_POSITION_LAT_COARSE = 0310;     // Label 310: Present Position Latitude (coarse)
    constexpr uint8_t INS_PRESENT_POSITION_LAT_FINE = 0120;       // Label 120: Present Position Latitude (fine)
    constexpr uint8_t INS_PRESENT_POSITION_LON_COARSE = 0311;     // Label 311: Present Position Longitude (coarse)
    constexpr uint8_t INS_PRESENT_POSITION_LON_FINE = 0121;       // Label 121: Present Position Longitude (fine)
    constexpr uint8_t INS_ALTITUDE_ABOVE_MSL = 0312;              // Label 312: INS Altitude above MSL
    constexpr uint8_t INS_ALTITUDE_RATE = 0313;                   // Label 313: INS Altitude Rate (vertical speed)
    constexpr uint8_t INS_BARO_CORRECTED_ALTITUDE = 0203;         // Label 203: Barometric Corrected Altitude

    // INS Velocity Labels
    constexpr uint8_t INS_GROUND_SPEED = 0361;                    // Label 361: Ground Speed
    constexpr uint8_t INS_TRACK_ANGLE_TRUE = 0362;                // Label 362: Track Angle True
    constexpr uint8_t INS_TRACK_ANGLE_MAG = 0314;                 // Label 314: Track Angle Magnetic
    constexpr uint8_t INS_DRIFT_ANGLE = 0315;                     // Label 315: Drift Angle
    constexpr uint8_t INS_NORTH_SOUTH_VELOCITY = 0366;            // Label 366: North/South Velocity Component
    constexpr uint8_t INS_EAST_WEST_VELOCITY = 0367;              // Label 367: East/West Velocity Component
    constexpr uint8_t INS_VERTICAL_VELOCITY = 0370;               // Label 370: Vertical Velocity
    constexpr uint8_t INS_ALONG_TRACK_ACCELERATION = 0331;        // Label 331: Along Track Acceleration
    constexpr uint8_t INS_CROSS_TRACK_ACCELERATION = 0332;        // Label 332: Cross Track Acceleration
    constexpr uint8_t INS_VERTICAL_ACCELERATION = 0333;           // Label 333: Vertical Acceleration

    // INS Attitude Labels (AHRS Reference Data)
    constexpr uint8_t INS_PITCH_ANGLE = 0324;                     // Label 324: Pitch Angle
    constexpr uint8_t INS_ROLL_ANGLE = 0325;                      // Label 325: Roll Angle (Bank Angle)
    constexpr uint8_t INS_TRUE_HEADING = 0314;                    // Label 314: True Heading
    constexpr uint8_t INS_MAGNETIC_HEADING = 0320;                // Label 320: Magnetic Heading
    constexpr uint8_t INS_PLATFORM_HEADING = 0316;                // Label 316: Platform Heading
    constexpr uint8_t INS_TRACK_ANGLE = 0317;                     // Label 317: Track Angle
    constexpr uint8_t INS_WIND_SPEED = 0315;                      // Label 315: Wind Speed
    constexpr uint8_t INS_WIND_DIRECTION = 0316;                  // Label 316: Wind Direction

    // INS Body Rate Labels
    constexpr uint8_t INS_BODY_PITCH_RATE = 0326;                 // Label 326: Body Pitch Rate (q)
    constexpr uint8_t INS_BODY_ROLL_RATE = 0327;                  // Label 327: Body Roll Rate (p)
    constexpr uint8_t INS_BODY_YAW_RATE = 0330;                   // Label 330: Body Yaw Rate (r)
    constexpr uint8_t INS_BODY_LONGITUDINAL_ACCEL = 0331;         // Label 331: Body Longitudinal Acceleration (Ax)
    constexpr uint8_t INS_BODY_LATERAL_ACCEL = 0332;              // Label 332: Body Lateral Acceleration (Ay)
    constexpr uint8_t INS_BODY_NORMAL_ACCEL = 0333;               // Label 333: Body Normal Acceleration (Az)

    // INS Status and Quality Labels
    constexpr uint8_t INS_SYSTEM_STATUS = 0270;                   // Label 270: INS System Status Word
    constexpr uint8_t INS_ALIGNMENT_STATUS = 0271;                // Label 271: INS Alignment Status
    constexpr uint8_t INS_MODE_STATUS = 0272;                     // Label 272: INS Mode Status
    constexpr uint8_t INS_DISCRETE_WORD_1 = 0273;                 // Label 273: INS Discrete Word 1
    constexpr uint8_t INS_DISCRETE_WORD_2 = 0274;                 // Label 274: INS Discrete Word 2
    constexpr uint8_t INS_EQUIPMENT_ID = 0275;                    // Label 275: Equipment Identification
    constexpr uint8_t INS_BIT_STATUS = 0276;                      // Label 276: Built In Test Status
    constexpr uint8_t INS_POSITION_QUALITY = 0277;                // Label 277: Position Quality Indicator

    // INS Wander Angle and Navigation Errors
    constexpr uint8_t INS_WANDER_ANGLE = 0334;                    // Label 334: Wander Angle
    constexpr uint8_t INS_CROSS_TRACK_DEVIATION = 0335;           // Label 335: Cross Track Deviation
    constexpr uint8_t INS_ALONG_TRACK_DISTANCE = 0336;            // Label 336: Along Track Distance
    constexpr uint8_t INS_DESIRED_TRACK = 0337;                   // Label 337: Desired Track Angle
    constexpr uint8_t INS_DISTANCE_TO_GO = 0340;                  // Label 340: Distance To Go

    // INS Time and Synchronization
    constexpr uint8_t INS_UTC_TIME_COARSE = 0125;                 // Label 125: UTC Time (coarse)
    constexpr uint8_t INS_UTC_TIME_FINE = 0126;                   // Label 126: UTC Time (fine)
    constexpr uint8_t INS_TIME_TO_GO = 0341;                      // Label 341: Time To Go to Waypoint

    // Update rates per ARINC 429 (in Hz)
    constexpr double POSITION_UPDATE_RATE_HZ = 25.0;
    constexpr double VELOCITY_UPDATE_RATE_HZ = 50.0;
    constexpr double ATTITUDE_UPDATE_RATE_HZ = 50.0;
    constexpr double RATE_UPDATE_RATE_HZ = 50.0;
    constexpr double STATUS_UPDATE_RATE_HZ = 10.0;
}

namespace arinc429_gps_labels {

    // GPS Position Labels (ARINC 743A-3 GPS Receiver)
    constexpr uint8_t GPS_LATITUDE_COARSE = 0110;                 // Label 110: GPS Latitude (coarse)
    constexpr uint8_t GPS_LATITUDE_FINE = 0111;                   // Label 111: GPS Latitude (fine)
    constexpr uint8_t GPS_LONGITUDE_COARSE = 0112;                // Label 112: GPS Longitude (coarse)
    constexpr uint8_t GPS_LONGITUDE_FINE = 0113;                  // Label 113: GPS Longitude (fine)
    // These project labels carry one ordered four word position transaction.
    constexpr uint8_t GPS_POSITION_LATITUDE_COARSE = 192;
    constexpr uint8_t GPS_POSITION_LATITUDE_FINE = 193;
    constexpr uint8_t GPS_POSITION_LONGITUDE_COARSE = 194;
    constexpr uint8_t GPS_POSITION_LONGITUDE_FINE = 195;
    constexpr std::array<uint8_t, 4> GPS_POSITION_WORD_LABELS = {
        GPS_POSITION_LATITUDE_COARSE,
        GPS_POSITION_LATITUDE_FINE,
        GPS_POSITION_LONGITUDE_COARSE,
        GPS_POSITION_LONGITUDE_FINE};
    constexpr bool isGPSPositionWordLabel(uint8_t label) {
        return label >= GPS_POSITION_LATITUDE_COARSE &&
               label <= GPS_POSITION_LONGITUDE_FINE;
    }
    constexpr uint8_t GPS_ALTITUDE_HAE = 0076;                    // Label 076: GPS Height Above Ellipsoid
    constexpr uint8_t GPS_ALTITUDE_MSL = 0370;                    // Label 370: GPS Altitude above MSL
    constexpr uint8_t GPS_GEOMETRIC_ALTITUDE = 0371;              // Label 371: GPS Geometric Altitude
    constexpr uint8_t GPS_GEOID_SEPARATION = 0372;                // Label 372: GPS Geoid Separation

    // GPS Velocity Labels
    constexpr uint8_t GPS_GROUND_SPEED = 0312;                    // Label 312: GPS Ground Speed
    constexpr uint8_t GPS_TRACK_ANGLE_TRUE = 0313;                // Label 313: GPS Track Angle True
    constexpr uint8_t GPS_VERTICAL_VELOCITY = 0165;               // Label 165: GPS Vertical Velocity
    constexpr uint8_t GPS_NORTH_VELOCITY = 0174;                  // Label 174: GPS North Velocity
    constexpr uint8_t GPS_EAST_VELOCITY = 0175;                   // Label 175: GPS East Velocity
    constexpr uint8_t GPS_DOWN_VELOCITY = 0176;                   // Label 176: GPS Down Velocity

    // GPS Accuracy and Quality Labels
    constexpr uint8_t GPS_HORIZONTAL_FOM = 0101;                  // Label 101: Horizontal Figure of Merit
    constexpr uint8_t GPS_VERTICAL_FOM = 0247;                    // Label 247: Vertical Figure of Merit
    constexpr uint8_t GPS_HDOP = 0377;                            // Label 377: Horizontal Dilution of Precision
    constexpr uint8_t GPS_VDOP = 0374;                            // Label 374: Vertical Dilution of Precision
    constexpr uint8_t GPS_PDOP = 0375;                            // Label 375: Position Dilution of Precision
    constexpr uint8_t GPS_TDOP = 0376;                            // Label 376: Time Dilution of Precision
    constexpr uint8_t GPS_HPL = 0136;                             // Label 136: Horizontal Protection Level
    constexpr uint8_t GPS_VPL = 0137;                             // Label 137: Vertical Protection Level
    constexpr uint8_t GPS_HFOM = 0247;                            // Label 247: Horizontal Figure of Merit
    constexpr uint8_t GPS_VFOM = 0373;                            // Label 373: Vertical Figure of Merit
    constexpr uint8_t GPS_EPU = 0075;                             // Label 075: Estimated Position Uncertainty

    // GPS Satellite Information Labels
    constexpr uint8_t GPS_SATELLITES_IN_VIEW = 0273;              // Label 273: Number of Satellites in View
    constexpr uint8_t GPS_SATELLITES_USED = 0274;                 // Label 274: Number of Satellites Used in Solution
    constexpr uint8_t GPS_SATELLITE_ID_1_4 = 0260;                // Label 260: Satellite IDs 1 through 4
    constexpr uint8_t GPS_SATELLITE_ID_5_8 = 0261;                // Label 261: Satellite IDs 5 through 8
    constexpr uint8_t GPS_SATELLITE_ID_9_12 = 0262;               // Label 262: Satellite IDs 9 through 12
    constexpr uint8_t GPS_SATELLITE_SNR_1_4 = 0263;               // Label 263: Satellite SNR 1 through 4
    constexpr uint8_t GPS_SATELLITE_SNR_5_8 = 0264;               // Label 264: Satellite SNR 5 through 8

    // GPS Time Labels
    constexpr uint8_t GPS_UTC_TIME_HOURS_MIN = 0150;              // Label 150: UTC Time Hours and Minutes
    constexpr uint8_t GPS_UTC_TIME_SECONDS = 0140;                // Label 140: UTC Time Seconds
    constexpr uint8_t GPS_DATE = 0260;                            // Label 260: GPS Date (Day/Month/Year)
    constexpr uint8_t GPS_TIME_TO_FIRST_FIX = 0265;               // Label 265: Time to First Fix
    constexpr uint8_t GPS_LEAP_SECONDS = 0266;                    // Label 266: GPS Leap Seconds

    // GPS Status and Health Labels
    constexpr uint8_t GPS_SENSOR_STATUS = 0270;                   // Label 270: GPS Sensor Status Word
    constexpr uint8_t GPS_RECEIVER_STATUS = 0271;                 // Label 271: GPS Receiver Status
    constexpr uint8_t GPS_FIX_TYPE = 0272;                        // Label 272: GPS Fix Type (2D/3D/DGPS)
    constexpr uint8_t GPS_RAIM_STATUS = 0275;                     // Label 275: RAIM Status and Availability
    constexpr uint8_t GPS_INTEGRITY_STATUS = 0276;                // Label 276: GPS Integrity Status
    constexpr uint8_t GPS_FAULT_DETECTION = 0277;                 // Label 277: GPS Fault Detection Status
    constexpr uint8_t GPS_BIT_STATUS = 0350;                      // Label 350: GPS Built In Test Status
    constexpr uint8_t GPS_EQUIPMENT_ID = 0351;                    // Label 351: GPS Equipment Identification

    // GPS Differential Correction Labels
    constexpr uint8_t GPS_DGPS_STATION_ID = 0352;                 // Label 352: DGPS Station ID
    constexpr uint8_t GPS_DGPS_AGE = 0353;                        // Label 353: DGPS Correction Age
    constexpr uint8_t GPS_SBAS_STATUS = 0354;                     // Label 354: SBAS (WAAS/EGNOS) Status
    constexpr uint8_t GPS_RTK_STATUS = 0355;                      // Label 355: RTK Status

    // GPS Magnetic Variation
    constexpr uint8_t GPS_MAGNETIC_VARIATION = 0014;              // Label 014: Magnetic Variation

    // Update rates per ARINC 429 (in Hz)
    constexpr double POSITION_UPDATE_RATE_HZ = 10.0;
    constexpr double VELOCITY_UPDATE_RATE_HZ = 10.0;
    constexpr double ACCURACY_UPDATE_RATE_HZ = 1.0;
    constexpr double STATUS_UPDATE_RATE_HZ = 1.0;
    constexpr double TIME_UPDATE_RATE_HZ = 1.0;
}

// Integrated INS/GPS Label Set for Tightly Coupled Navigation
namespace arinc429_ins_gps_integrated_labels {

    // Integrated Navigation Solution Labels
    constexpr uint8_t HYBRID_LATITUDE = 0310;                     // Label 310: Hybrid INS/GPS Latitude
    constexpr uint8_t HYBRID_LONGITUDE = 0311;                    // Label 311: Hybrid INS/GPS Longitude
    constexpr uint8_t HYBRID_ALTITUDE = 0312;                     // Label 312: Hybrid INS/GPS Altitude
    constexpr uint8_t HYBRID_GROUND_SPEED = 0147;                 // Label 147: Hybrid Ground Speed
    constexpr uint8_t HYBRID_TRACK_ANGLE = 0313;                  // Label 313: Hybrid Track Angle
    constexpr uint8_t HYBRID_VERTICAL_VELOCITY = 0165;            // Label 165: Hybrid Vertical Velocity
    constexpr uint8_t HYBRID_TRUE_HEADING = 0314;                 // Label 314: Hybrid True Heading

    // Integration Status Labels
    constexpr uint8_t INTEGRATION_MODE = 0360;                    // Label 360: INS/GPS Integration Mode
    constexpr uint8_t FILTER_INNOVATION = 0361;                   // Label 361: Kalman Filter Innovation
    constexpr uint8_t POSITION_ERROR_ESTIMATE = 0362;             // Label 362: Position Error Estimate
    constexpr uint8_t VELOCITY_ERROR_ESTIMATE = 0363;             // Label 363: Velocity Error Estimate
    constexpr uint8_t ATTITUDE_ERROR_ESTIMATE = 0364;             // Label 364: Attitude Error Estimate
    constexpr uint8_t INTEGRATION_STATUS = 0365;                  // Label 365: Integration System Status

    // Aiding Source Selection
    constexpr uint8_t AIDING_SOURCE_STATUS = 0250;                // Label 250: Navigation Aiding Source Status
    constexpr uint8_t GPS_AIDING_AVAILABLE = 0251;                // Label 251: GPS Aiding Available
    constexpr uint8_t INS_DEGRADATION_STATUS = 0252;              // Label 252: INS Degradation Status
    constexpr uint8_t TIME_SINCE_LAST_GPS = 0253;                 // Label 253: Time Since Last GPS Update
}

// INS/GPS Data Resolution and Scaling Factors per ARINC 429
struct ARINC429INSGPSScaling {
    // Position scaling (BNR format)
    static constexpr double LATITUDE_SCALE_DEG = 180.0 / (1 << 20);      // 180/2^20 deg LSB
    static constexpr double LONGITUDE_SCALE_DEG = 180.0 / (1 << 20);     // 180/2^20 deg LSB
    static constexpr double LATITUDE_FINE_SCALE_DEG = 180.0 / (1 << 30); // Fine resolution
    static constexpr double LONGITUDE_FINE_SCALE_DEG = 180.0 / (1 << 30);
    static constexpr double ALTITUDE_SCALE_FT = 0.125;                    // 0.125 ft LSB
    static constexpr double ALTITUDE_MSL_SCALE_FT = 1.0;                  // 1 ft LSB

    // Velocity scaling
    static constexpr double GROUND_SPEED_SCALE_KTS = 0.125;              // 0.125 knots LSB
    static constexpr double VERTICAL_SPEED_SCALE_FPM = 1.0;              // 1 ft/min LSB
    static constexpr double VELOCITY_COMPONENT_SCALE_KTS = 0.125;        // 0.125 knots LSB

    // Attitude scaling
    static constexpr double PITCH_SCALE_DEG = 180.0 / (1 << 14);         // ~0.011 deg LSB
    static constexpr double ROLL_SCALE_DEG = 180.0 / (1 << 14);          // ~0.011 deg LSB
    static constexpr double HEADING_SCALE_DEG = 180.0 / (1 << 14);       // ~0.011 deg LSB
    static constexpr double TRACK_ANGLE_SCALE_DEG = 180.0 / (1 << 14);   // ~0.011 deg LSB

    // Rate scaling
    static constexpr double BODY_RATE_SCALE_DPS = 128.0 / (1 << 14);     // deg/s LSB
    static constexpr double ACCEL_SCALE_G = 4.0 / (1 << 14);             // 4g full scale
    static constexpr uint32_t ACCEL_DATA_MASK = (1U << 19) - 1U;
    static constexpr uint32_t ACCEL_SIGN_BIT = 1U << 18;
    static constexpr int32_t ACCEL_MIN_CODE = -(1 << 18);
    static constexpr int32_t ACCEL_MAX_CODE = (1 << 18) - 1;

    // GPS specific scaling
    static constexpr double HDOP_SCALE = 0.1;                             // 0.1 LSB
    static constexpr double FOM_SCALE_M = 0.1;                            // 0.1 meters LSB
    static constexpr double PROTECTION_LEVEL_SCALE_M = 0.01;              // 0.01 meters LSB

    // Time scaling
    static constexpr double TIME_SCALE_SEC = 0.001;                       // 1 ms LSB
};

// INS/GPS Data Validity Requirements per DO-178C/DO-254
struct ARINC429INSGPSValidityRequirements {
    // Maximum age for valid data (ms)
    static constexpr uint32_t MAX_POSITION_AGE_MS = 100;          // PR-SIF-04 derived
    static constexpr uint32_t MAX_VELOCITY_AGE_MS = 50;
    static constexpr uint32_t MAX_ATTITUDE_AGE_MS = 25;
    static constexpr uint32_t MAX_RATE_AGE_MS = 20;
    static constexpr uint32_t MAX_GPS_POSITION_AGE_MS = 200;
    static constexpr uint32_t MAX_GPS_FIX_AGE_MS = 1000;
    static constexpr uint32_t MAX_POSITION_WORD_SKEW_MS = 20;

    // Minimum update rates (Hz) per PR-SIF-01
    static constexpr double MIN_POSITION_RATE_HZ = 10.0;
    static constexpr double MIN_VELOCITY_RATE_HZ = 25.0;
    static constexpr double MIN_ATTITUDE_RATE_HZ = 50.0;          // PR-SIF-06
    static constexpr double MIN_RATE_RATE_HZ = 50.0;
    static constexpr double MIN_GPS_UPDATE_RATE_HZ = 5.0;

    // Range validity per DR-SIF-01
    static constexpr double MIN_LATITUDE_DEG = -90.0;
    static constexpr double MAX_LATITUDE_DEG = 90.0;
    static constexpr double MIN_LONGITUDE_DEG = -180.0;
    static constexpr double MAX_LONGITUDE_DEG = 180.0;
    static constexpr double MIN_ALTITUDE_FT = -2000.0;
    static constexpr double MAX_ALTITUDE_FT = 100000.0;
    static constexpr double MIN_GROUND_SPEED_KTS = 0.0;
    static constexpr double MAX_GROUND_SPEED_KTS = 600.0;
    static constexpr double MIN_VERTICAL_SPEED_FPM = -10000.0;
    static constexpr double MAX_VERTICAL_SPEED_FPM = 10000.0;
    static constexpr double MIN_PITCH_DEG = -90.0;
    static constexpr double MAX_PITCH_DEG = 90.0;
    static constexpr double MIN_ROLL_DEG = -180.0;
    static constexpr double MAX_ROLL_DEG = 180.0;

    // Accuracy requirements per PR-SIF-03, PR-SIF-06, PR-SIF-07
    static constexpr double MAX_HORIZONTAL_POSITION_ERROR_M = 10.0;
    static constexpr double MAX_ATTITUDE_ERROR_DEG = 0.5;         // PR-SIF-06
    static constexpr double MAX_HEADING_ERROR_DEG = 1.0;          // PR-SIF-07
};

// INS/GPS ARINC 429 word structure for type safe access
struct ARINC429INSWord : public avionics::ARINC429Word {
    // INS specific data extraction
    double getLatitudeDeg() const;
    double getLongitudeDeg() const;
    double getAltitudeFt() const;
    double getGroundSpeedKts() const;
    double getTrackAngleDeg() const;
    double getVerticalSpeedFpm() const;
    double getPitchDeg() const;
    double getRollDeg() const;
    double getHeadingDeg() const;
    double getBodyPitchRateDps() const;
    double getBodyRollRateDps() const;
    double getBodyYawRateDps() const;
    double getAccelerationG(uint8_t axis) const;

    // Encoding methods
    void setLatitudeDeg(double lat_deg);
    void setLongitudeDeg(double lon_deg);
    void setAltitudeFt(double alt_ft);
    void setGroundSpeedKts(double gs_kts);
    void setTrackAngleDeg(double track_deg);
    void setVerticalSpeedFpm(double vs_fpm);
    void setPitchDeg(double pitch_deg);
    void setRollDeg(double roll_deg);
    void setHeadingDeg(double hdg_deg);
    void setBodyRateDps(double rate_dps);
    void setAccelerationG(double accel_g);

    // Validity check per DR-SIF-01
    bool isINSDataValid() const;
};

struct ARINC429GPSWord : public avionics::ARINC429Word {
    // GPS specific data extraction
    double getGPSLatitudeDeg() const;
    double getGPSLongitudeDeg() const;
    double getGPSAltitudeFt() const;
    double getGPSGroundSpeedKts() const;
    double getGPSTrackAngleDeg() const;
    double getGPSVerticalVelocityFpm() const;
    double getHDOP() const;
    double getVDOP() const;
    double getPDOP() const;
    uint8_t getSatellitesInView() const;
    uint8_t getSatellitesUsed() const;
    double getHorizontalProtectionLevelM() const;
    double getVerticalProtectionLevelM() const;
    double getHorizontalFigureOfMeritM() const;

    // Encoding methods
    void setGPSLatitudeDeg(double lat_deg);
    void setGPSLongitudeDeg(double lon_deg);
    void setGPSAltitudeFt(double alt_ft);
    void setGPSGroundSpeedKts(double gs_kts);
    void setGPSVerticalVelocityFpm(double vv_fpm);
    void setHDOP(double hdop);
    void setVDOP(double vdop);
    void setSatelliteCount(uint8_t in_view, uint8_t used);
    void setProtectionLevels(double hpl_m, double vpl_m);

    // GPS fix type enumeration
    enum class GPSFixType : uint8_t {
        NO_FIX = 0,
        FIX_2D = 1,
        FIX_3D = 2,
        DGPS_2D = 3,
        DGPS_3D = 4,
        RTK_FLOAT = 5,
        RTK_FIXED = 6,
        DEAD_RECKONING = 7
    };

    GPSFixType getFixType() const;
    void setFixType(GPSFixType fix_type);

    // Validity checks per DR-SIF-01
    bool isGPSDataValid() const;
    bool isGPSIntegrityValid() const;
    bool isRAIMAvailable() const;
};

struct ARINC429GPSCoordinateComponents {
    int32_t whole_degrees{0};
    int32_t fractional_counts{0};
};

class ARINC429GPSCoordinateCodec {
public:
    using PositionWords = std::array<avionics::ARINC429Word,
                                     arinc429_gps_labels::GPS_POSITION_WORD_LABELS.size()>;
    // Fractional values use signed counts with 18 binary places per degree.
    static constexpr int32_t FRACTIONAL_COUNTS_PER_DEGREE = 1 << 18;

    static bool encodePosition(double latitude_deg, double longitude_deg,
                               PositionWords& words, uint8_t sdi = 0) noexcept;
    static bool encodeLatitude(double latitude_deg,
                               ARINC429GPSCoordinateComponents& components) noexcept;
    static bool encodeLongitude(double longitude_deg,
                                ARINC429GPSCoordinateComponents& components) noexcept;
    static bool decodeLatitude(int32_t whole_degrees,
                               int32_t fractional_counts,
                               double& latitude_deg) noexcept;
    static bool decodeLongitude(int32_t whole_degrees,
                                int32_t fractional_counts,
                                double& longitude_deg) noexcept;

private:
    static bool encode(double coordinate_deg,
                       double minimum_deg,
                       double maximum_deg,
                       ARINC429GPSCoordinateComponents& components) noexcept;
    static bool decode(int32_t whole_degrees,
                       int32_t fractional_counts,
                       double minimum_deg,
                       double maximum_deg,
                       double& coordinate_deg) noexcept;
};

// INS/GPS sensor input adapter interface for IR-SIF-02 compliance
class ARINC429INSGPSAdapter {
public:
    struct Config {
        uint8_t num_ins_channels = 2;                             // SR-SIF-06
        uint8_t num_gps_channels = 2;
        bool enable_ins_voting = true;
        bool enable_gps_voting = true;
        bool enable_ins_gps_fusion = true;
        double min_update_rate_hz = 50.0;                         // IR-FCC-01
        std::chrono::milliseconds stale_data_timeout{100};
        std::chrono::milliseconds fault_detection_timeout{200};   // PR-SIF-05
        std::chrono::milliseconds annunciation_timeout{500};      // SR-SIF-07

        // Validation thresholds per DR-SIF-01
        double max_ins_attitude_discrepancy_deg = 1.0;
        double max_ins_position_discrepancy_m = 50.0;
        double max_gps_position_discrepancy_m = 20.0;
        double max_ins_velocity_discrepancy_mps = 2.0;
    };

    // INS channel data
    struct INSChannelData {
        uint8_t channel_id;
        bool is_valid;
        bool is_aligned;
        double latitude_deg;
        double longitude_deg;
        double altitude_ft;
        double pitch_deg;
        double roll_deg;
        double heading_deg;
        double pitch_rate_dps;
        double roll_rate_dps;
        double yaw_rate_dps;
        double ground_speed_kts;
        double track_angle_deg;
        double vertical_speed_fpm;
        double north_velocity_kts;
        double east_velocity_kts;
        double down_velocity_kts;
        double longitudinal_accel_g;
        double lateral_accel_g;
        double normal_accel_g;
        avionics::ARINC429SSM ssm;
        std::chrono::steady_clock::time_point last_update;
    };

    // GPS channel data
    struct GPSChannelData {
        uint8_t channel_id;
        bool is_valid;
        ARINC429GPSWord::GPSFixType fix_type;
        double latitude_deg;
        double longitude_deg;
        double altitude_msl_ft;
        double ground_speed_kts;
        double track_angle_deg;
        double vertical_velocity_fpm;
        double north_velocity_kts;
        double east_velocity_kts;
        double down_velocity_kts;
        double hdop;
        double vdop;
        double pdop;
        uint8_t satellites_in_view;
        uint8_t satellites_used;
        double horizontal_fom_m;
        double vertical_fom_m;
        double horizontal_protection_level_m;
        double vertical_protection_level_m;
        bool raim_available;
        bool raim_active;
        bool integrity_valid;
        avionics::ARINC429SSM ssm;
        std::chrono::steady_clock::time_point last_update;
    };

    // Fused navigation solution
    struct FusedNavigationData {
        // Position
        double latitude_deg;
        double longitude_deg;
        double altitude_ft;

        // Velocity
        double ground_speed_kts;
        double track_angle_deg;
        double vertical_speed_fpm;
        double north_velocity_kts;
        double east_velocity_kts;
        double down_velocity_kts;

        // Attitude
        double pitch_deg;
        double roll_deg;
        double heading_deg;

        // Body rates
        double pitch_rate_dps;
        double roll_rate_dps;
        double yaw_rate_dps;

        // Accelerations
        double longitudinal_accel_g;
        double lateral_accel_g;
        double normal_accel_g;

        // Quality indicators
        double horizontal_accuracy_m;
        double vertical_accuracy_m;
        double attitude_accuracy_deg;
        double heading_accuracy_deg;
        uint8_t gps_satellites_used;
        bool gps_available;
        bool ins_aligned;
        bool navigation_valid;

        // Source tracking
        bool position_from_gps;
        bool velocity_from_gps;
        bool attitude_from_ins;
        bool rates_from_ins;

        std::chrono::steady_clock::time_point timestamp;
    };

    // Compliance status for IR-SIF-02
    struct ComplianceStatus {
        bool ir_sif_02_compliant;
        bool all_ins_channels_receiving;
        bool all_gps_channels_receiving;
        bool fusion_operational;
        bool update_rate_met;
        double current_ins_update_rate_hz;
        double current_gps_update_rate_hz;
        uint64_t ins_words_received;
        uint64_t gps_words_received;
        uint64_t ins_parity_errors;
        uint64_t gps_parity_errors;
        uint64_t ins_stale_events;
        uint64_t gps_stale_events;
        std::string compliance_details;
    };

    ARINC429INSGPSAdapter();
    explicit ARINC429INSGPSAdapter(const Config& config);
    ~ARINC429INSGPSAdapter();

    // Initialization
    StatusCode initialize();
    StatusCode shutdown();
    bool isInitialized() const;

    // ARINC 429 interface connection
    StatusCode connectINSInterface(uint8_t channel, std::shared_ptr<avionics::ARINC429Interface> interface);
    StatusCode connectGPSInterface(uint8_t channel, std::shared_ptr<avionics::ARINC429Interface> interface);
    StatusCode disconnectINSInterface(uint8_t channel);
    StatusCode disconnectGPSInterface(uint8_t channel);

    // Data access
    INSChannelData getINSChannelData(uint8_t channel) const;
    GPSChannelData getGPSChannelData(uint8_t channel) const;
    FusedNavigationData getFusedNavigationData() const;

    // Voting and validation per SR-SIF-06
    INSChannelData getVotedINSData() const;
    GPSChannelData getVotedGPSData() const;

    // Compliance verification per IR-SIF-02
    ComplianceStatus getComplianceStatus() const;
    bool isIRSIF02Compliant() const;
    std::string generateComplianceReport() const;
    bool generateHTMLComplianceReport(const std::string& filename) const;

    // Label registration and processing
    void processINSWord(uint8_t channel, const avionics::ARINC429Word& word);
    void processGPSWord(uint8_t channel, const avionics::ARINC429Word& word);

    // Callbacks
    void setINSDataCallback(std::function<void(uint8_t, const INSChannelData&)> callback);
    void setGPSDataCallback(std::function<void(uint8_t, const GPSChannelData&)> callback);
    void setFusedDataCallback(std::function<void(const FusedNavigationData&)> callback);
    void setFaultCallback(std::function<void(const std::string&)> callback);

    // Statistics
    void resetStatistics();
    uint64_t getTotalWordsReceived() const;

private:
    class Implementation;
    std::unique_ptr<Implementation> pImpl_;
};

// Factory for creating configured INS/GPS adapters
class ARINC429INSGPSAdapterFactory {
public:
    static std::unique_ptr<ARINC429INSGPSAdapter> createDualChannel();
    static std::unique_ptr<ARINC429INSGPSAdapter> createTripleChannel();
    static std::unique_ptr<ARINC429INSGPSAdapter> create(const ARINC429INSGPSAdapter::Config& config);
};

// Utility functions for INS/GPS ARINC 429 processing
namespace arinc429_ins_gps_utils {

    // Label identification
    bool isINSLabel(uint8_t label);
    bool isGPSLabel(uint8_t label);
    bool isPositionLabel(uint8_t label);
    bool isVelocityLabel(uint8_t label);
    bool isAttitudeLabel(uint8_t label);
    bool isRateLabel(uint8_t label);
    bool isStatusLabel(uint8_t label);

    // Critical label identification for DAL requirements
    bool isCriticalINSLabel(uint8_t label);
    bool isCriticalGPSLabel(uint8_t label);

    // Recommended update rates
    std::chrono::milliseconds getRecommendedUpdateRate(uint8_t label);
    double getRecommendedUpdateRateHz(uint8_t label);

    // Data conversion utilities
    double decodeLatitude(uint32_t data, bool fine_resolution = false);
    double decodeLongitude(uint32_t data, bool fine_resolution = false);
    double decodeAltitude(uint32_t data);
    double decodeVelocity(uint32_t data);
    double decodeAttitude(uint32_t data);
    double decodeRate(uint32_t data);
    double decodeAcceleration(uint32_t data);
    double decodeDOP(uint32_t data);

    uint32_t encodeLatitude(double lat_deg, bool fine_resolution = false);
    uint32_t encodeLongitude(double lon_deg, bool fine_resolution = false);
    uint32_t encodeAltitude(double alt_ft);
    uint32_t encodeVelocity(double vel);
    uint32_t encodeAttitude(double angle_deg);
    uint32_t encodeRate(double rate_dps);
    uint32_t encodeAcceleration(double accel_g);

    // Validation utilities per DR-SIF-01
    bool validateINSPosition(double lat_deg, double lon_deg, double alt_ft);
    bool validateINSVelocity(double gs_kts, double vs_fpm);
    bool validateINSAttitude(double pitch_deg, double roll_deg, double hdg_deg);
    bool validateINSRates(double p_dps, double q_dps, double r_dps);
    bool validateGPSPosition(double lat_deg, double lon_deg, double alt_ft);
    bool validateGPSQuality(double hdop, double vdop, uint8_t sats_used);

    // Cross sensor comparison per DR-SIF-01
    bool compareINSChannels(const ARINC429INSGPSAdapter::INSChannelData& ch1,
                           const ARINC429INSGPSAdapter::INSChannelData& ch2,
                           double max_position_diff_m,
                           double max_attitude_diff_deg);
    bool compareGPSChannels(const ARINC429INSGPSAdapter::GPSChannelData& ch1,
                           const ARINC429INSGPSAdapter::GPSChannelData& ch2,
                           double max_position_diff_m);

    // Label name lookup for diagnostics
    std::string getINSLabelName(uint8_t label);
    std::string getGPSLabelName(uint8_t label);
}

} // namespace ap
