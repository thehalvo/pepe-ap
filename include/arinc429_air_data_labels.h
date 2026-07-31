#pragma once

// ARINC 429 Air Data Label Definitions
// IR-SIF-01 Compliance Implementation
//
// Provides explicit ARINC 429 label number definitions for Air Data Computer (ADC)
// per ARINC 429 Specification Parts 1 and 2 (ARINC Characteristic 429P1/P2)
// and ARINC 706 Air Data Computer Characteristics
//
// Implements requirements:
//   IR-SIF-01: Receive pitot static data via ARINC 429 data bus
//   FR-SIF-01: Accept real time data from pitot static systems
//   PR-SIF-01: Process sensor data inputs at minimum 40Hz
//   PR-SIF-02: Maintain airspeed measurement accuracy of plus or minus 3 knots
//   PR-SIF-05: Flag invalid or spurious sensor data within 200ms
//   SR-SIF-01: DAL B for safety critical sensor data reading and validation
//   SR-SIF-04: Built in self tests at power up
//   SR-SIF-05: Periodic built in tests during operation
//   DR-SIF-01: Input data validation including range checks
//
// DAL: B (Hazardous failure condition for air data)

#include <cstdint>
#include <chrono>
#include <array>
#include <string>
#include <functional>
#include "ap_types.h"
#include "arinc_429_interface.h"

namespace ap {

// ARINC 429 Air Data Label Definitions
// Labels are specified in octal per ARINC 429 specification
// SDI field identifies the source equipment (00=All systems, 01=System 1, 10=System 2, 11=System 3)
namespace arinc429_air_data_labels {

    // Primary Air Data Labels (ARINC 429 ATTACHMENT 2, Equipment ID 02x)
    // Airspeed labels
    constexpr uint8_t LABEL_COMPUTED_AIRSPEED = 0206;             // Label 206: Computed Airspeed (IAS/CAS)
    constexpr uint8_t LABEL_IAS = 0206;                           // Alias: Indicated Airspeed
    constexpr uint8_t LABEL_CAS = 0206;                           // Alias: Calibrated Airspeed
    constexpr uint8_t LABEL_TRUE_AIRSPEED = 0210;                 // Label 210: True Airspeed (TAS)
    constexpr uint8_t LABEL_TAS = 0210;                           // Alias: True Airspeed
    constexpr uint8_t LABEL_MACH_NUMBER = 0205;                   // Label 205: Mach Number
    constexpr uint8_t LABEL_MACH = 0205;                          // Alias: Mach Number
    constexpr uint8_t LABEL_MAX_ALLOWABLE_AIRSPEED = 0212;        // Label 212: Maximum Allowable Airspeed (VMO/MMO)
    constexpr uint8_t LABEL_VMO = 0212;                           // Alias: VMO
    constexpr uint8_t LABEL_AIRSPEED_TREND = 0172;                // Label 172: Airspeed Trend

    // Altitude labels
    constexpr uint8_t LABEL_BARO_CORRECTED_ALTITUDE = 0203;       // Label 203: Barometric Corrected Altitude
    constexpr uint8_t LABEL_BARO_ALT = 0203;                      // Alias: Barometric Altitude
    constexpr uint8_t LABEL_PRESSURE_ALTITUDE = 0204;             // Label 204: Pressure Altitude (29.92 in Hg)
    constexpr uint8_t LABEL_PRESSURE_ALT = 0204;                  // Alias: Pressure Altitude
    constexpr uint8_t LABEL_ALTITUDE_RATE = 0212;                 // Label 212: Altitude Rate (combined with VMO)
    constexpr uint8_t LABEL_SELECTED_ALTITUDE = 0103;             // Label 103: Selected Altitude (MCP)
    constexpr uint8_t LABEL_RADIO_HEIGHT = 0164;                  // Label 164: Radio Altitude

    // Vertical Speed labels
    constexpr uint8_t LABEL_INERTIAL_VERTICAL_SPEED = 0212;       // Label 212: Inertial Vertical Speed
    constexpr uint8_t LABEL_BARO_VERTICAL_SPEED = 0165;           // Label 165: Barometric Vertical Speed
    constexpr uint8_t LABEL_VERTICAL_SPEED = 0165;                // Alias: Vertical Speed (ft/min)

    // Pressure labels
    constexpr uint8_t LABEL_TOTAL_PRESSURE = 0203;                // Label 203: Total (Pitot) Pressure
    constexpr uint8_t LABEL_PITOT_PRESSURE = 0203;                // Alias: Pitot Pressure
    constexpr uint8_t LABEL_STATIC_PRESSURE = 0174;               // Label 174: Static Pressure
    constexpr uint8_t LABEL_IMPACT_PRESSURE = 0211;               // Label 211: Impact Pressure (Qc)
    constexpr uint8_t LABEL_DYNAMIC_PRESSURE = 0211;              // Alias: Dynamic Pressure
    constexpr uint8_t LABEL_CORRECTED_STATIC_PRESSURE = 0173;     // Label 173: Corrected Static Pressure (Ps)
    constexpr uint8_t LABEL_BARO_CORRECTION = 0235;               // Label 235: Barometric Correction (QNH/QFE)
    constexpr uint8_t LABEL_QNH = 0235;                           // Alias: QNH setting

    // Temperature labels
    constexpr uint8_t LABEL_TOTAL_AIR_TEMPERATURE = 0213;         // Label 213: Total Air Temperature (TAT)
    constexpr uint8_t LABEL_TAT = 0213;                           // Alias: Total Air Temperature
    constexpr uint8_t LABEL_STATIC_AIR_TEMPERATURE = 0214;        // Label 214: Static Air Temperature (SAT/OAT)
    constexpr uint8_t LABEL_SAT = 0214;                           // Alias: Static Air Temperature
    constexpr uint8_t LABEL_OAT = 0214;                           // Alias: Outside Air Temperature
    constexpr uint8_t LABEL_PROBE_TEMPERATURE = 0215;             // Label 215: Probe Temperature
    constexpr uint8_t LABEL_ISA_DEVIATION = 0216;                 // Label 216: ISA Deviation

    // Angle of Attack labels (per IR-SIF-03)
    constexpr uint8_t LABEL_ANGLE_OF_ATTACK = 0221;               // Label 221: Angle of Attack (AoA)
    constexpr uint8_t LABEL_AOA = 0221;                           // Alias: AoA
    constexpr uint8_t LABEL_ANGLE_OF_SIDESLIP = 0222;             // Label 222: Angle of Sideslip (AoS)
    constexpr uint8_t LABEL_AOS = 0222;                           // Alias: AoS
    constexpr uint8_t LABEL_AOA_RATE = 0223;                      // Label 223: AoA Rate of Change
    constexpr uint8_t LABEL_STALL_WARNING_MARGIN = 0224;          // Label 224: Stall Warning Margin
    constexpr uint8_t LABEL_ALPHA_FLOOR = 0225;                   // Label 225: Alpha Floor Threshold
    constexpr uint8_t LABEL_ALPHA_PROT = 0226;                    // Label 226: Alpha Protection Threshold
    constexpr uint8_t LABEL_ALPHA_MAX = 0227;                     // Label 227: Alpha Max (stall angle)

    // Air Data Computer Status labels
    constexpr uint8_t LABEL_ADC_SYSTEM_STATUS = 0270;             // Label 270: ADC System Status Word
    constexpr uint8_t LABEL_ADC_DISCRETE_1 = 0271;                // Label 271: ADC Discrete Word 1
    constexpr uint8_t LABEL_ADC_DISCRETE_2 = 0272;                // Label 272: ADC Discrete Word 2
    constexpr uint8_t LABEL_ADC_MAINTENANCE = 0273;               // Label 273: ADC Maintenance Discrete
    constexpr uint8_t LABEL_ADC_FAULT_STATUS = 0274;              // Label 274: ADC Fault Status
    constexpr uint8_t LABEL_ADC_EQUIPMENT_ID = 0275;              // Label 275: ADC Equipment Identification
    constexpr uint8_t LABEL_ADC_BIT_STATUS = 0276;                // Label 276: ADC Built In Test Status
    constexpr uint8_t LABEL_HEATER_STATUS = 0271;                 // Label 271: Probe Heater Status (in discrete 1)

    // Derived Air Data labels
    constexpr uint8_t LABEL_AIR_DENSITY = 0230;                   // Label 230: Air Density
    constexpr uint8_t LABEL_DENSITY_ALTITUDE = 0231;              // Label 231: Density Altitude
    constexpr uint8_t LABEL_SPEED_OF_SOUND = 0232;                // Label 232: Speed of Sound
    constexpr uint8_t LABEL_DYNAMIC_PRESSURE_RATIO = 0233;        // Label 233: Dynamic Pressure Ratio

    // Flight Envelope Protection Air Data labels
    constexpr uint8_t LABEL_STALL_SPEED = 0240;                   // Label 240: Stall Speed (current config)
    constexpr uint8_t LABEL_VS0 = 0241;                           // Label 241: VS0 (stall speed, landing config)
    constexpr uint8_t LABEL_VS1 = 0242;                           // Label 242: VS1 (stall speed, clean config)
    constexpr uint8_t LABEL_REFERENCE_SPEED = 0243;               // Label 243: VREF (reference landing speed)
    constexpr uint8_t LABEL_VREF = 0243;                          // Alias: VREF
    constexpr uint8_t LABEL_APPROACH_SPEED = 0244;                // Label 244: VAPP (approach speed)
    constexpr uint8_t LABEL_VAPP = 0244;                          // Alias: VAPP
    constexpr uint8_t LABEL_FLAP_LIMIT_SPEED = 0245;              // Label 245: VFE (flap extension speed)
    constexpr uint8_t LABEL_VFE = 0245;                           // Alias: VFE
    constexpr uint8_t LABEL_GEAR_LIMIT_SPEED = 0246;              // Label 246: VLO/VLE (gear operating speed)
    constexpr uint8_t LABEL_VLE = 0246;                           // Alias: VLE

    // Wind Data labels (from Air Data)
    constexpr uint8_t LABEL_WIND_SPEED = 0315;                    // Label 315: Wind Speed
    constexpr uint8_t LABEL_WIND_DIRECTION = 0316;                // Label 316: Wind Direction (true)
    constexpr uint8_t LABEL_HEADWIND_COMPONENT = 0317;            // Label 317: Headwind Component
    constexpr uint8_t LABEL_CROSSWIND_COMPONENT = 0320;           // Label 320: Crosswind Component

    // Update rates per ARINC 429 (in Hz) per PR-SIF-01
    constexpr double AIRSPEED_UPDATE_RATE_HZ = 50.0;
    constexpr double ALTITUDE_UPDATE_RATE_HZ = 50.0;
    constexpr double VERTICAL_SPEED_UPDATE_RATE_HZ = 25.0;
    constexpr double TEMPERATURE_UPDATE_RATE_HZ = 10.0;
    constexpr double AOA_UPDATE_RATE_HZ = 50.0;
    constexpr double STATUS_UPDATE_RATE_HZ = 10.0;
    constexpr double PRESSURE_UPDATE_RATE_HZ = 50.0;
}

// Air Data Resolution and Scaling Factors per ARINC 429 and ARINC 706
struct ARINC429AirDataScaling {
    // Airspeed scaling (BNR format)
    static constexpr double AIRSPEED_SCALE_KTS = 0.0625;           // 0.0625 knots LSB (16384 counts = 1024 kts)
    static constexpr double MACH_SCALE = 0.000244140625;           // 1/4096 Mach LSB
    static constexpr double TAS_SCALE_KTS = 0.125;                 // 0.125 knots LSB

    // Altitude scaling
    static constexpr double ALTITUDE_SCALE_FT = 0.25;              // 0.25 ft LSB
    static constexpr double ALTITUDE_FINE_SCALE_FT = 0.0625;       // 0.0625 ft LSB (fine resolution)
    static constexpr double PRESSURE_ALTITUDE_SCALE_FT = 1.0;      // 1 ft LSB
    static constexpr double RADIO_ALT_SCALE_FT = 0.125;            // 0.125 ft LSB

    // Vertical speed scaling
    static constexpr double VERTICAL_SPEED_SCALE_FPM = 1.0;        // 1 ft/min LSB
    static constexpr double INERTIAL_VS_SCALE_FPM = 0.5;           // 0.5 ft/min LSB (finer resolution)

    // Pressure scaling
    static constexpr double STATIC_PRESSURE_SCALE_MB = 0.03125;    // 0.03125 mb LSB
    static constexpr double STATIC_PRESSURE_SCALE_HPA = 0.03125;   // 0.03125 hPa LSB
    static constexpr double STATIC_PRESSURE_SCALE_PA = 3.125;      // 3.125 Pa LSB
    static constexpr double IMPACT_PRESSURE_SCALE_MB = 0.03125;    // 0.03125 mb LSB
    static constexpr double BARO_CORRECTION_SCALE_MB = 0.1;        // 0.1 mb LSB (QNH)
    static constexpr double BARO_CORRECTION_SCALE_INHG = 0.005;    // 0.005 inHg LSB

    // Temperature scaling
    static constexpr double TEMPERATURE_SCALE_C = 0.25;            // 0.25 deg C LSB
    static constexpr double TEMPERATURE_FINE_SCALE_C = 0.0625;     // 0.0625 deg C LSB (fine resolution)
    static constexpr double ISA_DEVIATION_SCALE_C = 0.5;           // 0.5 deg C LSB

    // Angle of Attack scaling
    static constexpr double AOA_SCALE_DEG = 180.0 / (1 << 14);     // ~0.011 deg LSB
    static constexpr double AOS_SCALE_DEG = 180.0 / (1 << 14);     // ~0.011 deg LSB
    static constexpr double AOA_RATE_SCALE_DPS = 128.0 / (1 << 14);// deg/s LSB

    // Wind scaling
    static constexpr double WIND_SPEED_SCALE_KTS = 0.125;          // 0.125 knots LSB
    static constexpr double WIND_DIR_SCALE_DEG = 180.0 / (1 << 14);// ~0.011 deg LSB

    // Density and speed of sound
    static constexpr double AIR_DENSITY_SCALE_KGM3 = 0.00001;      // 0.00001 kg/m^3 LSB
    static constexpr double SPEED_OF_SOUND_SCALE_KTS = 0.125;      // 0.125 knots LSB
};

// Air Data Validity Requirements per DO-178C/DO-254 and PR-SIF-02/PR-SIF-05
struct ARINC429AirDataValidityRequirements {
    // Maximum age for valid data (ms) per PR-SIF-04 derived
    static constexpr uint32_t MAX_AIRSPEED_AGE_MS = 50;
    static constexpr uint32_t MAX_ALTITUDE_AGE_MS = 50;
    static constexpr uint32_t MAX_VS_AGE_MS = 100;
    static constexpr uint32_t MAX_TEMPERATURE_AGE_MS = 200;
    static constexpr uint32_t MAX_AOA_AGE_MS = 25;
    static constexpr uint32_t MAX_PRESSURE_AGE_MS = 50;
    static constexpr uint32_t MAX_STATUS_AGE_MS = 1000;

    // Minimum update rates (Hz) per PR-SIF-01
    static constexpr double MIN_AIRSPEED_RATE_HZ = 40.0;
    static constexpr double MIN_ALTITUDE_RATE_HZ = 40.0;
    static constexpr double MIN_VS_RATE_HZ = 10.0;
    static constexpr double MIN_TEMPERATURE_RATE_HZ = 5.0;
    static constexpr double MIN_AOA_RATE_HZ = 40.0;
    static constexpr double MIN_PRESSURE_RATE_HZ = 40.0;

    // Range validity per DR-SIF-01
    static constexpr double MIN_IAS_KTS = 0.0;
    static constexpr double MAX_IAS_KTS = 500.0;
    static constexpr double MIN_TAS_KTS = 0.0;
    static constexpr double MAX_TAS_KTS = 600.0;
    static constexpr double MIN_MACH = 0.0;
    static constexpr double MAX_MACH = 1.2;
    static constexpr double MIN_ALTITUDE_FT = -2000.0;
    static constexpr double MAX_ALTITUDE_FT = 60000.0;
    static constexpr double MIN_VS_FPM = -10000.0;
    static constexpr double MAX_VS_FPM = 10000.0;
    static constexpr double MIN_TEMPERATURE_C = -100.0;
    static constexpr double MAX_TEMPERATURE_C = 100.0;
    static constexpr double MIN_AOA_DEG = -20.0;
    static constexpr double MAX_AOA_DEG = 40.0;
    static constexpr double MIN_STATIC_PRESSURE_HPA = 100.0;       // ~50,000 ft altitude
    static constexpr double MAX_STATIC_PRESSURE_HPA = 1100.0;      // Below sea level

    // Accuracy requirements per PR-SIF-02
    static constexpr double MAX_AIRSPEED_ERROR_KTS = 3.0;          // PR-SIF-02
    static constexpr double MAX_ALTITUDE_ERROR_FT = 50.0;
    static constexpr double MAX_VS_ERROR_FPM = 100.0;
    static constexpr double MAX_TEMPERATURE_ERROR_C = 1.0;
    static constexpr double MAX_AOA_ERROR_DEG = 0.5;

    // Rate of change limits for fault detection per PR-SIF-05
    static constexpr double MAX_AIRSPEED_RATE_KTS_PER_SEC = 50.0;
    static constexpr double MAX_ALTITUDE_RATE_FT_PER_SEC = 500.0;
    static constexpr double MAX_VS_RATE_FPM_PER_SEC = 2000.0;
    static constexpr double MAX_AOA_RATE_DEG_PER_SEC = 30.0;
};

// Air Data ARINC 429 word structure for type safe access
struct ARINC429AirDataWord : public avionics::ARINC429Word {
    // Airspeed data extraction
    double getIndicatedAirspeedKts() const;
    double getCalibratedAirspeedKts() const;
    double getTrueAirspeedKts() const;
    double getMachNumber() const;

    // Altitude data extraction
    double getBaroCorrectedAltitudeFt() const;
    double getPressureAltitudeFt() const;
    double getRadioAltitudeFt() const;

    // Vertical speed extraction
    double getVerticalSpeedFpm() const;
    double getInertialVerticalSpeedFpm() const;

    // Pressure extraction
    double getStaticPressureHpa() const;
    double getImpactPressureHpa() const;
    double getBaroCorrectionHpa() const;
    double getBaroCorrectionInHg() const;

    // Temperature extraction
    double getTotalAirTemperatureC() const;
    double getStaticAirTemperatureC() const;
    double getProbeTemperatureC() const;

    // Angle of Attack extraction
    double getAngleOfAttackDeg() const;
    double getAngleOfSideslipDeg() const;
    double getAoARateDps() const;

    // Wind extraction
    double getWindSpeedKts() const;
    double getWindDirectionDeg() const;

    // Encoding methods
    void setIndicatedAirspeedKts(double ias_kts);
    void setCalibratedAirspeedKts(double cas_kts);
    void setTrueAirspeedKts(double tas_kts);
    void setMachNumber(double mach);
    void setBaroCorrectedAltitudeFt(double alt_ft);
    void setPressureAltitudeFt(double alt_ft);
    void setVerticalSpeedFpm(double vs_fpm);
    void setStaticPressureHpa(double pressure_hpa);
    void setImpactPressureHpa(double pressure_hpa);
    void setTotalAirTemperatureC(double temp_c);
    void setStaticAirTemperatureC(double temp_c);
    void setAngleOfAttackDeg(double aoa_deg);
    void setWindSpeedKts(double wind_kts);
    void setWindDirectionDeg(double wind_deg);

    // Validity check per DR-SIF-01
    bool isAirDataValid() const;
};

// Air Data sensor input adapter interface for IR-SIF-01 compliance
class ARINC429AirDataAdapter {
public:
    struct Config {
        uint8_t num_adc_channels = 2;                              // SR-SIF-06
        uint8_t num_aoa_channels = 2;
        bool enable_adc_voting = true;
        bool enable_aoa_voting = true;
        double min_update_rate_hz = 50.0;                          // IR-FCC-01
        std::chrono::milliseconds stale_data_timeout{100};
        std::chrono::milliseconds fault_detection_timeout{200};    // PR-SIF-05
        std::chrono::milliseconds annunciation_timeout{500};       // SR-SIF-07

        // Validation thresholds per DR-SIF-01
        double max_adc_airspeed_discrepancy_kts = 5.0;
        double max_adc_altitude_discrepancy_ft = 100.0;
        double max_aoa_discrepancy_deg = 1.0;
    };

    // ADC channel data
    struct ADCChannelData {
        uint8_t channel_id;
        bool is_valid;
        double indicated_airspeed_kts;
        double calibrated_airspeed_kts;
        double true_airspeed_kts;
        double mach_number;
        double baro_corrected_altitude_ft;
        double pressure_altitude_ft;
        double vertical_speed_fpm;
        double static_pressure_hpa;
        double impact_pressure_hpa;
        double total_air_temperature_c;
        double static_air_temperature_c;
        double baro_correction_hpa;
        avionics::ARINC429SSM ssm;
        std::chrono::steady_clock::time_point last_update;
    };

    // AoA channel data
    struct AoAChannelData {
        uint8_t channel_id;
        bool is_valid;
        double angle_of_attack_deg;
        double angle_of_sideslip_deg;
        double aoa_rate_dps;
        double stall_margin_deg;
        bool stall_warning_active;
        avionics::ARINC429SSM ssm;
        std::chrono::steady_clock::time_point last_update;
    };

    // Fused air data solution
    struct FusedAirData {
        // Airspeed
        double indicated_airspeed_kts;
        double calibrated_airspeed_kts;
        double true_airspeed_kts;
        double mach_number;

        // Altitude
        double baro_corrected_altitude_ft;
        double pressure_altitude_ft;
        double vertical_speed_fpm;

        // Pressure
        double static_pressure_hpa;
        double impact_pressure_hpa;

        // Temperature
        double total_air_temperature_c;
        double static_air_temperature_c;

        // Angle of Attack
        double angle_of_attack_deg;
        double angle_of_sideslip_deg;
        double stall_margin_deg;

        // Quality indicators
        double airspeed_accuracy_kts;
        double altitude_accuracy_ft;
        double aoa_accuracy_deg;
        uint8_t num_valid_adc_channels;
        uint8_t num_valid_aoa_channels;
        bool air_data_valid;
        bool aoa_valid;

        std::chrono::steady_clock::time_point timestamp;
    };

    // Compliance status for IR-SIF-01
    struct ComplianceStatus {
        bool ir_sif_01_compliant;
        bool all_adc_channels_receiving;
        bool all_aoa_channels_receiving;
        bool fusion_operational;
        bool update_rate_met;
        double current_adc_update_rate_hz;
        double current_aoa_update_rate_hz;
        uint64_t adc_words_received;
        uint64_t aoa_words_received;
        uint64_t adc_parity_errors;
        uint64_t aoa_parity_errors;
        uint64_t adc_stale_events;
        uint64_t aoa_stale_events;
        std::string compliance_details;
    };

    ARINC429AirDataAdapter();
    explicit ARINC429AirDataAdapter(const Config& config);
    ~ARINC429AirDataAdapter();

    // Initialization
    StatusCode initialize();
    StatusCode shutdown();
    bool isInitialized() const;

    // ARINC 429 interface connection
    StatusCode connectADCInterface(uint8_t channel, std::shared_ptr<avionics::ARINC429Interface> interface);
    StatusCode connectAoAInterface(uint8_t channel, std::shared_ptr<avionics::ARINC429Interface> interface);
    StatusCode disconnectADCInterface(uint8_t channel);
    StatusCode disconnectAoAInterface(uint8_t channel);

    // Data access
    ADCChannelData getADCChannelData(uint8_t channel) const;
    AoAChannelData getAoAChannelData(uint8_t channel) const;
    FusedAirData getFusedAirData() const;

    // Voting and validation per SR-SIF-06
    ADCChannelData getVotedADCData() const;
    AoAChannelData getVotedAoAData() const;

    // Compliance verification per IR-SIF-01
    ComplianceStatus getComplianceStatus() const;
    bool isIRSIF01Compliant() const;
    std::string generateComplianceReport() const;
    bool generateHTMLComplianceReport(const std::string& filename) const;

    // Label registration and processing
    void processADCWord(uint8_t channel, const avionics::ARINC429Word& word);
    void processAoAWord(uint8_t channel, const avionics::ARINC429Word& word);

    // Callbacks
    void setADCDataCallback(std::function<void(uint8_t, const ADCChannelData&)> callback);
    void setAoADataCallback(std::function<void(uint8_t, const AoAChannelData&)> callback);
    void setFusedDataCallback(std::function<void(const FusedAirData&)> callback);
    void setFaultCallback(std::function<void(const std::string&)> callback);

    // Statistics
    void resetStatistics();
    uint64_t getTotalWordsReceived() const;

private:
    class Implementation;
    std::unique_ptr<Implementation> pImpl_;
};

// Factory for creating configured Air Data adapters
class ARINC429AirDataAdapterFactory {
public:
    static std::unique_ptr<ARINC429AirDataAdapter> createDualChannel();
    static std::unique_ptr<ARINC429AirDataAdapter> createTripleChannel();
    static std::unique_ptr<ARINC429AirDataAdapter> create(const ARINC429AirDataAdapter::Config& config);
};

// Utility functions for Air Data ARINC 429 processing
namespace arinc429_air_data_utils {

    // Label identification
    bool isAirDataLabel(uint8_t label);
    bool isAirspeedLabel(uint8_t label);
    bool isAltitudeLabel(uint8_t label);
    bool isPressureLabel(uint8_t label);
    bool isTemperatureLabel(uint8_t label);
    bool isAoALabel(uint8_t label);
    bool isStatusLabel(uint8_t label);

    // Critical label identification for DAL requirements
    bool isCriticalAirDataLabel(uint8_t label);

    // Recommended update rates
    std::chrono::milliseconds getRecommendedUpdateRate(uint8_t label);
    double getRecommendedUpdateRateHz(uint8_t label);

    // Data conversion utilities
    double decodeAirspeed(uint32_t data);
    double decodeMach(uint32_t data);
    double decodeAltitude(uint32_t data);
    double decodeVerticalSpeed(uint32_t data);
    double decodePressure(uint32_t data);
    double decodeTemperature(uint32_t data);
    double decodeAoA(uint32_t data);
    double decodeWindSpeed(uint32_t data);
    double decodeWindDirection(uint32_t data);

    uint32_t encodeAirspeed(double airspeed_kts);
    uint32_t encodeMach(double mach);
    uint32_t encodeAltitude(double altitude_ft);
    uint32_t encodeVerticalSpeed(double vs_fpm);
    uint32_t encodePressure(double pressure_hpa);
    uint32_t encodeTemperature(double temp_c);
    uint32_t encodeAoA(double aoa_deg);
    uint32_t encodeWindSpeed(double wind_kts);
    uint32_t encodeWindDirection(double wind_deg);

    // Validation utilities per DR-SIF-01
    bool validateAirspeed(double ias_kts, double mach, double altitude_ft);
    bool validateAltitude(double altitude_ft, double pressure_hpa);
    bool validateVerticalSpeed(double vs_fpm);
    bool validateTemperature(double temp_c, double altitude_ft);
    bool validateAoA(double aoa_deg, double airspeed_kts);
    bool validatePressure(double static_hpa, double impact_hpa);

    // Cross sensor comparison per DR-SIF-01
    bool compareADCChannels(const ARINC429AirDataAdapter::ADCChannelData& ch1,
                           const ARINC429AirDataAdapter::ADCChannelData& ch2,
                           double max_airspeed_diff_kts,
                           double max_altitude_diff_ft);
    bool compareAoAChannels(const ARINC429AirDataAdapter::AoAChannelData& ch1,
                           const ARINC429AirDataAdapter::AoAChannelData& ch2,
                           double max_aoa_diff_deg);

    // Label name lookup for diagnostics
    std::string getAirDataLabelName(uint8_t label);
}

} // namespace ap
