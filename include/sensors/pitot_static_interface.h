#ifndef PITOT_STATIC_INTERFACE_H
#define PITOT_STATIC_INTERFACE_H

#include "../sensor_interface.h"
#include <array>
#include <chrono>

namespace autopilot {
namespace sensors {

using ap::Sensor;

// Pitot-static system failure modes
enum class PitotStaticFailureMode {
    NONE = 0,
    PITOT_BLOCKAGE = 1,             // Pitot tube blocked (icing, debris)
    STATIC_BLOCKAGE = 2,            // Static port blocked
    PITOT_PARTIAL_BLOCKAGE = 3,     // Partial pitot blockage
    STATIC_PARTIAL_BLOCKAGE = 4,    // Partial static blockage
    DRAIN_HOLE_BLOCKAGE = 5,        // Water drain hole blocked
    PROBE_HEATER_FAILURE = 6,       // Pitot heat failure
    PRESSURE_SENSOR_FAILURE = 7,    // ADC/pressure sensor fault
    LEAK_DETECTED = 8,              // System leak detected
    CALIBRATION_ERROR = 9,          // Calibration out of bounds
    CROSS_PROBE_DISAGREEMENT = 10,  // Redundant probes disagree
    TEMPERATURE_OUT_OF_RANGE = 11,  // Operating temp exceeded
    VIBRATION_EXCESSIVE = 12,       // Excessive vibration detected
    ELECTRICAL_FAILURE = 13,        // Power or signal fault
    ICING_CONDITIONS = 14,          // Ice accumulation detected
    WATER_INGESTION = 15           // Water in system
};

// Individual probe status
struct PitotProbeStatus {
    uint8_t probe_id;               // Probe identifier (0-3)
    bool is_active;                 // Currently selected/active
    bool is_valid;                  // Data validity
    bool heater_on;                 // Heater status
    bool heater_fault;              // Heater failure detected
    float heater_current_a;         // Heater current draw
    float probe_temperature_c;      // Probe temperature
    float differential_pressure_pa; // Measured differential pressure
    float static_pressure_pa;       // Measured static pressure
    uint32_t fault_flags;          // Bit flags for various faults
    std::chrono::steady_clock::time_point last_valid_time;
};

// Pitot-static system configuration
struct PitotStaticConfig {
    uint8_t num_pitot_probes;       // Number of pitot probes (typically 2-3)
    uint8_t num_static_ports;       // Number of static ports (typically 2-4)
    bool has_aoa_vanes;            // System includes AoA vanes
    bool has_probe_heating;         // Probes have anti-ice heating
    bool has_drain_system;          // Water drain system installed
    
    // Redundancy configuration
    enum class RedundancyMode {
        SINGLE_SELECT,              // Use one probe at a time
        AVERAGING,                  // Average all valid probes
        VOTING,                     // Majority voting
        MONITOR_COMPARE             // Monitor with comparison
    } redundancy_mode;
    
    // DO-178C timing requirements
    static constexpr uint32_t MAX_LATENCY_MS = 40;
    static constexpr uint32_t UPDATE_RATE_HZ = 50;
    static constexpr float MAX_PROBE_DISAGREEMENT_PA = 50.0;
};

// Calibrated air data
struct AirDataMeasurements {
    // Primary measurements
    float indicated_airspeed_kts;   // IAS in knots
    float calibrated_airspeed_kts;  // CAS in knots
    float true_airspeed_kts;        // TAS in knots
    float mach_number;              // Mach number
    float pressure_altitude_ft;     // Pressure altitude
    float density_altitude_ft;      // Density altitude
    float static_air_temperature_c; // SAT
    float total_air_temperature_c;  // TAT
    
    // Derived parameters
    float dynamic_pressure_pa;      // Dynamic pressure (pitot - static)
    float static_pressure_pa;       // Static pressure
    float impact_pressure_pa;       // Impact/total pressure
    float air_density_kg_m3;        // Air density
    
    // Vertical speed
    float pressure_rate_ft_min;     // Pressure altitude rate
    float instantaneous_vs_ft_min;  // Instantaneous vertical speed
    float filtered_vs_ft_min;       // Filtered vertical speed
    
    // Accuracy estimates
    float airspeed_accuracy_kts;    // 1-sigma accuracy
    float altitude_accuracy_ft;     // 1-sigma accuracy
    float vs_accuracy_ft_min;       // 1-sigma accuracy
    
    // System status
    uint8_t active_pitot_probe;     // Currently active probe
    uint8_t active_static_port;     // Currently active port
    uint8_t num_valid_probes;       // Number of valid probes
    bool data_valid;                // Overall validity
    PitotStaticFailureMode failure_mode;
};

// Calibration data for pitot-static system
struct PitotStaticCalibration {
    // Position error correction tables
    struct PositionError {
        std::array<float, 20> ias_points_kts;      // IAS breakpoints
        std::array<float, 20> cas_corrections_kts; // CAS corrections
        uint8_t num_points;
    } position_error;
    
    // Static source error correction
    struct StaticSourceError {
        std::array<float, 10> mach_points;         // Mach breakpoints
        std::array<float, 10> altitude_points_ft;  // Altitude breakpoints
        std::array<std::array<float, 10>, 10> corrections_ft; // 2D correction table
    } static_source_error;
    
    // Probe-specific calibration
    struct ProbeCalibration {
        float pressure_offset_pa;    // Zero offset
        float pressure_scale;        // Scale factor
        float temperature_offset_c;  // Temperature offset
        std::chrono::system_clock::time_point calibration_date;
        bool is_valid;
    } probe_calibrations[4];  // Up to 4 probes
    
    // System lag compensation
    float altitude_lag_constant_s;  // Altitude lag time constant
    float airspeed_lag_constant_s;  // Airspeed lag time constant
};

class PitotStaticSystem : public Sensor {
public:
    PitotStaticSystem() : Sensor("PitotStatic") {}
    virtual ~PitotStaticSystem() = default;
    
    // Configuration and control
    virtual bool configureRedundancy(PitotStaticConfig::RedundancyMode mode) = 0;
    virtual bool selectPitotProbe(uint8_t probe_id) = 0;
    virtual bool selectStaticPort(uint8_t port_id) = 0;
    virtual bool enableProbeHeating(uint8_t probe_id, bool enable) = 0;
    
    // Data access
    virtual AirDataMeasurements getAirData() const = 0;
    virtual PitotProbeStatus getProbeStatus(uint8_t probe_id) const = 0;
    virtual std::vector<PitotProbeStatus> getAllProbeStatus() const = 0;
    
    // Calibration
    virtual bool loadCalibration(const PitotStaticCalibration& calibration) = 0;
    virtual bool performGroundCalibration() = 0;
    virtual bool updatePositionError(float ias_kts, float cas_correction_kts) = 0;
    
    // Diagnostics
    virtual bool performSystemTest() = 0;
    virtual bool checkForBlockage() = 0;
    virtual bool checkForLeaks() = 0;
    virtual float getSystemLeakRate() const = 0;
    
    // Fault injection (for testing)
    virtual bool injectFault(uint8_t probe_id, PitotStaticFailureMode fault) = 0;
    virtual bool clearFault(uint8_t probe_id) = 0;
};

// Enhanced air data computer interface
class AirDataComputer {
public:
    struct ADCConfig {
        float sea_level_pressure_hpa{1013.25f};
        float tropopause_altitude_ft{36089.0f};
        float temperature_lapse_rate_c_per_ft{-0.00198f};
        bool enable_true_airspeed_calc{true};
        bool enable_mach_calc{true};
        bool enable_ssec{true};

        ADCConfig() = default;
    };

    // Compute calibrated air data from raw pressures
    static AirDataMeasurements computeAirData(
        float pitot_pressure_pa,
        float static_pressure_pa,
        float total_temperature_c,
        const PitotStaticCalibration& calibration,
        const ADCConfig& config);

    static AirDataMeasurements computeAirData(
        float pitot_pressure_pa,
        float static_pressure_pa,
        float total_temperature_c,
        const PitotStaticCalibration& calibration) {
        return computeAirData(pitot_pressure_pa, static_pressure_pa, total_temperature_c, calibration, ADCConfig());
    }
    
    // Individual calculations
    static float computeIndicatedAirspeed(float dynamic_pressure_pa);
    static float computeCalibratedAirspeed(float ias_kts, const PitotStaticCalibration& cal);
    static float computeTrueAirspeed(float cas_kts, float pressure_altitude_ft, float sat_c);
    static float computeMachNumber(float impact_pressure_pa, float static_pressure_pa);
    static float computePressureAltitude(float static_pressure_pa, float qnh_hpa = 1013.25f);
    static float computeDensityAltitude(float pressure_altitude_ft, float sat_c);
    static float computeStaticAirTemperature(float total_temp_c, float mach);
    
    // Vertical speed calculations
    static float computeInstantaneousVS(float altitude_change_ft, float time_delta_s);
    static float filterVerticalSpeed(float raw_vs_ft_min, float filter_constant_s);
    
    // Error corrections
    static float applyPositionError(float ias_kts, const PitotStaticCalibration& cal);
    static float applyStaticSourceError(float altitude_ft, float mach, const PitotStaticCalibration& cal);
    
    // Reasonableness checks
    static bool validateAirspeed(float ias_kts, float altitude_ft);
    static bool validateAltitude(float altitude_ft);
    static bool validateVerticalSpeed(float vs_ft_min);
    static bool validateMachNumber(float mach, float altitude_ft);
};

// Redundancy manager for pitot-static system
class PitotStaticRedundancyManager {
public:
    struct RedundancyStatus {
        uint8_t num_valid_probes;
        uint8_t selected_probe;
        float probe_agreement_score;  // 0-1, higher is better
        bool redundancy_available;
        bool failover_occurred;
        PitotStaticFailureMode detected_failure;
    };
    
    // Process multiple probe inputs and provide voted/selected output
    static AirDataMeasurements processRedundantMeasurements(
        const std::vector<AirDataMeasurements>& measurements,
        PitotStaticConfig::RedundancyMode mode,
        RedundancyStatus& status);
    
    // Probe comparison and validation
    static bool compareProbes(const AirDataMeasurements& probe1, 
                             const AirDataMeasurements& probe2,
                             float tolerance_kts = 5.0f,
                             float altitude_tolerance_ft = 100.0f);
    
    // Fault detection across probes
    static PitotStaticFailureMode detectSystemFault(
        const std::vector<PitotProbeStatus>& probe_status,
        const std::vector<AirDataMeasurements>& measurements);
    
    // Select best probe based on health metrics
    static uint8_t selectBestProbe(const std::vector<PitotProbeStatus>& probe_status);

private:
    // Helper methods for redundancy processing
    static AirDataMeasurements averageMeasurements(
        const std::vector<AirDataMeasurements>& measurements);
    static AirDataMeasurements medianSelectMeasurements(
        const std::vector<AirDataMeasurements>& measurements);
    static float calculateAgreementScore(
        const std::vector<AirDataMeasurements>& measurements);
};

} // namespace sensors
} // namespace autopilot

#endif // PITOT_STATIC_INTERFACE_H