#ifndef AIR_DATA_SENSOR_INTERFACE_H
#define AIR_DATA_SENSOR_INTERFACE_H

#include "../sensor_interface.h"
#include "../hal/sensor_hal_interface.h"
#include <array>
#include <chrono>
#include <memory>
#include <string>
#include <vector>

namespace ap {

/**
 * @brief Air data sensor failure modes
 *
 * Failure modes for air data sensing system including pitot, static,
 * AoA, and sideslip measurements. Supports fault detection requirements
 * per FR-SIF-06, PR-SIF-05, and SR-SIF-07.
 *
 * DAL: B (hazardous failure condition)
 */
enum class AirDataFailureMode {
    NONE = 0,                       // No failure detected
    PITOT_BLOCKAGE = 1,             // Pitot tube blocked (ice, debris, insects)
    STATIC_BLOCKAGE = 2,            // Static port blocked
    PITOT_FROZEN = 3,               // Pitot tube frozen (ice accumulation)
    PROBE_HEATER_FAILURE = 4,       // Pitot or AoA probe heater failure
    PRESSURE_SENSOR_FAULT = 5,      // Pressure transducer or ADC fault
    AOA_VANE_STUCK = 6,             // Angle of attack vane mechanically stuck
    SIDESLIP_VANE_STUCK = 7,        // Sideslip vane mechanically stuck
    CROSS_PROBE_DISAGREEMENT = 8,   // Redundant probes report different values
    TEMPERATURE_OUT_OF_RANGE = 9,   // Operating temperature exceeded
    ICING_CONDITIONS = 10,          // Ice accumulation affecting measurements
    WATER_INGESTION = 11,           // Water in pitot static system
    CALIBRATION_INVALID = 12,       // Calibration data missing or expired
    ELECTRICAL_FAULT = 13,          // Power or signal wiring fault
    DATA_RATE_VIOLATION = 14,       // Update rate below minimum requirement
    LATENCY_VIOLATION = 15,         // Processing latency exceeded limit
    REDUNDANCY_LOSS = 16            // Insufficient redundancy for DAL level
};

/**
 * @brief Air data probe status structure
 *
 * Provides health and quality information for individual air data probes
 * to support redundancy management per SR-SIF-06 and DR-SIF-02.
 */
struct AirDataProbeStatus {
    uint8_t probe_id = 0;                   // Probe identifier (0 to 3)
    bool is_valid = false;                  // Data validity flag
    bool is_active = false;                 // Currently selected for output
    bool heater_enabled = false;            // Heater power state
    bool heater_fault = false;              // Heater malfunction detected
    float heater_current_a = 0.0f;          // Heater current draw in amps
    float probe_temperature_c = 0.0f;       // Probe body temperature
    float differential_pressure_pa = 0.0f;  // Pitot minus static pressure
    float static_pressure_pa = 0.0f;        // Static pressure
    float total_temperature_c = 0.0f;       // Total air temperature
    uint32_t fault_flags = 0;               // Bitfield of fault indicators
    uint32_t consecutive_failures = 0;      // Count of sequential read failures
    std::chrono::steady_clock::time_point last_valid_time; // Last good reading

    // Quality metrics for weighted voting per DR-SIF-03
    float data_quality_score = 1.0f;        // Quality factor (0.0 to 1.0)
    float noise_estimate = 0.0f;            // Estimated measurement noise
    float drift_estimate = 0.0f;            // Estimated sensor drift
};

/**
 * @brief Computed air data measurements
 *
 * Complete set of air data parameters computed from raw pressure
 * and temperature measurements with accuracy estimates.
 */
struct AirDataMeasurement {
    // Primary airspeed measurements
    Knots indicated_airspeed = 0.0;         // IAS from dynamic pressure
    Knots calibrated_airspeed = 0.0;        // CAS after position error correction
    Knots true_airspeed = 0.0;              // TAS corrected for density
    float mach_number = 0.0f;               // Mach number

    // Altitude measurements
    Feet pressure_altitude = 0.0;           // Pressure altitude referenced to 1013.25 hPa
    Feet density_altitude = 0.0;            // Density altitude
    float vertical_speed_ft_min = 0.0f;     // Instantaneous vertical speed
    float filtered_vs_ft_min = 0.0f;        // Filtered vertical speed

    // Temperature measurements
    float static_air_temperature_c = 0.0f;  // SAT corrected for ram rise
    float total_air_temperature_c = 0.0f;   // TAT measured

    // Angle measurements
    Degrees angle_of_attack = 0.0;          // AoA from vane sensor
    Degrees sideslip_angle = 0.0;           // Sideslip from vane sensor

    // Raw pressure data
    float dynamic_pressure_pa = 0.0f;       // Pitot minus static
    float static_pressure_pa = 0.0f;        // Static pressure
    float impact_pressure_pa = 0.0f;        // Total (pitot) pressure
    float air_density_kg_m3 = 0.0f;         // Computed air density

    // Accuracy estimates (1 sigma)
    float airspeed_accuracy_kts = 0.0f;     // Airspeed uncertainty
    float altitude_accuracy_ft = 0.0f;      // Altitude uncertainty
    float aoa_accuracy_deg = 0.0f;          // AoA uncertainty

    // Status information
    uint8_t active_probe = 0;               // Currently selected probe
    uint8_t num_valid_probes = 0;           // Count of valid probes
    bool data_valid = false;                // Overall data validity
    AirDataFailureMode failure_mode = AirDataFailureMode::NONE;
};

/**
 * @brief Air data sensor calibration data
 *
 * Calibration parameters for individual probes and system level
 * position error corrections.
 */
struct AirDataCalibration {
    // Probe specific calibration
    struct ProbeCalibration {
        float pressure_offset_pa = 0.0f;    // Zero offset correction
        float pressure_scale_factor = 1.0f; // Scale factor correction
        float temperature_offset_c = 0.0f;  // Temperature offset
        float aoa_offset_deg = 0.0f;        // AoA vane offset
        float aoa_scale_factor = 1.0f;      // AoA scale factor
        float sideslip_offset_deg = 0.0f;   // Sideslip offset
        float sideslip_scale_factor = 1.0f; // Sideslip scale factor
        std::chrono::system_clock::time_point calibration_date;
        std::string certificate_id;
        bool is_valid = false;
    };
    std::array<ProbeCalibration, 4> probe_calibrations;

    // Position error correction table
    struct PositionErrorTable {
        std::array<float, 20> ias_breakpoints_kts;
        std::array<float, 20> cas_corrections_kts;
        std::array<float, 10> altitude_breakpoints_ft;
        std::array<float, 10> altitude_corrections_ft;
        uint8_t num_airspeed_points = 0;
        uint8_t num_altitude_points = 0;
    } position_error;

    // Static source error correction
    struct StaticSourceErrorTable {
        std::array<float, 10> mach_breakpoints;
        std::array<float, 10> altitude_breakpoints_ft;
        std::array<std::array<float, 10>, 10> corrections_ft;
        uint8_t num_mach_points = 0;
        uint8_t num_altitude_points = 0;
    } static_source_error;
};

/**
 * @brief Air data sensor configuration
 *
 * System configuration parameters for redundancy mode, update rates,
 * and feature enables.
 */
struct AirDataConfig {
    // Probe configuration
    uint8_t num_pitot_probes = 3;           // Number of pitot probes
    uint8_t num_static_ports = 2;           // Number of static ports
    uint8_t num_aoa_vanes = 2;              // Number of AoA vanes
    uint8_t update_rate_hz = 50;            // Nominal update rate
    bool enable_probe_heating = true;       // Enable automatic probe heating
    bool enable_aoa_heating = true;         // Enable AoA vane heating

    // DO-178C timing requirements
    static constexpr uint32_t MAX_LATENCY_MS = 50;          // PR-SIF-04
    static constexpr uint32_t MIN_UPDATE_RATE_HZ = 40;      // PR-SIF-01
    static constexpr uint32_t FAULT_DETECTION_MAX_MS = 200; // PR-SIF-05
    static constexpr uint32_t ANNUNCIATION_MAX_MS = 500;    // SR-SIF-07

    // Accuracy requirements
    static constexpr float AIRSPEED_ACCURACY_KTS = 3.0f;    // PR-SIF-02
    static constexpr float ALTITUDE_ACCURACY_FT = 75.0f;
    static constexpr float AOA_ACCURACY_DEG = 0.5f;

    // Redundancy modes
    enum class RedundancyMode {
        VOTING_TRIPLEX,         // Three way voting (DAL A/B)
        VOTING_DUPLEX,          // Two way voting with monitor
        SINGLE_WITH_MONITOR,    // Single probe with cross check
        DEGRADED                // Single probe, no redundancy
    };
    RedundancyMode redundancy_mode = RedundancyMode::VOTING_TRIPLEX;
};

/**
 * @brief Air data integrity monitoring status
 *
 * RAIM equivalent integrity monitoring for air data providing
 * protection levels and exclusion capability.
 */
struct AirDataIntegrityStatus {
    // Protection limits (alert limits)
    float airspeed_protection_limit_kts = 10.0f;
    float altitude_protection_limit_ft = 200.0f;
    float aoa_protection_limit_deg = 2.0f;

    // Computed protection levels
    float computed_airspeed_protection = 0.0f;
    float computed_altitude_protection = 0.0f;
    float computed_aoa_protection = 0.0f;

    // Integrity status
    bool integrity_available = false;       // Enough probes for monitoring
    bool integrity_valid = false;           // Protection level below limit
    bool exclusion_performed = false;       // Faulty probe excluded
    uint8_t excluded_probe = 0xFF;          // ID of excluded probe
};

/**
 * @brief Air data sensor performance metrics
 *
 * Metrics for DO-178C certification compliance verification
 * including timing, accuracy, and fault detection performance.
 */
struct AirDataPerformanceMetrics {
    uint32_t total_updates = 0;             // Total update cycles
    uint32_t missed_updates = 0;            // Failed update cycles
    uint32_t timing_violations = 0;         // Rate or latency violations
    uint32_t accuracy_violations = 0;       // Accuracy out of spec
    uint32_t fault_detections = 0;          // Faults detected
    float max_latency_ms = 0.0f;            // Maximum observed latency
    float avg_latency_ms = 0.0f;            // Average latency
    float min_update_rate_hz = 100.0f;      // Minimum achieved rate
    std::chrono::steady_clock::time_point last_update;
    std::chrono::steady_clock::time_point session_start;
};

/**
 * @brief Extended air data sensor interface
 *
 * Production level air data sensor interface extending the base
 * AirDataSensor with redundancy management, integrity monitoring,
 * calibration, and fault handling per DO-178C DAL B requirements.
 *
 * Implements requirements:
 *   FR-SIF-01 through FR-SIF-08
 *   PR-SIF-01 through PR-SIF-07
 *   SR-SIF-01 through SR-SIF-07
 *   DR-SIF-01 through DR-SIF-04
 *
 * DAL: B (hazardous failure condition)
 */
class ExtendedAirDataSensor : public AirDataSensor {
public:
    virtual ~ExtendedAirDataSensor() = default;

    // Extended airspeed access
    virtual Knots getIndicatedAirspeed() const = 0;
    virtual Knots getTrueAirspeed() const = 0;
    virtual float getMachNumber() const = 0;

    // Extended altitude and vertical speed
    virtual float getVerticalSpeed() const = 0;
    virtual Feet getDensityAltitude() const = 0;

    // Temperature access
    virtual float getStaticAirTemperature() const = 0;
    virtual float getTotalAirTemperature() const = 0;

    // Complete air data structure
    virtual AirDataMeasurement getAirDataMeasurement() const = 0;

    // Failure and status
    virtual AirDataFailureMode getFailureMode() const = 0;
    virtual uint8_t getValidProbeCount() const = 0;

    // Integrity monitoring
    virtual bool isIntegrityValid() const = 0;
    virtual float getAirspeedProtectionLevel() const = 0;
    virtual AirDataIntegrityStatus getIntegrityStatus() const = 0;

    // Redundancy management
    virtual bool configureRedundancy(AirDataConfig::RedundancyMode mode) = 0;
    virtual AirDataConfig::RedundancyMode getRedundancyMode() const = 0;

    // Probe control
    virtual bool enableProbeHeating(uint8_t probe_id, bool enable) = 0;
    virtual AirDataProbeStatus getProbeStatus(uint8_t probe_id) const = 0;
    virtual std::vector<AirDataProbeStatus> getAllProbeStatus() const = 0;

    // Calibration
    virtual bool loadCalibration(const AirDataCalibration& calibration) = 0;
    virtual bool loadProbeCalibration(uint8_t probe_id,
                                       const AirDataCalibration::ProbeCalibration& calibration) = 0;
    virtual AirDataCalibration getCalibration() const = 0;

    // Performance and certification
    virtual AirDataPerformanceMetrics getPerformanceMetrics() const = 0;
    virtual bool isTimingCompliant() const = 0;
    virtual bool isAccuracyCompliant() const = 0;

    // Diagnostics
    virtual bool performSelfTest() = 0;
    virtual bool injectFault(uint8_t probe_id, AirDataFailureMode fault) = 0;
    virtual bool clearFault(uint8_t probe_id) = 0;
};

/**
 * @brief Factory function to create production air data sensor
 *
 * Creates a production level air data sensor driver with HAL integration,
 * redundancy management, and fault handling.
 *
 * @param hal_interface Hardware abstraction layer interface
 * @param name Sensor name for identification
 * @return Unique pointer to AirDataSensor implementation
 */
std::unique_ptr<AirDataSensor> createAirDataSensorDriver(
    autopilot::hal::AirDataSensorHAL* hal_interface,
    const std::string& name = "AirDataSensor");

/**
 * @brief Factory function to create extended air data sensor
 *
 * Creates a production level extended air data sensor with full
 * interface for redundancy, integrity, and certification.
 *
 * @param hal_interface Hardware abstraction layer interface
 * @param config System configuration
 * @param name Sensor name for identification
 * @return Unique pointer to ExtendedAirDataSensor implementation
 */
std::unique_ptr<ExtendedAirDataSensor> createExtendedAirDataSensor(
    autopilot::hal::AirDataSensorHAL* hal_interface,
    const AirDataConfig& config = AirDataConfig(),
    const std::string& name = "ExtendedAirDataSensor");

} // namespace ap

#endif // AIR_DATA_SENSOR_INTERFACE_H
