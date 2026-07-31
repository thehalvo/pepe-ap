#ifndef AIRCRAFT_TEMPERATURE_CALIBRATION_H
#define AIRCRAFT_TEMPERATURE_CALIBRATION_H

/**
 * @file aircraft_temperature_calibration.h
 * @brief Aircraft Specific Temperature Calibration Data for Sensor Compensation
 *
 * This module provides aircraft specific temperature calibration tables
 * derived from wind tunnel testing, flight test data, and manufacturer
 * calibration reports. Calibration data supports the piecewise linear
 * lookup table interpolation in temperature_compensation.cpp.
 *
 * Implements requirements:
 *   SR-SIF-02: DAL A advanced sensor corrections with direct safety effect
 *   DR-SIF-01: Input data validation including cross sensor comparisons
 *   FR-SIF-01: Accept real time data from pitot static systems
 *   FR-SIF-02: Accept real time data from INS/GPS systems
 *   FR-SIF-03: Accept real time data from angle of attack sensors
 *   CR-SW-01: All DAL A software shall achieve MC/DC structural coverage
 *
 * Reference Standards:
 *   DO-178C Software Considerations in Airborne Systems
 *   SAE AS8002 Air Data Computer (ADC) Calibration Procedures
 *   RTCA DO-260B ADS-B Performance Requirements
 */

#include "temperature_compensation.h"
#include "aircraft_configuration.h"
#include <array>
#include <chrono>
#include <optional>
#include <string>
#include <unordered_map>
#include <vector>

namespace ap {
namespace calibration {

/**
 * @brief Sensor installation position affecting thermal characteristics
 */
enum class SensorInstallationPosition {
    NOSE_MOUNTED,           // Pitot tubes, AoA vanes on nose
    FUSELAGE_SIDE,          // Fuselage mounted sensors
    WING_LEADING_EDGE,      // Wing mounted pitot static
    ENGINE_NACELLE,         // Engine area (higher thermal exposure)
    TAIL_MOUNTED,           // Empennage mounted sensors
    COCKPIT_INTERNAL        // Internal avionics bay
};

/**
 * @brief Calibration source documentation for traceability
 */
struct CalibrationSource {
    std::string document_id;
    std::string document_title;
    std::string revision;
    std::chrono::system_clock::time_point issue_date;
    std::string test_facility;
    std::string approval_authority;
    bool is_oem_data = false;
};

/**
 * @brief Temperature calibration profile for a specific sensor type on an aircraft
 */
struct SensorCalibrationProfile {
    std::string sensor_model;
    std::string sensor_part_number;
    SensorInstallationPosition position = SensorInstallationPosition::NOSE_MOUNTED;

    TemperatureCoefficients coefficients;

    CalibrationSource calibration_source;

    double calibration_accuracy = 0.001;
    double field_adjustment_factor = 1.0;

    bool requires_periodic_recalibration = true;
    int recalibration_interval_hours = 1000;
};

/**
 * @brief Aircraft specific calibration data set
 */
struct AircraftCalibrationDataSet {
    AircraftType aircraft_type = AircraftType::GENERIC_NARROW_BODY;
    std::string aircraft_model;
    std::string calibration_version;

    std::vector<SensorCalibrationProfile> pitot_static_profiles;
    std::vector<SensorCalibrationProfile> aoa_profiles;
    std::vector<SensorCalibrationProfile> gyro_profiles;
    std::vector<SensorCalibrationProfile> accelerometer_profiles;
    std::vector<SensorCalibrationProfile> temperature_probe_profiles;
    std::vector<SensorCalibrationProfile> gps_receiver_profiles;

    std::chrono::system_clock::time_point data_effective_date;
    std::chrono::system_clock::time_point data_expiration_date;

    bool is_approved_for_production = false;
    std::string approval_document_reference;
};

/**
 * @brief Aircraft Temperature Calibration Provider
 *
 * Provides aircraft specific temperature calibration coefficients based on
 * the aircraft type. Calibration data is derived from wind tunnel testing,
 * flight test campaigns, and OEM calibration reports.
 *
 * The provider supports loading calibration data from external files for
 * field updates while maintaining default factory calibrations for each
 * supported aircraft type.
 */
class AircraftTemperatureCalibrationProvider {
public:
    AircraftTemperatureCalibrationProvider();
    ~AircraftTemperatureCalibrationProvider();

    /**
     * @brief Initialize with an aircraft type
     * @param type Aircraft type
     * @return StatusCode indicating success or failure
     */
    StatusCode initialize(AircraftType type);

    /**
     * @brief Load calibration data from an external file
     * @param file_path Path to calibration data file
     * @return StatusCode indicating success or failure
     *
     * File format supports JSON or binary calibration data.
     * External calibration data overrides factory defaults.
     */
    StatusCode loadCalibrationDataFromFile(const std::string& file_path);

    /**
     * @brief Save current calibration data to file
     * @param file_path Path to save calibration data
     * @return StatusCode indicating success or failure
     */
    StatusCode saveCalibrationDataToFile(const std::string& file_path);

    /**
     * @brief Get pitot static calibration coefficients
     * @param sensor_id Sensor identifier
     * @param channel Channel number (0 = primary, 1 = secondary, etc.)
     * @return Temperature coefficients for the sensor
     *
     * @requirement FR-SIF-01 Accept real time data from pitot static systems
     * @requirement SR-SIF-02 DAL A advanced corrections
     */
    TemperatureCoefficients getPitotStaticCoefficients(
        const std::string& sensor_id,
        int channel = 0) const;

    /**
     * @brief Get angle of attack sensor calibration coefficients
     * @param sensor_id Sensor identifier
     * @param channel Channel number
     * @return Temperature coefficients for the sensor
     *
     * @requirement FR-SIF-03 Accept real time data from angle of attack sensors
     * @requirement SR-SIF-02 DAL A advanced corrections
     */
    TemperatureCoefficients getAoACoefficients(
        const std::string& sensor_id,
        int channel = 0) const;

    /**
     * @brief Get gyroscope calibration coefficients
     * @param sensor_id Sensor identifier
     * @param axis Axis identifier (X, Y, Z)
     * @return Temperature coefficients for the sensor
     *
     * @requirement FR-SIF-02 Accept real time data from INS systems
     * @requirement SR-SIF-02 DAL A advanced corrections
     */
    TemperatureCoefficients getGyroCoefficients(
        const std::string& sensor_id,
        char axis = 'X') const;

    /**
     * @brief Get accelerometer calibration coefficients
     * @param sensor_id Sensor identifier
     * @param axis Axis identifier (X, Y, Z)
     * @return Temperature coefficients for the sensor
     *
     * @requirement FR-SIF-02 Accept real time data from INS systems
     * @requirement SR-SIF-02 DAL A advanced corrections
     */
    TemperatureCoefficients getAccelerometerCoefficients(
        const std::string& sensor_id,
        char axis = 'X') const;

    /**
     * @brief Get complete calibration data set for current aircraft
     * @return Reference to the aircraft calibration data set
     */
    const AircraftCalibrationDataSet& getCalibrationDataSet() const;

    /**
     * @brief Check if calibration data is valid and current
     * @return true if calibration data is valid
     */
    bool isCalibrationValid() const;

    /**
     * @brief Get calibration data expiration status
     * @return Number of days until expiration (negative if expired)
     */
    int getCalibrationDaysRemaining() const;

    /**
     * @brief Generate calibration compliance report for certification
     * @param output_path Path for report output
     * @return StatusCode indicating success or failure
     *
     * @requirement CR-DEL-01 Requirements Traceability Matrix
     */
    StatusCode generateCalibrationReport(const std::string& output_path);

    /**
     * @brief Validate calibration data integrity
     * @return StatusCode indicating validation result
     *
     * Checks CRC, range limits, and cross sensor consistency.
     */
    StatusCode validateCalibrationIntegrity();

    static std::vector<TemperatureCoefficients::LookupPoint>
        createPitotStaticLookupTable(AircraftType type, SensorInstallationPosition pos);
    static std::vector<TemperatureCoefficients::LookupPoint>
        createAoALookupTable(AircraftType type);
    static std::vector<TemperatureCoefficients::LookupPoint>
        createGyroLookupTable(AircraftType type);
    static std::vector<TemperatureCoefficients::LookupPoint>
        createAccelerometerLookupTable(AircraftType type);

private:
    AircraftType current_aircraft_type_;
    AircraftCalibrationDataSet calibration_data_;
    bool initialized_ = false;

    void loadDefaultNarrowBodyCalibration();
    void loadDefaultWideBodyCalibration();
    void loadDefaultRegionalJetCalibration();
    void loadDefaultBusinessJetCalibration();
    void loadDefaultCommuterCalibration();
};

/**
 * @brief Extended factory for creating aircraft specific temperature coefficients
 */
class AircraftTemperatureCompensationFactory {
public:
    /**
     * @brief Create pitot static coefficients for specific aircraft type
     * @param sensor_id Sensor identifier
     * @param type Aircraft type
     * @param position Sensor installation position
     * @return Temperature coefficients with aircraft specific lookup table
     *
     * @requirement FR-SIF-01 Accept real time data from pitot static systems
     * @requirement SR-SIF-02 DAL A advanced corrections
     */
    static TemperatureCoefficients createPitotStaticCoefficients(
        const std::string& sensor_id,
        AircraftType type,
        SensorInstallationPosition position = SensorInstallationPosition::NOSE_MOUNTED);

    /**
     * @brief Create AoA sensor coefficients for specific aircraft type
     * @param sensor_id Sensor identifier
     * @param type Aircraft type
     * @return Temperature coefficients with aircraft specific lookup table
     *
     * @requirement FR-SIF-03 Accept real time data from AoA sensors
     * @requirement SR-SIF-02 DAL A advanced corrections
     */
    static TemperatureCoefficients createAoACoefficients(
        const std::string& sensor_id,
        AircraftType type);

    /**
     * @brief Create gyroscope coefficients for specific aircraft type
     * @param sensor_id Sensor identifier
     * @param type Aircraft type
     * @param axis Axis identifier
     * @return Temperature coefficients with aircraft specific lookup table
     *
     * @requirement FR-SIF-02 Accept real time data from INS systems
     * @requirement SR-SIF-02 DAL A advanced corrections
     */
    static TemperatureCoefficients createGyroCoefficients(
        const std::string& sensor_id,
        AircraftType type,
        char axis = 'X');

    /**
     * @brief Create accelerometer coefficients for specific aircraft type
     * @param sensor_id Sensor identifier
     * @param type Aircraft type
     * @param axis Axis identifier
     * @return Temperature coefficients with aircraft specific lookup table
     *
     * @requirement FR-SIF-02 Accept real time data from INS systems
     * @requirement SR-SIF-02 DAL A advanced corrections
     */
    static TemperatureCoefficients createAccelerometerCoefficients(
        const std::string& sensor_id,
        AircraftType type,
        char axis = 'X');

    /**
     * @brief Create complete sensor compensation set for aircraft
     * @param aircraft_config Aircraft configuration
     * @return Map of sensor ID to temperature coefficients
     */
    static std::unordered_map<std::string, TemperatureCoefficients>
        createCompleteSensorSet(const AircraftConfiguration& aircraft_config);
};

} // namespace calibration
} // namespace ap

#endif // AIRCRAFT_TEMPERATURE_CALIBRATION_H
