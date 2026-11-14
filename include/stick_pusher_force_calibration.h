#ifndef STICK_PUSHER_FORCE_CALIBRATION_H
#define STICK_PUSHER_FORCE_CALIBRATION_H

#include "ap_types.h"
#include "aircraft_configuration.h"
#include <vector>
#include <map>
#include <memory>

namespace ap {

/**
 * @brief Flight condition parameters affecting stick pusher force calibration
 *
 * @requirement [DR-SP-01] Stall warning thresholds configurable based on aircraft configuration
 * @requirement [FR-SP-01] Monitor angle of attack to identify approach to stall and stall events
 * @requirement [FR-SP-02] Monitor airspeed trends to identify approach to stall and stall events
 */
struct FlightConditionParameters {
    double altitude_ft;           // Pressure altitude in feet
    double temperature_c;         // Outside air temperature in Celsius
    double weight_lbs;           // Aircraft weight in pounds
    double cg_position_mac;      // Center of gravity as % of Mean Aerodynamic Chord
    double bank_angle_deg;       // Current bank angle in degrees
    double load_factor_g;        // Current load factor in g
    bool engine_failure;         // Engine failure condition
    double crosswind_component_kt; // Crosswind component in knots
    double ice_accretion_factor; // Ice contamination factor (0.0-1.0)

    // Phase detection parameters for sophisticated flight phase determination
    double airspeed_kts;          // Current indicated airspeed in knots
    double vertical_speed_fpm;    // Vertical speed in feet per minute (positive = climbing)
    double thrust_setting_pct;    // Engine thrust setting percentage (0 to 100)
    double vref_kts;              // Reference landing speed (Vref) in knots
    double stall_speed_kts;       // Current stall speed for configuration in knots
    double radar_altitude_ft;     // Radar altitude in feet above ground level
    double pitch_angle_deg;       // Current pitch angle in degrees
    bool on_ground;               // Aircraft on ground indicator

    FlightConditionParameters()
        : altitude_ft(0.0),
          temperature_c(15.0),
          weight_lbs(0.0),
          cg_position_mac(0.25),
          bank_angle_deg(0.0),
          load_factor_g(1.0),
          engine_failure(false),
          crosswind_component_kt(0.0),
          ice_accretion_factor(0.0),
          airspeed_kts(0.0),
          vertical_speed_fpm(0.0),
          thrust_setting_pct(0.0),
          vref_kts(0.0),
          stall_speed_kts(0.0),
          radar_altitude_ft(0.0),
          pitch_angle_deg(0.0),
          on_ground(false) {}
};

/**
 * @brief Stick pusher force calibration data point
 */
struct ForceCalibrationPoint {
    double base_force;           // Normalized pusher force command (0.0-1.0)
    double force_gradient;       // Normalized force command increase per degree AoA
    double initial_force_ratio;  // Initial force as ratio of base force
    double ramp_time_sec;        // Time to reach full force
    double modulation_amplitude; // Force modulation amplitude for buffet
    double modulation_frequency; // Force modulation frequency in Hz
    double max_force_limit;      // Maximum normalized pusher force command

    ForceCalibrationPoint()
        : base_force(0.5),
          force_gradient(0.1),
          initial_force_ratio(0.3),
          ramp_time_sec(1.5),
          modulation_amplitude(0.0),
          modulation_frequency(0.0),
          max_force_limit(1.0) {}

    ForceCalibrationPoint(double base_force_value,
                          double force_gradient_value,
                          double initial_force_ratio_value,
                          double ramp_time_sec_value,
                          double modulation_amplitude_value,
                          double modulation_frequency_value,
                          double max_force_limit_value)
        : base_force(base_force_value),
          force_gradient(force_gradient_value),
          initial_force_ratio(initial_force_ratio_value),
          ramp_time_sec(ramp_time_sec_value),
          modulation_amplitude(modulation_amplitude_value),
          modulation_frequency(modulation_frequency_value),
          max_force_limit(max_force_limit_value) {}
};

/**
 * @brief Stick pusher force schedule based on flight phase
 */
enum class ForceSchedulePhase {
    TAKEOFF,      // Takeoff phase - reduced forces to prevent rotation issues
    CLIMB,        // Climb phase - normal forces
    CRUISE,       // Cruise phase - normal forces
    DESCENT,      // Descent phase - normal forces
    APPROACH,     // Approach phase - enhanced forces for safety
    LANDING,      // Landing phase - calibrated for go-around capability
    GO_AROUND     // Go-around phase - optimized for climb performance
};

/**
 * @brief Stick Pusher Force Calibration System
 *
 * Provides comprehensive force calibration for the stick pusher system
 * based on flight conditions, aircraft configuration, and phase of flight.
 *
 * DAL: A (critical to stall protection effectiveness)
 */
class StickPusherForceCalibration {
public:
    /**
     * @brief Constructor
     * @param config Aircraft configuration
     */
    explicit StickPusherForceCalibration(const AircraftConfiguration& config);

    /**
     * @brief Initialize the force calibration system
     * @return Status code
     */
    StatusCode initialize();

    /**
     * @brief Calculate calibrated pusher force for current conditions
     * @param aoa_margin_deg Current AoA margin to stall in degrees
     * @param conditions Current flight condition parameters
     * @param flap_position_deg Current flap position
     * @param gear_extended Whether landing gear is extended
     * @param flight_phase Current flight phase
     * @return Calibrated force calibration data
     */
    ForceCalibrationPoint calculateCalibratedForce(
        double aoa_margin_deg,
        const FlightConditionParameters& conditions,
        double flap_position_deg,
        bool gear_extended,
        ForceSchedulePhase flight_phase) const;

    /**
     * @brief Get force adjustment factor for altitude
     * @param altitude_ft Pressure altitude in feet
     * @param temperature_c Outside air temperature
     * @return Force adjustment factor (multiplier)
     */
    double getAltitudeAdjustmentFactor(double altitude_ft, double temperature_c) const;

    /**
     * @brief Get force adjustment factor for weight and CG
     * @param weight_lbs Aircraft weight in pounds
     * @param cg_position_mac CG position as % MAC
     * @return Force adjustment factor (multiplier)
     */
    double getWeightCGAdjustmentFactor(double weight_lbs, double cg_position_mac) const;

    /**
     * @brief Get force adjustment for asymmetric conditions
     * @param engine_failure Whether engine has failed
     * @param crosswind_kt Crosswind component in knots
     * @param bank_angle_deg Current bank angle
     * @return Force adjustment factor (multiplier)
     */
    double getAsymmetricAdjustmentFactor(
        bool engine_failure,
        double crosswind_kt,
        double bank_angle_deg) const;

    /**
     * @brief Get force schedule for flight phase
     * @param phase Current flight phase
     * @return Base force calibration for the phase
     */
    ForceCalibrationPoint getPhaseSchedule(ForceSchedulePhase phase) const;

    /**
     * @brief Apply ice contamination adjustments to force calibration
     * @param base_calibration Base calibration point
     * @param ice_factor Ice contamination factor (0.0-1.0)
     * @return Adjusted calibration point
     */
    ForceCalibrationPoint applyIceAdjustments(
        const ForceCalibrationPoint& base_calibration,
        double ice_factor) const;

    /**
     * @brief Validate force calibration against safety limits
     * @param calibration Calibration point to validate
     * @return true if calibration is within safe limits
     */
    bool validateCalibration(const ForceCalibrationPoint& calibration) const;

    /**
     * @brief Get minimum effective pusher force for conditions
     * @param conditions Current flight conditions
     * @return Minimum force threshold (0.0-1.0)
     */
    double getMinimumEffectiveForce(const FlightConditionParameters& conditions) const;

    /**
     * @brief Load calibration tables from configuration file
     * @param filename Path to calibration data file (CSV or XML format)
     * @return Status code
     */
    StatusCode loadCalibrationTables(const std::string& filename);

    /**
     * @brief Save current calibration tables to file
     * @param filename Path to output file
     * @param format Output format ("csv" or "xml")
     * @return Status code
     */
    StatusCode saveCalibrationTables(const std::string& filename,
                                      const std::string& format = "csv") const;

    /**
     * @brief Validate loaded calibration data integrity
     * @return true if all loaded data is valid
     */
    bool validateLoadedCalibration() const;

    /**
     * @brief Get calibration file format from filename extension
     * @param filename Path to calibration file
     * @return Format string ("csv", "xml", or "unknown")
     */
    static std::string detectFileFormat(const std::string& filename);

    /**
     * @brief Detect current flight phase based on conditions
     *
     * Provides sophisticated phase detection considering flap position,
     * approach speed profiles, landing configuration, vertical speed,
     * and thrust settings.
     *
     * @param conditions Current flight condition parameters
     * @param flap_position_deg Current flap position in degrees
     * @param gear_extended Whether landing gear is extended
     * @return Detected flight phase
     *
     * @requirement [DR-SP-01] Stall warning thresholds configurable based on aircraft configuration
     * @requirement [FR-SP-01] Monitor angle of attack to identify approach to stall
     * @requirement [FR-SP-02] Monitor airspeed trends to identify approach to stall
     */
    ForceSchedulePhase detectFlightPhase(
        const FlightConditionParameters& conditions,
        double flap_position_deg,
        bool gear_extended) const;

private:
    // Aircraft configuration
    AircraftConfiguration aircraft_config_;

    // Calibration tables
    struct CalibrationTables {
        // Altitude/temperature adjustment table
        std::map<double, std::map<double, double>> altitude_temp_factors;

        // Weight/CG adjustment table
        std::map<double, std::map<double, double>> weight_cg_factors;

        // Configuration-specific base forces
        std::map<std::pair<double, bool>, ForceCalibrationPoint> config_forces;

        // Phase-specific force schedules
        std::map<ForceSchedulePhase, ForceCalibrationPoint> phase_schedules;

        // Asymmetric condition adjustments
        struct AsymmetricFactors {
            double engine_failure_mult;
            double crosswind_gradient;  // Force increase per knot crosswind
            double bank_angle_gradient; // Force increase per degree bank
        } asymmetric_factors;

        // Ice contamination adjustments
        struct IceFactors {
            double force_increase_gradient;    // Force increase per ice factor
            double initial_force_increase;     // Initial force boost with ice
            double modulation_amp_increase;    // Buffet increase with ice
            double ramp_time_reduction;        // Faster activation with ice
        } ice_factors;

        // Safety limits
        struct SafetyLimits {
            double min_force;              // Minimum allowable force
            double max_force;              // Maximum allowable force
            double max_force_gradient;     // Maximum force change rate
            double max_initial_force;      // Maximum initial application
            double min_ramp_time;          // Minimum ramp time
        } safety_limits;
    } calibration_tables_;
    mutable bool calibration_violation_logged_{false};

    /**
     * @brief Initialize default calibration tables
     */
    void initializeDefaultTables();

    /**
     * @brief Interpolate between calibration points
     */
    double interpolateTableValue(
        const std::map<double, std::map<double, double>>& table,
        double x, double y) const;

    /**
     * @brief Apply all adjustment factors to base calibration
     */
    ForceCalibrationPoint applyAdjustments(
        const ForceCalibrationPoint& base,
        double altitude_factor,
        double weight_cg_factor,
        double asymmetric_factor,
        double aoa_margin_factor) const;

    /**
     * @brief Calculate AoA margin factor for force scaling
     */
    double calculateAoAMarginFactor(double aoa_margin_deg, double protection_margin_deg) const;

    bool validatePhaseSchedule(const ForceCalibrationPoint& calibration) const;

    /**
     * @brief Determine current flight phase from conditions
     */
    ForceSchedulePhase determineFlightPhase(
        const FlightConditionParameters& conditions,
        double flap_position_deg,
        bool gear_extended) const;

    /**
     * @brief Parse CSV format calibration file
     */
    StatusCode parseCSVCalibration(std::ifstream& file);

    /**
     * @brief Parse XML format calibration file
     */
    StatusCode parseXMLCalibration(std::ifstream& file);

    /**
     * @brief Parse a single CSV line into fields
     */
    static std::vector<std::string> splitCSVLine(const std::string& line,
                                                  char delimiter = ',',
                                                  char quote = '"');

    /**
     * @brief Parse configuration forces section from CSV
     */
    StatusCode parseConfigForcesCSV(std::ifstream& file);

    /**
     * @brief Parse phase schedules section from CSV
     */
    StatusCode parsePhaseSchedulesCSV(std::ifstream& file);

    /**
     * @brief Parse adjustment factors section from CSV
     */
    StatusCode parseAdjustmentFactorsCSV(std::ifstream& file);

    /**
     * @brief Parse 2D lookup table from CSV
     */
    StatusCode parse2DTableCSV(std::ifstream& file,
                               std::map<double, std::map<double, double>>& table);

    /**
     * @brief Parse ForceCalibrationPoint from CSV fields
     */
    static bool parseForceCalibrationPoint(const std::vector<std::string>& fields,
                                           size_t start_index,
                                           ForceCalibrationPoint& point);

    /**
     * @brief Convert flight phase string to enum
     */
    static ForceSchedulePhase parseFlightPhase(const std::string& phase_str);

    /**
     * @brief Extract XML element content between tags
     */
    static std::string extractXMLElement(const std::string& xml,
                                         const std::string& tag_name);

    /**
     * @brief Extract all XML elements with given tag name
     */
    static std::vector<std::string> extractXMLElements(const std::string& xml,
                                                        const std::string& tag_name);

    /**
     * @brief Extract XML attribute value
     */
    static std::string extractXMLAttribute(const std::string& element,
                                           const std::string& attr_name);

    /**
     * @brief Track whether calibration was loaded from file
     */
    bool calibration_loaded_from_file_ = false;

    /**
     * @brief Source file path for loaded calibration
     */
    std::string calibration_source_file_;
};

/**
 * @brief Factory function to create force calibration system
 * @param config Aircraft configuration
 * @return Unique pointer to calibration system
 */
std::unique_ptr<StickPusherForceCalibration> createForceCalibration(
    const AircraftConfiguration& config);

} // namespace ap

#endif // STICK_PUSHER_FORCE_CALIBRATION_H
