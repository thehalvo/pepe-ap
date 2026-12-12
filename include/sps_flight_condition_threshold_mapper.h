#ifndef SPS_FLIGHT_CONDITION_THRESHOLD_MAPPER_H
#define SPS_FLIGHT_CONDITION_THRESHOLD_MAPPER_H

#include "ap_types.h"
#include "aircraft_configuration.h"
#include "wind_estimation.h"
#include <cmath>
#include <chrono>
#include <mutex>
#include <string>
#include <vector>
#include <functional>

namespace ap {

/**
 * @brief Flight condition parameters for SPS threshold mapping
 *
 * This structure captures all flight condition parameters that affect
 * nuisance prevention thresholds per PR-SP-05 requirements.
 *
 * @requirement [PR-SP-05] No nuisance activations more than 5 degrees AoA below actual stall
 * @requirement [DR-SP-01] Stall warning thresholds configurable based on aircraft configuration
 */
struct SPSFlightConditionParameters {
    // Weight parameters
    double current_weight_kg = 50000.0;         // Current aircraft weight in kg
    double max_weight_kg = 79000.0;             // Maximum takeoff weight in kg
    double weight_ratio = 0.63;                 // Ratio of current to max weight (0.0 to 1.0)

    // Aircraft configuration
    bool flaps_extended = false;                // Flaps extended indicator
    int flap_position = 0;                      // Flap detent position (0=clean, 1, 2, 3, 4, 5)
    bool slats_extended = false;                // Slats extended indicator
    double slat_position_deg = 0.0;             // Slat extension in degrees
    bool gear_extended = false;                 // Landing gear extended
    bool speed_brakes_deployed = false;         // Speed brakes deployed
    double thrust_setting_pct = 0.0;            // Thrust setting percentage (0 to 100)

    // Center of gravity
    double cg_position_pct_mac = 25.0;          // CG position as % MAC
    bool cg_forward_of_limit = false;           // CG is forward of recommended limit
    bool cg_aft_of_limit = false;               // CG is aft of recommended limit

    // Density altitude parameters
    double pressure_altitude_ft = 0.0;          // Pressure altitude in feet
    double temperature_c = 15.0;                // Outside air temperature in Celsius
    double density_altitude_ft = 0.0;           // Calculated density altitude in feet
    double air_density_ratio = 1.0;             // Air density / sea level standard density

    // Flight phase
    FlightPhase phase = FlightPhase::CRUISE;    // Current flight phase
    bool in_critical_phase = false;             // Takeoff, approach, landing, or go around

    // Environmental conditions
    EnvironmentalCondition turbulence = EnvironmentalCondition::CALM;
    bool icing_detected = false;
    bool windshear_detected = false;
    double gust_intensity = 0.0;                // Gust intensity (0.0 to 1.0)

    // Sensor health
    double sensor_degradation = 0.0;            // Sensor accuracy degradation (0.0 to 1.0)
    int valid_aoa_sensors = 3;                  // Number of valid AoA sensors

    // Computed reference values
    double stall_aoa_current_config = 14.0;     // Stall AoA for current configuration
    double stall_speed_current_config = 100.0;  // Stall speed for current configuration

    // Timestamp
    std::chrono::steady_clock::time_point timestamp = std::chrono::steady_clock::now();

    /**
     * @brief Calculate density altitude from pressure altitude and temperature
     */
    void calculateDensityAltitude() {
        // Standard atmosphere calculation
        // ISA temperature at pressure altitude: 15C - (1.98C per 1000ft)
        double isa_temp_c = 15.0 - (1.98 * pressure_altitude_ft / 1000.0);
        double temp_deviation_c = temperature_c - isa_temp_c;

        // Density altitude = Pressure altitude + (120 * temp deviation)
        density_altitude_ft = pressure_altitude_ft + (120.0 * temp_deviation_c);

        // Calculate air density ratio (sigma)
        // Using barometric formula approximation
        double pressure_ratio = std::pow(1.0 - (6.5e-3 * density_altitude_ft * 0.3048) / 288.15, 5.2561);
        double temp_ratio = 288.15 / (temperature_c + 273.15);
        air_density_ratio = pressure_ratio * temp_ratio;

        timestamp = std::chrono::steady_clock::now();
    }

    /**
     * @brief Update computed reference values based on configuration
     * @param base_stall_aoa Base stall AoA in clean configuration
     * @param base_stall_speed Base stall speed in clean configuration
     */
    void updateReferenceValues(double base_stall_aoa, double base_stall_speed) {
        // Flaps reduce stall AoA and stall speed
        double flap_aoa_reduction = flap_position * 0.5;  // 0.5 deg per flap position
        double flap_speed_reduction = flap_position * 3.0; // 3 knots per flap position

        // Slats increase stall AoA margin
        double slat_aoa_increase = slats_extended ? 2.0 : 0.0;

        // Weight affects stall speed (not AoA directly)
        double weight_factor = std::sqrt(weight_ratio);

        // Calculate current configuration stall parameters
        stall_aoa_current_config = base_stall_aoa - flap_aoa_reduction + slat_aoa_increase;
        stall_speed_current_config = (base_stall_speed - flap_speed_reduction) * weight_factor;

        // Density altitude correction for stall speed (TAS = IAS / sqrt(sigma))
        stall_speed_current_config *= std::sqrt(1.0 / air_density_ratio);
    }
};

/**
 * @brief Threshold adjustments for nuisance prevention
 *
 * Contains all threshold adjustments computed from flight conditions
 * for the NuisancePreventionSystem.
 *
 * @requirement [PR-SP-05] No nuisance activations more than 5 degrees AoA below actual stall
 */
struct SPSThresholdAdjustments {
    // AoA threshold adjustments
    double aoa_hysteresis_adjustment = 0.0;     // Adjustment to AoA hysteresis (degrees)
    double aoa_filter_tau_adjustment = 0.0;     // Adjustment to AoA filter time constant (seconds)
    double aoa_warning_margin_adjustment = 0.0; // Adjustment to warning margin (degrees)

    // Speed threshold adjustments
    double speed_hysteresis_adjustment = 0.0;   // Adjustment to speed hysteresis (knots)
    double speed_filter_tau_adjustment = 0.0;   // Adjustment to speed filter time constant (seconds)

    // Timing adjustments
    double activation_delay_adjustment = 0.0;   // Adjustment to activation delay (seconds)
    double deactivation_delay_adjustment = 0.0; // Adjustment to deactivation delay (seconds)

    // Confidence adjustments
    double confidence_threshold_adjustment = 0.0; // Adjustment to confidence thresholds
    double turbulence_penalty_adjustment = 0.0;   // Adjustment to turbulence confidence penalty

    // Maneuver detection adjustments
    double maneuver_g_threshold_adjustment = 0.0;      // Adjustment to g threshold
    double maneuver_suppression_time_adjustment = 0.0; // Adjustment to suppression time (seconds)

    // Rate limit adjustments
    double max_aoa_rate_adjustment = 0.0;       // Adjustment to max AoA rate (deg/sec)
    double max_speed_rate_adjustment = 0.0;     // Adjustment to max speed rate (kts/sec)

    // Combined scale factors
    double overall_sensitivity_factor = 1.0;    // Overall sensitivity scale (1.0 = nominal)
    double safety_margin_factor = 1.0;          // Safety margin scale (1.0 = nominal)

    // Metadata
    std::string adjustment_rationale;           // Human readable rationale
    std::chrono::steady_clock::time_point calculation_time;
    double calculation_duration_us = 0.0;       // Calculation time in microseconds

    // Requirement traceability
    std::vector<std::string> applicable_requirements;
};

/**
 * @brief Mapping configuration for flight condition to threshold adjustments
 */
struct SPSThresholdMappingConfig {
    // Weight mapping parameters
    double heavy_weight_threshold = 0.85;       // Weight ratio above which is "heavy"
    double light_weight_threshold = 0.60;       // Weight ratio below which is "light"
    double heavy_weight_sensitivity_factor = 1.2;  // Increase sensitivity by 20% when heavy
    double light_weight_sensitivity_factor = 0.9;  // Decrease sensitivity by 10% when light

    // Flap configuration mapping
    double flap_sensitivity_factor_per_position = 0.05;  // 5% per flap position
    double gear_extended_sensitivity_factor = 1.1;       // 10% increase with gear

    // CG mapping parameters
    double aft_cg_threshold_pct = 30.0;         // CG position considered aft
    double forward_cg_threshold_pct = 20.0;     // CG position considered forward
    double aft_cg_aoa_hysteresis_increase = 0.3;  // Increase AoA hysteresis for aft CG
    double forward_cg_aoa_hysteresis_increase = 0.2; // Increase for forward CG

    // Density altitude mapping
    double high_density_altitude_threshold_ft = 5000.0;   // High density altitude threshold
    double very_high_density_altitude_threshold_ft = 10000.0;
    double high_altitude_sensitivity_factor = 1.15;       // 15% increase above high threshold
    double very_high_altitude_sensitivity_factor = 1.25;  // 25% increase above very high

    // Flight phase mapping
    double takeoff_sensitivity_factor = 1.3;    // 30% increase during takeoff
    double approach_sensitivity_factor = 1.25;  // 25% increase during approach
    double landing_sensitivity_factor = 1.3;    // 30% increase during landing
    double climb_sensitivity_factor = 1.1;      // 10% increase during climb
    double descent_sensitivity_factor = 1.1;    // 10% increase during descent
    double cruise_sensitivity_factor = 1.0;     // Nominal during cruise
    double emergency_sensitivity_factor = 1.5;  // 50% increase during emergency

    // Environmental mapping
    double turbulence_sensitivity_factor = 1.3;       // 30% increase in turbulence
    double severe_turbulence_sensitivity_factor = 1.5; // 50% increase in severe turbulence
    double icing_sensitivity_factor = 1.4;            // 40% increase in icing
    double windshear_sensitivity_factor = 1.4;        // 40% increase in windshear

    // Sensor degradation mapping
    double degraded_sensor_sensitivity_factor = 1.25;  // 25% increase with degraded sensors
    double single_sensor_sensitivity_factor = 1.4;     // 40% increase with single sensor

    // Safety limits
    double max_sensitivity_factor = 2.0;        // Maximum allowed sensitivity increase
    double min_sensitivity_factor = 0.7;        // Minimum allowed sensitivity (never too aggressive)
    double max_aoa_hysteresis_deg = 2.5;        // Maximum AoA hysteresis
    double min_aoa_hysteresis_deg = 0.5;        // Minimum AoA hysteresis

    // Rate limiting
    double max_sensitivity_change_rate = 0.5;   // Maximum sensitivity change per second
    bool enable_rate_limiting = true;

    // Timing requirement (DO-178C compliance)
    bool enforce_timing_requirement = true;
    double max_calculation_time_ms = 20.0;      // Must complete within FCC cycle time
};

/**
 * @brief Flight Condition Threshold Mapper for Stall Protection System
 *
 * This class provides explicit mapping between flight conditions and
 * nuisance prevention threshold adjustments per PR-SP-05 requirements.
 *
 * The mapper takes current flight conditions (weight, configuration,
 * density altitude, flight phase) and computes appropriate threshold
 * adjustments to prevent nuisance activations while maintaining safety.
 *
 * @requirement [PR-SP-05] No nuisance activations more than 5 degrees AoA below actual stall
 * @requirement [DR-SP-01] Stall warning thresholds configurable based on aircraft configuration
 * @requirement [PR-FCC-01] Complete each FCC iteration cycle within 20 ms
 *
 * DAL: A (catastrophic failure condition)
 */
class SPSFlightConditionThresholdMapper {
public:
    /**
     * @brief Constructor
     * @param aircraft_config Aircraft configuration
     * @param mapping_config Threshold mapping configuration
     */
    explicit SPSFlightConditionThresholdMapper(
        const AircraftConfiguration& aircraft_config,
        const SPSThresholdMappingConfig& mapping_config = SPSThresholdMappingConfig());

    ~SPSFlightConditionThresholdMapper() = default;

    /**
     * @brief Initialize the threshold mapper
     * @return Status code
     */
    StatusCode initialize();

    /**
     * @brief Calculate threshold adjustments based on current flight conditions
     * @param conditions Current flight condition parameters
     * @return Calculated threshold adjustments
     *
     * @requirement [PR-SP-05] No nuisance activations more than 5 degrees AoA below actual stall
     */
    SPSThresholdAdjustments calculateAdjustments(
        const SPSFlightConditionParameters& conditions);

    /**
     * @brief Update flight condition parameters from aircraft state
     * @param state Current aircraft state
     * @param atmospheric Current atmospheric conditions
     * @return Updated flight condition parameters
     */
    SPSFlightConditionParameters updateConditionsFromState(
        const AircraftState& state,
        const AtmosphericConditions& atmospheric);

    /**
     * @brief Get current mapping configuration
     * @return Current configuration
     */
    SPSThresholdMappingConfig getConfiguration() const;

    /**
     * @brief Update mapping configuration
     * @param config New configuration
     */
    void updateConfiguration(const SPSThresholdMappingConfig& config);

    /**
     * @brief Get baseline adjustments (no flight condition effects)
     * @return Baseline threshold adjustments
     */
    SPSThresholdAdjustments getBaselineAdjustments() const;

    /**
     * @brief Check if timing requirement is met
     * @return true if all calculations complete within required time
     */
    bool meetsTimingRequirement() const;

    /**
     * @brief Get timing statistics
     * @return Pair of (max_time_ms, average_time_ms)
     */
    std::pair<double, double> getTimingStatistics() const;

    /**
     * @brief Generate mapping report for certification evidence
     * @return Human readable report
     */
    std::string generateMappingReport() const;

    /**
     * @brief Generate JSON certification evidence
     * @return JSON formatted evidence string
     */
    std::string generateCertificationEvidence() const;

    /**
     * @brief Get adjustment history for analysis
     * @return Recent adjustments
     */
    std::vector<SPSThresholdAdjustments> getAdjustmentHistory() const;

    /**
     * @brief Register callback for threshold change notifications
     * @param callback Callback function
     */
    void registerThresholdChangeCallback(
        std::function<void(const SPSThresholdAdjustments&)> callback);

private:
    /**
     * @brief Calculate weight based adjustments
     * @param conditions Flight conditions
     * @param baseline Baseline adjustments
     * @return Weight adjusted thresholds
     */
    SPSThresholdAdjustments calculateWeightAdjustments(
        const SPSFlightConditionParameters& conditions,
        const SPSThresholdAdjustments& baseline);

    /**
     * @brief Calculate configuration based adjustments
     * @param conditions Flight conditions
     * @param baseline Baseline adjustments
     * @return Configuration adjusted thresholds
     */
    SPSThresholdAdjustments calculateConfigurationAdjustments(
        const SPSFlightConditionParameters& conditions,
        const SPSThresholdAdjustments& baseline);

    /**
     * @brief Calculate density altitude based adjustments
     * @param conditions Flight conditions
     * @param baseline Baseline adjustments
     * @return Density altitude adjusted thresholds
     */
    SPSThresholdAdjustments calculateDensityAltitudeAdjustments(
        const SPSFlightConditionParameters& conditions,
        const SPSThresholdAdjustments& baseline);

    /**
     * @brief Calculate flight phase based adjustments
     * @param conditions Flight conditions
     * @param baseline Baseline adjustments
     * @return Flight phase adjusted thresholds
     */
    SPSThresholdAdjustments calculateFlightPhaseAdjustments(
        const SPSFlightConditionParameters& conditions,
        const SPSThresholdAdjustments& baseline);

    /**
     * @brief Calculate environmental condition adjustments
     * @param conditions Flight conditions
     * @param baseline Baseline adjustments
     * @return Environment adjusted thresholds
     */
    SPSThresholdAdjustments calculateEnvironmentalAdjustments(
        const SPSFlightConditionParameters& conditions,
        const SPSThresholdAdjustments& baseline);

    /**
     * @brief Calculate sensor health based adjustments
     * @param conditions Flight conditions
     * @param baseline Baseline adjustments
     * @return Sensor health adjusted thresholds
     */
    SPSThresholdAdjustments calculateSensorHealthAdjustments(
        const SPSFlightConditionParameters& conditions,
        const SPSThresholdAdjustments& baseline);

    /**
     * @brief Combine multiple adjustment sets
     * @param adjustments Vector of adjustment sets to combine
     * @return Combined adjustments
     */
    SPSThresholdAdjustments combineAdjustments(
        const std::vector<SPSThresholdAdjustments>& adjustments);

    /**
     * @brief Apply safety constraints to adjustments
     * @param adjustments Unconstrained adjustments
     * @return Safety constrained adjustments
     */
    SPSThresholdAdjustments applySafetyConstraints(
        const SPSThresholdAdjustments& adjustments);

    /**
     * @brief Apply rate limiting to prevent rapid threshold changes
     * @param new_adjustments New calculated adjustments
     * @param previous Adjustments Previous adjustments
     * @param delta_time Time since last calculation
     * @return Rate limited adjustments
     */
    SPSThresholdAdjustments applyRateLimiting(
        const SPSThresholdAdjustments& new_adjustments,
        const SPSThresholdAdjustments& previous_adjustments,
        double delta_time);

    /**
     * @brief Validate adjustments meet safety requirements
     * @param adjustments Adjustments to validate
     * @return true if valid
     */
    bool validateAdjustments(const SPSThresholdAdjustments& adjustments);

    /**
     * @brief Record timing for performance monitoring
     * @param calculation_time_us Calculation time in microseconds
     */
    void recordTiming(double calculation_time_us);

    /**
     * @brief Build rationale string for current adjustments
     * @param conditions Flight conditions
     * @param adjustments Calculated adjustments
     * @return Rationale string
     */
    std::string buildRationale(
        const SPSFlightConditionParameters& conditions,
        const SPSThresholdAdjustments& adjustments);

    /**
     * @brief Get applicable requirements for traceability
     * @param conditions Flight conditions
     * @return Vector of requirement IDs
     */
    std::vector<std::string> getApplicableRequirements(
        const SPSFlightConditionParameters& conditions);

    // Configuration
    AircraftConfiguration aircraft_config_;
    SPSThresholdMappingConfig mapping_config_;
    bool initialized_;

    // State tracking
    SPSThresholdAdjustments previous_adjustments_;
    std::chrono::steady_clock::time_point last_calculation_time_;

    // Timing statistics
    mutable std::mutex mutex_;
    double max_calculation_time_us_;
    double total_calculation_time_us_;
    size_t calculation_count_;
    std::vector<double> recent_calculation_times_;

    // History
    std::vector<SPSThresholdAdjustments> adjustment_history_;
    static constexpr size_t MAX_HISTORY_SIZE = 500;

    // Callbacks
    std::vector<std::function<void(const SPSThresholdAdjustments&)>> callbacks_;
};

/**
 * @brief Factory for creating pre-configured threshold mappers
 */
class SPSThresholdMapperFactory {
public:
    /**
     * @brief Create conservative mapper (larger margins)
     */
    static std::unique_ptr<SPSFlightConditionThresholdMapper> createConservative(
        const AircraftConfiguration& config);

    /**
     * @brief Create nominal mapper (standard margins)
     */
    static std::unique_ptr<SPSFlightConditionThresholdMapper> createNominal(
        const AircraftConfiguration& config);

    /**
     * @brief Create adaptive mapper (dynamic margins)
     */
    static std::unique_ptr<SPSFlightConditionThresholdMapper> createAdaptive(
        const AircraftConfiguration& config);
};

} // namespace ap

#endif // SPS_FLIGHT_CONDITION_THRESHOLD_MAPPER_H
