#ifndef FEP_DYNAMIC_MARGIN_ADJUSTER_H
#define FEP_DYNAMIC_MARGIN_ADJUSTER_H

#include "ap_types.h"
#include "aircraft_configuration.h"
#include <chrono>
#include <mutex>
#include <map>
#include <string>

namespace ap {

/**
 * @brief Margin adjustment strategy for different conditions
 */
enum class MarginStrategy {
    CONSERVATIVE,   // Larger margins for increased safety
    NOMINAL,        // Standard design margins
    AGGRESSIVE,     // Reduced margins for performance (within limits)
    ADAPTIVE        // Dynamically adjust based on real-time conditions
};

/**
 * @brief Flight condition factors affecting margins
 */
struct FlightConditionFactors {
    FlightPhase phase = FlightPhase::CRUISE;
    EnvironmentalCondition turbulence = EnvironmentalCondition::CALM;
    bool icing_detected = false;
    bool windshear_detected = false;
    bool heavy_rain = false;
    double gust_intensity = 0.0;        // 0.0 to 1.0 scale
    double sensor_degradation = 0.0;    // 0.0 (perfect) to 1.0 (degraded)
    double system_health = 1.0;         // 1.0 (healthy) to 0.0 (degraded)

    // Temperature effects per FR-FEP-01/FR-FEP-05
    double temperature_c = 15.0;        // Outside air temperature in Celsius
    double altitude_ft = 0.0;           // Altitude in feet for ISA calculations
    double isa_deviation_c = 0.0;       // Temperature deviation from ISA
    bool temperature_valid = false;     // Temperature data validity flag
};

/**
 * @brief Aircraft configuration factors affecting margins
 */
struct AircraftConfigFactors {
    bool flaps_extended = false;
    int flap_position = 0;              // 0=clean, 1-5=extended positions
    bool gear_extended = false;
    double weight_ratio = 1.0;          // Current weight / max weight
    double cg_position_percent = 25.0;  // Center of gravity position
    bool high_altitude = false;         // Above 35,000 ft
};

/**
 * @brief Dynamic margin values for all envelope limits
 */
struct DynamicMargins {
    // Speed margins
    double min_speed_warning_margin_kts = 10.0;
    double max_speed_warning_margin_kts = 5.0;

    // Angle of attack margins
    double max_aoa_warning_margin_deg = 3.0;
    double min_aoa_warning_margin_deg = 1.0;

    // Bank angle margins
    double max_bank_warning_margin_deg = 5.0;

    // Pitch angle margins
    double max_pitch_up_warning_margin_deg = 5.0;
    double max_pitch_down_warning_margin_deg = 5.0;

    // Load factor margins
    double max_load_factor_warning_margin = 0.2;
    double min_load_factor_warning_margin = 0.2;

    // Metadata
    std::string adjustment_rationale;
    double safety_factor = 1.0;         // Applied safety multiplier
    std::chrono::steady_clock::time_point calculation_time;
};

/**
 * @brief Margin adjustment configuration
 */
struct MarginAdjustmentConfig {
    MarginStrategy strategy = MarginStrategy::ADAPTIVE;

    // Adjustment limits (safety constraints)
    double min_speed_margin_kts = 5.0;      // Never go below 5 knots
    double max_speed_margin_kts = 20.0;     // Never exceed 20 knots
    double min_aoa_margin_deg = 1.0;        // Never go below 1 degree
    double max_aoa_margin_deg = 5.0;        // Never exceed 5 degrees

    // Adjustment rates (how aggressively to adjust)
    double turbulence_factor = 1.5;         // Increase margins by 50% in turbulence
    double icing_factor = 1.3;              // Increase margins by 30% in icing
    double windshear_factor = 1.4;          // Increase margins by 40% in windshear
    double takeoff_landing_factor = 1.2;    // Increase margins by 20% in T/O or landing
    double heavy_weight_factor = 1.1;       // Increase margins by 10% when heavy
    double degraded_sensor_factor = 1.25;   // Increase margins by 25% with sensor issues

    // Temperature adjustment factors per FR-FEP-01/FR-FEP-05
    double hot_day_factor = 1.15;           // Increase margins by 15% in hot conditions (ISA+20C)
    double extreme_hot_factor = 1.25;       // Increase margins by 25% in extreme heat (ISA+30C)
    double cold_day_factor = 0.95;          // Slightly reduce margins in cold (ISA-20C)
    double hot_threshold_c = 15.0;          // ISA deviation above which hot adjustments apply
    double extreme_hot_threshold_c = 25.0;  // ISA deviation above which extreme hot applies
    double cold_threshold_c = -15.0;        // ISA deviation below which cold adjustments apply

    // Enable/disable specific adjustments
    bool enable_phase_adjustment = true;
    bool enable_weather_adjustment = true;
    bool enable_config_adjustment = true;
    bool enable_weight_adjustment = true;
    bool enable_sensor_health_adjustment = true;
    bool enable_temperature_adjustment = true;  // Temperature effects per FR-FEP-01

    // Performance constraints
    bool enforce_200ms_timing = true;       // DO-178C Section 4.2 requirement
    bool enable_adjustment_rate_limiting = true;  // Prevent rapid margin changes
    double max_margin_change_rate = 0.1;    // Max change per second (prevent oscillation)
};

/**
 * @brief FEP Dynamic Margin Adjuster
 *
 * Dynamically adjusts flight envelope protection margins based on:
 * - Flight phase (takeoff, cruise, landing, etc.)
 * - Environmental conditions (turbulence, icing, windshear)
 * - Aircraft configuration (flaps, gear, weight, CG)
 * - System health (sensor accuracy, redundancy status)
 *
 * This provides adaptive envelope protection that maintains safety
 * while optimizing performance across varying flight conditions.
 *
 * DAL: A (catastrophic failure condition)
 * Timing: Must complete within 200ms per DO-178C Section 4.2
 */
class FEPDynamicMarginAdjuster {
public:
    /**
     * @brief Constructor
     * @param config Aircraft configuration
     * @param adjustment_config Margin adjustment configuration
     */
    explicit FEPDynamicMarginAdjuster(
        const AircraftConfiguration& config,
        const MarginAdjustmentConfig& adjustment_config = MarginAdjustmentConfig());

    ~FEPDynamicMarginAdjuster() = default;

    /**
     * @brief Initialize the margin adjuster
     * @return Status code
     */
    StatusCode initialize();

    /**
     * @brief Calculate dynamic margins based on current conditions
     * @param state Current aircraft state
     * @param flight_factors Flight condition factors
     * @param config_factors Aircraft configuration factors
     * @return Calculated dynamic margins
     */
    DynamicMargins calculateDynamicMargins(
        const AircraftState& state,
        const FlightConditionFactors& flight_factors,
        const AircraftConfigFactors& config_factors);

    /**
     * @brief Update margin adjustment configuration
     * @param config New configuration
     */
    void updateConfiguration(const MarginAdjustmentConfig& config);

    /**
     * @brief Get current margin adjustment configuration
     * @return Current configuration
     */
    MarginAdjustmentConfig getConfiguration() const;

    /**
     * @brief Get baseline (nominal) margins
     * @return Baseline margins from aircraft configuration
     */
    DynamicMargins getBaselineMargins() const;

    /**
     * @brief Set margin adjustment strategy
     * @param strategy New strategy
     */
    void setStrategy(MarginStrategy strategy);

    /**
     * @brief Get current margin adjustment strategy
     * @return Current strategy
     */
    MarginStrategy getStrategy() const;

    /**
     * @brief Get timing statistics
     * @return Pair of (max_calculation_time_ms, average_calculation_time_ms)
     */
    std::pair<double, double> getTimingStatistics() const;

    /**
     * @brief Check if timing requirement is met
     * @return true if all calculations complete within 200ms
     */
    bool meetsTimingRequirement() const;

    /**
     * @brief Get margin adjustment history for analysis
     * @return Recent margin adjustments
     */
    std::vector<DynamicMargins> getMarginHistory() const;

    /**
     * @brief Generate margin adjustment report
     * @return Human-readable report of margin adjustments and rationale
     */
    std::string generateAdjustmentReport() const;

private:
    /**
     * @brief Calculate phase-based margin adjustments
     * @param phase Current flight phase
     * @param baseline Baseline margins
     * @return Adjusted margins
     */
    DynamicMargins calculatePhaseAdjustment(
        FlightPhase phase,
        const DynamicMargins& baseline);

    /**
     * @brief Calculate weather-based margin adjustments
     * @param factors Flight condition factors
     * @param baseline Baseline margins
     * @return Adjusted margins
     */
    DynamicMargins calculateWeatherAdjustment(
        const FlightConditionFactors& factors,
        const DynamicMargins& baseline);

    /**
     * @brief Calculate configuration-based margin adjustments
     * @param factors Aircraft configuration factors
     * @param baseline Baseline margins
     * @return Adjusted margins
     */
    DynamicMargins calculateConfigAdjustment(
        const AircraftConfigFactors& factors,
        const DynamicMargins& baseline);

    /**
     * @brief Calculate weight/CG-based margin adjustments
     * @param factors Aircraft configuration factors
     * @param baseline Baseline margins
     * @return Adjusted margins
     */
    DynamicMargins calculateWeightCGAdjustment(
        const AircraftConfigFactors& factors,
        const DynamicMargins& baseline);

    /**
     * @brief Calculate sensor health-based margin adjustments
     * @param factors Flight condition factors
     * @param baseline Baseline margins
     * @return Adjusted margins
     */
    DynamicMargins calculateSensorHealthAdjustment(
        const FlightConditionFactors& factors,
        const DynamicMargins& baseline);

    /**
     * @brief Calculate temperature-based margin adjustments per FR-FEP-01/FR-FEP-05
     * @param factors Flight condition factors including temperature data
     * @param baseline Baseline margins
     * @return Adjusted margins accounting for temperature effects on stall and control
     */
    DynamicMargins calculateTemperatureAdjustment(
        const FlightConditionFactors& factors,
        const DynamicMargins& baseline);

    /**
     * @brief Apply safety constraints to margins
     * @param margins Calculated margins
     * @return Constrained margins within safety limits
     */
    DynamicMargins applySafetyConstraints(const DynamicMargins& margins);

    /**
     * @brief Apply rate limiting to prevent rapid margin changes
     * @param new_margins New calculated margins
     * @param previous_margins Previous margins
     * @param delta_time Time since last calculation
     * @return Rate-limited margins
     */
    DynamicMargins applyRateLimiting(
        const DynamicMargins& new_margins,
        const DynamicMargins& previous_margins,
        double delta_time);

    /**
     * @brief Combine multiple margin adjustments
     * @param adjustments Vector of margin adjustments to combine
     * @return Combined margins
     */
    DynamicMargins combineAdjustments(const std::vector<DynamicMargins>& adjustments);

    /**
     * @brief Validate margins meet certification requirements
     * @param margins Margins to validate
     * @return true if valid
     */
    bool validateMargins(const DynamicMargins& margins);

    /**
     * @brief Record timing for performance monitoring
     * @param calculation_time_ms Calculation time in milliseconds
     */
    void recordTiming(double calculation_time_ms);

    // Configuration and state
    AircraftConfiguration aircraft_config_;
    MarginAdjustmentConfig adjustment_config_;
    bool initialized_;

    // Previous state for rate limiting
    DynamicMargins previous_margins_;
    std::chrono::steady_clock::time_point last_calculation_time_;

    // Timing statistics
    mutable std::mutex mutex_;
    double max_calculation_time_ms_;
    double total_calculation_time_ms_;
    size_t calculation_count_;
    std::vector<double> recent_calculation_times_;

    // History for analysis
    std::vector<DynamicMargins> margin_history_;
    static constexpr size_t MAX_HISTORY_SIZE = 1000;
};

/**
 * @brief Factory for creating pre-configured margin adjusters
 */
class MarginAdjusterFactory {
public:
    /**
     * @brief Create conservative adjuster (larger margins)
     */
    static std::unique_ptr<FEPDynamicMarginAdjuster> createConservative(
        const AircraftConfiguration& config);

    /**
     * @brief Create nominal adjuster (standard margins)
     */
    static std::unique_ptr<FEPDynamicMarginAdjuster> createNominal(
        const AircraftConfiguration& config);

    /**
     * @brief Create adaptive adjuster (dynamic margins)
     */
    static std::unique_ptr<FEPDynamicMarginAdjuster> createAdaptive(
        const AircraftConfiguration& config);
};

} // namespace ap

#endif // FEP_DYNAMIC_MARGIN_ADJUSTER_H
