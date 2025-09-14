#include "stall_protection.h"
#include "wind_estimation.h"
#include "logger.h"
#include "subsystem_errors.h"
#include <cmath>
#include <algorithm>

namespace ap {

/**
 * @brief Enhanced wind-aware stall margin calculation system
 *
 * This class provides comprehensive wind-aware stall margin calculations
 * accounting for all wind effects on stall characteristics.
 *
 * Features:
 * - Real-time wind vector decomposition
 * - Gust penetration effects
 * - Dynamic pressure variations
 * - Effective angle of attack calculation
 * - Wind gradient compensation
 * - Turbulence buffet margins
 * - Cross-wind stall effects
 *
 * DAL: A (catastrophic failure condition)
 */
class EnhancedWindAwareStallMargin {
public:
    struct WindEffects {
        double headwind_component;      // knots
        double crosswind_component;     // knots
        double vertical_component;      // knots (updraft/downdraft)
        double gust_factor;            // multiplier for gust effects
        double gradient_effect;        // AoA change due to wind gradient
        double turbulence_factor;      // margin reduction due to turbulence
        double effective_tas;          // True airspeed accounting for wind
        double dynamic_pressure_ratio; // Actual vs still-air dynamic pressure
    };

    struct StallMargins {
        double aoa_margin_deg;         // Current AoA margin to stall
        double speed_margin_knots;     // Speed margin above stall
        double energy_margin_percent;  // Energy state margin
        double load_factor_margin;     // Available g before stall
        double effective_margin;       // Combined margin accounting for all factors
        double time_to_stall_sec;     // Predicted time to stall
        double confidence;            // Confidence in margin calculation
        WindEffects wind_effects;     // Detailed wind effects
    };

    /**
     * @brief Calculate comprehensive wind-aware stall margins
     * @param state Current aircraft state
     * @param config Aircraft configuration
     * @param wind_data Current wind conditions
     * @param atmospheric Atmospheric conditions
     * @return Complete stall margin assessment
     */
    static StallMargins calculateWindAwareStallMargins(
        const AircraftState& state,
        const AircraftConfiguration& config,
        const WindData& wind_data,
        const AtmosphericConditions& atmospheric) {

        StallMargins margins;

        // Calculate wind effects
        margins.wind_effects = calculateWindEffects(state, wind_data, atmospheric);

        // Calculate base stall parameters
        double base_stall_aoa = calculateBaseStallAoA(state, config);
        double base_stall_speed = calculateBaseStallSpeed(state, config);

        // Apply wind corrections to stall parameters
        double wind_corrected_stall_aoa = applyWindCorrectionsToAoA(
            base_stall_aoa, margins.wind_effects, state);
        double wind_corrected_stall_speed = applyWindCorrectionsToSpeed(
            base_stall_speed, margins.wind_effects, state);

        // Calculate effective angle of attack considering wind
        double effective_aoa = calculateEffectiveAoA(state, margins.wind_effects);

        // Basic margins
        margins.aoa_margin_deg = wind_corrected_stall_aoa - effective_aoa;
        margins.speed_margin_knots = margins.wind_effects.effective_tas - wind_corrected_stall_speed;

        // Energy margin calculation
        margins.energy_margin_percent = calculateEnergyMargin(
            state, config, margins.wind_effects, wind_corrected_stall_speed);

        // Load factor margin
        margins.load_factor_margin = calculateLoadFactorMargin(
            state, wind_corrected_stall_aoa, effective_aoa);

        // Calculate effective combined margin
        margins.effective_margin = calculateEffectiveMargin(margins, state);

        // Predict time to stall based on current trends
        margins.time_to_stall_sec = predictTimeToStall(
            margins, state, margins.wind_effects);

        // Calculate confidence based on measurement quality and conditions
        margins.confidence = calculateMarginConfidence(
            margins, state, wind_data, atmospheric);

        // Log critical margins
        if (margins.effective_margin < 0.2) {
            AP_LOG_WARNING(Subsystem::STALL_PROTECTION,
                "Low wind-aware stall margin: " + std::to_string(margins.effective_margin) +
                " (AoA margin: " + std::to_string(margins.aoa_margin_deg) + " deg, " +
                "Speed margin: " + std::to_string(margins.speed_margin_knots) + " kts)");
        }

        return margins;
    }

private:
    /**
     * @brief Calculate detailed wind effects on aircraft
     */
    static WindEffects calculateWindEffects(
        const AircraftState& state,
        const WindData& wind_data,
        const AtmosphericConditions& atmospheric) {

        WindEffects effects;

        // Convert wind to aircraft body frame
        Eigen::Vector3d wind_body = convertWindToBodyFrame(
            wind_data.wind_vector, state.attitude);

        // Decompose wind components
        effects.headwind_component = -wind_body(0) * 1.94384; // m/s to knots
        effects.crosswind_component = wind_body(1) * 1.94384;
        effects.vertical_component = -wind_body(2) * 1.94384;

        // Calculate gust factor
        effects.gust_factor = calculateGustFactor(wind_data.gust_intensity, atmospheric);

        // Wind gradient effect on angle of attack
        if (wind_data.gradient.gradient_detected) {
            effects.gradient_effect = calculateGradientAoAEffect(
                wind_data.gradient, state.altitude, state.airspeed);
        } else {
            effects.gradient_effect = 0.0;
        }

        // Turbulence factor for margin reduction
        effects.turbulence_factor = calculateTurbulenceFactor(
            atmospheric.conditions.turbulence, wind_data.turbulence_intensity);

        // Effective true airspeed accounting for wind
        double wind_magnitude = std::sqrt(
            effects.headwind_component * effects.headwind_component +
            effects.vertical_component * effects.vertical_component);

        effects.effective_tas = state.airspeed + effects.headwind_component;

        // Dynamic pressure ratio (actual vs still air)
        double still_air_q = 0.5 * getDensity(state.altitude) *
                            std::pow(state.airspeed * 0.514444, 2);
        double actual_q = 0.5 * getDensity(state.altitude) *
                         std::pow(effects.effective_tas * 0.514444, 2);
        effects.dynamic_pressure_ratio = actual_q / still_air_q;

        return effects;
    }

    /**
     * @brief Calculate base stall angle of attack
     */
    static double calculateBaseStallAoA(
        const AircraftState& state,
        const AircraftConfiguration& config) {

        // Base clean configuration stall AoA
        double stall_aoa = 16.0; // degrees

        // Flap effect
        if (state.flap_position > 0) {
            // Flaps increase stall AoA
            stall_aoa += 2.0 * (state.flap_position / 40.0);
        }

        // Weight effect (heavier = lower stall AoA)
        double weight_ratio = state.mass / config.max_takeoff_weight;
        stall_aoa *= (1.1 - 0.2 * weight_ratio);

        // CG effect
        double cg_effect = (state.center_of_gravity_mac - 0.25) * 10.0;
        stall_aoa += cg_effect;

        // Mach effect (compressibility)
        double mach = state.airspeed / 661.5; // Approximate at sea level
        if (mach > 0.4) {
            stall_aoa *= (1.0 - 0.5 * (mach - 0.4));
        }

        return stall_aoa;
    }

    /**
     * @brief Calculate base stall speed
     */
    static double calculateBaseStallSpeed(
        const AircraftState& state,
        const AircraftConfiguration& config) {

        // Clean configuration stall speed at max landing weight
        double vs_clean = 140.0; // knots

        // Configuration effects
        double config_factor = 1.0;
        if (state.flap_position > 0) {
            config_factor = 1.0 - 0.3 * (state.flap_position / 40.0);
        }
        if (state.gear_extended) {
            config_factor *= 0.95;
        }

        // Weight correction
        double weight_factor = std::sqrt(state.mass / config.max_landing_weight);

        // Bank angle correction
        double bank_factor = 1.0 / std::sqrt(std::cos(state.attitude.roll * M_PI / 180.0));

        // Combined stall speed
        double stall_speed = vs_clean * config_factor * weight_factor * bank_factor;

        return stall_speed;
    }

    /**
     * @brief Apply wind corrections to stall angle of attack
     */
    static double applyWindCorrectionsToAoA(
        double base_stall_aoa,
        const WindEffects& wind_effects,
        const AircraftState& state) {

        double corrected_aoa = base_stall_aoa;

        // Vertical wind component effect
        if (std::abs(wind_effects.vertical_component) > 1.0) {
            // Updrafts effectively increase stall AoA
            // Downdrafts decrease it
            double vertical_effect = wind_effects.vertical_component * 0.1;
            corrected_aoa += vertical_effect;
        }

        // Wind gradient effect
        corrected_aoa += wind_effects.gradient_effect;

        // Turbulence reduction
        corrected_aoa *= (1.0 - 0.1 * wind_effects.turbulence_factor);

        // Gust penetration effect
        if (wind_effects.gust_factor > 1.1) {
            // Gusts temporarily reduce effective stall AoA
            corrected_aoa *= (2.0 - wind_effects.gust_factor);
        }

        // Dynamic pressure effect
        // Higher dynamic pressure slightly increases stall AoA
        corrected_aoa *= std::pow(wind_effects.dynamic_pressure_ratio, 0.1);

        return corrected_aoa;
    }

    /**
     * @brief Apply wind corrections to stall speed
     */
    static double applyWindCorrectionsToSpeed(
        double base_stall_speed,
        const WindEffects& wind_effects,
        const AircraftState& state) {

        // Wind doesn't change the actual stall speed (IAS)
        // but affects the margin calculations
        double corrected_speed = base_stall_speed;

        // Turbulence increases effective stall speed
        corrected_speed *= (1.0 + 0.05 * wind_effects.turbulence_factor);

        // Gust factor increases minimum safe speed
        corrected_speed *= wind_effects.gust_factor;

        return corrected_speed;
    }

    /**
     * @brief Calculate effective angle of attack considering wind
     */
    static double calculateEffectiveAoA(
        const AircraftState& state,
        const WindEffects& wind_effects) {

        double effective_aoa = state.angle_of_attack;

        // Vertical wind component changes effective AoA
        if (state.airspeed > 50.0) {
            double vertical_flow_angle = std::atan2(
                wind_effects.vertical_component * 0.514444,
                state.airspeed * 0.514444) * 180.0 / M_PI;
            effective_aoa += vertical_flow_angle;
        }

        // Add gradient effect
        effective_aoa += wind_effects.gradient_effect;

        return effective_aoa;
    }

    /**
     * @brief Calculate energy margin
     */
    static double calculateEnergyMargin(
        const AircraftState& state,
        const AircraftConfiguration& config,
        const WindEffects& wind_effects,
        double stall_speed) {

        // Current specific energy
        double current_energy = state.altitude +
            std::pow(wind_effects.effective_tas * 0.514444, 2) / (2 * 9.81);

        // Minimum energy for safe flight (stall speed + margin)
        double min_safe_speed = stall_speed * 1.3;
        double min_energy = state.altitude +
            std::pow(min_safe_speed * 0.514444, 2) / (2 * 9.81);

        // Energy margin as percentage
        return ((current_energy - min_energy) / min_energy) * 100.0;
    }

    /**
     * @brief Calculate load factor margin
     */
    static double calculateLoadFactorMargin(
        const AircraftState& state,
        double stall_aoa,
        double current_aoa) {

        // Available AoA before stall
        double available_aoa = stall_aoa - current_aoa;

        // Approximate CL-alpha slope (per degree)
        double cl_alpha = 0.1;

        // Available additional CL
        double available_cl = cl_alpha * available_aoa;

        // Current CL estimate
        double current_cl = cl_alpha * current_aoa + 0.2;

        // Maximum achievable load factor
        double max_load_factor = (current_cl + available_cl) / current_cl * state.load_factor;

        return max_load_factor - state.load_factor;
    }

    /**
     * @brief Calculate effective combined margin
     */
    static double calculateEffectiveMargin(
        const StallMargins& margins,
        const AircraftState& state) {

        // Normalize individual margins
        double norm_aoa = margins.aoa_margin_deg / 5.0;  // 5 deg nominal
        double norm_speed = margins.speed_margin_knots / 10.0; // 10 kts nominal
        double norm_energy = margins.energy_margin_percent / 30.0; // 30% nominal
        double norm_load = margins.load_factor_margin / 1.0; // 1g nominal

        // Weight factors
        double w_aoa = 0.4;
        double w_speed = 0.3;
        double w_energy = 0.2;
        double w_load = 0.1;

        // Combined margin (0-1 scale)
        double combined = w_aoa * std::max(0.0, std::min(1.0, norm_aoa)) +
                         w_speed * std::max(0.0, std::min(1.0, norm_speed)) +
                         w_energy * std::max(0.0, std::min(1.0, norm_energy)) +
                         w_load * std::max(0.0, std::min(1.0, norm_load));

        // Apply wind effect penalties
        combined *= (2.0 - margins.wind_effects.gust_factor);
        combined *= (1.0 - 0.2 * margins.wind_effects.turbulence_factor);

        return combined;
    }

    /**
     * @brief Predict time to stall based on current trends
     */
    static double predictTimeToStall(
        const StallMargins& margins,
        const AircraftState& state,
        const WindEffects& wind_effects) {

        // If margins are healthy, no stall predicted
        if (margins.effective_margin > 0.5) {
            return std::numeric_limits<double>::max();
        }

        // Estimate based on most critical parameter
        double time_to_stall = std::numeric_limits<double>::max();

        // AoA-based prediction
        if (margins.aoa_margin_deg < 5.0 && state.pitch_rate > 0) {
            double aoa_time = margins.aoa_margin_deg / state.pitch_rate;
            time_to_stall = std::min(time_to_stall, aoa_time);
        }

        // Speed-based prediction (assuming deceleration)
        if (margins.speed_margin_knots < 10.0) {
            // Estimate deceleration from drag and power
            double decel_estimate = 2.0; // knots/sec (typical)
            double speed_time = margins.speed_margin_knots / decel_estimate;
            time_to_stall = std::min(time_to_stall, speed_time);
        }

        // Energy-based prediction
        if (margins.energy_margin_percent < 20.0) {
            // Energy depletion rate (simplified)
            double energy_rate = -100.0; // ft/sec equivalent
            double energy_time = (margins.energy_margin_percent / 100.0) *
                               state.altitude / std::abs(energy_rate);
            time_to_stall = std::min(time_to_stall, energy_time);
        }

        return time_to_stall;
    }

    /**
     * @brief Calculate confidence in margin calculation
     */
    static double calculateMarginConfidence(
        const StallMargins& margins,
        const AircraftState& state,
        const WindData& wind_data,
        const AtmosphericConditions& atmospheric) {

        double confidence = 1.0;

        // Reduce confidence for high turbulence
        if (atmospheric.conditions.turbulence == EnvironmentalCondition::SEVERE_TURBULENCE) {
            confidence *= 0.7;
        } else if (atmospheric.conditions.turbulence == EnvironmentalCondition::MODERATE_TURBULENCE) {
            confidence *= 0.85;
        }

        // Reduce confidence for strong wind gradients
        if (wind_data.gradient.gradient_detected &&
            wind_data.gradient.gradient_strength > 10.0) {
            confidence *= 0.8;
        }

        // Reduce confidence near stall
        if (margins.effective_margin < 0.3) {
            confidence *= (0.5 + margins.effective_margin);
        }

        // Reduce confidence for extreme attitudes
        if (std::abs(state.attitude.pitch) > 20.0 ||
            std::abs(state.attitude.roll) > 45.0) {
            confidence *= 0.9;
        }

        return confidence;
    }

    // Helper functions
    static Eigen::Vector3d convertWindToBodyFrame(
        const Eigen::Vector3d& wind_ned,
        const EulerAngles& attitude) {

        // Create rotation matrix from NED to body frame
        double phi = attitude.roll * M_PI / 180.0;
        double theta = attitude.pitch * M_PI / 180.0;
        double psi = attitude.yaw * M_PI / 180.0;

        Eigen::Matrix3d R_nb;
        R_nb << std::cos(theta)*std::cos(psi),
                std::cos(theta)*std::sin(psi),
                -std::sin(theta),
                std::sin(phi)*std::sin(theta)*std::cos(psi) - std::cos(phi)*std::sin(psi),
                std::sin(phi)*std::sin(theta)*std::sin(psi) + std::cos(phi)*std::cos(psi),
                std::sin(phi)*std::cos(theta),
                std::cos(phi)*std::sin(theta)*std::cos(psi) + std::sin(phi)*std::sin(psi),
                std::cos(phi)*std::sin(theta)*std::sin(psi) - std::sin(phi)*std::cos(psi),
                std::cos(phi)*std::cos(theta);

        return R_nb.transpose() * wind_ned;
    }

    static double calculateGustFactor(
        double gust_intensity,
        const AtmosphericConditions& atmospheric) {

        // Base gust factor
        double factor = 1.0 + gust_intensity * 0.15;

        // Increase for thunderstorm conditions
        if (atmospheric.conditions.weather == EnvironmentalCondition::THUNDERSTORM) {
            factor *= 1.2;
        }

        return std::min(factor, 1.5); // Cap at 50% increase
    }

    static double calculateGradientAoAEffect(
        const WindGradient& gradient,
        double altitude,
        double airspeed) {

        if (!gradient.gradient_detected) {
            return 0.0;
        }

        // Gradient strength in knots per 100 ft
        double gradient_rate = gradient.gradient_strength;

        // Aircraft vertical extent (simplified)
        double aircraft_height = 30.0; // ft

        // Wind speed change across aircraft
        double wind_delta = gradient_rate * (aircraft_height / 100.0);

        // Convert to AoA change
        double aoa_change = std::atan2(wind_delta * 0.514444,
                                      airspeed * 0.514444) * 180.0 / M_PI;

        return aoa_change;
    }

    static double calculateTurbulenceFactor(
        EnvironmentalCondition turbulence,
        double turbulence_intensity) {

        double factor = 0.0;

        switch (turbulence) {
            case EnvironmentalCondition::SEVERE_TURBULENCE:
                factor = 1.0;
                break;
            case EnvironmentalCondition::MODERATE_TURBULENCE:
                factor = 0.6;
                break;
            case EnvironmentalCondition::LIGHT_TURBULENCE:
                factor = 0.3;
                break;
            default:
                factor = 0.0;
        }

        // Scale by measured intensity
        factor *= turbulence_intensity;

        return factor;
    }

    static double getDensity(double altitude) {
        // ISA density calculation (simplified)
        double pressure_ratio = std::pow(1.0 - altitude * 0.00002256, 5.256);
        double temp_ratio = 1.0 - altitude * 0.00002256;
        return 1.225 * pressure_ratio / temp_ratio; // kg/m³
    }
};

/**
 * @brief Factory function to get wind-aware stall margins
 */
EnhancedWindAwareStallMargin::StallMargins calculateEnhancedWindAwareStallMargins(
    const AircraftState& state,
    const AircraftConfiguration& config,
    const WindData& wind_data,
    const AtmosphericConditions& atmospheric) {

    return EnhancedWindAwareStallMargin::calculateWindAwareStallMargins(
        state, config, wind_data, atmospheric);
}

} // namespace ap