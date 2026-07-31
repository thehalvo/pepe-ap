#pragma once

#include <chrono>
#include <cstdint>
#include <vector>
#include <unordered_map>
#include <optional>
#include <cmath>
#include <string>
#include <memory>
#include <functional>

namespace autopilot {

/**
 * Mathematical models for component aging, wear, and lifetime prediction
 *
 * Implements physics of failure models per MIL-HDBK-217F and industry standards:
 *   Exponential degradation for electronic component wear
 *   Linear degradation for mechanical wear
 *   Weibull distribution for lifetime prediction
 *   Bathtub curve for combined infant mortality, random failure, and wear out
 *   Environmental stress acceleration factors
 *
 * DO-178C DAL A certified component
 * Requirements: SR-FCC-01, SR-FCC-02, SR-SIF-04, SR-SIF-05, DR-FCC-06, VR-FCC-01
 */

enum class DegradationModelType {
    EXPONENTIAL,        // H(t) = H0 * exp(-lambda * t)
    LINEAR,             // H(t) = H0 - alpha * t
    POWER_LAW,          // H(t) = H0 * (1 - (t/L)^n)
    LOGARITHMIC,        // H(t) = H0 - k * ln(1 + t)
    ARRHENIUS,          // Temperature accelerated aging
    COFFIN_MANSON,      // Thermal cycling fatigue
    PECK,               // Humidity accelerated aging
    INVERSE_POWER_LAW   // Voltage stress aging
};

enum class LifetimeDistribution {
    WEIBULL,            // Most common for mechanical/electronic components
    EXPONENTIAL,        // Constant failure rate (random failures)
    LOGNORMAL,          // Time to failure with multiplicative degradation
    NORMAL,             // Wear out with symmetric distribution
    GAMMA               // Shock degradation processes
};

enum class BathtubRegion {
    INFANT_MORTALITY,   // Decreasing failure rate (beta < 1)
    RANDOM_FAILURE,     // Constant failure rate (beta = 1)
    WEAR_OUT            // Increasing failure rate (beta > 1)
};

struct EnvironmentalStressFactors {
    double temperature_celsius{25.0};
    double reference_temperature_celsius{25.0};
    double activation_energy_ev{0.7};

    double humidity_percent{50.0};
    double reference_humidity_percent{50.0};
    double humidity_exponent{2.66};

    double vibration_grms{0.0};
    double reference_vibration_grms{0.5};
    double vibration_exponent{2.0};

    double voltage_ratio{1.0};
    double voltage_exponent{2.5};

    double thermal_cycle_range_celsius{0.0};
    double thermal_cycles_per_hour{0.0};
    double coffin_manson_exponent{2.0};
};

struct WeibullParameters {
    double shape{2.0};                      // Beta: <1=infant, 1=random, >1=wear
    double scale{10000.0};                  // Eta (hours): characteristic life
    double location{0.0};                   // Gamma: failure free period
    double confidence_lower{0.0};
    double confidence_upper{0.0};

    bool isInfantMortality() const { return shape < 1.0; }
    bool isRandomFailure() const { return std::abs(shape - 1.0) < 0.1; }
    bool isWearOut() const { return shape > 1.0; }
    BathtubRegion getRegion() const {
        if (shape < 0.95) return BathtubRegion::INFANT_MORTALITY;
        if (shape > 1.05) return BathtubRegion::WEAR_OUT;
        return BathtubRegion::RANDOM_FAILURE;
    }
};

struct ComponentWearState {
    std::string component_id;
    std::string component_type;

    double operational_hours{0.0};
    double flight_hours{0.0};
    uint64_t power_cycles{0};
    uint64_t thermal_cycles{0};

    double accumulated_damage{0.0};
    double current_health{1.0};
    double degradation_rate_per_hour{0.0};

    double predicted_remaining_life_hours{0.0};
    double remaining_life_confidence_interval{0.0};

    std::chrono::system_clock::time_point installation_time;
    std::chrono::system_clock::time_point last_assessment_time;

    EnvironmentalStressFactors cumulative_stress;
    WeibullParameters fitted_weibull;
};

struct DegradationModelResult {
    double current_health{1.0};
    double degradation_rate{0.0};
    double remaining_useful_life_hours{0.0};
    double rul_lower_bound{0.0};
    double rul_upper_bound{0.0};
    double failure_probability_24h{0.0};
    double failure_probability_168h{0.0};
    double confidence_level{0.95};
    std::string model_used;
    bool requires_maintenance{false};
    std::string maintenance_urgency;
};

struct LifetimePredictionResult {
    double mean_time_to_failure_hours{0.0};
    double median_time_to_failure_hours{0.0};
    double b10_life_hours{0.0};
    double b50_life_hours{0.0};

    double reliability_at_current_age{1.0};
    double reliability_at_target_life{0.0};
    double hazard_rate{0.0};

    WeibullParameters weibull_fit;
    double goodness_of_fit{0.0};

    std::vector<double> survival_curve_times;
    std::vector<double> survival_curve_values;
};

class AgingDegradationModels {
public:
    struct Config {
        double failure_threshold{0.3};
        double maintenance_threshold{0.5};
        double warning_threshold{0.7};
        double confidence_level{0.95};
        double boltzmann_constant_ev_k{8.617333262e-5};
        size_t min_data_points_weibull{5};
        size_t bootstrap_iterations{1000};
        bool use_mle_estimation{true};
    };

    AgingDegradationModels();
    explicit AgingDegradationModels(const Config& config);
    ~AgingDegradationModels() = default;

    DegradationModelResult computeExponentialDegradation(
        double initial_health,
        double operational_hours,
        double degradation_rate_per_hour) const;

    DegradationModelResult computeLinearDegradation(
        double initial_health,
        double operational_hours,
        double wear_rate_per_hour) const;

    DegradationModelResult computePowerLawDegradation(
        double initial_health,
        double operational_hours,
        double design_life_hours,
        double power_exponent) const;

    DegradationModelResult computeLogarithmicDegradation(
        double initial_health,
        double operational_hours,
        double degradation_constant) const;

    LifetimePredictionResult computeWeibullLifetime(
        const WeibullParameters& params,
        double current_age_hours,
        double target_life_hours = 0.0) const;

    LifetimePredictionResult computeExponentialLifetime(
        double failure_rate_per_hour,
        double current_age_hours) const;

    LifetimePredictionResult computeLognormalLifetime(
        double median_life_hours,
        double shape_parameter,
        double current_age_hours) const;

    WeibullParameters fitWeibullDistribution(
        const std::vector<double>& failure_times_hours,
        const std::vector<bool>& censored = {}) const;

    WeibullParameters fitWeibullMLE(
        const std::vector<double>& failure_times_hours,
        const std::vector<bool>& censored) const;

    WeibullParameters fitWeibullMedianRank(
        const std::vector<double>& failure_times_hours) const;

    double computeArrheniusAccelerationFactor(
        double test_temperature_celsius,
        double use_temperature_celsius,
        double activation_energy_ev) const;

    double computePeckAccelerationFactor(
        double test_humidity_percent,
        double use_humidity_percent,
        double test_temperature_celsius,
        double use_temperature_celsius,
        double humidity_exponent = 2.66,
        double activation_energy_ev = 0.7) const;

    double computeCoffinMansonCycles(
        double thermal_range_celsius,
        double reference_range_celsius,
        double reference_cycles,
        double exponent = 2.0) const;

    double computeVibrationAccelerationFactor(
        double test_grms,
        double use_grms,
        double exponent = 2.0) const;

    double computeCombinedAccelerationFactor(
        const EnvironmentalStressFactors& stress) const;

    ComponentWearState updateWearState(
        const ComponentWearState& current_state,
        double delta_hours,
        const EnvironmentalStressFactors& environmental_stress,
        DegradationModelType model = DegradationModelType::EXPONENTIAL) const;

    double computePalmgrenMinerDamage(
        const std::vector<double>& stress_levels,
        const std::vector<uint64_t>& cycles_at_level,
        const std::vector<double>& cycles_to_failure_at_level) const;

    BathtubRegion determineBathtubRegion(
        double operational_hours,
        const WeibullParameters& component_weibull) const;

    double computeHazardRate(
        double time_hours,
        const WeibullParameters& params) const;

    double computeReliability(
        double time_hours,
        const WeibullParameters& params) const;

    double computeUnreliability(
        double time_hours,
        const WeibullParameters& params) const;

    double computeConditionalReliability(
        double current_age_hours,
        double additional_time_hours,
        const WeibullParameters& params) const;

    std::pair<double, double> computeRemainingLifeDistribution(
        double current_age_hours,
        const WeibullParameters& params,
        double confidence_level = 0.95) const;

    std::vector<std::pair<double, double>> generateSurvivalCurve(
        const WeibullParameters& params,
        double max_time_hours,
        size_t num_points = 100) const;

    std::vector<std::pair<double, double>> generateHazardCurve(
        const WeibullParameters& params,
        double max_time_hours,
        size_t num_points = 100) const;

    double computeMTTF(const WeibullParameters& params) const;
    double computeMedianLife(const WeibullParameters& params) const;
    double computeBXLife(const WeibullParameters& params, double x_percent) const;

    const Config& getConfig() const { return config_; }
    void updateConfig(const Config& new_config) { config_ = new_config; }

private:
    Config config_;

    double gammaFunction(double z) const;
    double gammaLn(double z) const;
    double incompleteGamma(double a, double x) const;
    double inverseNormalCDF(double p) const;
    double normalCDF(double x) const;
    double normalPDF(double x) const;

    std::pair<double, double> newtonRaphsonWeibull(
        const std::vector<double>& times,
        const std::vector<bool>& censored,
        double initial_beta) const;
};

class ComponentAgingTracker {
public:
    struct ComponentTypeProfile {
        std::string type_name;
        WeibullParameters baseline_weibull;
        double nominal_degradation_rate;
        DegradationModelType preferred_model;
        double design_life_hours;
        double maintenance_interval_hours;

        double temperature_activation_energy{0.7};
        double humidity_exponent{2.66};
        double vibration_exponent{2.0};

        std::vector<std::string> failure_modes;
        std::unordered_map<std::string, double> failure_mode_proportions;
    };

    explicit ComponentAgingTracker(
        std::shared_ptr<AgingDegradationModels> models = nullptr);
    ~ComponentAgingTracker() = default;

    void registerComponentType(const ComponentTypeProfile& profile);

    void registerComponent(
        const std::string& component_id,
        const std::string& type_name,
        double initial_health = 1.0,
        double initial_operational_hours = 0.0);

    void updateOperationalTime(
        const std::string& component_id,
        double delta_hours,
        bool is_flight_time,
        const EnvironmentalStressFactors& stress = {});

    void recordThermalCycle(
        const std::string& component_id,
        double temperature_range_celsius);

    void recordPowerCycle(const std::string& component_id);

    DegradationModelResult assessComponent(
        const std::string& component_id) const;

    LifetimePredictionResult predictLifetime(
        const std::string& component_id) const;

    std::optional<ComponentWearState> getWearState(
        const std::string& component_id) const;

    std::vector<std::string> getComponentsRequiringMaintenance() const;

    std::vector<std::string> getComponentsApproachingEndOfLife(
        double threshold_hours = 500.0) const;

    void updateFromFleetData(
        const std::string& component_type,
        const std::vector<double>& fleet_failure_times,
        const std::vector<bool>& censored = {});

    std::string generateAgingReport() const;

private:
    std::shared_ptr<AgingDegradationModels> models_;
    std::unordered_map<std::string, ComponentTypeProfile> type_profiles_;
    std::unordered_map<std::string, ComponentWearState> component_states_;
    std::unordered_map<std::string, std::string> component_types_;
};

namespace sensor_aging_profiles {
    ComponentAgingTracker::ComponentTypeProfile createAirspeedSensorProfile();
    ComponentAgingTracker::ComponentTypeProfile createAltitudeSensorProfile();
    ComponentAgingTracker::ComponentTypeProfile createAttitudeSensorProfile();
    ComponentAgingTracker::ComponentTypeProfile createAoASensorProfile();
    ComponentAgingTracker::ComponentTypeProfile createGPSReceiverProfile();
    ComponentAgingTracker::ComponentTypeProfile createINSProfile();
    ComponentAgingTracker::ComponentTypeProfile createTemperatureSensorProfile();
    ComponentAgingTracker::ComponentTypeProfile createPressureSensorProfile();
    ComponentAgingTracker::ComponentTypeProfile createServoActuatorProfile();
    ComponentAgingTracker::ComponentTypeProfile createFCCProfile();
}

}  // namespace autopilot
