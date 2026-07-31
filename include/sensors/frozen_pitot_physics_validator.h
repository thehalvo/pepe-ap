#pragma once
#include "../ap_types.h"
#include "pitot_static_interface.h"
#include <vector>
#include <cmath>

namespace autopilot {
namespace sensors {

/**
 * @brief Physics-based validation for frozen pitot tube detection
 *
 * This class implements advanced physics constraints to detect frozen pitot conditions
 * by analyzing the relationships between various flight parameters that must obey
 * physical laws. A frozen pitot tube violates these relationships in predictable ways.
 */
class FrozenPitotPhysicsValidator {
public:
    struct ValidationResult {
        bool passed = true;
        float confidence = 1.0f;
        std::string failure_reason;

        struct PhysicsChecks {
            bool energy_conservation = true;
            bool lift_equation_consistency = true;
            bool drag_polar_consistency = true;
            bool power_required_consistency = true;
            bool altitude_ias_relationship = true;
            bool mach_temperature_consistency = true;
            bool pressure_altitude_consistency = true;
        } checks;
    };

    struct AircraftParameters {
        // Basic aircraft characteristics
        float wing_area_sqm = 124.6f;          // Example: Boeing 737
        float mass_kg = 70000.0f;              // Typical operating weight
        float cd0 = 0.02f;                     // Parasitic drag coefficient
        float k_induced = 0.04f;               // Induced drag factor
        float max_cl = 1.5f;                   // Maximum lift coefficient
        float stall_cl = 1.2f;                 // Stall lift coefficient

        // Engine parameters
        float max_thrust_n = 120000.0f;        // Total thrust available
        float thrust_lapse_rate = 0.7f;        // Thrust reduction with altitude

        // Operating limits
        float min_speed_kts = 120.0f;          // Minimum operating speed
        float max_speed_kts = 340.0f;          // Maximum operating speed (VMO)
        float max_mach = 0.82f;                // MMO
    };

    FrozenPitotPhysicsValidator();
    explicit FrozenPitotPhysicsValidator(const AircraftParameters& params);

    /**
     * @brief Validate flight parameters against physics constraints
     *
     * @param state Current aircraft state
     * @param air_data Air data measurements to validate
     * @return ValidationResult indicating if physics constraints are satisfied
     */
    ValidationResult validate(const ap::AircraftState& state, const AirDataMeasurements& air_data);

    /**
     * @brief Check for frozen pitot specific signatures
     *
     * Frozen pitot tubes create specific patterns that violate physics:
     * - IAS increases with altitude (opposite of normal)
     * - Energy balance is violated
     * - Lift/drag relationships become inconsistent
     */
    bool checkFrozenPitotSignature(const ap::AircraftState& state,
                                  const AirDataMeasurements& air_data,
                                  float& anomaly_score);

    /**
     * @brief Validate lift equation consistency
     *
     * Lift = 0.5 * rho * V^2 * S * CL = Weight (in level flight)
     */
    bool validateLiftEquation(const ap::AircraftState& state,
                             const AirDataMeasurements& air_data,
                             float& cl_calculated);

private:
    AircraftParameters params_;

    /**
     * @brief Validate energy conservation
     *
     * Total energy = Kinetic Energy + Potential Energy
     * Should be conserved in steady flight (with thrust/drag balance)
     */
    bool validateEnergyConservation(const ap::AircraftState& state,
                                   const AirDataMeasurements& air_data,
                                   float& error_magnitude);

    /**
     * @brief Validate drag polar relationship
     *
     * CD = CD0 + k * CL^2
     * Thrust = Drag (in steady flight)
     */
    bool validateDragPolar(const ap::AircraftState& state,
                          const AirDataMeasurements& air_data,
                          float cl_calculated);

    /**
     * @brief Validate power required curve
     *
     * Power = Thrust * Velocity
     * Should follow expected curve for aircraft
     */
    bool validatePowerRequired(const ap::AircraftState& state,
                              const AirDataMeasurements& air_data);

    /**
     * @brief Check altitude-IAS relationship
     *
     * For frozen pitot: IAS incorrectly increases with altitude
     * Normal: IAS decreases with altitude for constant TAS
     */
    bool validateAltitudeIASRelationship(const AirDataMeasurements& air_data,
                                        float altitude_change,
                                        float ias_change);

    /**
     * @brief Validate Mach number and temperature consistency
     *
     * M = V / a, where a = sqrt(gamma * R * T)
     */
    bool validateMachTemperature(const AirDataMeasurements& air_data);

    /**
     * @brief Validate pressure altitude computation
     *
     * Check if indicated altitude matches expected from pressure
     */
    bool validatePressureAltitude(const AirDataMeasurements& air_data);

    /**
     * @brief Calculate air density at altitude
     */
    float calculateAirDensity(float altitude_ft, float temperature_c) const;

    /**
     * @brief Calculate expected IAS for given TAS and altitude
     */
    float calculateExpectedIAS(float tas_kts, float altitude_ft, float temperature_c) const;

    /**
     * @brief Calculate lift coefficient from current flight conditions
     */
    float calculateLiftCoefficient(float velocity_ms, float air_density, float weight_n) const;

    /**
     * @brief Calculate thrust available at altitude
     */
    float calculateThrustAvailable(float altitude_ft, float mach) const;
};

/**
 * @brief Extended physics validation with historical analysis
 */
class FrozenPitotTrendAnalyzer {
public:
    struct TrendResult {
        bool frozen_pitot_trend_detected = false;
        float trend_confidence = 0.0f;
        float ias_altitude_gradient;      // Should be negative normally
        float energy_rate_violation;      // Energy gain/loss imbalance
        float lift_coefficient_trend;     // Should be relatively stable
        std::vector<std::pair<float, float>> ias_altitude_history; // For visualization
    };

    FrozenPitotTrendAnalyzer();

    /**
     * @brief Analyze trends over time to detect frozen pitot
     */
    TrendResult analyzeTrends(const std::vector<ap::AircraftState>& state_history,
                             const std::vector<AirDataMeasurements>& air_data_history);

    /**
     * @brief Reset trend analysis
     */
    void reset();

private:
    static constexpr size_t MIN_SAMPLES_FOR_TREND = 10;
    static constexpr float FROZEN_PITOT_GRADIENT_THRESHOLD = 0.1f; // Positive gradient indicates frozen

    /**
     * @brief Calculate gradient using least squares regression
     */
    float calculateGradient(const std::vector<std::pair<float, float>>& data) const;

    /**
     * @brief Detect anomalous energy changes
     */
    float detectEnergyAnomaly(const std::vector<ap::AircraftState>& states,
                             const std::vector<AirDataMeasurements>& air_data) const;
};

} // namespace sensors
} // namespace autopilot