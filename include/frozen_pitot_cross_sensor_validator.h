#pragma once
#include "cross_sensor_reasonableness_validator.h"
#include "sensors/frozen_pitot_detector.h"
#include "sensors/gps_sensor_interface.h"
#include "ap_types.h"
#include <functional>

namespace autopilot {
namespace sensors {

struct EngineData {
    double n1_percent{0.0};
    double n2_percent{0.0};
    double fuel_flow_pph{0.0};
    double egt_celsius{0.0};
    double thrust_pounds{0.0};
    bool valid{false};
};

/**
 * @brief Cross-sensor validation rules specifically for frozen pitot detection
 *
 * Implements advanced cross-sensor checks to detect frozen pitot tubes by
 * comparing multiple sensor sources and checking for characteristic patterns.
 */
class FrozenPitotCrossSensorValidator {
public:
    /**
     * @brief Frozen pitot cross-sensor validation result
     */
    struct FrozenPitotValidationResult {
        bool frozenPitotDetected{false};
        float confidence{0.0f};
        std::vector<std::string> failedChecks;
        std::vector<std::string> suspiciousPatterns;
        std::chrono::steady_clock::time_point timestamp;
    };

    /**
     * @brief Cross-sensor validation rules for frozen pitot
     */
    enum class FrozenPitotRule {
        IAS_ALTITUDE_CORRELATION,      // IAS incorrectly correlates with altitude
        IAS_GPS_GROUNDSPEED_MISMATCH, // Large unexplained difference
        IAS_INS_VELOCITY_MISMATCH,     // IAS disagrees with INS
        IAS_AOA_LIFT_INCONSISTENCY,    // Lift equation violation
        IAS_POWER_SETTING_MISMATCH,    // IAS doesn't match engine power
        PITOT_STATIC_PRESSURE_ANOMALY, // Pressure relationships wrong
        IAS_VS_ENERGY_IMBALANCE,       // Energy rate doesn't match
        MULTIPLE_PITOT_DISAGREEMENT,   // Pitot probes disagree unusually
        IAS_MACH_TEMPERATURE_VIOLATION,// Mach/temperature relationship wrong
        IAS_TAS_DIVERGENCE            // IAS/TAS relationship violates physics
    };

    FrozenPitotCrossSensorValidator();

    /**
     * @brief Register frozen pitot validation rules with main validator
     */
    static void registerFrozenPitotRules(CrossSensorReasonablenessValidator& validator);

    /**
     * @brief Perform comprehensive frozen pitot cross-sensor validation
     *
     * @param airData Current air data measurements
     * @param state Current aircraft state
     * @param gpsData GPS position/velocity data
     * @param engineData Engine parameters
     * @return Validation result
     */
    FrozenPitotValidationResult validateForFrozenPitot(
        const AirDataMeasurements& airData,
        const ap::AircraftState& state,
        const GPSData& gpsData,
        const EngineData& engineData
    );

    /**
     * @brief Check specific frozen pitot rule
     */
    bool checkRule(
        FrozenPitotRule rule,
        const AirDataMeasurements& airData,
        const ap::AircraftState& state,
        float& confidence
    );

private:
    // Rule implementations
    bool checkIasAltitudeCorrelation(
        const AirDataMeasurements& airData,
        const ap::AircraftState& state,
        float& confidence
    );

    bool checkIasGpsGroundspeedMismatch(
        const AirDataMeasurements& airData,
        const GPSData& gpsData,
        float& confidence
    );

    bool checkIasInsVelocityMismatch(
        const AirDataMeasurements& airData,
        const ap::AircraftState& state,
        float& confidence
    );

    bool checkIasAoaLiftInconsistency(
        const AirDataMeasurements& airData,
        const ap::AircraftState& state,
        float& confidence
    );

    bool checkIasPowerSettingMismatch(
        const AirDataMeasurements& airData,
        const EngineData& engineData,
        const ap::AircraftState& state,
        float& confidence
    );

    bool checkPitotStaticPressureAnomaly(
        const AirDataMeasurements& airData,
        float& confidence
    );

    bool checkIasVsEnergyImbalance(
        const AirDataMeasurements& airData,
        const ap::AircraftState& state,
        float& confidence
    );

    bool checkMultiplePitotDisagreement(
        const std::vector<AirDataMeasurements>& allPitotData,
        float& confidence
    );

    bool checkIasMachTemperatureViolation(
        const AirDataMeasurements& airData,
        float& confidence
    );

    bool checkIasTasDivergence(
        const AirDataMeasurements& airData,
        float& confidence
    );

    // Historical data for correlation analysis
    struct HistoricalData {
        std::deque<AirDataMeasurements> airDataHistory;
        std::deque<ap::AircraftState> stateHistory;
        std::deque<GPSData> gpsHistory;
        std::deque<EngineData> engineHistory;
        static constexpr size_t MAX_HISTORY_SIZE = 50;
    };
    HistoricalData history_;

    // Helper methods
    float calculateCorrelation(
        const std::vector<float>& x,
        const std::vector<float>& y
    );

    float calculateExpectedIas(
        const EngineData& engine,
        float altitude,
        float weight
    );

    float calculateWindComponent(
        const AirDataMeasurements& airData,
        const GPSData& gpsData,
        const ap::AircraftState& state
    );
};

/**
 * @brief Integration helper for cross-sensor validation framework
 */
class FrozenPitotValidationIntegrator {
public:
    /**
     * @brief Create physics validator for frozen pitot detection
     */
    static std::function<CrossSensorReasonablenessValidator::ValidationResult(
        const std::vector<std::shared_ptr<Sensor>>&)>
    createFrozenPitotPhysicsValidator();

    /**
     * @brief Create correlation validator for frozen pitot patterns
     */
    static std::function<bool(double, double)>
    createIasAltitudeCorrelationValidator();

    /**
     * @brief Create energy balance validator
     */
    static std::function<bool(const ap::AircraftState&, const AirDataMeasurements&)>
    createEnergyBalanceValidator();

    /**
     * @brief Add all frozen pitot validation rules to system
     */
    static void integrateAllRules(
        CrossSensorReasonablenessValidator& mainValidator,
        MultiSensorCorrelationFramework& correlator
    );
};

} // namespace sensors
} // namespace autopilot