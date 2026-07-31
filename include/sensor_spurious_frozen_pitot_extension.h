#pragma once
#include "sensor_spurious_data_detection.h"
#include "sensors/frozen_pitot_detector.h"
#include "ap_types.h"

namespace autopilot {
namespace sensors {

/**
 * @brief Extension to SpuriousDataDetector for frozen pitot tube detection
 *
 * Enhances the existing FREEZE detection with specific frozen pitot patterns
 * while maintaining DO-178C 200ms detection requirement.
 */
class FrozenPitotSpuriousExtension {
public:
    /**
     * @brief Enhanced spurious data event for frozen pitot
     */
    struct FrozenPitotEvent : public SpuriousDataEvent {
        // Additional frozen pitot specific data
        float ias_altitude_correlation;
        float confidence_score;
        bool physics_violation_detected;
        std::string frozen_pitot_diagnostic;
    };

    /**
     * @brief Process airspeed sensor for frozen pitot detection
     *
     * This integrates with SpuriousDataDetector to provide specialized
     * frozen pitot detection within the 200ms requirement.
     *
     * @param detector Reference to the main spurious data detector
     * @param air_data Current air data measurements
     * @param aircraft_state Current aircraft state
     * @param timestamp Data timestamp
     * @return Enhanced detection event if frozen pitot detected
     */
    static std::optional<FrozenPitotEvent> process_frozen_pitot(
        SpuriousDataDetector& detector,
        const AirDataMeasurements& air_data,
        const ap::AircraftState& aircraft_state,
        std::chrono::steady_clock::time_point timestamp
    );

    /**
     * @brief Register frozen pitot detection rules with correlator
     */
    static void register_frozen_pitot_rules(
        MultiSensorCorrelationFramework& correlator
    );

private:
    // Frozen pitot specific validation
    static bool validate_ias_altitude_physics(
        double ias_kts,
        double altitude_ft,
        double vertical_speed_ft_min
    );

    static bool validate_ias_tas_consistency(
        double ias_kts,
        double tas_kts,
        double altitude_ft,
        double temperature_c
    );

    static bool validate_pitot_static_relationship(
        double dynamic_pressure_pa,
        double static_pressure_pa,
        double total_pressure_pa
    );
};

/**
 * @brief Integrated spurious data detector with frozen pitot capability
 */
class EnhancedSpuriousDataDetector : public SpuriousDataDetector {
public:
    EnhancedSpuriousDataDetector(const SpuriousDetectionConfig& config);

    /**
     * @brief Process air data with frozen pitot detection
     */
    std::optional<SpuriousDataEvent> process_air_data(
        const AirDataMeasurements& air_data,
        const ap::AircraftState& aircraft_state,
        std::chrono::steady_clock::time_point timestamp
    );

    /**
     * @brief Get frozen pitot detector for advanced analysis
     */
    FrozenPitotDetector& get_frozen_pitot_detector() {
        return *frozen_pitot_detector_;
    }

private:
    std::unique_ptr<FrozenPitotDetector> frozen_pitot_detector_;
    std::deque<std::pair<AirDataMeasurements, ap::AircraftState>> history_;
    static constexpr size_t HISTORY_SIZE = 10; // 200ms at 50Hz
};

} // namespace sensors
} // namespace autopilot