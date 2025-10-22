#include "../../include/sensor_spurious_frozen_pitot_extension.h"
#include <cmath>

namespace autopilot {
namespace sensors {

std::optional<FrozenPitotSpuriousExtension::FrozenPitotEvent>
FrozenPitotSpuriousExtension::process_frozen_pitot(
    SpuriousDataDetector& detector,
    const AirDataMeasurements& air_data,
    const AircraftState& aircraft_state,
    std::chrono::steady_clock::time_point timestamp) {

    // First, use the standard spurious data detector for basic FREEZE detection
    auto base_event = detector.process_sample(
        "pitot_primary",
        "airspeed",
        air_data.indicated_airspeed_kts,
        timestamp
    );

    // If no basic anomaly detected, check for frozen pitot specific patterns
    if (!base_event || base_event->type != SpuriousDataType::FREEZE) {
        // Check for frozen pitot even without basic freeze detection
        // This is important because frozen pitot might show changing values
        // (increasing with altitude) which wouldn't trigger basic freeze detection

        // Quick physics check
        bool physics_violation = !validate_ias_altitude_physics(
            air_data.indicated_airspeed_kts,
            air_data.pressure_altitude_ft,
            air_data.filtered_vs_ft_min
        );

        bool tas_inconsistent = !validate_ias_tas_consistency(
            air_data.indicated_airspeed_kts,
            air_data.true_airspeed_kts,
            air_data.pressure_altitude_ft,
            air_data.static_air_temperature_c
        );

        // If physics violations detected, create frozen pitot event
        if (physics_violation || tas_inconsistent) {
            FrozenPitotEvent frozen_event;
            frozen_event.type = SpuriousDataType::FREEZE;
            frozen_event.sensor_value = air_data.indicated_airspeed_kts;
            frozen_event.sensor_id = "pitot_primary";
            frozen_event.sensor_type = "airspeed";
            frozen_event.data_timestamp = timestamp;
            frozen_event.detection_timestamp = std::chrono::steady_clock::now();
            frozen_event.detection_latency_us = std::chrono::duration_cast<std::chrono::microseconds>(
                frozen_event.detection_timestamp - timestamp
            );
            frozen_event.safety_critical = true;
            frozen_event.detection_algorithm = "frozen_pitot_physics";
            frozen_event.physics_violation_detected = true;
            frozen_event.confidence_score = (physics_violation ? 0.5f : 0.0f) +
                                          (tas_inconsistent ? 0.5f : 0.0f);
            frozen_event.frozen_pitot_diagnostic = "Frozen pitot suspected: ";
            if (physics_violation) {
                frozen_event.frozen_pitot_diagnostic += "IAS-altitude physics violation; ";
            }
            if (tas_inconsistent) {
                frozen_event.frozen_pitot_diagnostic += "IAS-TAS relationship inconsistent; ";
            }

            return frozen_event;
        }

        return std::nullopt;
    }

    // Enhance the basic freeze event with frozen pitot analysis
    FrozenPitotEvent enhanced_event;
    enhanced_event.type = base_event->type;
    enhanced_event.sensor_value = base_event->sensor_value;
    enhanced_event.expected_value = base_event->expected_value;
    enhanced_event.deviation = base_event->deviation;
    enhanced_event.sensor_id = base_event->sensor_id;
    enhanced_event.sensor_type = base_event->sensor_type;
    enhanced_event.data_timestamp = base_event->data_timestamp;
    enhanced_event.detection_timestamp = base_event->detection_timestamp;
    enhanced_event.detection_latency_us = base_event->detection_latency_us;
    enhanced_event.safety_critical = true;
    enhanced_event.detection_algorithm = "spurious_freeze_enhanced";
    enhanced_event.confidence_score = base_event->confidence_score;

    // Additional frozen pitot checks
    bool physics_ok = validate_ias_altitude_physics(
        air_data.indicated_airspeed_kts,
        air_data.pressure_altitude_ft,
        air_data.filtered_vs_ft_min
    );

    bool tas_ok = validate_ias_tas_consistency(
        air_data.indicated_airspeed_kts,
        air_data.true_airspeed_kts,
        air_data.pressure_altitude_ft,
        air_data.static_air_temperature_c
    );

    bool pressure_ok = validate_pitot_static_relationship(
        air_data.dynamic_pressure_pa,
        air_data.static_pressure_pa,
        air_data.impact_pressure_pa
    );

    enhanced_event.physics_violation_detected = !physics_ok || !tas_ok || !pressure_ok;

    // Calculate IAS-altitude correlation (simplified)
    // In a full implementation, this would use historical data
    enhanced_event.ias_altitude_correlation = 0.0f;

    // Adjust confidence based on frozen pitot indicators
    if (!physics_ok) enhanced_event.confidence_score += 0.2f;
    if (!tas_ok) enhanced_event.confidence_score += 0.2f;
    if (!pressure_ok) enhanced_event.confidence_score += 0.1f;
    enhanced_event.confidence_score = std::min(1.0f, enhanced_event.confidence_score);

    // Diagnostic information
    enhanced_event.frozen_pitot_diagnostic = "Freeze detected with frozen pitot indicators: ";
    if (!physics_ok) enhanced_event.frozen_pitot_diagnostic += "physics violation; ";
    if (!tas_ok) enhanced_event.frozen_pitot_diagnostic += "IAS/TAS mismatch; ";
    if (!pressure_ok) enhanced_event.frozen_pitot_diagnostic += "pressure inconsistency; ";

    return enhanced_event;
}

void FrozenPitotSpuriousExtension::register_frozen_pitot_rules(
    MultiSensorCorrelator& correlator) {

    // Rule 1: IAS should decrease with altitude in climb (constant thrust)
    correlator.add_correlation_rule(
        "airspeed", "altitude",
        [](double ias, double altitude) {
            // This is simplified - would need rate information
            return true; // Placeholder
        }
    );

    // Rule 2: IAS and TAS relationship based on altitude
    correlator.add_correlation_rule(
        "indicated_airspeed", "true_airspeed",
        [](double ias, double tas) {
            // TAS should be higher than IAS at altitude
            // For now, simple check
            return tas >= ias;
        }
    );

    // Rule 3: Dynamic pressure consistency
    correlator.add_correlation_rule(
        "dynamic_pressure", "indicated_airspeed",
        [](double dynamic_pressure, double ias) {
            // IAS = k * sqrt(dynamic_pressure)
            // where k depends on units and air density
            const double k = 1.94384f * std::sqrt(2.0f / 1.225f); // Approximate
            double calculated_ias = k * std::sqrt(std::abs(dynamic_pressure));
            return std::abs(calculated_ias - ias) < 5.0; // 5 knot tolerance
        }
    );

    // Rule 4: Pitot pressure relationship
    correlator.add_correlation_rule(
        "pitot_pressure", "static_pressure",
        [](double pitot, double static_pressure) {
            // Pitot should be >= static pressure
            return pitot >= static_pressure;
        }
    );
}

bool FrozenPitotSpuriousExtension::validate_ias_altitude_physics(
    double ias_kts,
    double altitude_ft,
    double vertical_speed_ft_min) {

    // Skip validation if not climbing/descending significantly
    if (std::abs(vertical_speed_ft_min) < 100) {
        return true;
    }

    // Frozen pitot signature:
    // - Climbing: IAS increases (wrong)
    // - Descending: IAS decreases (wrong)
    //
    // This is a simplified check - in reality would need historical data
    // to properly detect the correlation

    // For now, check if IAS is reasonable for altitude
    // At higher altitudes, IAS should be lower for same TAS
    if (altitude_ft > 20000 && ias_kts > 300) {
        return false; // Suspiciously high IAS at altitude
    }

    if (altitude_ft > 30000 && ias_kts > 250) {
        return false; // Very suspicious
    }

    return true;
}

bool FrozenPitotSpuriousExtension::validate_ias_tas_consistency(
    double ias_kts,
    double tas_kts,
    double altitude_ft,
    double temperature_c) {

    // Calculate expected TAS from IAS
    // TAS = IAS * sqrt(rho0/rho)

    // Standard sea level density
    const double rho0 = 1.225; // kg/m³

    // Calculate density at altitude
    double temperature_k = temperature_c + 273.15;
    double pressure_ratio = std::pow(1.0 - 0.0065 * altitude_ft * 0.3048 / 288.15, 5.256);
    double density_ratio = pressure_ratio * 288.15 / temperature_k;
    double rho = rho0 * density_ratio;

    // Expected TAS
    double expected_tas = ias_kts / std::sqrt(density_ratio);

    // Check consistency (allow 10% error)
    double error_percent = std::abs(tas_kts - expected_tas) / expected_tas * 100.0;

    return error_percent < 10.0;
}

bool FrozenPitotSpuriousExtension::validate_pitot_static_relationship(
    double dynamic_pressure_pa,
    double static_pressure_pa,
    double total_pressure_pa) {

    // Basic relationship: total = static + dynamic
    double calculated_total = static_pressure_pa + dynamic_pressure_pa;

    // Check consistency (allow 2% error)
    double error_percent = std::abs(total_pressure_pa - calculated_total) / total_pressure_pa * 100.0;

    return error_percent < 2.0;
}

// EnhancedSpuriousDataDetector implementation

EnhancedSpuriousDataDetector::EnhancedSpuriousDataDetector(
    const SpuriousDetectionConfig& config)
    : SpuriousDataDetector(config) {

    frozen_pitot_detector_ = std::make_unique<FrozenPitotDetector>();
}

std::optional<SpuriousDataEvent> EnhancedSpuriousDataDetector::process_air_data(
    const AirDataMeasurements& air_data,
    const AircraftState& aircraft_state,
    std::chrono::steady_clock::time_point timestamp) {

    // Add to history
    history_.emplace_back(air_data, aircraft_state);
    if (history_.size() > HISTORY_SIZE) {
        history_.pop_front();
    }

    // First, try standard spurious detection on airspeed
    auto base_result = process_sample(
        "airspeed_primary",
        "airspeed",
        air_data.indicated_airspeed_kts,
        timestamp
    );

    // Run frozen pitot detection
    auto frozen_result = frozen_pitot_detector_->detect(
        air_data,
        aircraft_state,
        {} // Probe status would come from pitot static driver
    );

    // If frozen pitot is confirmed and no base anomaly, create event
    if (frozen_result.status == FrozenPitotDetector::DetectionStatus::CONFIRMED ||
        frozen_result.status == FrozenPitotDetector::DetectionStatus::CRITICAL) {

        SpuriousDataEvent event;
        event.type = SpuriousDataType::FREEZE;
        event.sensor_value = air_data.indicated_airspeed_kts;
        event.sensor_id = "airspeed_primary";
        event.sensor_type = "airspeed";
        event.data_timestamp = timestamp;
        event.detection_timestamp = frozen_result.detection_time;
        event.detection_latency_us = std::chrono::duration_cast<std::chrono::microseconds>(
            frozen_result.detection_time - timestamp
        );
        event.safety_critical = true;
        event.detection_algorithm = "frozen_pitot_detector";
        event.confidence_score = frozen_result.indicators.confidence_score;

        // Ensure we meet 200ms requirement
        if (event.detection_latency_us.count() > 200000) {
            // Log warning - detection took too long
            event.detection_algorithm += "_DELAYED";
        }

        return event;
    }

    // Return base result if no frozen pitot detected
    return base_result;
}

} // namespace sensors
} // namespace autopilot